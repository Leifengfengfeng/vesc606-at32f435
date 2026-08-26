/*
	Copyright 2016 - 2022 Benjamin Vedder	benjamin@vedder.se

	This file is part of the VESC firmware.

	The VESC firmware is free software: you can redistribute it and/or modify
	it under the terms of the GNU General Public License as published by
	the Free Software Foundation, either version 3 of the License, or
	(at your option) any later version.

	The VESC firmware is distributed in the hope that it will be useful,
	but WITHOUT ANY WARRANTY; without even the implied warranty of
	MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
	GNU General Public License for more details.

	You should have received a copy of the GNU General Public License
	along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#pragma GCC push_options
#pragma GCC optimize("Os")

#include "mc_interface.h"
#include "mcpwm.h"
#include "mcpwm_foc.h"
#include "ledpwm.h"
#include "at32f435_437_conf.h"
#include "hw.h"
#include "terminal.h"
#include "utils_math.h"
#include "utils_sys.h"
#include "ch.h"
#include "hal.h"
#include "commands.h"
#include "encoder/encoder.h"
#include "buffer.h"
#include "comm_can.h"
#include "shutdown.h"
#include "app.h"
#include "mempools.h"
#include "crc.h"
#include "bms.h"
#include "events.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

// 模块说明（中文）:
// 本文件实现了电机控制接口层（Motor Control Interface），它位于上层应用与底层 PWM/FOC 实现之间，
// 提供统一的对外 API：设置占空比、速度、位置、电流、开环/闭环模式切换、手刹、断电/释放等操作；
// 同时提供若干运行状态查询函数（电流、电压、功率、里程计、转速、故障码等）。
//
// 实现要点：
// - 支持 BLDC/DC 与 FOC 两种底层实现，函数内部会根据当前配置选择调用 `mcpwm_...` 或 `mcpwm_foc_...`。
// - 对某些操作在调用前会触发 `SHUTDOWN_RESET()` 以清除看门狗/安全状态，并调用 `mc_interface_try_input()`
//   检查是否允许接受新的输入命令。
// - 多电机硬件支持（DUAL_MOTORS / DUAL_PARALLEL）：线程可选择操作特定电机，内部使用 `motor_now()` 获取
//   当前线程对应的电机状态结构。
// - 本文件还维护了若干用于运行统计、采样缓存、故障信息和配置备份的全局变量。

// Macros
#define DIR_MULT (motor_now()->m_conf.m_invert_direction ? -1.0 : 1.0)

// Global variables
volatile uint16_t ADC_Value[HW_ADC_CHANNELS + HW_ADC_CHANNELS_EXTRA];
volatile float ADC_curr_norm_value[6];
volatile float ADC_curr_raw[6];

typedef struct
{
	mc_configuration m_conf;
	mc_fault_code m_fault_now;
	setup_stats m_stats;
	int m_ignore_iterations;
	int m_drv_fault_iterations;
	unsigned int m_cycles_running;
	bool m_lock_enabled;
	bool m_lock_override_once;
	float m_motor_current_sum;
	float m_input_current_sum;
	float m_motor_current_iterations;
	float m_input_current_iterations;
	float m_motor_id_sum;
	float m_motor_iq_sum;
	float m_motor_id_iterations;
	float m_motor_iq_iterations;
	float m_motor_vd_sum;
	float m_motor_vq_sum;
	float m_motor_vd_iterations;
	float m_motor_vq_iterations;
	float m_amp_seconds;
	float m_amp_seconds_charged;
	float m_watt_seconds;
	float m_watt_seconds_charged;
	float m_position_set;
	float m_temp_fet;
	float m_temp_motor;
	float m_gate_driver_voltage;
	float m_motor_current_unbalance;
	float m_motor_current_unbalance_error_rate;
	float m_f_samp_now;
	float m_input_voltage_filtered;
	float m_input_voltage_filtered_slower;
	float m_temp_override;
	float m_i_in_filter;

	// Backup data counters
	uint64_t m_odometer_last;
	uint64_t m_runtime_last;
} motor_if_state_t; // 电机接口状态结构：包含配置、故障、统计、滤波和累计能量/里程计等运行时数据

// Private variables
static volatile motor_if_state_t m_motor_1;
#ifdef HW_HAS_DUAL_MOTORS
static volatile motor_if_state_t m_motor_2;
#endif

// 采样（Sampling）相关变量说明：
// 这些数组用于在调试/采样模式下缓存采样数据（电流、电压、相位、状态等）。
// 使用了特定的 RAM 分区（section ".ram4"）以保证在实时中断中可用且速度较快。
// m_sample_len/m_sample_int 等变量控制采样长度、采样间隔与触发等行为。
// m_sample_mode 指示当前采样模式（调试时选择显示的信号）。
// m_sample_is_second_motor 指示当前采样是否为第二个电机（在双电机硬件上）。
// m_gnss、m_wheel_speed_override 等为额外的采样/覆盖用途状态。
// 请根据采样需求在运行时通过相应接口启动/停止采样并通过 send_func_sample 发送数据。
//
// Sampling variables
#ifndef ADC_SAMPLE_MAX_LEN
#define ADC_SAMPLE_MAX_LEN 1000 // 20 byte per sample
#endif
__attribute__((section(".ram4"))) static volatile int16_t m_curr0_samples[ADC_SAMPLE_MAX_LEN];
__attribute__((section(".ram4"))) static volatile int16_t m_curr1_samples[ADC_SAMPLE_MAX_LEN];
__attribute__((section(".ram4"))) static volatile int16_t m_curr2_samples[ADC_SAMPLE_MAX_LEN];
__attribute__((section(".ram4"))) static volatile int16_t m_ph1_samples[ADC_SAMPLE_MAX_LEN];
__attribute__((section(".ram4"))) static volatile int16_t m_ph2_samples[ADC_SAMPLE_MAX_LEN];
__attribute__((section(".ram4"))) static volatile int16_t m_ph3_samples[ADC_SAMPLE_MAX_LEN];
__attribute__((section(".ram4"))) static volatile int16_t m_vzero_samples[ADC_SAMPLE_MAX_LEN];
__attribute__((section(".ram4"))) static volatile uint8_t m_status_samples[ADC_SAMPLE_MAX_LEN];
__attribute__((section(".ram4"))) static volatile int16_t m_curr_fir_samples[ADC_SAMPLE_MAX_LEN];
__attribute__((section(".ram4"))) static volatile int16_t m_f_sw_samples[ADC_SAMPLE_MAX_LEN];
__attribute__((section(".ram4"))) static volatile int8_t m_phase_samples[ADC_SAMPLE_MAX_LEN];

static volatile int m_sample_len;
static volatile int m_sample_int;
static volatile bool m_sample_raw;
static volatile debug_sampling_mode m_sample_mode;
static volatile debug_sampling_mode m_sample_mode_last;
static volatile int m_sample_offset_last;
static volatile int m_sample_now;
static volatile int m_sample_trigger;
static volatile float m_last_adc_duration_sample;
static volatile bool m_sample_is_second_motor;
static volatile gnss_data m_gnss = {0};
static volatile bool m_wheel_speed_override = false;
static volatile float m_wheel_speed_override_value = 0.0;

typedef struct
{
	bool is_second_motor;
	mc_fault_code fault_code;
	const char *info_str;
	int info_argn;
	float info_args[2];
} fault_data_local;

static volatile fault_data_local m_fault_data = {0, FAULT_CODE_NONE, 0, 0, {0, 0}};

// 私有函数声明（Private functions）
// 这些函数仅在本文件内部使用：
// - update_override_limits: 根据当前配置和运行时状态更新限制值（例如最大电流/斜坡等），
//   以便外部命令或界面反映配置变更。
// - run_timer_tasks: 由定时线程周期执行一些定时维护任务（统计、状态更新等）。
// - update_stats: 周期性统计运行数据（电流/功率累加、温度等）。
// - motor_now: 返回当前线程对应的 `motor_if_state_t` 指针（支持双电机场景）。
// - send_sample_block: 将采样缓存打包并通过回调发送。
//
// 这些函数一般不对外暴露，但构成了 mc_interface 功能的内部实现细节。
//
// Private functions
static void update_override_limits(volatile motor_if_state_t *motor, volatile mc_configuration *conf);
static void run_timer_tasks(volatile motor_if_state_t *motor);
static void update_stats(volatile motor_if_state_t *motor);
static volatile motor_if_state_t *motor_now(void);
static void send_sample_block(int ind, int offset);

// Function pointers
static void (*pwn_done_func)(void) = 0;
static void (*volatile send_func_sample)(unsigned char *data, unsigned int len) = 0;

// 线程及其工作区说明：
// - timer_thread: 周期性定时器线程，用于周期性统计、状态更新和维护（例如采样触发、故障检测等）。
// - sample_send_thread: 将采样数据从环形缓存或临时缓冲发送到请求方（通常用于调试通信通道）。
// - fault_stop_thread: 在发生致命故障时负责执行停止流程（断开电机、记录状态并回调）。
// - stat_thread: 统计线程，定期将统计数据写入持久化或输出到上层接口。
//
// 注意：线程优先级应根据实时性要求设置，某些线程运行在较高优先级以满足控制与安全需求。
//
// Threads
static THD_WORKING_AREA(timer_thread_wa, 512);
static THD_FUNCTION(timer_thread, arg);
static THD_WORKING_AREA(sample_send_thread_wa, 512);
static THD_FUNCTION(sample_send_thread, arg);
static thread_t *sample_send_tp;
static THD_WORKING_AREA(fault_stop_thread_wa, 512);
static THD_FUNCTION(fault_stop_thread, arg);
static thread_t *fault_stop_tp;
static THD_WORKING_AREA(stat_thread_wa, 512);
static THD_FUNCTION(stat_thread, arg);

void mc_interface_init(void)
{
	memset((void *)&m_motor_1, 0, sizeof(motor_if_state_t));
#ifdef HW_HAS_DUAL_MOTORS
	memset((void *)&m_motor_2, 0, sizeof(motor_if_state_t));
#endif

	conf_general_read_mc_configuration((mc_configuration *)&m_motor_1.m_conf, false);
#ifdef HW_HAS_DUAL_MOTORS
	conf_general_read_mc_configuration((mc_configuration *)&m_motor_2.m_conf, true);
#endif

#ifdef HW_HAS_DUAL_MOTORS
	m_motor_1.m_conf.motor_type = MOTOR_TYPE_FOC;
	m_motor_2.m_conf.motor_type = MOTOR_TYPE_FOC;
#endif

	m_last_adc_duration_sample = 0.0;
	m_sample_len = 1000;
	m_sample_int = 1;
	m_sample_now = 0;
	m_sample_raw = false;
	m_sample_trigger = 0;
	m_sample_mode = DEBUG_SAMPLING_OFF;
	m_sample_mode_last = DEBUG_SAMPLING_OFF;
	m_sample_offset_last = 0;
	m_sample_is_second_motor = false;

	// 重置统计数据（清空累计量、计数器等）以确保从干净的初始状态开始
	mc_interface_stat_reset();

	// 启动后台线程：定时器、采样发送、故障处理与统计线程
	// 这些线程执行周期性维护任务、采样数据发送和故障终止等功能
	// 线程启动顺序与目的：
	// 1. timer_thread：每 1ms 执行 run_timer_tasks，用于维护/采样/限制更新（实时性最高）。
	// 2. sample_send_thread：负责将采样缓冲打包并通过回调发送（优先级稍低）。
	// 3. fault_stop_thread：高优先级的故障处理线程，确保在故障时快速停止 PWM 并记录日志。
	// 4. stat_thread：较低优先级的统计聚合线程，用于周期性更新统计信息并写入备份。
	chThdCreateStatic(timer_thread_wa, sizeof(timer_thread_wa), NORMALPRIO, timer_thread, NULL);
	chThdCreateStatic(sample_send_thread_wa, sizeof(sample_send_thread_wa), NORMALPRIO - 1, sample_send_thread, NULL);
	chThdCreateStatic(fault_stop_thread_wa, sizeof(fault_stop_thread_wa), HIGHPRIO - 3, fault_stop_thread, NULL);
	chThdCreateStatic(stat_thread_wa, sizeof(stat_thread_wa), NORMALPRIO, stat_thread, NULL);

	// 保存当前线程选择并切换到电机 1 上下文，以便下面对驱动器的配置作用于主电机
	int motor_old = mc_interface_get_motor_thread();
	mc_interface_select_motor_thread(1);
#ifdef HW_HAS_DRV8301
	drv8301_set_oc_mode(motor_now()->m_conf.m_drv8301_oc_mode);
	drv8301_set_oc_adj(motor_now()->m_conf.m_drv8301_oc_adj);
#elif defined(HW_HAS_DRV8320S)
	drv8320s_set_oc_mode(motor_now()->m_conf.m_drv8301_oc_mode);
	drv8320s_set_oc_adj(motor_now()->m_conf.m_drv8301_oc_adj);
#elif defined(HW_HAS_DRV8323S)
	drv8323s_set_oc_mode(motor_now()->m_conf.m_drv8301_oc_mode);
	drv8323s_set_oc_adj(motor_now()->m_conf.m_drv8301_oc_adj);
	DRV8323S_CUSTOM_SETTINGS();
#endif

#if defined HW_HAS_DUAL_MOTORS || defined HW_HAS_DUAL_PARALLEL
	mc_interface_select_motor_thread(2);
#ifdef HW_HAS_DRV8301
	drv8301_set_oc_mode(motor_now()->m_conf.m_drv8301_oc_mode);
	drv8301_set_oc_adj(motor_now()->m_conf.m_drv8301_oc_adj);
#elif defined(HW_HAS_DRV8320S)
	drv8320s_set_oc_mode(motor_now()->m_conf.m_drv8301_oc_mode);
	drv8320s_set_oc_adj(motor_now()->m_conf.m_drv8301_oc_adj);
#elif defined(HW_HAS_DRV8323S)
	drv8323s_set_oc_mode(motor_now()->m_conf.m_drv8301_oc_mode);
	drv8323s_set_oc_adj(motor_now()->m_conf.m_drv8301_oc_adj);
	DRV8323S_CUSTOM_SETTINGS();
#endif
#endif
	mc_interface_select_motor_thread(motor_old);

	encoder_init(&motor_now()->m_conf);

	// 初始化编码器之后初始化底层驱动实现：
	// 步骤：先确保编码器可用（有些控制模式依赖编码器），然后根据当前配置的 motor_type 初始化对应的 PWM/FOC 模块。
	// 这一步可能会配置中断、定时器、DMA 与电流传感器偏置等硬件资源。
	switch (motor_now()->m_conf.motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		// BLDC/DC 的 mcpwm 实现负责 PWM 输出与开关频率控制
		mcpwm_init(&motor_now()->m_conf); // 这里决定阉割掉BLDC/DC
		break;

	case MOTOR_TYPE_FOC:
		// FOC 实现需要两套配置（双电机平台）或同一配置两次（单电机）来初始化控制器
#ifdef HW_HAS_DUAL_MOTORS
		mcpwm_foc_init((mc_configuration *)&m_motor_1.m_conf, (mc_configuration *)&m_motor_2.m_conf);
#else
		mcpwm_foc_init((mc_configuration *)&m_motor_1.m_conf, (mc_configuration *)&m_motor_1.m_conf);
#endif
		break;

	default:
		break;
	}

	bms_init((bms_config *)&m_motor_1.m_conf.bms);
}

int mc_interface_motor_now(void)
{
#if defined HW_HAS_DUAL_MOTORS || defined HW_HAS_DUAL_PARALLEL
	int isr_motor = mcpwm_foc_isr_motor();
	int thd_motor = chThdGetSelfX()->motor_selected;

	// 决定当前上下文应控制哪个电机：
	// 步骤：
	// 1. 优先使用 ISR 指示的电机（mcpwm_foc_isr_motor），因为中断上下文代表实时控制路径。
	// 2. 若 ISR 未指定，则使用当前线程局部存储的选择（chThdGetSelfX()->motor_selected）。
	// 3. 否则默认返回 1（单电机或未指定时的默认电机）。
	if (isr_motor > 0)
	{
		return isr_motor;
	}
	else if (thd_motor > 0)
	{
		return thd_motor;
	}
	else
	{
		return 1;
	}
#else
	return 1;
#endif
}

// 说明：该函数在中断或线程上下文中被调用，用于决定当前应该控制哪个电机（单电机时恒为 1）。
// 在双电机硬件上，优先使用 ISR（中断服务例程）所指示的电机，其次为线程本地选择，最后默认 1。

/**
 * Select motor for current thread. When a thread has a motor selected,
 * the mc_interface functions will use that motor for that thread. This
 * is only relevant for dual motor hardware.
 *
 * @param motor
 * 0: no specific motor selected, the last motor will be used.
 * 1: motor 1 selected (default).
 * 2: motor 2 selected.
 */
void mc_interface_select_motor_thread(int motor)
{
#if defined HW_HAS_DUAL_MOTORS || defined HW_HAS_DUAL_PARALLEL
	if (motor == 0 || motor == 1 || motor == 2)
	{
		// 将当前线程的 motor_selected 字段设置为选择的电机编号（0 表示不指定）
		// 步骤：
		// 1. 获取当前线程控制块 chThdGetSelfX()。
		// 2. 将其 motor_selected 字段设置为传入值（0/1/2）。
		// 3. 该值供 mc_interface_motor_now 在非中断上下文时选择当前电机使用。
		chThdGetSelfX()->motor_selected = motor;
	}
#else
	(void)motor;
#endif
}

/**
 * Get the motor selected for the current thread.
 *
 * @return
 * 0: no specific motor selected, the last motor will be used.
 * 1: motor 1 selected (default).
 * 2: motor 2 selected.
 */
int mc_interface_get_motor_thread(void)
{
	// 返回当前线程选择的电机编号（0 表示未指定，1/2 表示相应电机）
	// 步骤：
	// 1. 访问当前线程控制块 chThdGetSelfX()。
	// 2. 读取并返回其 motor_selected 字段，该字段由 mc_interface_select_motor_thread 设置。
	// 3. 函数只读取值并返回，不做任何写入或安全检查。
	return chThdGetSelfX()->motor_selected;
}

// 获取当前线程选择的电机编号（与 mc_interface_select_motor_thread 配对使用）

// 返回当前线程/中断上下文对应的 `mc_configuration` 指针。
// 步骤：
// 1. 根据当前线程或中断上下文（motor_now()）选取对应电机的配置副本。
// 2. 返回指向该配置的指针以供只读查询。请注意调用者不应在未拷贝的情况下修改该指针指向的内容。
const volatile mc_configuration *mc_interface_get_configuration(void)
{
	// 返回当前线程/中断上下文对应电机的配置指针（只读）
	// 步骤：
	// 1. 调用 motor_now() 获取当前线程或 ISR 对应的 motor_if_state_t 指针，该函数会根据中断或线程选择正确的电机实例。
	// 2. 返回该结构体内的 m_conf 字段地址，调用者可以读取配置但不应直接修改它。
	// 3. 若需要修改配置，应先拷贝到临时 mc_configuration，修改后通过 mc_interface_set_configuration 应用。
	return &motor_now()->m_conf;
}

void mc_interface_set_configuration(mc_configuration *configuration)
{
	volatile motor_if_state_t *motor = motor_now();

#if defined HW_HAS_DUAL_PARALLEL
	configuration->motor_type = MOTOR_TYPE_FOC;
#else
#ifdef HW_HAS_DUAL_MOTORS
#ifndef HW_SET_SINGLE_MOTOR
	configuration->motor_type = MOTOR_TYPE_FOC;
#endif
#endif
#endif

	// 如果传感器端口模式发生改变，需要重初始化编码器接口以应用新配置
	if (motor->m_conf.m_sensor_port_mode != configuration->m_sensor_port_mode)
	{
		encoder_deinit();			 // 释放旧的编码器资源
		encoder_init(configuration); // 用新配置初始化编码器
	}
	else
	{
		// 否则只是更新编码器的运行配置（参数热更新）
		encoder_update_config(configuration);
	}

#ifdef HW_HAS_DRV8301
	drv8301_set_oc_mode(configuration->m_drv8301_oc_mode);
	drv8301_set_oc_adj(configuration->m_drv8301_oc_adj);
#elif defined(HW_HAS_DRV8320S)
	drv8320s_set_oc_mode(configuration->m_drv8301_oc_mode);
	drv8320s_set_oc_adj(configuration->m_drv8301_oc_adj);
#elif defined(HW_HAS_DRV8323S)
	drv8323s_set_oc_mode(configuration->m_drv8301_oc_mode);
	drv8323s_set_oc_adj(configuration->m_drv8301_oc_adj);
#endif

	// 上面的驱动芯片配置步骤：
	// 步骤说明：
	// 1. 根据编译时检测到的驱动芯片（DRV8301/DRV8320S/DRV8323S）调用相应的 API。
	// 2. 这些调用会设置驱动器的过流模式与校准偏移，使硬件保护逻辑与新的配置一致。
	// 3. 该操作是对硬件的直接配置，不会改变运行时的控制逻辑，但必须在电机启动前完成。

#ifdef HW_HAS_DUAL_PARALLEL
	mc_interface_select_motor_thread(2);
#ifdef HW_HAS_DRV8301
	drv8301_set_oc_mode(configuration->m_drv8301_oc_mode);
	drv8301_set_oc_adj(configuration->m_drv8301_oc_adj);
#elif defined(HW_HAS_DRV8320S)
	drv8320s_set_oc_mode(configuration->m_drv8301_oc_mode);
	drv8320s_set_oc_adj(configuration->m_drv8301_oc_adj);
#elif defined(HW_HAS_DRV8323S)
	drv8323s_set_oc_mode(configuration->m_drv8301_oc_mode);
	drv8323s_set_oc_adj(configuration->m_drv8301_oc_adj);
#endif
	mc_interface_select_motor_thread(1);
#endif

	// 如果电机类型改变（例如从 BLDC 切换到 FOC），需要反初始化并重新初始化底层实现
	if (motor->m_conf.motor_type != configuration->motor_type)
	{
		// 电机类型变更流程（安全步骤）：
		// 1. 反初始化底层驱动以确保之前运行时状态/中断/DMA 被安全停用。
		// 2. 释放底层资源后再根据新的类型重新初始化对应实现。
		// 注意：反初始化顺序需要谨慎，以避免在反初始化后留下未处理的中断或 DMA 回调。
		mcpwm_deinit();
		mcpwm_foc_deinit();

#ifdef HW_SET_SINGLE_MOTOR
		if (configuration->motor_type == MOTOR_TYPE_FOC)
		{
			hw_init_gpio();
		}
		else
		{
			HW_SET_SINGLE_MOTOR();
		}
#endif

		// 更新当前 motor 的配置副本
		motor->m_conf = *configuration;

		// 根据新的 motor_type 初始化相应的底层驱动
		switch (motor->m_conf.motor_type)
		{
		case MOTOR_TYPE_BLDC:
		case MOTOR_TYPE_DC:
			// 初始化 BLDC/DC 的 mcpwm 实现：此调用会设置 PWM 定时器、GPIO 及相关回调
			mcpwm_init(&motor->m_conf); // 这里决定阉割掉BLDC/DC
			break;

		case MOTOR_TYPE_FOC:
			// 初始化 FOC 实现：需要为每个电机传入其配置
			// 在双电机平台上，将两个独立的配置传入 FOC 初始化函数
#ifdef HW_HAS_DUAL_MOTORS
			mcpwm_foc_init((mc_configuration *)&m_motor_1.m_conf, (mc_configuration *)&m_motor_2.m_conf);
#else
			// 单电机平台传入同一配置两次以匹配接口签名
			mcpwm_foc_init((mc_configuration *)&m_motor_1.m_conf, (mc_configuration *)&m_motor_1.m_conf);
#endif
			break;

		default:
			break;
		}
	}
	else
	{
		motor->m_conf = *configuration;
	}

	// 更新运行时的覆盖限制（例如最大电流/电压等），保证新配置下的保护阈值生效
	update_override_limits(motor, &motor->m_conf);

	switch (motor->m_conf.motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		mcpwm_set_configuration(&motor->m_conf);
		break;

	case MOTOR_TYPE_FOC:
#ifdef HW_HAS_DUAL_MOTORS
		if (motor == &m_motor_1)
		{
			m_motor_2.m_conf.foc_f_zv = motor->m_conf.foc_f_zv;
			m_motor_2.m_conf.motor_type = motor->m_conf.motor_type;
		}
		else
		{
			m_motor_1.m_conf.foc_f_zv = motor->m_conf.foc_f_zv;
			m_motor_1.m_conf.motor_type = motor->m_conf.motor_type;
		}
#endif
		mcpwm_foc_set_configuration((mc_configuration *)&motor->m_conf);
		break;

	default:
		break;
	}

	// 重新初始化 BMS（电池管理）配置以应用新的 BMS 参数
	bms_init(&configuration->bms);
}

bool mc_interface_dccal_done(void)
{
	// 检查 DC 偏置校准（DC calibration）是否完成。
	// 步骤：
	// 1. 根据当前电机类型选择对应的底层查询接口（BLDC/DC 的 mcpwm 或 FOC 的 mcpwm_foc）。
	// 2. 底层返回 true 表示偏置校准已经完成并且电流传感器偏置稳定，可用于后续的电流基准检测与容错判断。
	bool ret = false;
	switch (motor_now()->m_conf.motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		ret = mcpwm_is_dccal_done();
		break;

	case MOTOR_TYPE_FOC:
		ret = mcpwm_foc_is_dccal_done();
		break;

	default:
		break;
	}

	return ret;
}

// 检查直流偏置校准（DC calibration）是否完成，针对不同底层实现调用相应查询函数

/**
 * Set a function that should be called after each PWM cycle.
 *
 * Note: this function is called from an interrupt.
 *
 * @param p_func
 * The function to be called. 0 will not call any function.
 */
void mc_interface_set_pwm_callback(void (*p_func)(void))
{
	// 设置 PWM 周期完成时的回调函数（中断上下文调用）。
	// 步骤：
	// 1. 接收外部提供的函数指针 `p_func`，NULL 表示取消回调。
	// 2. 将函数指针原子地写入模块级静态变量 `pwn_done_func`。
	// 3. 由底层 ISR 在每次 PWM 周期结束时检查该指针并调用（因此回调必须是短的中断安全函数）。
	pwn_done_func = p_func;
}

/**
 * Lock the control by disabling all control commands.
 */
void mc_interface_lock(void)
{
	// 锁定控制接口，禁止处理外部控制命令（除非使用一次性覆盖）。
	// 步骤：
	// 1. 通过 `motor_now()` 获取当前线程/中断上下文对应的 `motor_if_state_t` 指针。
	// 2. 将 `m_lock_enabled` 设置为 true，后续 `mc_interface_try_input()` 会以此拒绝输入。
	motor_now()->m_lock_enabled = true;
}

/**
 * Unlock all control commands.
 */
void mc_interface_unlock(void)
{
	// 解除控制接口锁定，恢复外部控制命令接收。
	// 步骤：获取当前线程对应的电机状态结构并将 `m_lock_enabled` 清零。
	motor_now()->m_lock_enabled = false;
}

/**
 * Allow just one motor control command in the locked state.
 */
void mc_interface_lock_override_once(void)
{
	// 在锁定状态下允许一次性覆盖输入：下一次有效输入会被允许且该标志随后被清除。
	// 步骤：将 `m_lock_override_once` 置为 true，`mc_interface_try_input()` 在允许一次性输入后会把此标志重置。
	motor_now()->m_lock_override_once = true;
}

mc_fault_code mc_interface_get_fault(void)
{
	// 返回当前线程/中断上下文对应电机的最近故障码（只读）。
	// 步骤：直接读取 `motor_now()->m_fault_now` 并返回给调用方；不做任何清除或修改。
	return motor_now()->m_fault_now;
}

// 将 `mc_fault_code` 枚举转换成易读的字符串，便于日志输出与调试。
// 步骤：根据传入的故障码返回对应的常量字符串；未匹配的码返回 "Unknown fault"。
const char *mc_interface_fault_to_string(mc_fault_code fault)
{
	switch (fault)
	{
	case FAULT_CODE_NONE:
		return "FAULT_CODE_NONE";
		break;
	case FAULT_CODE_OVER_VOLTAGE:
		return "FAULT_CODE_OVER_VOLTAGE";
		break;
	case FAULT_CODE_UNDER_VOLTAGE:
		return "FAULT_CODE_UNDER_VOLTAGE";
		break;
	case FAULT_CODE_DRV:
		return "FAULT_CODE_DRV";
		break;
	case FAULT_CODE_ABS_OVER_CURRENT:
		return "FAULT_CODE_ABS_OVER_CURRENT";
		break;
	case FAULT_CODE_OVER_TEMP_FET:
		return "FAULT_CODE_OVER_TEMP_FET";
		break;
	case FAULT_CODE_OVER_TEMP_MOTOR:
		return "FAULT_CODE_OVER_TEMP_MOTOR";
		break;
	case FAULT_CODE_GATE_DRIVER_OVER_VOLTAGE:
		return "FAULT_CODE_GATE_DRIVER_OVER_VOLTAGE";
		break;
	case FAULT_CODE_GATE_DRIVER_UNDER_VOLTAGE:
		return "FAULT_CODE_GATE_DRIVER_UNDER_VOLTAGE";
		break;
	case FAULT_CODE_MCU_UNDER_VOLTAGE:
		return "FAULT_CODE_MCU_UNDER_VOLTAGE";
		break;
	case FAULT_CODE_BOOTING_FROM_WATCHDOG_RESET:
		return "FAULT_CODE_BOOTING_FROM_WATCHDOG_RESET";
		break;
	case FAULT_CODE_ENCODER_SPI:
		return "FAULT_CODE_ENCODER_SPI";
		break;
	case FAULT_CODE_ENCODER_SINCOS_BELOW_MIN_AMPLITUDE:
		return "FAULT_CODE_ENCODER_SINCOS_BELOW_MIN_AMPLITUDE";
		break;
	case FAULT_CODE_ENCODER_SINCOS_ABOVE_MAX_AMPLITUDE:
		return "FAULT_CODE_ENCODER_SINCOS_ABOVE_MAX_AMPLITUDE";
		break;
	case FAULT_CODE_FLASH_CORRUPTION:
		return "FAULT_CODE_FLASH_CORRUPTION";
	case FAULT_CODE_FLASH_CORRUPTION_APP_CFG:
		return "FAULT_CODE_FLASH_CORRUPTION_APP_CFG";
	case FAULT_CODE_FLASH_CORRUPTION_MC_CFG:
		return "FAULT_CODE_FLASH_CORRUPTION_MC_CFG";
	case FAULT_CODE_HIGH_OFFSET_CURRENT_SENSOR_1:
		return "FAULT_CODE_HIGH_OFFSET_CURRENT_SENSOR_1";
	case FAULT_CODE_HIGH_OFFSET_CURRENT_SENSOR_2:
		return "FAULT_CODE_HIGH_OFFSET_CURRENT_SENSOR_2";
	case FAULT_CODE_HIGH_OFFSET_CURRENT_SENSOR_3:
		return "FAULT_CODE_HIGH_OFFSET_CURRENT_SENSOR_3";
	case FAULT_CODE_UNBALANCED_CURRENTS:
		return "FAULT_CODE_UNBALANCED_CURRENTS";
	case FAULT_CODE_BRK:
		return "FAULT_CODE_BRK";
	case FAULT_CODE_RESOLVER_LOT:
		return "FAULT_CODE_RESOLVER_LOT";
	case FAULT_CODE_RESOLVER_DOS:
		return "FAULT_CODE_RESOLVER_DOS";
	case FAULT_CODE_RESOLVER_LOS:
		return "FAULT_CODE_RESOLVER_LOS";
	case FAULT_CODE_ENCODER_NO_MAGNET:
		return "FAULT_CODE_ENCODER_NO_MAGNET";
	case FAULT_CODE_ENCODER_MAGNET_TOO_STRONG:
		return "FAULT_CODE_ENCODER_MAGNET_TOO_STRONG";
	case FAULT_CODE_PHASE_FILTER:
		return "FAULT_CODE_PHASE_FILTER";
	case FAULT_CODE_ENCODER_FAULT:
		return "FAULT_CODE_ENCODER_FAULT";
	case FAULT_CODE_LV_OUTPUT_FAULT:
		return "FAULT_CODE_LV_OUTPUT_FAULT";
	}

	return "Unknown fault";
}

mc_state mc_interface_get_state(void)
{
	// 获取当前底层电机控制器的状态，并将其返回给上层。
	// 步骤：
	// 1. 读取当前线程/中断上下文对应的配置（通过 motor_now()）。
	// 2. 根据配置中的 motor_type 调用对应的底层状态查询接口。
	//    - BLDC/DC 使用 `mcpwm_get_state()`
	//    - FOC 使用 `mcpwm_foc_get_state()`
	// 3. 将底层返回的状态直接返回给调用者（只读、快速）。
	mc_state ret = MC_STATE_OFF;
	switch (motor_now()->m_conf.motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		ret = mcpwm_get_state();
		break;

	case MOTOR_TYPE_FOC:
		ret = mcpwm_foc_get_state();
		break;

	default:
		break;
	}

	return ret;
}

mc_control_mode mc_interface_get_control_mode(void)
{
	// 获取当前控制器的控制模式（主要在 FOC 下有效）。
	// 步骤：
	// 1. 初始化返回值为 `CONTROL_MODE_NONE`。
	// 2. 读取当前配置的 `motor_type`（通过 `motor_now()`）。
	// 3. 若为 FOC，调用 `mcpwm_foc_control_mode()` 获取详细控制模式并返回；否则返回 `CONTROL_MODE_NONE`。
	mc_control_mode ret = CONTROL_MODE_NONE;
	switch (motor_now()->m_conf.motor_type)
	{
	case MOTOR_TYPE_FOC:
		ret = mcpwm_foc_control_mode();
		break;

	default:
		break;
	}
	return ret;
}

void mc_interface_set_duty(float dutyCycle)
{
	// 设置电机占空比（对外接口），内部按电机类型路由到底层实现
	// 步骤：
	// 1. 如果占空比绝对值明显大于 0，则调用 `SHUTDOWN_RESET()` 重置关断计时器/看门狗。
	// 2. 调用 `mc_interface_try_input()` 检查是否允许此类输入（例如是否被锁定或正在检测）。
	//    若不允许则直接返回，不做任何动作。
	// 3. 按配置的 `motor_type` 选择调用 `mcpwm_set_duty` 或 `mcpwm_foc_set_duty`，并应用方向修正 `DIR_MULT`。
	// 4. 使用 `events_add` 记录事件以便日志/远程监控。
	if (fabsf(dutyCycle) > 0.001)
	{
		SHUTDOWN_RESET();
	}

	if (mc_interface_try_input())
	{
		return;
	}

	switch (motor_now()->m_conf.motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		mcpwm_set_duty(DIR_MULT * dutyCycle);
		break;

	case MOTOR_TYPE_FOC:
		mcpwm_foc_set_duty(DIR_MULT * dutyCycle);
		break;

	default:
		break;
	}

	events_add("set_duty", dutyCycle);
}

void mc_interface_set_duty_noramp(float dutyCycle)
{
	// 设置占空比（无斜坡），立即应用到底层控制器
	// 步骤：
	// 1. 若占空比显著，调用 `SHUTDOWN_RESET()` 以重置关断/看门狗。
	// 2. 调用 `mc_interface_try_input()` 检查是否允许控制输入，若不允许则直接返回。
	// 3. 根据 `motor_type` 路由到对应底层实现并应用 `DIR_MULT` 方向修正。
	// 4. 记录事件用于日志。
	if (fabsf(dutyCycle) > 0.001)
	{
		SHUTDOWN_RESET();
	}

	if (mc_interface_try_input())
	{
		return;
	}

	switch (motor_now()->m_conf.motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		mcpwm_set_duty_noramp(DIR_MULT * dutyCycle);
		break;

	case MOTOR_TYPE_FOC:
		mcpwm_foc_set_duty_noramp(DIR_MULT * dutyCycle);
		break;

	default:
		break;
	}

	events_add("set_duty_noramp", dutyCycle);
}

void mc_interface_set_pid_speed(float rpm)
{
	// 设置 PID 速度目标（rpm），按电机类型和方向修正路由到底层
	// 步骤：
	// 1. 若 rpm 显著非 0，调用 `SHUTDOWN_RESET()`。
	// 2. 调用 `mc_interface_try_input()` 检查是否允许输入。
	// 3. 根据底层类型调用对应的 set_pid_speed 实现，并应用方向修正。
	// 4. 使用 events_add 记录事件。
	if (fabsf(rpm) > 0.001)
	{
		SHUTDOWN_RESET();
	}

	if (mc_interface_try_input())
	{
		return;
	}

	switch (motor_now()->m_conf.motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		mcpwm_set_pid_speed(DIR_MULT * rpm);
		break;

	case MOTOR_TYPE_FOC:
		mcpwm_foc_set_pid_speed(DIR_MULT * rpm);
		break;

	default:
		break;
	}

	events_add("set_pid_speed", rpm);
}

void mc_interface_set_pid_pos(float pos)
{
	// 设置 PID 位置目标（用于位置控制），并处理方向与编码器偏移
	// 步骤：
	// 1. 调用 SHUTDOWN_RESET() 重置关断计时器，以防在设置位置时触发保护。
	// 2. 检查是否允许输入（mc_interface_try_input），若不允许则返回。
	// 3. 保存原始位置值到运行状态的 `m_position_set`（用于查询）。
	// 4. 将位置加上全局 PID 偏移 `p_pid_offset`（用于零位校准），并乘以方向修正 `DIR_MULT`。
	// 5. 如果使用编码器且配置了反向，则翻转符号。
	// 6. 归一化角度范围（utils_norm_angle）。
	// 7. 根据 motor_type 路由到底层位置设置接口，最后记录事件。
	SHUTDOWN_RESET();

	if (mc_interface_try_input())
	{
		return;
	}

	volatile mc_configuration *conf = &motor_now()->m_conf;

	// 保存供外部查询的目标位置
	motor_now()->m_position_set = pos;

	// 应用位置偏移与方向修正
	pos += motor_now()->m_conf.p_pid_offset;
	pos *= DIR_MULT;

	// 若编码器被配置且需要反向，则翻转符号
	if (encoder_is_configured())
	{
		if (conf->foc_encoder_inverted)
		{
			pos *= -1.0;
		}
	}

	// 归一化角度，确保在有效区间内
	utils_norm_angle(&pos);

	// 路由到底层实现设置位置
	switch (conf->motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		mcpwm_set_pid_pos(pos);
		break;

	case MOTOR_TYPE_FOC:
		mcpwm_foc_set_pid_pos(pos);
		break;

	default:
		break;
	}

	events_add("set_pid_pos", pos);
}

void mc_interface_set_current(float current)
{
	// 设置目标电流（闭环电流控制），按类型路由到底层
	// 步骤：
	// 1. 若电流显著，调用 SHUTDOWN_RESET() 保证安全计时器重置。
	// 2. 检查是否允许输入，若不允许则返回。
	// 3. 根据 motor_type 调用相应的底层接口并应用方向修正。
	// 4. 记录事件。
	if (fabsf(current) > 0.001)
	{
		SHUTDOWN_RESET();
	}

	if (mc_interface_try_input())
	{
		return;
	}

	switch (motor_now()->m_conf.motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		mcpwm_set_current(DIR_MULT * current);
		break;

	case MOTOR_TYPE_FOC:
		mcpwm_foc_set_current(DIR_MULT * current);
		break;

	default:
		break;
	}

	events_add("set_current", current);
}

void mc_interface_set_brake_current(float current)
{
	// 设置制动电流（用于制动模式），对不同底层进行路由
	// 步骤：
	// 1. 若制动电流非零，重置关断/看门狗计时器以确保安全。
	// 2. 检查是否允许输入（mc_interface_try_input）。
	// 3. 按 motor_type 调用对应的制动电流设置接口，并应用方向修正 `DIR_MULT`。
	// 4. 记录事件供日志使用。
	if (fabsf(current) > 0.001)
	{
		SHUTDOWN_RESET();
	}

	if (mc_interface_try_input())
	{
		return;
	}

	switch (motor_now()->m_conf.motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		mcpwm_set_brake_current(DIR_MULT * current);
		break;

	case MOTOR_TYPE_FOC:
		mcpwm_foc_set_brake_current(DIR_MULT * current);
		break;

	default:
		break;
	}

	events_add("set_current_brake", current);
}

/**
 * Set current relative to the minimum and maximum current limits.
 *
 * @param current
 * The relative current value, range [-1.0 1.0]
 */
void mc_interface_set_current_rel(float val)
{
	// 按最小/最大电流限制的相对值设置电流（val 范围 [-1,1]），用于方便的百分比控制
	// 详细步骤：
	// 1) 参数保护：如果输入值的绝对值很小（接近 0），则不认为是无效命令，仍然继续处理；但在显著非零时调用 SHUTDOWN_RESET() 以重置安全看门狗。
	// 2) 读取运行时配置 `cfg` 与当前实际占空比 `duty`，占空比用于判断当前驱动方向以决定使用放电或制动的限制。
	// 3) 判定使用哪一侧的限制：
	//    - 当电机静止或命令方向与当前占空比方向一致时，使用放电方向的限制 `lo_current_max`（允许输出大电流）。
	//    - 当命令方向与当前占空比相反时，使用制动方向的限制 `lo_current_min`（限制回充/制动力）。
	// 4) 将相对值 `val` 映射到实际电流并调用 `mc_interface_set_current` 以路由到底层实现。
	// 5) 若映射后的绝对电流大于闭环最小电流阈值 `cc_min_current`，则短时取消电流关闭延时以保证控制响应及时。
	if (fabsf(val) > 0.001)
	{
		SHUTDOWN_RESET();
	}

	volatile mc_configuration *cfg = &motor_now()->m_conf;
	float duty = mc_interface_get_duty_cycle_now();

	if (fabsf(duty) < 0.02 || SIGN(val) == SIGN(duty))
	{
		// 同方向或静止时按最大放电电流映射
		mc_interface_set_current(val * cfg->lo_current_max);
	}
	else
	{
		// 反向时按最小（制动）电流映射
		mc_interface_set_current(val * fabsf(cfg->lo_current_min));
	}

	// 若计算后的电流大于闭环最小阈值，则取消电流关闭延时以立即响应
	if (fabsf(val * cfg->l_abs_current_max) > cfg->cc_min_current)
	{
		mc_interface_set_current_off_delay(0.1);
	}
}

/**
 * Set brake current relative to the minimum current limit.
 *
 * @param current
 * The relative current value, range [0.0 1.0]
 */
void mc_interface_set_brake_current_rel(float val)
{
	// 按配置中最小电流的比例设置制动电流（相对值 [0,1]）
	// 详细步骤：
	// 1) 参数保护：若输入接近 0 则仍允许处理，但在显著值时调用 SHUTDOWN_RESET() 以重置安全计时器。
	// 2) 读取当前运行时配置 `cfg` 并计算实际制动电流：`actual = val * fabs(lo_current_min)`。
	// 3) 调用 `mc_interface_set_brake_current(actual)` 将实际值路由到底层实现。
	// 4) 若计算得到的绝对电流大于闭环最小阈值 `cc_min_current`，则短时取消电流关闭延时以保证闭环控制不被延迟关闭影响。
	if (fabsf(val) > 0.001)
	{
		SHUTDOWN_RESET();
	}

	volatile mc_configuration *cfg = &motor_now()->m_conf;

	mc_interface_set_brake_current(val * fabsf(cfg->lo_current_min));
	if (fabsf(val * cfg->lo_current_min) > cfg->cc_min_current)
	{
		mc_interface_set_current_off_delay(0.1);
	}
}

/**
 * Set open loop current vector to brake motor.
 *
 * @param current
 * The current value.
 */
void mc_interface_set_handbrake(float current)
{
	// 设置手刹（开环电流向量）以对电机施加制动力
	// 步骤：
	// 1. 若电流显著，调用 SHUTDOWN_RESET()。
	// 2. 检查是否允许输入。
	// 3. 对于 BLDC/DC 平台目前采用制动电流近似实现；FOC 平台调用专用 handbrake 接口。
	// 4. 记录事件。
	if (fabsf(current) > 0.001)
	{
		SHUTDOWN_RESET();
	}

	if (mc_interface_try_input())
	{
		return;
	}

	switch (motor_now()->m_conf.motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		// TODO: BLDC/DC 尚未提供专门的 handbrake，退化到制动电流
		mcpwm_set_brake_current(current);
		break;

	case MOTOR_TYPE_FOC:
		mcpwm_foc_set_handbrake(current);
		break;

	default:
		break;
	}

	events_add("set_handbrake", current);
}

/**
 * Set handbrake brake current relative to the minimum current limit.
 *
 * @param current
 * The relative current value, range [0.0 1.0]
 */
void mc_interface_set_handbrake_rel(float val)
{
	// 按 lo_current_min 的比例设置手刹电流
	if (fabsf(val) > 0.001)
	{
		SHUTDOWN_RESET();
	}

	mc_interface_set_handbrake(val * fabsf(motor_now()->m_conf.lo_current_min));
}

void mc_interface_set_openloop_current(float current, float rpm)
{
	// 设置开环电流向量，通常用于标定或强制驱动（不依赖闭环控制）
	// 详细步骤：
	// 1) 参数保护：若输入 current 非零，调用 SHUTDOWN_RESET() 以确保安全计时器与看门狗重置。
	// 2) 许可检查：调用 mc_interface_try_input()，若不允许则直接返回，避免在不安全状态下驱动电机。
	// 3) 功能路由：
	//    - 若底层为 FOC，则调用 `mcpwm_foc_set_openloop_current(current, DIR_MULT * rpm)`，FOC 可以在开环下使用电流和转速参考。
	//    - 若底层为 BLDC/DC，则该接口未实现，直接忽略（以保持向后兼容）。
	// 4) 记录事件 `set_openloop_current`，便于日志和远程监控。
	if (fabsf(current) > 0.001)
	{
		SHUTDOWN_RESET();
	}

	if (mc_interface_try_input())
	{
		return;
	}

	switch (motor_now()->m_conf.motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		// BLDC/DC 不支持开环电流向量接口，忽略
		break;

	case MOTOR_TYPE_FOC:
		mcpwm_foc_set_openloop_current(current, DIR_MULT * rpm);
		break;

	default:
		break;
	}

	events_add("set_openloop_current", current);
}
void mc_interface_set_openloop_phase(float current, float phase)
{
	// 开环相位控制：以指定电流和相位直接驱动电机（用于实验/标定）
	// 详细步骤：
	// 1) 参数保护：在 current 明显时调用 SHUTDOWN_RESET()，保证系统处于响应状态。
	// 2) 输入许可检查：调用 mc_interface_try_input()，若不允许则立即返回以防误动作。
	// 3) 行为路由：
	//    - 若为 FOC 底层，则调用 `mcpwm_foc_set_openloop_phase(current, DIR_MULT * phase)`，FOC 底层负责按相位驱动。
	//    - BLDC/DC 底层通常不支持该接口，故忽略调用。
	// 4) 记录事件 `set_openloop_phase`，便于诊断与日志。
	if (fabsf(current) > 0.001)
	{
		SHUTDOWN_RESET();
	}

	if (mc_interface_try_input())
	{
		return;
	}

	switch (motor_now()->m_conf.motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		break;

	case MOTOR_TYPE_FOC:
		mcpwm_foc_set_openloop_phase(current, DIR_MULT * phase);
		break;

	default:
		break;
	}

	events_add("set_openloop_phase", phase);
}
void mc_interface_set_openloop_duty(float dutyCycle, float rpm)
{
	// 开环占空比控制接口：直接设置输出占空比（用于手动／标定），并可传入参考 rpm
	// 详细步骤：
	// 1) 参数保护：若 dutyCycle 显著则先调用 SHUTDOWN_RESET()，确保系统安全计时器被重置。
	// 2) 输入许可：调用 mc_interface_try_input()，若不允许则返回，防止在锁定或检测期间误触发输出。
	// 3) 功能路由：FOC 底层可处理该命令，调用 `mcpwm_foc_set_openloop_duty(dutyCycle, DIR_MULT * rpm)`；BLDC/DC 底层通常忽略。
	// 4) 记录事件 `set_openloop_duty`，便于远程监控与日志记录。
	if (fabsf(dutyCycle) > 0.001)
	{
		SHUTDOWN_RESET();
	}

	if (mc_interface_try_input())
	{
		return;
	}

	switch (motor_now()->m_conf.motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		break;

	case MOTOR_TYPE_FOC:
		mcpwm_foc_set_openloop_duty(dutyCycle, DIR_MULT * rpm);
		break;

	default:
		break;
	}

	events_add("set_openloop_duty", dutyCycle);
}
void mc_interface_set_openloop_duty_phase(float dutyCycle, float phase)
{
	// 开环占空比+相位控制接口：用于精确测试/标定
	// 步骤：与其他开环接口类似，检查输入、路由到底层并记录事件
	if (fabsf(dutyCycle) > 0.001)
	{
		SHUTDOWN_RESET();
	}

	if (mc_interface_try_input())
	{
		return;
	}

	switch (motor_now()->m_conf.motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		break;

	case MOTOR_TYPE_FOC:
		// 注意：此处相位是否需要应用 DIR_MULT 取决于底层实现，保持原样调用
		mcpwm_foc_set_openloop_duty_phase(dutyCycle, phase);
		break;

	default:
		break;
	}

	events_add("set_openloop_duty_phase", phase);
}

void mc_interface_brake_now(void)
{
	// 立即制动：
	// 步骤：
	// 1. 通过 SHUTDOWN_RESET() 重置关断/看门狗，保证命令能被及时执行。
	// 2. 将占空比分配为 0（调用 mc_interface_set_duty），底层会根据当前制动配置处理。
	SHUTDOWN_RESET();

	mc_interface_set_duty(0.0);
}

/**
 * Disconnect the motor and let it turn freely.
 */
void mc_interface_release_motor(void)
{
	// 释放电机驱动，使电机断开控制并自由旋转
	// 步骤：
	// 1. 检查是否允许输入（mc_interface_try_input），若不允许则不进行释放。
	// 2. 根据底层类型调用相应的释放接口（mcpwm_release_motor / mcpwm_foc_release_motor）。
	// 3. 记录事件。
	if (mc_interface_try_input())
	{
		return;
	}

	switch (motor_now()->m_conf.motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		mcpwm_release_motor();
		break;

	case MOTOR_TYPE_FOC:
		mcpwm_foc_release_motor();
		break;

	default:
		break;
	}

	events_add("release_motor", 0.0);
}

void mc_interface_release_motor_override(void)
{
	// 强制释放电机（跳过输入许可检查），用于紧急或管理员命令
	switch (motor_now()->m_conf.motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		mcpwm_release_motor();
		break;

	case MOTOR_TYPE_FOC:
		mcpwm_foc_release_motor();
		break;

	default:
		break;
	}

	events_add("release_motor_override", 0.0);
}

bool mc_interface_wait_for_motor_release(float timeout)
{
	systime_t time_start = chVTGetSystemTimeX();
	bool res = false;

	// 等待直到底层状态变为 MC_STATE_OFF 或超时。用于上层在安全释放前等待实际硬件停止。
	// 等待底层状态变为 MC_STATE_OFF 或超时：
	// 步骤：根据 motor_type 选择对应的状态查询函数并以 1ms 间隔轮询，直到超时或状态为 OFF
	switch (motor_now()->m_conf.motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		while (UTILS_AGE_S(time_start) < timeout)
		{
			if (mcpwm_get_state() == MC_STATE_OFF)
			{
				res = true;
				break;
			}

			// 每次等待 1ms 以避免忙等待占用 CPU
			chThdSleepMilliseconds(1);
		}
		break;

	case MOTOR_TYPE_FOC:
		while (UTILS_AGE_S(time_start) < timeout)
		{
			if (mcpwm_foc_get_state() == MC_STATE_OFF)
			{
				res = true;
				break;
			}

			chThdSleepMilliseconds(1);
		}
		break;

	default:
		break;
	}

	return res;
}

/**
 * Stop the motor and use braking.
 */
float mc_interface_get_duty_cycle_set(void)
{
	// 获取目标占空比（set）并统一方向语义
	// 步骤：
	// 1. 根据当前 motor_type 从对应底层读取原始目标占空比（未应用方向修正）。
	// 2. 将读到的值乘以方向修正因子 `DIR_MULT`，保证对外接口的方向一致性。
	float ret = 0.0;

	switch (motor_now()->m_conf.motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		ret = mcpwm_get_duty_cycle_set();
		break;

	case MOTOR_TYPE_FOC:
		ret = mcpwm_foc_get_duty_cycle_set();
		break;

	default:
		break;
	}

	return DIR_MULT * ret;
}

float mc_interface_get_duty_cycle_now(void)
{
	// 获取当前实时占空比并应用方向修正
	// 步骤：从底层读取当前实际占空比（用于反馈/监控），再应用 `DIR_MULT` 以匹配外部方向约定
	float ret = 0.0;

	switch (motor_now()->m_conf.motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		ret = mcpwm_get_duty_cycle_now();
		break;

	case MOTOR_TYPE_FOC:
		ret = mcpwm_foc_get_duty_cycle_now();
		break;

	default:
		break;
	}

	return DIR_MULT * ret;
}

float mc_interface_get_sampling_frequency_now(void)
{
	// 查询当前采样或开关频率：
	// 步骤：BLDC/DC 平台关注开关频率（switching），FOC 平台关注控制采样频率（sampling）。
	float ret = 0.0;

	switch (motor_now()->m_conf.motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		ret = mcpwm_get_switching_frequency_now();
		break;

	case MOTOR_TYPE_FOC:
		ret = mcpwm_foc_get_sampling_frequency_now();
		break;

	default:
		break;
	}

	return ret;
}

float mc_interface_get_rpm(void)
{
	// 获取当前电机转速（RPM）并统一方向语义
	// 步骤：
	// 1. 根据 motor_type 使用对应底层接口读取转速（BLDC/DC: mcpwm，FOC: mcpwm_foc）。
	// 2. 对返回值乘以 `DIR_MULT`，保证对外 API 与配置方向一致。
	float ret = 0.0;

	switch (motor_now()->m_conf.motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		ret = mcpwm_get_rpm();
		break;

	case MOTOR_TYPE_FOC:
		ret = mcpwm_foc_get_rpm();
		break;

	default:
		break;
	}

	return DIR_MULT * ret;
}

/**
 * Get the amount of amp hours drawn from the input source.
 *
 * @param reset
 * If true, the counter will be reset after this call.
 *
 * @return
 * The amount of amp hours drawn.
 */
float mc_interface_get_amp_hours(bool reset)
{
	// 将累计的安秒（amp-seconds）转换为安时（amp-hours），并按需重置计数。
	// 步骤：
	// 1. 从当前电机状态读取累计安秒 `m_amp_seconds`。
	// 2. 将安秒除以 3600 得到安时（1 Ah = 3600 As）。
	// 3. 如果调用者请求重置（reset 为 true），则将累计变量清零以便重新开始统计。
	// 4. 返回计算得到的安时值（返回前不修改已返回的数值）。
	float val = motor_now()->m_amp_seconds / 3600;

	if (reset)
	{
		motor_now()->m_amp_seconds = 0.0;
	}

	return val;
}

/**
 * Get the amount of amp hours fed back into the input source.
 *
 * @param reset
 * If true, the counter will be reset after this call.
 *
 * @return
 * The amount of amp hours fed back.
 */
float mc_interface_get_amp_hours_charged(bool reset)
{
	// 将回充（充电）的累计安秒转换为安时，并按需重置计数。
	// 步骤：读取 `m_amp_seconds_charged`，除以 3600 得到 Ah，若 reset 为真则清零该累计值。
	float val = motor_now()->m_amp_seconds_charged / 3600;

	if (reset)
	{
		motor_now()->m_amp_seconds_charged = 0.0;
	}

	return val;
}

/**
 * Get the amount of watt hours drawn from the input source.
 *
 * @param reset
 * If true, the counter will be reset after this call.
 *
 * @return
 * The amount of watt hours drawn.
 */
float mc_interface_get_watt_hours(bool reset)
{
	// 将累计的瓦秒（watt-seconds）转换为瓦时（watt-hours），并按需重置计数。
	// 步骤：读取 `m_watt_seconds`，用 3600 做单位换算，若 reset 为真则清零累计值。
	float val = motor_now()->m_watt_seconds / 3600;

	if (reset)
	{
		motor_now()->m_watt_seconds = 0.0;
	}

	return val;
}

/**
 * Get the amount of watt hours fed back into the input source.
 *
 * @param reset
 * If true, the counter will be reset after this call.
 *
 * @return
 * The amount of watt hours fed back.
 */
float mc_interface_get_watt_hours_charged(bool reset)
{
	// 将回充的瓦秒转换为瓦时并按需重置
	float val = motor_now()->m_watt_seconds_charged / 3600;

	if (reset)
	{
		motor_now()->m_watt_seconds_charged = 0.0;
	}

	return val;
}

float mc_interface_get_tot_current(void)
{
	// 读取当前电机的总电流（未方向修正）。
	// 步骤：
	// 1. 根据当前配置的 `motor_type` 选择底层的读取接口。
	// 2. BLDC/DC 使用 `mcpwm_get_tot_current()`，FOC 使用 `mcpwm_foc_get_tot_current()`（通常已包含滤波）。
	// 3. 未知类型返回 0。该函数返回的是未经 `DIR_MULT` 方向修正的原始测量值。
	float ret = 0.0;

	switch (motor_now()->m_conf.motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		ret = mcpwm_get_tot_current();
		break;

	case MOTOR_TYPE_FOC:
		ret = mcpwm_foc_get_tot_current();
		break;

	default:
		break;
	}

	return ret;
}

float mc_interface_get_tot_current_filtered(void)
{
	// 获取经过滤波的输入电流（供 UI/控制策略使用的更稳定值）。
	// 步骤：根据当前 `motor_type` 调用相应底层的滤波电流接口并返回结果。
	float ret = 0.0;

	switch (motor_now()->m_conf.motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		ret = mcpwm_get_tot_current_filtered();
		break;

	case MOTOR_TYPE_FOC:
		ret = mcpwm_foc_get_tot_current_filtered();
		break;

	default:
		break;
	}

	return ret;
}

float mc_interface_get_tot_current_directional(void)
{
	// 获取带方向语义的总输入电流（正负代表方向），并将结果乘以全局方向因子返回。
	// 步骤：
	// 1. 根据 motor_type 调用底层 directional 电流读取接口。
	// 2. 对读取到的值乘以 `DIR_MULT` 以匹配对外统一的方向约定。
	float ret = 0.0;

	switch (motor_now()->m_conf.motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		ret = mcpwm_get_tot_current_directional();
		break;

	case MOTOR_TYPE_FOC:
		ret = mcpwm_foc_get_tot_current_directional();
		break;

	default:
		break;
	}

	return DIR_MULT * ret;
}

float mc_interface_get_tot_current_directional_filtered(void)
{
	// 获取带方向语义且经过滤波的输入电流，返回值乘以方向因子。
	// 步骤：调用底层对应的 filtered directional 接口并乘以 `DIR_MULT` 返回。
	float ret = 0.0;

	switch (motor_now()->m_conf.motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		ret = mcpwm_get_tot_current_directional_filtered();
		break;

	case MOTOR_TYPE_FOC:
		ret = mcpwm_foc_get_tot_current_directional_filtered();
		break;

	default:
		break;
	}

	return DIR_MULT * ret;
}

float mc_interface_get_tot_current_in(void)
{
	// 读取输入侧的总电流（来自电源/电池），不同实现通过各自接口提供。
	// 步骤：根据 motor_type 调用 `mcpwm_get_tot_current_in()` 或 `mcpwm_foc_get_tot_current_in()` 并返回。
	float ret = 0.0;

	switch (motor_now()->m_conf.motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		ret = mcpwm_get_tot_current_in();
		break;

	case MOTOR_TYPE_FOC:
		ret = mcpwm_foc_get_tot_current_in();
		break;

	default:
		break;
	}

	return ret;
}

float mc_interface_get_tot_current_in_filtered(void)
{
	// 获取经过滤波的输入电流，通常用于显示或慢速控制环路。
	// 步骤：调用对应底层的 filtered 输入电流接口并返回结果。
	float ret = 0.0;

	switch (motor_now()->m_conf.motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		ret = mcpwm_get_tot_current_in_filtered();
		break;

	case MOTOR_TYPE_FOC:
		ret = mcpwm_foc_get_tot_current_in_filtered();
		break;

	default:
		break;
	}

	return ret;
}

float mc_interface_get_input_voltage_filtered(void)
{
	return motor_now()->m_input_voltage_filtered;
}

float mc_interface_get_abs_motor_current_unbalance(void)
{
	float ret = 0.0;

#ifdef HW_HAS_3_SHUNTS
	switch (motor_now()->m_conf.motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		break;

	case MOTOR_TYPE_FOC:
		ret = mcpwm_foc_get_abs_motor_current_unbalance();
		break;

	default:
		break;
	}
#endif
	return ret;
}

int mc_interface_set_tachometer_value(int steps)
{
	// 设置（覆写）转数计数器的值。
	// 步骤：
	// 1. 根据当前 `motor_type` 路由到底层实现的设置函数，注意对传入的 steps 应用方向修正 `DIR_MULT`。
	// 2. 底层返回时可能带有方向语义，函数对返回值同样乘以 `DIR_MULT` 以对外统一方向。
	int ret = 0;
	switch (motor_now()->m_conf.motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		ret = mcpwm_set_tachometer_value(DIR_MULT * steps);
		break;

	case MOTOR_TYPE_FOC:
		ret = mcpwm_foc_set_tachometer_value(DIR_MULT * steps);
		break;

	default:
		break;
	}

	return DIR_MULT * ret;
}

int mc_interface_get_tachometer_value(bool reset)
{
	// 读取转数计数器（可选择重置）。
	// 步骤：
	// 1. 根据当前 `motor_type` 调用对应底层的读取接口，并传入 reset 标志。
	// 2. 对返回值乘以 `DIR_MULT` 以匹配对外的方向约定并返回。
	int ret = 0;

	switch (motor_now()->m_conf.motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		ret = mcpwm_get_tachometer_value(reset);
		break;

	case MOTOR_TYPE_FOC:
		ret = mcpwm_foc_get_tachometer_value(reset);
		break;

	default:
		break;
	}

	return DIR_MULT * ret;
}

int mc_interface_get_tachometer_abs_value(bool reset)
{
	// 读取转数计数器的绝对值（不带方向），可选择重置计数。
	// 步骤：根据当前 `motor_type` 调用对应底层接口并返回其结果（不做方向修正）。
	int ret = 0;

	switch (motor_now()->m_conf.motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		ret = mcpwm_get_tachometer_abs_value(reset);
		break;

	case MOTOR_TYPE_FOC:
		ret = mcpwm_foc_get_tachometer_abs_value(reset);
		break;

	default:
		break;
	}

	return ret;
}

float mc_interface_get_last_inj_adc_isr_duration(void)
{
	// 返回最后一次 ADC 注入中断处理函数的耗时（秒），用于性能监控/调试。
	// 步骤：根据当前 `motor_type` 路由到底层接口并返回测得的耗时样本。
	float ret = 0.0;

	switch (motor_now()->m_conf.motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		ret = mcpwm_get_last_inj_adc_isr_duration();
		break;

	case MOTOR_TYPE_FOC:
		ret = mcpwm_foc_get_last_adc_isr_duration();
		break;

	default:
		break;
	}

	return ret;
}

float mc_interface_read_reset_avg_motor_current(void)
{
	// 读取并重置平均电机电流统计（基于累加和与迭代次数）
	// 注意：如果 iterations 为 0 会导致除以 0，这里假设在调用上下文中 iterations > 0
	float res = motor_now()->m_motor_current_sum / motor_now()->m_motor_current_iterations;

	// 清零累加器与计数以便下次重新开始统计
	motor_now()->m_motor_current_sum = 0.0;
	motor_now()->m_motor_current_iterations = 0.0;

	return res;
}

float mc_interface_read_reset_avg_input_current(void)
{
	// 读取并重置平均输入电流统计（供监控/日志使用）
	float res = motor_now()->m_input_current_sum / motor_now()->m_input_current_iterations;
	motor_now()->m_input_current_sum = 0.0;
	motor_now()->m_input_current_iterations = 0.0;
	return res;
}

/**
 * Read and reset the average direct axis motor current. (FOC only)
 *
 * @return
 * The average D axis current.
 */
float mc_interface_read_reset_avg_id(void)
{
	// 读取并重置 FOC 的平均 d 轴电流（id），仅在 FOC 模式下有意义
	float res = motor_now()->m_motor_id_sum / motor_now()->m_motor_id_iterations;
	motor_now()->m_motor_id_sum = 0.0;
	motor_now()->m_motor_id_iterations = 0.0;
	return res;
}

/**
 * Read and reset the average quadrature axis motor current. (FOC only)
 *
 * @return
 * The average Q axis current.
 */
float mc_interface_read_reset_avg_iq(void)
{
	// 读取并重置 FOC 的平均 q 轴电流（iq），返回时应用方向修正
	float res = motor_now()->m_motor_iq_sum / motor_now()->m_motor_iq_iterations;
	motor_now()->m_motor_iq_sum = 0.0;
	motor_now()->m_motor_iq_iterations = 0.0;
	return DIR_MULT * res;
}

/**
 * Read and reset the average direct axis motor voltage. (FOC only)
 *
 * @return
 * The average D axis voltage.
 */
float mc_interface_read_reset_avg_vd(void)
{
	// 读取并重置 FOC 的平均 d 轴电压（vd）统计
	float res = motor_now()->m_motor_vd_sum / motor_now()->m_motor_vd_iterations;
	motor_now()->m_motor_vd_sum = 0.0;
	motor_now()->m_motor_vd_iterations = 0.0;
	return res;
}

/**
 * Read and reset the average quadrature axis motor voltage. (FOC only)
 *
 * @return
 * The average Q axis voltage.
 */
float mc_interface_read_reset_avg_vq(void)
{
	// 读取并重置 FOC 的平均 q 轴电压（vq），返回时应用方向修正
	float res = motor_now()->m_motor_vq_sum / motor_now()->m_motor_vq_iterations;
	motor_now()->m_motor_vq_sum = 0.0;
	motor_now()->m_motor_vq_iterations = 0.0;
	return DIR_MULT * res;
}

float mc_interface_get_pid_pos_set(void)
{
	// 返回当前设置的目标位置（由 set_pid_pos 设置），此值未被方向修正
	return motor_now()->m_position_set;
}

float mc_interface_get_pid_pos_now(void)
{
	// 获取当前的 PID 位置反馈（单位为度或弧度，取决于底层实现一致性），并做方向/偏移校正
	float ret = 0.0;

	volatile mc_configuration *conf = &motor_now()->m_conf;

	// 根据具体的 motor_type 从不同来源读取当前位置
	switch (conf->motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		// BLDC/DC 使用编码器直接读取角度
		ret = encoder_read_deg();
		break;

	case MOTOR_TYPE_FOC:
		// FOC 使用 mcpwm_foc 提供的 PID 位置反馈（可能来自估算器或编码器）
		ret = mcpwm_foc_get_pid_pos_now();
		break;

	default:
		break;
	}

	// 如果编码器被配置且反向标志设置，则翻转符号
	if (encoder_is_configured())
	{
		if (conf->foc_encoder_inverted)
		{
			ret *= -1.0;
		}
	}

	// 应用整体方向修正并减去 PID 位置偏移量（用于零位校准）
	ret *= DIR_MULT;
	ret -= motor_now()->m_conf.p_pid_offset;
	// 归一化角度到 [-180, 180) 或指定范围
	utils_norm_angle(&ret);

	return ret;
}

/**
 * Update the offset such that the current angle becomes angle_now
 */
void mc_interface_update_pid_pos_offset(float angle_now, bool store)
{
	// 调整 p_pid_offset，使当前角度被视为 angle_now（用于位置校准）
	mc_configuration *mcconf = mempools_alloc_mcconf();
	*mcconf = *mc_interface_get_configuration();

	// 将当前读到的位置与目标角度之差加到偏移中
	mcconf->p_pid_offset += mc_interface_get_pid_pos_now() - angle_now;
	utils_norm_angle(&mcconf->p_pid_offset);

	// 如果需要持久化，则存储到配置区（针对 motor2 时传入 is_motor_2 标志）
	if (store)
	{
		conf_general_store_mc_configuration(mcconf, mc_interface_get_motor_thread() == 2);
	}

	// 应用新的配置以使偏移生效
	mc_interface_set_configuration(mcconf);

	mempools_free_mcconf(mcconf);
}

float mc_interface_get_last_sample_adc_isr_duration(void)
{
	// 返回最后一次 ADC 注入中断处理的耗时样本（秒），由 mc_timer_isr 更新
	return m_last_adc_duration_sample;
}

void mc_interface_sample_print_data(debug_sampling_mode mode, uint16_t len, uint8_t decimation, bool raw,
									void (*reply_func)(unsigned char *data, unsigned int len))
{

	// 设置采样回调与参数，并启动/发送样本
	send_func_sample = reply_func;

	// 限制采样长度到缓冲允许的最大值
	if (len > ADC_SAMPLE_MAX_LEN)
	{
		len = ADC_SAMPLE_MAX_LEN;
	}

	// 支持多种发送模式：发送上一次样本、发送单个样本或启动新采样
	if (mode == DEBUG_SAMPLING_SEND_LAST_SAMPLES)
	{
		// 触发发送线程发送上次采集到的数据块
		chEvtSignal(sample_send_tp, (eventmask_t)1);
	}
	else if (mode == DEBUG_SAMPLING_SEND_SINGLE_SAMPLE)
	{
		// 发送单条样本，len 被当作索引
		send_sample_block(len, m_sample_offset_last);
	}
	else
	{
		// 初始化采样参数并启动采样流程
		m_sample_trigger = -1;
		m_sample_now = 0;
		m_sample_len = len;
		m_sample_int = decimation;
		m_sample_mode = mode;
		m_sample_raw = raw;
#ifdef HW_HAS_DUAL_MOTORS
		// 在双电机平台上记录当前线程对应的电机，决定采样来源
		m_sample_is_second_motor = motor_now() == &m_motor_2;
#endif
	}
}

/**
 * Get filtered MOSFET temperature. The temperature is pre-calculated, so this
 * functions is fast.
 *
 * @return
 * The filtered MOSFET temperature.
 */
float mc_interface_temp_fet_filtered(void)
{
	// 返回滤波后的 MOSFET 温度，值已由定时器线程或采样流程预先计算并滤波。
	// 步骤：
	// 1. 通过 `motor_now()` 获取当前线程/上下文对应的 `motor_if_state_t`。
	// 2. 直接返回其 `m_temp_fet` 字段（该字段在 `update_override_limits` 或定时任务中更新）。
	// 注意：该函数应保持快速且仅供只读查询使用。
	return motor_now()->m_temp_fet;
}

/**
 * Get filtered motor temperature. The temperature is pre-calculated, so this
 * functions is fast.
 *
 * @return
 * The filtered motor temperature.
 */
float mc_interface_temp_motor_filtered(void)
{
	// 返回滤波后的电机温度值。
	// 步骤：
	// 1. 获取当前线程对应的 `motor_if_state_t`（`motor_now()`）。
	// 2. 直接返回 `m_temp_motor` 字段（由传感器读取和滤波逻辑维护）。
	// 3. 该接口为快速读取，调用者不应对返回值进行写回操作。
	return motor_now()->m_temp_motor;
}

/**
 * Get the battery level, based on battery settings in configuration. Notice that
 * this function is based on remaining watt hours, and not amp hours.
 *
 * @param wh_left
 * Pointer to where to store the remaining watt hours, can be null.
 *
 * @return
 * Battery level, range 0 to 1
 */
float mc_interface_get_battery_level(float *wh_left)
{
	const volatile mc_configuration *conf = mc_interface_get_configuration();
	const float v_in = motor_now()->m_input_voltage_filtered_slower;
	float battery_avg_voltage = 0.0;
	float battery_avg_voltage_left = 0.0;
	float ah_left = 0;
	float ah_tot = conf->si_battery_ah;
	// 根据电池类型估算剩余容量（基于电压与估算的电池模型）
	// 步骤：
	// 1. 读取配置中的电池类型、单节电压范围与额定安时。
	// 2. 使用当前滤波后的输入电压 `v_in` 作为整组电池电压估计值。
	// 3. 不同电池化学使用不同的映射规则将电压映射到剩余容量百分比或安时。
	// 4. 将剩余安时乘以估算的平均电压得到剩余瓦时，并返回剩余瓦时占总瓦时的比值。
	switch (conf->si_battery_type)
	{
	case BATTERY_TYPE_LIION_3_0__4_2:
		// 1. 估算电池组的平均满电/空电电压
		battery_avg_voltage = ((3.2 + 4.2) / 2.0) * (float)(conf->si_battery_cells);
		// 2. 估算当前剩余电池平均电压（使用最低端与当前电压平均）
		battery_avg_voltage_left = ((3.2 * (float)(conf->si_battery_cells) + v_in) / 2.0);
		// 3. 将每节电压映射为容量百分比并通过 Li-ion 的电压到容量规范化函数修正
		float batt_left = utils_map(v_in / (float)(conf->si_battery_cells),
									3.2, 4.2, 0.0, 1.0);
		batt_left = utils_batt_liion_norm_v_to_capacity(batt_left);
		// 4. 考虑电池深度放电保护，缩小可用安时（经验系数 0.85）
		ah_tot *= 0.85; // 0.85 because the battery is not fully depleted at 3.2V / cell
		ah_left = batt_left * ah_tot;
		break;

	case BATTERY_TYPE_LIIRON_2_6__3_6:
		// 类似处理但使用 LiFePo4 的电压范围
		battery_avg_voltage = ((2.8 + 3.6) / 2.0) * (float)(conf->si_battery_cells);
		battery_avg_voltage_left = ((2.8 * (float)(conf->si_battery_cells) + v_in) / 2.0);
		ah_left = utils_map(v_in / (float)(conf->si_battery_cells),
							2.6, 3.6, 0.0, conf->si_battery_ah);
		break;

	case BATTERY_TYPE_LEAD_ACID:
		// 铅酸的估算比较粗糙，保留原逻辑并标注 TODO
		battery_avg_voltage = ((2.1 + 2.36) / 2.0) * (float)(conf->si_battery_cells);
		battery_avg_voltage_left = ((2.1 * (float)(conf->si_battery_cells) + v_in) / 2.0);
		ah_left = utils_map(v_in / (float)(conf->si_battery_cells),
							2.1, 2.36, 0.0, conf->si_battery_ah);
		break;

	default:
		break;
	}

	// 计算总瓦时与剩余瓦时，并返回剩余率
	const float wh_batt_tot = ah_tot * battery_avg_voltage;
	const float wh_batt_left = ah_left * battery_avg_voltage_left;

	if (wh_left)
	{
		*wh_left = wh_batt_left;
	}

	// 返回剩余瓦时占比（0..1），注意除零风险在配置不合理时可能出现
	return wh_batt_left / wh_batt_tot;
}

/**
 * Get the speed based on wheel diameter, gearing and motor pole settings.
 *
 * @return
 * Speed, in m/s
 */
float mc_interface_get_speed(void)
{
	// 获取行驶速度（m/s）并支持外部覆盖与硬件传感器优先策略
	// 步骤：
	// 1. 若上层通过 override 覆盖了车速，直接返回覆盖值（用于仿真/测试）。
	// 2. 若硬件支持车速传感器，优先使用硬件提供的速度以获得更精确的值。
	// 3. 否则使用电机转速、极对数、轮径和齿比估算线速度。
	if (m_wheel_speed_override)
	{
		return m_wheel_speed_override_value;
	}
	else
	{
#ifdef HW_HAS_WHEEL_SPEED_SENSOR
		return hw_get_speed();
#else
		const volatile mc_configuration *conf = mc_interface_get_configuration();
		// 电机的 rpm 可能已经被方向修正，转换到每转/秒并考虑极对数
		const float rpm = mc_interface_get_rpm() / (conf->si_motor_poles / 2.0);
		// 将 rpm -> rps -> 线速度（m/s）: (rpm/60) * 轮径 * PI / 齿比
		return (rpm / 60.0) * conf->si_wheel_diameter * M_PI / conf->si_gear_ratio;
#endif
	}
}

/**
 * Get the distance traveled based on wheel diameter, gearing and motor pole settings.
 *
 * @return
 * Distance traveled since boot, in meters
 */
float mc_interface_get_distance(void)
{
	// 通过电机的转数计数（tachometer）估算行驶距离：
	// tacho 单位为转数计步，需要根据电机极对数和齿比分母换算为轮转数
	const volatile mc_configuration *conf = mc_interface_get_configuration();
	const float tacho_scale = (conf->si_wheel_diameter * M_PI) / (3.0 * conf->si_motor_poles * conf->si_gear_ratio);
	// 返回自启动以来的增量距离（未取绝对值）
	return mc_interface_get_tachometer_value(false) * tacho_scale;
}

/**
 * Get the absolute distance traveled based on wheel diameter, gearing and motor pole settings.
 *
 * @return
 * Absolute distance traveled since boot, in meters
 */
float mc_interface_get_distance_abs(void)
{
#ifdef HW_HAS_WHEEL_SPEED_SENSOR
	// 硬件直接提供绝对距离计数时，直接使用硬件值
	return hw_get_distance_abs();
#else
	// 否则同样使用 tacho 的绝对计数结合缩放因子计算绝对距离
	const volatile mc_configuration *conf = mc_interface_get_configuration();
	const float tacho_scale = (conf->si_wheel_diameter * M_PI) / (3.0 * conf->si_motor_poles * conf->si_gear_ratio);
	return mc_interface_get_tachometer_abs_value(false) * tacho_scale;
#endif
}

void mc_interface_override_wheel_speed(bool ovr, float speed)
{
	// 允许上层覆盖或取消覆盖车速的估算值。步骤：
	// 1. 设置覆盖开关 `m_wheel_speed_override`，当为 true 时 `mc_interface_get_speed` 将直接返回覆盖值。
	// 2. 设置覆盖速度 `m_wheel_speed_override_value`（单位 m/s）。
	m_wheel_speed_override = ovr;
	m_wheel_speed_override_value = speed;
}

setup_values mc_interface_get_setup_values(void)
{
	// 收集当前设备与网络中其他 VESC 的统计信息并组合返回
	setup_values val = {0, 0, 0, 0, 0, 0, 0};
	val.num_vescs = 1; // 默认至少有本机

	// 本机的累计值（不重置）
	val.ah_tot += mc_interface_get_amp_hours(false);
	val.ah_charge_tot += mc_interface_get_amp_hours_charged(false);
	val.wh_tot += mc_interface_get_watt_hours(false);
	val.wh_charge_tot += mc_interface_get_watt_hours_charged(false);
	val.current_tot += mc_interface_get_tot_current_filtered();
	val.current_in_tot += mc_interface_get_tot_current_in_filtered();

	// 检查 CAN 总线上缓存的其他 VESC 状态消息并合并最近的值
	// 遍历 CAN 状态缓存并合并短时间内（0.1s）收到的其他 VESC 的统计数据
	for (int i = 0; i < CAN_STATUS_MSGS_TO_STORE; i++)
	{
		can_status_msg *msg = comm_can_get_status_msg_index(i);
		if (msg->id >= 0 && UTILS_AGE_S(msg->rx_time) < 0.1)
		{
			// 累计其他设备的瞬时电流并增加设备计数
			val.current_tot += msg->current;
			val.num_vescs++;
		}

		can_status_msg_2 *msg2 = comm_can_get_status_msg_2_index(i);
		if (msg2->id >= 0 && UTILS_AGE_S(msg2->rx_time) < 0.1)
		{
			// 累计其他设备的安时与充电安时
			val.ah_tot += msg2->amp_hours;
			val.ah_charge_tot += msg2->amp_hours_charged;
		}

		can_status_msg_3 *msg3 = comm_can_get_status_msg_3_index(i);
		if (msg3->id >= 0 && UTILS_AGE_S(msg3->rx_time) < 0.1)
		{
			// 累计其他设备的瓦时与回充瓦时
			val.wh_tot += msg3->watt_hours;
			val.wh_charge_tot += msg3->watt_hours_charged;
		}

		can_status_msg_4 *msg4 = comm_can_get_status_msg_4_index(i);
		if (msg4->id >= 0 && UTILS_AGE_S(msg4->rx_time) < 0.1)
		{
			// 累计其他设备的输入电流，用于系统级输入电流统计
			val.current_in_tot += msg4->current_in;
		}
	}

	return val;
}

volatile gnss_data *mc_interface_gnss(void)
{
	// 返回指向内部 GNSS 数据结构的指针（只读或上层可复制后使用）
	return &m_gnss;
}

/**
 * Set odometer value in meters.
 *
 * @param new_odometer_meters
 * new odometer value in meters
 */
void mc_interface_set_odometer(uint64_t new_odometer_meters)
{
	// 直接设置持久备份 odometer 字段（以米为单位）。
	// 步骤：
	// 1. 将传入的新里程值写入全局备份结构 `g_backup` 的 odometer 字段。
	// 2. 注意：此处仅修改内存中的备份结构，实际持久化（flash 写入）由其他模块根据策略触发。
	g_backup.odometer = new_odometer_meters;
}

/**
 * Return current odometer value in meters.
 *
 * @return
 * Odometer value in meters, including current trip
 */
uint64_t mc_interface_get_odometer(void)
{
	// 返回持久化备份的里程计值（以米为单位）。
	// 步骤：直接从全局备份结构中读取 odometer 字段并返回，可能包含运行时未刷写到 NVM 的增量。
	return g_backup.odometer;
}

/**
 * Ignore motor control commands for this amount of time.
 */
void mc_interface_ignore_input(int time_ms)
{
	// 在运行时忽略外部控制命令指定的毫秒数（用于检测/初始化期间短暂禁止控制输入）。
	// 步骤：
	// 1. 获取当前线程对应的电机状态结构指针（motor_now）。
	// 2. 将其 m_ignore_iterations 计数器设置为 time_ms。当该计数器大于 0 时，mc_interface_try_input
	//    会拒绝新的控制输入。
	volatile motor_if_state_t *motor = motor_now();
	motor->m_ignore_iterations = time_ms;
}

/**
 * Ignore motor control commands for this amount of time on both motors.
 */
void mc_interface_ignore_input_both(int time_ms)
{
	// 对两台电机同时设置忽略输入时间（双电机场景使用）。
	// 步骤：直接将两台电机各自的 m_ignore_iterations 计数器设置为 time_ms，
	// 使得在该时间内任何控制命令都会被 mc_interface_try_input 拒绝。
	m_motor_1.m_ignore_iterations = time_ms;

#ifdef HW_HAS_DUAL_MOTORS
	m_motor_2.m_ignore_iterations = time_ms;
#endif
}

void mc_interface_release_motor_override_both(void)
{
	// 强制对两台电机执行释放操作（跳过 input 检查），并恢复原先线程选择。
	// 步骤：
	// 1. 记住当前线程选择的电机编号（motor_last）。
	// 2. 切换到电机 1 并调用强制释放接口。
	// 3. 切换到电机 2 并调用强制释放接口（如果存在第二电机）。
	// 4. 恢复线程原先的电机选择。
	int motor_last = mc_interface_get_motor_thread();
	mc_interface_select_motor_thread(1);
	mc_interface_release_motor_override();
	mc_interface_select_motor_thread(2);
	mc_interface_release_motor_override();
	mc_interface_select_motor_thread(motor_last);
}

bool mc_interface_wait_for_motor_release_both(float timeout)
{
	// 等待两台电机都完成释放或超时：
	// 步骤：保存当前线程选择，依次切换到电机 1 与 2 并调用单电机等待函数；若任一等待失败则恢复选择并返回 false。
	int motor_last = mc_interface_get_motor_thread();

	mc_interface_select_motor_thread(1);
	if (!mc_interface_wait_for_motor_release(timeout))
	{
		mc_interface_select_motor_thread(motor_last);
		return false;
	}

	mc_interface_select_motor_thread(2);
	if (!mc_interface_wait_for_motor_release(timeout))
	{
		mc_interface_select_motor_thread(motor_last);
		return false;
	}

	mc_interface_select_motor_thread(motor_last);

	return true;
}

void mc_interface_set_current_off_delay(float delay_sec)
{
	// 设置电流关闭延时（用于闭环控制在电流变到 0 后延迟关闭），仅在允许输入时生效。
	// 步骤：
	// 1. 检查是否允许输入（mc_interface_try_input 返回非零表示不允许）。
	// 2. 规范化输入参数：对 NaN 值置 0 并限制上限为 5 秒以避免过长延时。
	// 3. 仅 FOC 实现支持该设置，路由到 mcpwm_foc_set_current_off_delay。
	if (mc_interface_try_input())
	{
		return;
	}

	UTILS_NAN_ZERO(delay_sec);
	if (delay_sec > 5.0)
	{
		delay_sec = 5.0;
	}

	switch (motor_now()->m_conf.motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:

		// BLDC/DC 平台没有该延时设置的实现，直接忽略
		break;

	case MOTOR_TYPE_FOC:
		// 路由到 FOC 底层以设置延时参数
		mcpwm_foc_set_current_off_delay(delay_sec);
		break;

	default:
		break;
	}
}

void mc_interface_override_temp_motor(float temp)
{
	// 强制覆盖电机温度读数：
	// 步骤：直接将当前电机状态的 m_temp_override 字段设为传入值，后续读取温度时在传感器禁用时使用该覆盖值。
	motor_now()->m_temp_override = temp;
}

// MC implementation functions

/**
 * A helper function that should be called before sending commands to control
 * the motor. If the state is detecting, the detection will be stopped.
 *
 * @return
 * The amount if milliseconds left until user commands are allowed again.
 *
 */
int mc_interface_try_input(void)
{
	// 输入前的保护检查：用于决定是否允许执行控制命令

	// 当处于检测状态时，强制停止 PWM 并设置忽略计时器，防止外部命令干扰检测
	if (mc_interface_get_state() == MC_STATE_DETECTING)
	{
		mcpwm_stop_pwm();
		motor_now()->m_ignore_iterations = MCPWM_DETECT_STOP_TIME;
	}

	// 默认返回值为当前剩余的忽略迭代次数（ms）
	int retval = motor_now()->m_ignore_iterations;

	// 如果没有被忽略并且锁定使能，则只有在一次覆盖标志存在时允许一次输入
	if (!motor_now()->m_ignore_iterations && motor_now()->m_lock_enabled)
	{
		if (!motor_now()->m_lock_override_once)
		{
			// 返回非零表示暂时不允许输入
			retval = 1;
		}
		else
		{
			// 覆盖一次生效后清除该标志
			motor_now()->m_lock_override_once = false;
		}
	}

	// 确保底层实现已经初始化完成，否则不允许输入
	switch (motor_now()->m_conf.motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		if (!mcpwm_init_done())
		{
			retval = 1;
		}
		break;

	case MOTOR_TYPE_FOC:
		if (!mcpwm_foc_init_done())
		{
			retval = 1;
		}
		break;

	default:
		break;
	}

	return retval;
}

void mc_interface_set_fault_info(const char *str, int argn, float arg0, float arg1)
{
	// 保存故障的附加信息以便故障处理线程记录更完整的上下文。
	// 步骤：
	// 1. 将传入的字符串指针与参数保存到共享的 m_fault_data 结构中。
	// 2. 注意：该字符串指针仅被保存，不会在此处进行内存管理，需保证其在故障处理周期内有效。
	m_fault_data.info_str = str;
	m_fault_data.info_argn = argn;
	m_fault_data.info_args[0] = arg0;
	m_fault_data.info_args[1] = arg1;
}

void mc_interface_fault_stop(mc_fault_code fault, bool is_second_motor, bool is_isr)
{
	// 触发故障停止流程：
	// 步骤：
	// 1. 将故障码与目标电机标志写入共享的 m_fault_data 结构，供故障处理线程读取。
	// 2. 根据调用上下文（中断或线程）选择合适的事件通知 API 来唤醒故障处理线程（fault_stop_thread）。
	m_fault_data.fault_code = fault;
	m_fault_data.is_second_motor = is_second_motor;

	if (is_isr)
	{
		// 中断上下文：使用中断安全的锁与事件发送函数
		chSysLockFromISR();
		chEvtSignalI(fault_stop_tp, (eventmask_t)1);
		chSysUnlockFromISR();
	}
	else
	{
		// 线程上下文：直接发送事件唤醒故障处理线程
		chEvtSignal(fault_stop_tp, (eventmask_t)1);
	}
}

#pragma GCC pop_options

void mc_interface_mc_timer_isr(bool is_second_motor)
{
	// 每个 PWM 周期（或定时器周期）由此 ISR 更新与检查若干实时相关项：
	// - LED 状态刷新
	// - 输入电压的快速滤波与欠/过压检测（使用积分器避免误触发）
	// - 读取当前控制器状态与电流测量（FOC/BLDC 不同接口）以供后续统计与保护
	// - 输入电流的短时滤波（用于输入映射限制）
	// - 运行周期计数与用户回调触发
	// - 运行能量/安时的短时积分归档
	// - 调试采样的条件判断与采样数据写入环形缓冲

	// 1) 更新 LED PWM（状态指示），保证指示灯周期性刷新。
	ledpwm_update_pwm();

	// 2) 选择对应电机的运行时状态结构（双电机场景下根据参数选择）
#ifdef HW_HAS_DUAL_MOTORS
	motor_if_state_t *motor = is_second_motor ? (motor_if_state_t *)&m_motor_2 : (motor_if_state_t *)&m_motor_1;
#else
	motor_if_state_t *motor = (motor_if_state_t *)&m_motor_1;
	(void)is_second_motor;
#endif

	// 3) 快速读取当前配置指针与原始输入电压，并对输入电压做短时间常数的低通滤波，降低噪声
	mc_configuration *conf_now = (mc_configuration *)&motor->m_conf;
	const float input_voltage = GET_INPUT_VOLTAGE();
	UTILS_LP_FAST(motor->m_input_voltage_filtered, input_voltage, 0.02);

	// 4) 电压范围检查：使用积分器（wrong_voltage_integrator）累计偏差，避免瞬态脉冲导致误判
	static float wrong_voltage_integrator = 0.0;
	float voltage_diff_now = 0.0;

	if (input_voltage < conf_now->l_min_vin)
	{
		// 输入电压低于配置下限，计算欠压偏差
		voltage_diff_now = conf_now->l_min_vin - input_voltage;
	}
	else if (input_voltage > conf_now->l_max_vin)
	{
		// 输入电压高于配置上限，计算过压偏差
		voltage_diff_now = input_voltage - conf_now->l_max_vin;
	}

	if (voltage_diff_now > 1.0e-3)
	{
		// 若存在显著偏差，累加到积分器
		wrong_voltage_integrator += voltage_diff_now;

		// 当积分器超过阈值时触发欠压或过压故障，并防止积分器无限增大（windup 保护）
		const float max_voltage = (conf_now->l_max_vin * 0.05);
		if (wrong_voltage_integrator > max_voltage)
		{
			mc_interface_fault_stop(input_voltage < conf_now->l_min_vin ? FAULT_CODE_UNDER_VOLTAGE : FAULT_CODE_OVER_VOLTAGE, is_second_motor, true);

			wrong_voltage_integrator = max_voltage * 2.0;
		}
	}
	else
	{
		// 电压回到安全范围时逐步衰减积分器，避免立即清零造成震荡
		if (wrong_voltage_integrator > 1.0)
		{
			wrong_voltage_integrator -= 1.0;
		}
		else
		{
			wrong_voltage_integrator = 0.0;
		}
	}

	// 5) 根据当前电机类型以最低开销获取状态与测量值（FOC 有专门的快速接口）
	mc_state state;
	float current;
	float current_filtered;
	float current_in_filtered;
	float abs_current;
	float abs_current_filtered;
	if (conf_now->motor_type == MOTOR_TYPE_FOC)
	{
		// FOC: 获取对应电机实例的快速测量值（传入 is_second_motor）以避免额外分支开销
		state = mcpwm_foc_get_state_motor(is_second_motor);
		current = mcpwm_foc_get_tot_current_motor(is_second_motor);
		current_filtered = mcpwm_foc_get_tot_current_filtered_motor(is_second_motor);
		current_in_filtered = mcpwm_foc_get_tot_current_in_filtered_motor(is_second_motor);
		abs_current = mcpwm_foc_get_abs_motor_current_motor(is_second_motor);
		abs_current_filtered = mcpwm_foc_get_abs_motor_current_filtered_motor(is_second_motor);
	}
	else
	{
		// BLDC/DC: 使用通用接口获取测量值
		state = mcpwm_get_state();
		current = mcpwm_get_tot_current();
		current_filtered = mcpwm_get_tot_current_filtered();
		current_in_filtered = mcpwm_get_tot_current_in_filtered();
		abs_current = mcpwm_get_tot_current();
		abs_current_filtered = current_filtered;
	}

	// 6) 对输入电流做快速低通处理，后续用于输入电流映射与限制（update_override_limits 使用）
	UTILS_LP_FAST(motor->m_i_in_filter, current_in_filtered, motor->m_conf.l_in_current_map_filter);

	// 7) 更新运行周期计数，用于判断是否处于持续运行状态
	if (state == MC_STATE_RUNNING)
	{
		motor->m_cycles_running++;
	}
	else
	{
		motor->m_cycles_running = 0;
	}

	// 8) 若用户注册了 PWM 完成回调，则在中断上下文中调用（注意回调执行时间应尽可能短）
	if (pwn_done_func)
	{
		pwn_done_func();
	}

	// 9) 累加用于后续统计的电流/电压/ID/IQ/VD/VQ 累计值与计数器
	motor->m_motor_current_sum += current_filtered;
	motor->m_input_current_sum += current_in_filtered;
	motor->m_motor_current_iterations++;
	motor->m_input_current_iterations++;

	// FOC 专用统计：读取 id/iq/vd/vq 并累加
	motor->m_motor_id_sum += mcpwm_foc_get_id();
	motor->m_motor_iq_sum += mcpwm_foc_get_iq();
	motor->m_motor_id_iterations++;
	motor->m_motor_iq_iterations++;

	motor->m_motor_vd_sum += mcpwm_foc_get_vd();
	motor->m_motor_vq_sum += mcpwm_foc_get_vq();
	motor->m_motor_vd_iterations++;
	motor->m_motor_vq_iterations++;

	// 10) 绝对过流保护：根据配置选择使用瞬时或滤波后的电流进行比较
	if (conf_now->l_slow_abs_current)
	{
		if (fabsf(abs_current_filtered) > conf_now->l_abs_current_max)
		{
			mc_interface_fault_stop(FAULT_CODE_ABS_OVER_CURRENT, is_second_motor, true);
		}
	}
	else
	{
		if (fabsf(abs_current) > conf_now->l_abs_current_max)
		{
			mc_interface_fault_stop(FAULT_CODE_ABS_OVER_CURRENT, is_second_motor, true);
		}
	}

	// 11) 驱动芯片（DRV）故障检测：根据硬件配置检查相应的故障标志并触发故障处理
#ifdef HW_HAS_DUAL_PARALLEL
	if (IS_DRV_FAULT() || IS_DRV_FAULT_2())
	{
		is_second_motor = IS_DRV_FAULT_2();
#else
	if (is_second_motor ? IS_DRV_FAULT_2() : IS_DRV_FAULT())
	{
#endif
		mc_interface_fault_stop(FAULT_CODE_DRV, is_second_motor, true);
	}

	// 12) 硬件 BRK（制动）标志位检测（如果板子支持），若触发则记录并锁死 BRK 引脚
#ifdef HW_USE_BRK
	if (tmr_flag_get(TMR1, TMR_BRK_FLAG) != RESET)
	{
		mc_interface_fault_stop(FAULT_CODE_BRK, is_second_motor, true);
		palSetPadMode(BRK_GPIO, BRK_PIN, PAL_MODE_OUTPUT_PUSHPULL);
		palClearPad(BRK_GPIO, BRK_PIN);
	}
#endif

	// 13) 监测门极驱动器供电是否越界（若硬件提供该监测）
#ifdef HW_HAS_GATE_DRIVER_SUPPLY_MONITOR
	if (motor->m_gate_driver_voltage > HW_GATE_DRIVER_SUPPLY_MAX_VOLTAGE)
	{
		mc_interface_fault_stop(FAULT_CODE_GATE_DRIVER_OVER_VOLTAGE, is_second_motor, true);
	}

	if (motor->m_gate_driver_voltage < HW_GATE_DRIVER_SUPPLY_MIN_VOLTAGE)
	{
		mc_interface_fault_stop(FAULT_CODE_GATE_DRIVER_UNDER_VOLTAGE, is_second_motor, true);
	}
#endif

	// 14) 低压输出保护检测（如硬件支持）
#ifdef HW_HAS_LV_OUTPUT_PROTECTION
	if (IS_LV_OUTPUT_FAULT())
	{
		mc_interface_fault_stop(FAULT_CODE_LV_OUTPUT_FAULT, is_second_motor, true);
	}
#endif

	// 15) 能量计数（安时/瓦时）积分：使用短时累加器并每 0.01s 刷新到主计数器，减少全局变量的更新频率
	float t_samp = 1.0 / motor->m_f_samp_now;

	if (fabsf(current_filtered) > 1.0)
	{
		static float curr_diff_sum = 0.0;
		static float curr_diff_samples = 0;

		curr_diff_sum += current_in_filtered * t_samp;
		curr_diff_samples += t_samp;

		if (curr_diff_samples >= 0.01)
		{
			if (curr_diff_sum > 0.0)
			{
				// 放电：累加到消耗计数
				motor->m_amp_seconds += curr_diff_sum;
				motor->m_watt_seconds += curr_diff_sum * input_voltage;
			}
			else
			{
				// 充电：累加到回充计数（注意符号）
				motor->m_amp_seconds_charged -= curr_diff_sum;
				motor->m_watt_seconds_charged -= curr_diff_sum * input_voltage;
			}

			curr_diff_samples = 0.0;
			curr_diff_sum = 0.0;
		}
	}

	// 16) 调试采样流程：根据当前采样模式决定是否写入环形缓冲并在条件满足时触发发送线程
	bool sample = false;
	debug_sampling_mode sample_mode =
		m_sample_is_second_motor == is_second_motor ? m_sample_mode : DEBUG_SAMPLING_OFF;

	switch (sample_mode)
	{
	case DEBUG_SAMPLING_NOW:
		if (m_sample_now == m_sample_len)
		{
			m_sample_mode = DEBUG_SAMPLING_OFF;
			m_sample_mode_last = DEBUG_SAMPLING_NOW;
			chSysLockFromISR();
			chEvtSignalI(sample_send_tp, (eventmask_t)1);
			chSysUnlockFromISR();
		}
		else
		{
			sample = true;
		}
		break;

	case DEBUG_SAMPLING_START:
		if (state == MC_STATE_RUNNING || m_sample_now > 0)
		{
			sample = true;
		}

		if (m_sample_now == m_sample_len)
		{
			m_sample_mode_last = m_sample_mode;
			m_sample_mode = DEBUG_SAMPLING_OFF;
			chSysLockFromISR();
			chEvtSignalI(sample_send_tp, (eventmask_t)1);
			chSysUnlockFromISR();
		}
		break;

	case DEBUG_SAMPLING_TRIGGER_START:
	case DEBUG_SAMPLING_TRIGGER_START_NOSEND:
	{
		sample = true;

		int sample_last = -1;
		if (m_sample_trigger >= 0)
		{
			sample_last = m_sample_trigger - m_sample_len;
			if (sample_last < 0)
			{
				sample_last += ADC_SAMPLE_MAX_LEN;
			}
		}

		if (m_sample_now == sample_last)
		{
			m_sample_mode_last = m_sample_mode;
			sample = false;

			if (m_sample_mode == DEBUG_SAMPLING_TRIGGER_START)
			{
				chSysLockFromISR();
				chEvtSignalI(sample_send_tp, (eventmask_t)1);
				chSysUnlockFromISR();
			}

			m_sample_mode = DEBUG_SAMPLING_OFF;
		}

		if (state == MC_STATE_RUNNING && m_sample_trigger < 0)
		{
			m_sample_trigger = m_sample_now;
		}
	}
	break;

	case DEBUG_SAMPLING_TRIGGER_FAULT:
	case DEBUG_SAMPLING_TRIGGER_FAULT_NOSEND:
	{
		sample = true;

		int sample_last = -1;
		if (m_sample_trigger >= 0)
		{
			sample_last = m_sample_trigger - m_sample_len;
			if (sample_last < 0)
			{
				sample_last += ADC_SAMPLE_MAX_LEN;
			}
		}

		if (m_sample_now == sample_last)
		{
			m_sample_mode_last = m_sample_mode;
			sample = false;

			if (m_sample_mode == DEBUG_SAMPLING_TRIGGER_FAULT)
			{
				chSysLockFromISR();
				chEvtSignalI(sample_send_tp, (eventmask_t)1);
				chSysUnlockFromISR();
			}

			m_sample_mode = DEBUG_SAMPLING_OFF;
		}

		if (motor->m_fault_now != FAULT_CODE_NONE && m_sample_trigger < 0)
		{
			m_sample_trigger = m_sample_now;
		}
	}
	break;

	default:
		break;
	}

	// 17) 将样本写入环形缓冲（按 decimation），并更新样本索引与附带样本信息
	if (sample)
	{
		static int a = 0;
		a++;

		if (a >= m_sample_int)
		{
			a = 0;

			if (m_sample_now >= ADC_SAMPLE_MAX_LEN)
			{
				m_sample_now = 0;
			}

			int16_t zero;
			if (conf_now->motor_type == MOTOR_TYPE_FOC)
			{
				if (is_second_motor)
				{
					zero = (ADC_V_L4 + ADC_V_L5 + ADC_V_L6) / 3;
				}
				else
				{
					zero = (ADC_V_L1 + ADC_V_L2 + ADC_V_L3) / 3;
				}
				m_phase_samples[m_sample_now] = (uint8_t)(mcpwm_foc_get_phase() / 360.0 * 250.0);
				//				m_phase_samples[m_sample_now] = (uint8_t)(mcpwm_foc_get_phase_observer() / 360.0 * 250.0);
				//				float ang = utils_angle_difference(mcpwm_foc_get_phase_observer(), mcpwm_foc_get_phase_encoder()) + 180.0;
				//				m_phase_samples[m_sample_now] = (uint8_t)(ang / 360.0 * 250.0);
			}
			else
			{
				zero = mcpwm_vzero;
				m_phase_samples[m_sample_now] = 0;
			}

			if (state == MC_STATE_DETECTING)
			{
				m_curr0_samples[m_sample_now] = (int16_t)(mcpwm_detect_currents[mcpwm_get_comm_step() - 1] * (8.0 / FAC_CURRENT));
				m_curr1_samples[m_sample_now] = (int16_t)(mcpwm_detect_currents_diff[mcpwm_get_comm_step() - 1] * (8.0 / FAC_CURRENT));
				m_curr2_samples[m_sample_now] = 0;

				m_ph1_samples[m_sample_now] = (int16_t)mcpwm_detect_voltages[0];
				m_ph2_samples[m_sample_now] = (int16_t)mcpwm_detect_voltages[1];
				m_ph3_samples[m_sample_now] = (int16_t)mcpwm_detect_voltages[2];
			}
			else
			{
				if (is_second_motor)
				{
					if (m_sample_raw)
					{
						m_curr0_samples[m_sample_now] = ADC_curr_raw[3];
						m_curr1_samples[m_sample_now] = ADC_curr_raw[4];
						m_curr2_samples[m_sample_now] = ADC_curr_raw[5];
					}
					else
					{
						m_curr0_samples[m_sample_now] = ADC_curr_norm_value[3] * (8.0 / FAC_CURRENT);
						m_curr1_samples[m_sample_now] = ADC_curr_norm_value[4] * (8.0 / FAC_CURRENT);
						m_curr2_samples[m_sample_now] = ADC_curr_norm_value[5] * (8.0 / FAC_CURRENT);
					}

					m_ph1_samples[m_sample_now] = ADC_V_L4 - zero;
					m_ph2_samples[m_sample_now] = ADC_V_L5 - zero;
					m_ph3_samples[m_sample_now] = ADC_V_L6 - zero;
				}
				else
				{
					if (m_sample_raw)
					{
						m_curr0_samples[m_sample_now] = ADC_curr_raw[0];
						m_curr1_samples[m_sample_now] = ADC_curr_raw[1];
						m_curr2_samples[m_sample_now] = ADC_curr_raw[2];
					}
					else
					{
						m_curr0_samples[m_sample_now] = ADC_curr_norm_value[0] * (8.0 / FAC_CURRENT);
						m_curr1_samples[m_sample_now] = ADC_curr_norm_value[1] * (8.0 / FAC_CURRENT);
						m_curr2_samples[m_sample_now] = ADC_curr_norm_value[2] * (8.0 / FAC_CURRENT);
					}

					m_ph1_samples[m_sample_now] = ADC_V_L1 - zero;
					m_ph2_samples[m_sample_now] = ADC_V_L2 - zero;
					m_ph3_samples[m_sample_now] = ADC_V_L3 - zero;
				}
			}

			m_vzero_samples[m_sample_now] = zero;
			m_curr_fir_samples[m_sample_now] = (int16_t)(current * (8.0 / FAC_CURRENT));
			m_f_sw_samples[m_sample_now] = (int16_t)(0.1 / t_samp / m_sample_int);
			m_status_samples[m_sample_now] = mcpwm_get_comm_step() | (mcpwm_read_hall_phase() << 3);

			m_sample_now++;

			m_last_adc_duration_sample = mc_interface_get_last_inj_adc_isr_duration();
		}
	}
}

void mc_interface_adc_inj_int_handler(void)
{
	// ADC 注入中断分发：
	// 步骤：
	// 1. 判断当前配置的 motor_type。对于 BLDC/DC，ADC 注入由 mcpwm 层处理，需要调用其 ISR 处理函数。
	// 2. 对于 FOC，ADC 注入通常由 mcpwm_foc 的内部 ISR/控制循环处理，此处无需额外转发。
	// 3. 该函数仅做分发，不应在此处进行耗时处理以免阻塞中断。
	switch (m_motor_1.m_conf.motor_type)
	{
	case MOTOR_TYPE_BLDC:
	case MOTOR_TYPE_DC:
		// BLDC/DC 平台：直接调用 mcpwm 层的注入中断处理器
		mcpwm_adc_inj_int_handler();
		break;

	case MOTOR_TYPE_FOC:
		// FOC 平台：注入中断由 mcpwm_foc 内部处理，此处保持空实现
		break;

	default:
		break;
	}
}

/**
 * Update the override limits for a configuration based on MOSFET temperature etc.
 *
 * @param conf
 * The configaration to update.
 */
static void update_override_limits(volatile motor_if_state_t *motor, volatile mc_configuration *conf)
{
	// 判断传入的是哪个电机（主电机或副电机），用于读取对应的 ADC/状态索引
	bool is_motor_1 = motor == &m_motor_1;

	// 读取滤波后的输入电压，用于后续的输入电流限制与瓦时计算
	const float v_in = motor->m_input_voltage_filtered;

	// 获取当前转速（rpm），FOC 使用快速接口以减少延迟，BLDC 使用通用查询
	float rpm_now = 0.0;
	if (motor->m_conf.motor_type == MOTOR_TYPE_FOC)
	{
		// 对于 FOC，使用低延迟的快速 RPM 接口，乘以方向修正符号
		rpm_now = DIR_MULT * mcpwm_foc_get_rpm_fast();
	}
	else
	{
		// BLDC/DC 使用较通用的接口
		rpm_now = mc_interface_get_rpm();
	}

	// 绝对值形式的 rpm 与当前占空比绝对值，用在后续阈值映射中
	float rpm_abs = fabsf(rpm_now);
	const float duty_now_abs = fabsf(mc_interface_get_duty_cycle_now());

	// 更新 MOSFET 温度的滤波值：在双并联时取两个 MOSFET 温度的最大值进行滤波
#ifdef HW_HAS_DUAL_PARALLEL
	UTILS_LP_FAST(motor->m_temp_fet, fmaxf(NTC_TEMP(ADC_IND_TEMP_MOS), NTC_TEMP(ADC_IND_TEMP_MOS_M2)), 0.1);
#else
	// 单电机场景根据电机编号选择对应的 ADC 通道
	UTILS_LP_FAST(motor->m_temp_fet, NTC_TEMP(is_motor_1 ? ADC_IND_TEMP_MOS : ADC_IND_TEMP_MOS_M2), 0.1);
#endif

	// 计算电机温度（不同传感器类型有不同计算方法）
	float temp_motor = 0.0;
	switch (conf->m_motor_temp_sens_type)
	{
	case TEMP_SENSOR_NTC_10K_25C:
		// 常见的 10k NTC 温度计算
		temp_motor = is_motor_1 ? NTC_TEMP_MOTOR(conf->m_ntc_motor_beta) : NTC_TEMP_MOTOR_2(conf->m_ntc_motor_beta);
		break;

	case TEMP_SENSOR_NTC_100K_25C:
		temp_motor = is_motor_1 ? NTC100K_TEMP_MOTOR(conf->m_ntc_motor_beta) : NTC100K_TEMP_MOTOR_2(conf->m_ntc_motor_beta);
		break;

	case TEMP_SENSOR_PTC_1K_100C:
		// PTC 温度传感器的计算，使用电阻-温度关系函数
		temp_motor = is_motor_1 ? PTC_TEMP_MOTOR(1000.0, conf->m_ptc_motor_coeff, 100) : PTC_TEMP_MOTOR_2(1000.0, conf->m_ptc_motor_coeff, 100);
		break;

	case TEMP_SENSOR_KTY83_122:
	{
		// KTY 系列使用多项式近似根据 ADC 读数换算到温度
		float res = NTC_RES_MOTOR(ADC_Value[is_motor_1 ? ADC_IND_TEMP_MOTOR : ADC_IND_TEMP_MOTOR_2]);
		float pow2 = res * res;
		temp_motor = 0.0000000102114874947423 * pow2 * res - 0.000069967997703501 * pow2 +
					 0.243402040973194 * res - 160.145048329356;
	}
	break;

	case TEMP_SENSOR_KTY84_130:
	{
		float res = NTC_RES_MOTOR(ADC_Value[is_motor_1 ? ADC_IND_TEMP_MOTOR : ADC_IND_TEMP_MOTOR_2]);
		temp_motor = -7.82531699e-12 * res * res * res * res + 6.34445902e-8 * res * res * res -
					 0.00020119157 * res * res + 0.407683016 * res - 161.357536;
	}
	break;

	case TEMP_SENSOR_NTCX:
		temp_motor = is_motor_1 ? NTCX_TEMP_MOTOR(conf->m_ntcx_ptcx_res, conf->m_ntc_motor_beta, conf->m_ntcx_ptcx_temp_base) : NTCX_TEMP_MOTOR_2(conf->m_ntcx_ptcx_res, conf->m_ntc_motor_beta, conf->m_ntcx_ptcx_temp_base);
		break;

	case TEMP_SENSOR_PTCX:
		temp_motor = is_motor_1 ? PTC_TEMP_MOTOR(conf->m_ntcx_ptcx_res, conf->m_ptc_motor_coeff, conf->m_ntcx_ptcx_temp_base) : PTC_TEMP_MOTOR_2(conf->m_ntcx_ptcx_res, conf->m_ptc_motor_coeff, conf->m_ntcx_ptcx_temp_base);
		break;

	case TEMP_SENSOR_PT1000:
	{
		// PT1000 使用逆多项式近似换算
		float res = NTC_RES_MOTOR(ADC_Value[is_motor_1 ? ADC_IND_TEMP_MOTOR : ADC_IND_TEMP_MOTOR_2]);
		temp_motor = -(sqrtf(-0.00232 * res + 17.59246) - 3.908) / 0.00116;
	}
	break;

	case TEMP_SENSOR_DISABLED:
		// 传感器禁用时使用外部覆盖值（用于测试）
		temp_motor = motor->m_temp_override;
		break;
	}

	// 避免温度读数异常导致的无效值进入滤波器（如 ADC 读 0 或除以 0），将异常值重置为特定常量
	if (UTILS_IS_NAN(temp_motor) || UTILS_IS_INF(temp_motor) || temp_motor > 600.0 || temp_motor < -200.0)
	{
		temp_motor = -100.0;
	}

	// 快速低通滤波应用到 motor->m_temp_motor，减少噪声影响
	UTILS_LP_FAST(motor->m_temp_motor, temp_motor, MOTOR_TEMP_LPF);

#ifdef HW_HAS_GATE_DRIVER_SUPPLY_MONITOR
	// 如果硬件支持门极驱动器供电监测，低通滤波门极驱动电压读数
	UTILS_LP_FAST(motor->m_gate_driver_voltage, GET_GATE_DRIVER_SUPPLY_VOLTAGE(), 0.01);
#endif

	// 基本限制值（从配置获取并应用比例缩放）
	const float l_current_min_tmp = conf->l_current_min * conf->l_current_min_scale;
	const float l_current_max_tmp = conf->l_current_max * conf->l_current_max_scale;

	// --- 基于 MOSFET 温度的限流计算 ---
	float lo_min_mos = l_current_min_tmp;
	float lo_max_mos = l_current_max_tmp;
	if (motor->m_temp_fet < (conf->l_temp_fet_start + 0.1))
	{
		// 温度低于开始降额温度：保持默认限流
	}
	else if (motor->m_temp_fet > (conf->l_temp_fet_end - 0.1))
	{
		// 温度超过结束阈值：将 MOSFET 限流置 0 并触发过温故障
		lo_min_mos = 0.0;
		lo_max_mos = 0.0;
		mc_interface_fault_stop(FAULT_CODE_OVER_TEMP_FET, !is_motor_1, false);
	}
	else
	{
		// 在开始与结束之间线性映射最大电流到 0，保护器件
		float maxc = fabsf(l_current_max_tmp);
		if (fabsf(l_current_min_tmp) > maxc)
		{
			maxc = fabsf(l_current_min_tmp);
		}

		maxc = utils_map(motor->m_temp_fet, conf->l_temp_fet_start, conf->l_temp_fet_end, maxc, 0.0);

		// 根据符号恢复 min/max 的方向性
		if (fabsf(l_current_min_tmp) > maxc)
		{
			lo_min_mos = SIGN(l_current_min_tmp) * maxc;
		}

		if (fabsf(l_current_max_tmp) > maxc)
		{
			lo_max_mos = SIGN(l_current_max_tmp) * maxc;
		}
	}

	// --- 基于电机温度的限流计算 ---
	float lo_min_mot = l_current_min_tmp;
	float lo_max_mot = l_current_max_tmp;
	if (motor->m_temp_motor < (conf->l_temp_motor_start + 0.1))
	{
		// 温度较低：保持默认值
	}
	else if (motor->m_temp_motor > (conf->l_temp_motor_end - 0.1))
	{
		// 电机温度过高：置零并触发电机过温故障
		lo_min_mot = 0.0;
		lo_max_mot = 0.0;
		mc_interface_fault_stop(FAULT_CODE_OVER_TEMP_MOTOR, !is_motor_1, false);
	}
	else
	{
		float maxc = fabsf(l_current_max_tmp);
		if (fabsf(l_current_min_tmp) > maxc)
		{
			maxc = fabsf(l_current_min_tmp);
		}

		maxc = utils_map(motor->m_temp_motor, conf->l_temp_motor_start, conf->l_temp_motor_end, maxc, 0.0);

		if (fabsf(l_current_min_tmp) > maxc)
		{
			lo_min_mot = SIGN(l_current_min_tmp) * maxc;
		}

		if (fabsf(l_current_max_tmp) > maxc)
		{
			lo_max_mot = SIGN(l_current_max_tmp) * maxc;
		}
	}

	// --- 启动/加速期间保持一定的制动力以允许刹车功率 ---
	const float temp_fet_accel_start = utils_map(conf->l_temp_accel_dec, 0.0, 1.0, conf->l_temp_fet_start, 25.0);
	const float temp_fet_accel_end = utils_map(conf->l_temp_accel_dec, 0.0, 1.0, conf->l_temp_fet_end, 25.0);
	const float temp_motor_accel_start = utils_map(conf->l_temp_accel_dec, 0.0, 1.0, conf->l_temp_motor_start, 25.0);
	const float temp_motor_accel_end = utils_map(conf->l_temp_accel_dec, 0.0, 1.0, conf->l_temp_motor_end, 25.0);

	float lo_fet_temp_accel = 0.0;
	if (motor->m_temp_fet < (temp_fet_accel_start + 0.1))
	{
		// 温度低于加速阈值：允许最大电流
		lo_fet_temp_accel = l_current_max_tmp;
	}
	else if (motor->m_temp_fet > (temp_fet_accel_end - 0.1))
	{
		// 温度超出加速保护区间：禁止加速期间的额外电流
		lo_fet_temp_accel = 0.0;
	}
	else
	{
		// 在区间内线性插值
		lo_fet_temp_accel = utils_map(motor->m_temp_fet, temp_fet_accel_start,
									  temp_fet_accel_end, l_current_max_tmp, 0.0);
	}

	float lo_motor_temp_accel = 0.0;
	if (motor->m_temp_motor < (temp_motor_accel_start + 0.1))
	{
		lo_motor_temp_accel = l_current_max_tmp;
	}
	else if (motor->m_temp_motor > (temp_motor_accel_end - 0.1))
	{
		lo_motor_temp_accel = 0.0;
	}
	else
	{
		lo_motor_temp_accel = utils_map(motor->m_temp_motor, temp_motor_accel_start,
										temp_motor_accel_end, l_current_max_tmp, 0.0);
	}

	// --- 转速相关限制（高转速时降低电流） ---
	float lo_max_rpm = 0.0;
	const float rpm_pos_cut_start = conf->l_max_erpm * conf->l_erpm_start;
	const float rpm_pos_cut_end = conf->l_max_erpm;
	if (rpm_now < (rpm_pos_cut_start + 0.1))
	{
		// 转速低于开始降额点：允许最大电流
		lo_max_rpm = l_current_max_tmp;
	}
	else if (rpm_now > (rpm_pos_cut_end - 0.1))
	{
		// 超出极限：置零
		lo_max_rpm = 0.0;
	}
	else
	{
		// 在区间内线性映射到 0
		lo_max_rpm = utils_map(rpm_now, rpm_pos_cut_start, rpm_pos_cut_end, l_current_max_tmp, 0.0);
	}

	// 负向（反转）转速限制（对称处理）
	float lo_min_rpm = 0.0;
	const float rpm_neg_cut_start = conf->l_min_erpm * conf->l_erpm_start;
	const float rpm_neg_cut_end = conf->l_min_erpm;
	if (rpm_now > (rpm_neg_cut_start - 0.1))
	{
		lo_min_rpm = l_current_max_tmp;
	}
	else if (rpm_now < (rpm_neg_cut_end + 0.1))
	{
		lo_min_rpm = 0.0;
	}
	else
	{
		lo_min_rpm = utils_map(rpm_now, rpm_neg_cut_start, rpm_neg_cut_end, l_current_max_tmp, 0.0);
	}

	// --- 启动时电流递减保护 ---
	float lo_max_curr_dec = l_current_max_tmp;
	if (rpm_abs < conf->foc_start_curr_dec_rpm)
	{
		// 根据当前绝对转速在 [0, foc_start_curr_dec_rpm] 区间插值限制
		lo_max_curr_dec = utils_map(rpm_abs, 0, conf->foc_start_curr_dec_rpm,
									conf->foc_start_curr_dec * l_current_max_tmp, l_current_max_tmp);
	}

	// --- 占空比相关的最大电流限制 ---
	float lo_max_duty = 0.0;
	if (duty_now_abs < (conf->l_duty_start * conf->l_max_duty) || conf->l_duty_start > 0.99)
	{
		lo_max_duty = l_current_max_tmp;
	}
	else
	{
		// 当占空比较高时，限制最大电流以避免在高占空比下过热
		lo_max_duty = utils_map(duty_now_abs, (conf->l_duty_start * conf->l_max_duty),
								conf->l_max_duty, l_current_max_tmp, conf->cc_min_current * 5.0);
	}

	// --- 输入电流（来自电池）限幅 ---
	// 电池欠压/过压导致的输入电流限制映射
	float lo_in_max_batt = 0.0;
	if (v_in > (conf->l_battery_cut_start - 0.1))
	{
		lo_in_max_batt = conf->l_in_current_max;
	}
	else if (v_in < (conf->l_battery_cut_end + 0.1))
	{
		lo_in_max_batt = 0.0;
	}
	else
	{
		lo_in_max_batt = utils_map(v_in, conf->l_battery_cut_start,
								   conf->l_battery_cut_end, conf->l_in_current_max, 0.0);
	}

	// 再生过压限制：在输入电压过高时限制充电电流
	float lo_in_min_batt = 0.0;
	if (v_in < (conf->l_battery_regen_cut_start + 0.1))
	{
		lo_in_min_batt = conf->l_in_current_min;
	}
	else if (v_in > (conf->l_battery_regen_cut_end - 0.1))
	{
		lo_in_min_batt = 0.0;
	}
	else
	{
		lo_in_min_batt = utils_map(v_in, conf->l_battery_regen_cut_start,
								   conf->l_battery_regen_cut_end, conf->l_in_current_min, 0.0);
	}

	// 将瓦特限制转换为等效的电流限制（P = V * I）
	const float lo_in_max_watt = conf->l_watt_max / v_in;
	const float lo_in_min_watt = conf->l_watt_min / v_in;

	// 综合瓦特与电池限制，取最保守的（绝对值最小）
	float lo_in_max = utils_min_abs(lo_in_max_watt, lo_in_max_batt);
	float lo_in_min = utils_min_abs(lo_in_min_watt, lo_in_min_batt);

	// 考虑 BMS（电池管理）的限制，它可能进一步缩减输入电流范围
	bms_update_limits(&lo_in_min, &lo_in_max, conf->l_in_current_min, conf->l_in_current_max);

	// 最终将配置中的输入电流上下界限制到计算得到的范围内
	conf->lo_in_current_max = utils_min_abs(conf->l_in_current_max, lo_in_max);
	conf->lo_in_current_min = utils_min_abs(conf->l_in_current_min, lo_in_min);

	// --- 基于输入电流映射限制 iq（电流轴） ---
	// 由于输入电流与 id/iq 的组合关系复杂，先用一个简单的近似基于输入电流限制 iq
	float lo_max_i_in = l_current_max_tmp;
	if (motor->m_i_in_filter > 0.0 && conf->l_in_current_map_start < 0.98)
	{
		float frac = motor->m_i_in_filter / conf->lo_in_current_max;
		if (frac > conf->l_in_current_map_start)
		{
			lo_max_i_in = utils_map(frac, conf->l_in_current_map_start,
									1.0, l_current_max_tmp, 0.0);
		}

		if (lo_max_i_in < 0.0)
		{
			lo_max_i_in = 0.0;
		}
	}

	// --- 合并所有限制以得到最终的电流上下界 ---
	float lo_max = utils_min_abs(lo_max_mos, lo_max_mot);
	float lo_min = utils_min_abs(lo_min_mos, lo_min_mot);

	// 将 lo_max 依次与其他限制取更保守值
	lo_max = utils_min_abs(lo_max, lo_max_rpm);
	lo_max = utils_min_abs(lo_max, lo_min_rpm);
	lo_max = utils_min_abs(lo_max, lo_max_curr_dec);
	lo_max = utils_min_abs(lo_max, lo_fet_temp_accel);
	lo_max = utils_min_abs(lo_max, lo_motor_temp_accel);
	lo_max = utils_min_abs(lo_max, lo_max_duty);
	lo_max = utils_min_abs(lo_max, lo_max_i_in);

	// 确保 lo_max 不小于最小闭环电流阈值，避免被设为过小导致控制异常
	if (lo_max < conf->cc_min_current)
	{
		lo_max = conf->cc_min_current;
	}

	if (lo_min > -conf->cc_min_current)
	{
		lo_min = -conf->cc_min_current;
	}

	// 最终写回配置
	conf->lo_current_max = lo_max;
	conf->lo_current_min = lo_min;
}

static volatile motor_if_state_t *motor_now(void)
{
#ifdef HW_HAS_DUAL_MOTORS
	return mc_interface_motor_now() == 1 ? &m_motor_1 : &m_motor_2;
#else
	return &m_motor_1;
#endif
}

static void run_timer_tasks(volatile motor_if_state_t *motor)
{
	// 运行周期性定时任务：此函数在定时线程中每 1ms 被调用。
	// 主要职责（逐步）：
	// 1) 切换线程上下文到对应电机，保证后续对 motor_now()/mc_interface_get_* 的调用针对正确电机。
	// 2) 更新慢速/快速滤波器（输入电压、门极电源等），为 UI、限制计算与持久化提供平滑值。
	// 3) 更新备份字段（里程、运行时间），并处理计时器回绕与仅对主电机写备份的策略。
	// 4) 递减忽略输入计数器并在无故障时清除故障码。
	// 5) 监测驱动器故障计数并在超过阈值时尝试清除硬件故障标志。
	// 6) 调用 update_override_limits 更新运行时的电流/输入限幅等保护阈值。
	// 7) 根据配置控制 AUX 输出并检查编码器/FOC 校准与电流不平衡等安全条件。
	bool is_motor_1 = motor == &m_motor_1;
	// 将当前线程的 motor 选择设置为对应电机，确保后续调用使用正确的线程本地电机
	mc_interface_select_motor_thread(is_motor_1 ? 1 : 2);

	// 根据配置计算电压低通滤波系数，使用幂函数来得到非线性滤波常数
	float voltage_fc = powf(2.0, -(float)motor->m_conf.m_batt_filter_const * 0.25);
	if (UTILS_AGE_S(0) < 10)
	{
		// 启动阶段使用更快的滤波常数以快速收敛初始电压值
		voltage_fc = 0.01;
	}
	// 低通滤波当前的输入电压到较慢的通道，供 GUI/持久化等使用
	UTILS_LP_FAST(motor->m_input_voltage_filtered_slower, motor->m_input_voltage_filtered, voltage_fc);

	// 仅对 motor 1 更新持久化备份数据（里程与运行时间），避免两次写入同一备份区域
	if (is_motor_1)
	{
		// 1) 读取当前绝对里程并与上次记录做差，增量累加到备份结构 g_backup.odometer。
		uint64_t odometer = mc_interface_get_distance_abs();
		g_backup.odometer += odometer - m_motor_1.m_odometer_last;
		m_motor_1.m_odometer_last = odometer;

		// 2) 使用系统节拍计算已运行的秒数并处理回绕：chVTGetSystemTimeX()/CH_CFG_ST_FREQUENCY 得到当前秒数。
		uint64_t runtime = chVTGetSystemTimeX() / CH_CFG_ST_FREQUENCY;

		// 3) 若计时器发生回绕（runtime < last），将 last 置 0 以避免负向累加。
		if (runtime < m_motor_1.m_runtime_last)
		{
			m_motor_1.m_runtime_last = 0;
		}

		// 4) 将增量累加到备份 runtime，并更新 last 记录。
		g_backup.runtime += runtime - m_motor_1.m_runtime_last;
		m_motor_1.m_runtime_last = runtime;
	}

	// 更新当前采样频率（供其他模块使用）
	motor->m_f_samp_now = mc_interface_get_sampling_frequency_now();

	// 递减忽略输入计数器（如果大于 0）。当计数器为 0 且驱动器未报告硬件故障时，清除软件层故障码。
	if (motor->m_ignore_iterations > 0)
	{
		// 进入忽略期，减少计数
		motor->m_ignore_iterations--;
	}
	else
	{
		// 忽略期结束且硬件无故障，则保证软件层故障码为 NONE
		if (!(is_motor_1 ? IS_DRV_FAULT() : IS_DRV_FAULT_2()))
		{
			motor->m_fault_now = FAULT_CODE_NONE;
		}
	}

	// 驱动器故障计数：若检测到驱动器故障则增加计数并在超过阈值时尝试清除硬件故障标志
	if (is_motor_1 ? IS_DRV_FAULT() : IS_DRV_FAULT_2())
	{
		motor->m_drv_fault_iterations++;
		if (motor->m_drv_fault_iterations >= motor->m_conf.m_fault_stop_time_ms)
		{
			HW_RESET_DRV_FAULTS();
			motor->m_drv_fault_iterations = 0;
		}
	}
	else
	{
		motor->m_drv_fault_iterations = 0;
	}

	// 根据当前温度、转速等动态更新最终的运行限制（覆盖配置中的最大/最小值）
	update_override_limits(motor, &motor->m_conf);

	// 如果是主电机（motor 1），根据配置控制辅助输出（AUX）的行为
	if (is_motor_1)
	{
		switch (motor->m_conf.m_out_aux_mode)
		{
		case OUT_AUX_MODE_UNUSED:
			break;

		case OUT_AUX_MODE_OFF:
			AUX_OFF();
			break;

		case OUT_AUX_MODE_ON_AFTER_2S:
			// 启动 2 秒后打开 AUX
			if (chVTGetSystemTimeX() >= MS2ST(2000))
			{
				AUX_ON();
			}
			break;

		case OUT_AUX_MODE_ON_AFTER_5S:
			if (chVTGetSystemTimeX() >= MS2ST(5000))
			{
				AUX_ON();
			}
			break;

		case OUT_AUX_MODE_ON_AFTER_10S:
			if (chVTGetSystemTimeX() >= MS2ST(10000))
			{
				AUX_ON();
			}
			break;

		case OUT_AUX_MODE_ON_WHEN_RUNNING:
			// 根据电机状态决定 AUX 开关
			if (mc_interface_get_state() == MC_STATE_RUNNING)
			{
				AUX_ON();
			}
			else
			{
				AUX_OFF();
			}
			break;

		case OUT_AUX_MODE_ON_WHEN_NOT_RUNNING:
			if (mc_interface_get_state() == MC_STATE_RUNNING)
			{
				AUX_OFF();
			}
			else
			{
				AUX_ON();
			}
			break;

		case OUT_AUX_MODE_MOTOR_50:
			if (mc_interface_temp_motor_filtered() > 50.0)
			{
				AUX_ON();
			}
			else
			{
				AUX_OFF();
			}
			break;

		case OUT_AUX_MODE_MOSFET_50:
			if (mc_interface_temp_fet_filtered() > 50.0)
			{
				AUX_ON();
			}
			else
			{
				AUX_OFF();
			}
			break;

		case OUT_AUX_MODE_MOTOR_70:
			if (mc_interface_temp_motor_filtered() > 70.0)
			{
				AUX_ON();
			}
			else
			{
				AUX_OFF();
			}
			break;

		case OUT_AUX_MODE_MOSFET_70:
			if (mc_interface_temp_fet_filtered() > 70.0)
			{
				AUX_ON();
			}
			else
			{
				AUX_OFF();
			}
			break;

		case OUT_AUX_MODE_MOTOR_MOSFET_50:
			if (mc_interface_temp_motor_filtered() > 50.0 ||
				mc_interface_temp_fet_filtered() > 50.0)
			{
				AUX_ON();
			}
			else
			{
				AUX_OFF();
			}
			break;

		case OUT_AUX_MODE_MOTOR_MOSFET_70:
			if (mc_interface_temp_motor_filtered() > 70.0 ||
				mc_interface_temp_fet_filtered() > 70.0)
			{
				AUX_ON();
			}
			else
			{
				AUX_OFF();
			}
			break;
		}
	}

	// 检查编码器相关故障并在必要时报错/清除
	encoder_check_faults(&motor->m_conf, !is_motor_1);

	// 检查 FOC 的 DC 校准是否完成，并在完成后验证电流传感器偏置是否在允许范围
	bool dc_cal_done = mc_interface_dccal_done();
	// TODO: Implement for BLDC and GPDRIVE
	if (motor->m_conf.motor_type == MOTOR_TYPE_FOC && dc_cal_done)
	{
		float curr0_offset;
		float curr1_offset;
		float curr2_offset;

#ifdef HW_HAS_DUAL_MOTORS
		mcpwm_foc_get_current_offsets(&curr0_offset, &curr1_offset, &curr2_offset, motor == &m_motor_2);
#else
		mcpwm_foc_get_current_offsets(&curr0_offset, &curr1_offset, &curr2_offset, false);
#endif

#ifdef HW_HAS_DUAL_PARALLEL
#define MIDDLE_ADC 4096
#else
#define MIDDLE_ADC 2048
#endif

		// 若某传感器偏置过大则触发对应故障
		if (fabsf(curr0_offset - MIDDLE_ADC) > HW_MAX_CURRENT_OFFSET)
		{
			mc_interface_fault_stop(FAULT_CODE_HIGH_OFFSET_CURRENT_SENSOR_1, !is_motor_1, false);
		}
		if (fabsf(curr1_offset - MIDDLE_ADC) > HW_MAX_CURRENT_OFFSET)
		{
			mc_interface_fault_stop(FAULT_CODE_HIGH_OFFSET_CURRENT_SENSOR_2, !is_motor_1, false);
		}
#ifdef HW_HAS_3_SHUNTS
		if (fabsf(curr2_offset - MIDDLE_ADC) > HW_MAX_CURRENT_OFFSET)
		{
			mc_interface_fault_stop(FAULT_CODE_HIGH_OFFSET_CURRENT_SENSOR_3, !is_motor_1, false);
		}
#endif
	}

	// 监测三相电流平衡（仅在使用 3 分流器且非高电流模式时有效）
#ifdef HW_HAS_3_SHUNTS
	if (motor->m_conf.foc_current_sample_mode != FOC_CURRENT_SAMPLE_MODE_HIGH_CURRENT && dc_cal_done)
	{
		motor->m_motor_current_unbalance = mc_interface_get_abs_motor_current_unbalance();

		// 衰减或增加不平衡错误率，用于容忍短时不平衡
		if (fabsf(motor->m_motor_current_unbalance) > fabsf(MCCONF_MAX_CURRENT_UNBALANCE))
		{
			UTILS_LP_FAST(motor->m_motor_current_unbalance_error_rate, 1.0, (1 / 1000.0));
		}
		else
		{
			UTILS_LP_FAST(motor->m_motor_current_unbalance_error_rate, 0.0, (1 / 1000.0));
		}

		if (motor->m_motor_current_unbalance_error_rate > MCCONF_MAX_CURRENT_UNBALANCE_RATE)
		{
			mc_interface_fault_stop(FAULT_CODE_UNBALANCED_CURRENTS, !is_motor_1, false);
		}
	}
#endif

#ifdef HW_HAS_WHEEL_SPEED_SENSOR
	// 若存在车速传感器，定期由硬件层更新车速状态
	hw_update_speed_sensor();
#endif
}

static THD_FUNCTION(timer_thread, arg)
{
	(void)arg;

	chRegSetThreadName("mcif timer");

	for (;;)
	{
		// 周期性调用定时任务，间隔约 1ms（与控制逻辑频率无关，主要用于维护/采样/备份）
		run_timer_tasks(&m_motor_1);
#ifdef HW_HAS_DUAL_MOTORS
		// 若支持双电机，分别为第二个电机执行同样的维护任务
		run_timer_tasks(&m_motor_2);
#endif

		// 休眠 1ms 以防止占满 CPU，并把周期控制给其他线程/中断
		chThdSleepMilliseconds(1);
	}
}

static void update_stats(volatile motor_if_state_t *motor)
{
	// 更新统计聚合数据：本函数周期性调用以累积用于 UI/日志的平均与最大值
	// 详细步骤：
	// 1) 切换线程上下文到当前 motor，这样后续 mc_interface_get_* 的调用都会针对正确电机。
	// 2) 收集系统级聚合值（通过 mc_interface_get_setup_values），该值会合并本机与 CAN 总线上的其他 VESC 数据。
	// 3) 计算本次样本的瞬时量：输入功率、速度、MOSFET 温度、电机温度与电流等。
	// 4) 将这些瞬时量累加到 motor->m_stats 中的累计和（用于后续平均计算），并自增样本计数。
	// 5) 对历史最大值进行比较并在当前样本更大时更新最大值字段。

	mc_interface_select_motor_thread(motor == (&m_motor_1) ? 1 : 2);

	setup_values val = mc_interface_get_setup_values();

	// 计算瞬时功率（输入电压 * 合并输入电流）
	const double power = mc_interface_get_input_voltage_filtered() * fabsf(val.current_in_tot);
	// 读取估算线速度与滤波后的温度
	const double speed = mc_interface_get_speed();
	const double temp_mos = mc_interface_temp_fet_filtered();
	const double temp_mot = mc_interface_temp_motor_filtered();

	// 将本次样本累加到聚合统计（用于后续的平均计算）
	motor->m_stats.power_sum += power;							   // 累加功率和
	motor->m_stats.speed_sum += fabs(speed);					   // 累加速度绝对值
	motor->m_stats.temp_mos_sum += temp_mos;					   // 累加 MOSFET 温度和
	motor->m_stats.temp_motor_sum += temp_mot;					   // 累加电机温度和
	motor->m_stats.current_sum += fabs((double)(val.current_tot)); // 累加瞬时电流绝对值
	motor->m_stats.samples += (double)1.0;						   // 样本计数加一

	// 更新最大值（若本次样本超过历史最大则替换对应字段）
	if (power > (double)motor->m_stats.max_power)
	{
		motor->m_stats.max_power = power;
	}

	if (fabs(speed) > (double)motor->m_stats.max_speed)
	{
		motor->m_stats.max_speed = fabsf(speed);
	}

	if (temp_mos > (double)motor->m_stats.max_temp_mos)
	{
		motor->m_stats.max_temp_mos = temp_mos;
	}

	if (temp_mot > (double)motor->m_stats.max_temp_motor)
	{
		motor->m_stats.max_temp_motor = temp_mot;
	}

	if (fabsf(val.current_tot) > motor->m_stats.max_current)
	{
		motor->m_stats.max_current = fabsf(val.current_tot);
	}
}

float mc_interface_stat_speed_avg(void)
{
	// 返回速度平均值：步骤为从当前线程的统计结构读取累计和并除以样本数
	volatile setup_stats *s = &motor_now()->m_stats;
	double res = s->speed_sum / s->samples;
	return res;
}

float mc_interface_stat_speed_max(void)
{
	return motor_now()->m_stats.max_speed;
}

float mc_interface_stat_power_avg(void)
{
	// 返回平均功率（瓦），由累计功率和样本数计算
	volatile setup_stats *s = &motor_now()->m_stats;
	double res = s->power_sum / s->samples;
	return res;
}

float mc_interface_stat_power_max(void)
{
	return motor_now()->m_stats.max_power;
}

float mc_interface_stat_current_avg(void)
{
	// 返回平均电流（绝对值），用于展示长期电流消耗
	volatile setup_stats *s = &motor_now()->m_stats;
	double res = s->current_sum / s->samples;
	return res;
}

float mc_interface_stat_current_max(void)
{
	return motor_now()->m_stats.max_current;
}

float mc_interface_stat_temp_mosfet_avg(void)
{
	// 返回 MOSFET 平均温度
	volatile setup_stats *s = &motor_now()->m_stats;
	double res = s->temp_mos_sum / s->samples;
	return res;
}

float mc_interface_stat_temp_mosfet_max(void)
{
	return motor_now()->m_stats.max_temp_mos;
}

float mc_interface_stat_temp_motor_avg(void)
{
	// 返回电机平均温度
	volatile setup_stats *s = &motor_now()->m_stats;
	double res = s->temp_motor_sum / s->samples;
	return res;
}

float mc_interface_stat_temp_motor_max(void)
{
	return motor_now()->m_stats.max_temp_motor;
}

float mc_interface_stat_count_time(void)
{
	// 返回统计计时开始到现在的时间（秒）
	return UTILS_AGE_S(motor_now()->m_stats.time_start);
}

void mc_interface_stat_reset(void)
{
	// 重置统计结构到初始状态：
	// 步骤：清零全部累加字段、设置统计开始时间并初始化最大值为极小值以便第一次更新时替换
	volatile setup_stats *s = &motor_now()->m_stats;
	memset((void *)s, 0, sizeof(setup_stats));
	s->time_start = chVTGetSystemTimeX();
	s->max_temp_mos = -300.0;
	s->max_temp_motor = -300.0;
}

static THD_FUNCTION(stat_thread, arg)
{
	(void)arg;

	chRegSetThreadName("StatCounter");

	for (;;)
	{
		// 周期性调用 update_stats 为每个电机累积统计数据，间隔 10ms
		update_stats(&m_motor_1);
#ifdef HW_HAS_DUAL_MOTORS
		update_stats(&m_motor_2);
#endif

		// 休眠 10ms 以控制统计频率并降低 CPU 占用
		chThdSleepMilliseconds(10);
	}
}

static void send_sample_block(int ind, int offset)
{
	// 将环形采样缓冲中的第 ind 项（考虑 offset）打包并通过回调发送。
	// 详细步骤：
	// 1) 计算并规约实际环形缓冲索引 ind_samp = ind + offset，使其在 [0, ADC_SAMPLE_MAX_LEN) 内。
	// 2) 创建发送缓冲并写入协议头与样本编号。
	// 3) 根据 m_sample_raw 决定以原始 ADC 单位发送还是转换为物理量（安/伏），并将样本依次写入缓冲。
	//    - 原始模式：直接发送采样数组中的整型采样值，便于底层调试。
	//    - 物理量模式：依据量程/分压系数将原始样本换算为浮点物理值再写入。
	// 4) 附加开关频率估计、状态字节、相位字节与原始样本序号以便接收端解析上下文。
	// 5) 通过注册的回调 `send_func_sample` 发出缓冲数据（传输方式由上层实现）。

	uint8_t buffer[50];
	int32_t index = 0;
	int ind_samp = ind + offset;

	// 1) 规约索引到环形缓冲范围
	while (ind_samp >= ADC_SAMPLE_MAX_LEN)
	{
		ind_samp -= ADC_SAMPLE_MAX_LEN;
	}

	while (ind_samp < 0)
	{
		ind_samp += ADC_SAMPLE_MAX_LEN;
	}

	// 2) 协议命令字与样本编号
	buffer[index++] = COMM_SAMPLE_PRINT;
	buffer_append_int16(buffer, ind, &index);

	// 3) 根据请求的格式写入样本数据（原始或物理量）
	if (m_sample_raw)
	{
		// 原始量化值与辅助样本直接发送，便于低级调试：顺序为三相电流、三相相电压、中性点与 FIR 电流
		buffer_append_float32_auto(buffer, (float)m_curr0_samples[ind_samp], &index);
		buffer_append_float32_auto(buffer, (float)m_curr1_samples[ind_samp], &index);
		buffer_append_float32_auto(buffer, (float)m_curr2_samples[ind_samp], &index);
		buffer_append_float32_auto(buffer, (float)m_ph1_samples[ind_samp], &index);
		buffer_append_float32_auto(buffer, (float)m_ph2_samples[ind_samp], &index);
		buffer_append_float32_auto(buffer, (float)m_ph3_samples[ind_samp], &index);
		buffer_append_float32_auto(buffer, (float)m_vzero_samples[ind_samp], &index);
		buffer_append_float32_auto(buffer, (float)m_curr_fir_samples[ind_samp], &index);
	}
	else
	{
		// 转换到物理量：电流按 FAC_CURRENT 换算，电压按 ADC/分压/缩放系数换算为伏特
		buffer_append_float32_auto(buffer, (float)m_curr0_samples[ind_samp] / (8.0 / FAC_CURRENT), &index);
		buffer_append_float32_auto(buffer, (float)m_curr1_samples[ind_samp] / (8.0 / FAC_CURRENT), &index);
		buffer_append_float32_auto(buffer, (float)m_curr2_samples[ind_samp] / (8.0 / FAC_CURRENT), &index);
		buffer_append_float32_auto(buffer, ((float)m_ph1_samples[ind_samp] / 4096.0 * V_REG) * ((VIN_R1 + VIN_R2) / VIN_R2) * ADC_VOLTS_PH_FACTOR, &index);
		buffer_append_float32_auto(buffer, ((float)m_ph2_samples[ind_samp] / 4096.0 * V_REG) * ((VIN_R1 + VIN_R2) / VIN_R2) * ADC_VOLTS_PH_FACTOR, &index);
		buffer_append_float32_auto(buffer, ((float)m_ph3_samples[ind_samp] / 4096.0 * V_REG) * ((VIN_R1 + VIN_R2) / VIN_R2) * ADC_VOLTS_PH_FACTOR, &index);
		buffer_append_float32_auto(buffer, ((float)m_vzero_samples[ind_samp] / 4096.0 * V_REG) * ((VIN_R1 + VIN_R2) / VIN_R2) * ADC_VOLTS_INPUT_FACTOR, &index);
		buffer_append_float32_auto(buffer, (float)m_curr_fir_samples[ind_samp] / (8.0 / FAC_CURRENT), &index);
	}

	// 4) 附加开关频率估计、状态字节、相位字节与原始样本序号
	buffer_append_float32_auto(buffer, (float)m_f_sw_samples[ind_samp] * 10.0, &index);
	buffer[index++] = m_status_samples[ind_samp];
	buffer[index++] = m_phase_samples[ind_samp];
	buffer_append_int32(buffer, ind, &index);

	// 5) 发送：调用外部注册的回调函数完成具体传输（USB/CAN/串口等）
	send_func_sample(buffer, index);
}

static THD_FUNCTION(sample_send_thread, arg)
{
	(void)arg;

	chRegSetThreadName("SampleSender");
	sample_send_tp = chThdGetSelfX();

	for (;;)
	{
		// 等待采样发送事件（由中断或其他线程触发），事件到达后开始打包并发送样本
		chEvtWaitAny((eventmask_t)1);

		int len = 0;
		int offset = 0;

		// 根据上一次的采样模式决定要发送的数据长度与偏移（触发模式需要发送环形缓冲的全部样本）
		switch (m_sample_mode_last)
		{
		case DEBUG_SAMPLING_NOW:
		case DEBUG_SAMPLING_START:
			// 连续采样或立即采样：只发送当前设置的样本长度
			len = m_sample_len;
			break;

		case DEBUG_SAMPLING_TRIGGER_START:
		case DEBUG_SAMPLING_TRIGGER_FAULT:
		case DEBUG_SAMPLING_TRIGGER_START_NOSEND:
		case DEBUG_SAMPLING_TRIGGER_FAULT_NOSEND:
			// 触发式模式需要发送整个环形缓冲：从触发点回溯 m_sample_len
			len = ADC_SAMPLE_MAX_LEN;
			// 计算发送时的偏移量，使得触发点成为发送序列的起点
			offset = m_sample_trigger - m_sample_len;
			break;

		default:
			// 未知模式则什么也不发送
			break;
		}

		// 记录本次发送使用的偏移量，便于后续重发或调试
		m_sample_offset_last = offset;

		// 遍历每个待发送的样本索引，调用 send_sample_block 将单个样本打包并通过回调发送
		for (int i = 0; i < len; i++)
		{
			send_sample_block(i, offset);
		}
	}
}

static THD_FUNCTION(fault_stop_thread, arg)
{
	(void)arg;

	chRegSetThreadName("Fault Stop");
	fault_stop_tp = chThdGetSelfX();

	for (;;)
	{
		// 等待故障事件发生，被 mc_interface_fault_stop 或中断触发
		chEvtWaitAny((eventmask_t)1);

		// 复制一份共享的故障数据以便线程内处理（避免并发修改）
		fault_data_local fault_data_copy = m_fault_data;

#ifdef HW_HAS_DUAL_MOTORS
		// 根据故障标记选择对应的电机状态结构
		volatile motor_if_state_t *motor = fault_data_copy.is_second_motor ? &m_motor_2 : &m_motor_1;
#else
		volatile motor_if_state_t *motor = &m_motor_1;
#endif

		// 为当前线程选择相应的电机 id，确保后续调用如 conf/encoder 使用正确上下文
		mc_interface_select_motor_thread(fault_data_copy.is_second_motor ? 2 : 1);

		// 如果该故障已被记录为当前故障，则延长忽略时间并跳过重复处理
		if (motor->m_fault_now == fault_data_copy.fault_code)
		{
			motor->m_ignore_iterations = motor->m_conf.m_fault_stop_time_ms;
			continue;
		}

		// 某些硬件在启动时可能报告临时 DRV 故障，此处只有在 dccal 完成或当前非 DRV 故障时才记录日志
		bool is_log_ok = (mc_interface_dccal_done() || motor->m_fault_now != FAULT_CODE_DRV);

		if (is_log_ok && motor->m_fault_now == FAULT_CODE_NONE)
		{
			// 将故障上下文抓取并打包为终端日志，便于诊断
			utils_sys_lock_cnt();
			volatile int val_samp = TMR8->c1dt;
			volatile int current_samp = TMR1->c4dt;
			volatile int tim_top = TMR1->pr;
			utils_sys_unlock_cnt();

			fault_data fdata;
			// 填充故障上下文字段：电机编号、故障码、电流、电压、占空比、转速、计数器等
			fdata.motor = fault_data_copy.is_second_motor ? 2 : 1;
			fdata.fault = fault_data_copy.fault_code;
			fdata.current = mc_interface_get_tot_current();
			fdata.current_filtered = mc_interface_get_tot_current_filtered();
			fdata.voltage = GET_INPUT_VOLTAGE();
			fdata.gate_driver_voltage = motor->m_gate_driver_voltage;
			fdata.duty = mc_interface_get_duty_cycle_now();
			fdata.rpm = mc_interface_get_rpm();
			fdata.tacho = mc_interface_get_tachometer_value(false);
			fdata.cycles_running = motor->m_cycles_running;
			fdata.tim_val_samp = val_samp;
			fdata.tim_current_samp = current_samp;
			fdata.tim_top = tim_top;
			fdata.comm_step = mcpwm_get_comm_step();
			fdata.temperature = NTC_TEMP(ADC_IND_TEMP_MOS);
#ifdef HW_HAS_DRV8301
			if (fault_data_copy.fault_code == FAULT_CODE_DRV)
			{
				fdata.drv8301_faults = drv8301_read_faults();
			}
#elif defined(HW_HAS_DRV8320S)
			if (fault_data_copy.fault_code == FAULT_CODE_DRV)
			{
				fdata.drv8301_faults = drv8320s_read_faults();
			}
#elif defined(HW_HAS_DRV8323S)
			if (fault_data_copy.fault_code == FAULT_CODE_DRV)
			{
				fdata.drv8301_faults = drv8323s_read_faults();
			}
#endif
			// 复制可能由上层设置的附加字符串与参数以便完整记录
			fdata.info_str = fault_data_copy.info_str;
			fdata.info_argn = fault_data_copy.info_argn;
			fdata.info_args[0] = fault_data_copy.info_args[0];
			fdata.info_args[1] = fault_data_copy.info_args[1];
			// 清除局部副本中的附加信息指针，避免重复打印
			fault_data_copy.info_str = 0;
			fault_data_copy.info_argn = 0;
			// 将故障信息加入终端日志队列
			terminal_add_fault_data(&fdata);
		}

		// 设置忽略时间，防止在故障处理期间接受新的用户命令
		motor->m_ignore_iterations = motor->m_conf.m_fault_stop_time_ms;

		// 根据电机类型调用不同的停止/断开接口，确保 PWM/FOC 输出被禁用
		switch (motor->m_conf.motor_type)
		{
		case MOTOR_TYPE_BLDC:
		case MOTOR_TYPE_DC:
			// BLDC/DC 使用通用的 mcpwm 停止函数
			mcpwm_stop_pwm();
			break;

		case MOTOR_TYPE_FOC:
			// FOC 需要传入是否为第二电机的标志以正确停止对应通道
			mcpwm_foc_stop_pwm(fault_data_copy.is_second_motor);
			break;

		default:
			break;
		}

		// 将故障码写入电机状态，供其他逻辑查询使用
		motor->m_fault_now = fault_data_copy.fault_code;
	}
}

/**
 * Get mc_configuration CRC (motor 1 or 2)
 *
 * @param conf
 * Pointer to mc_configuration or NULL for current config
 *
 * @param is_motor_2
 * true if motor2, false if motor1
 *
 * @return
 * CRC16 (with crc field in struct temporarily set to zero).
 */
unsigned mc_interface_calc_crc(mc_configuration *conf_in, bool is_motor_2)
{
	// 计算 mc_configuration 的 CRC，传入 NULL 则使用当前保存的配置（motor1 或 motor2）
	volatile mc_configuration *conf = conf_in;

	if (conf == NULL)
	{
		if (is_motor_2)
		{
#ifdef HW_HAS_DUAL_MOTORS
			conf = &(m_motor_2.m_conf);
#else
			// 请求 motor2 但硬件不支持时返回 0
			return 0;
#endif
		}
		else
		{
			conf = &(m_motor_1.m_conf);
		}
	}

	// 为了计算 CRC，需要临时将结构体内部的 crc 字段置为 0，避免自包含影响计算结果。
	// 步骤：
	// 1. 保存原始的 conf->crc 到临时变量 crc_old。
	// 2. 将 conf->crc 设为 0，以便对整个结构体（除 crc 字段外）计算校验和。
	// 3. 调用通用的 crc16 函数计算校验值。
	// 4. 恢复 conf->crc 为原值并返回计算得到的 CRC。
	unsigned crc_old = conf->crc;
	conf->crc = 0;
	unsigned crc_new = crc16((uint8_t *)conf, sizeof(mc_configuration));
	conf->crc = crc_old;
	return crc_new;
}
