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

// 本文件包含多个FOC（Field Oriented Control）相关的数学与控制辅助函数。
// 我在下方对每个函数及关键代码块添加了详细的中文注释，解释变量意义、计算步骤和设计意图。
// 注意：所有注释均为说明性质，未修改任何原有逻辑或变量名。

#include "foc_math.h"
#include "utils_math.h"
#include <math.h>

// See http://cas.ensmp.fr/~praly/Telechargement/Journaux/2010-IEEE_TPEL-Lee-Hong-Nam-Ortega-Praly-Astolfi.pdf
/*
 * foc_observer_update
 * 说明：这是磁链/通量或状态观测器的更新函数。输入为alpha/beta坐标系下的电压（v_alpha, v_beta）
 * 和电流（i_alpha, i_beta），以及时间步长 dt。函数内部根据配置选择不同的观测器类型并更新
 * 状态量 `state`（通常包含观测到的磁链分量 x1, x2，和 flux lambda_est 等）。如果提供 `phase` 指针，
 * 则用观测到的磁链计算并输出电角度（相位）。
 *
 * 变量说明：
 * - conf_now: 当前电机/控制配置，包含阻抗、磁链、饱和补偿参数等。
 * - R: 电机电阻（初始值来自配置，随后可能被温度补偿覆盖）。
 * - L: 电机电感（可能受饱和补偿影响）。
 * - lambda: 电机磁链（flux linkage），观测器使用的参考值。
 */
void foc_observer_update(float v_alpha, float v_beta, float i_alpha, float i_beta,
						 float dt, observer_state *state, float *phase, motor_all_state_t *motor)
{

	mc_configuration *conf_now = motor->m_conf;

	// 初始从配置读取标称阻抗、电感和磁链
	float R = conf_now->foc_motor_r;
	float L = conf_now->foc_motor_l;
	float lambda = conf_now->foc_motor_flux_linkage;

	// 饱和补偿（Saturation compensation）
	// 目的：在高电流时电感和磁链会发生饱和，使观测器参数不再等于静态配置值。
	// 这里根据配置选项调整 L（电感）和 lambda（磁链）供后续观测器使用。
	switch (conf_now->foc_sat_comp_mode)
	{
	case SAT_COMP_LAMBDA:
		// 使用观测到的 lambda_est 按比例缩放电感 L。换句话说，假设电感变化与磁链变化成比例。
		// （注意：该假设是否精确依赖于电机特性，这里是一个经验性近似。）
		if (conf_now->foc_observer_type >= FOC_OBSERVER_ORTEGA_LAMBDA_COMP ||
			conf_now->foc_observer_type >= FOC_OBSERVER_MXLEMMING_LAMBDA_COMP ||
			conf_now->foc_observer_type >= FOC_OBSERVER_MXV_LAMBDA_COMP ||
			conf_now->foc_observer_type >= FOC_OBSERVER_MXV_LAMBDA_COMP_LIN)
		{
			L = L * (state->lambda_est / lambda);
		}
		break;

	case SAT_COMP_FACTOR:
	{
		// 使用一个基于电流的因子按比例减少电感和磁链：comp_fact = 配置系数 * (当前滤波后电流 / 最大电流)
		// 该方法将电感和磁链线性缩减，模拟饱和效应。
		const float comp_fact = conf_now->foc_sat_comp * (motor->m_motor_state.i_abs_filter / conf_now->l_current_max);
		L -= L * comp_fact;
		lambda -= lambda * comp_fact;
	}
	break;

	case SAT_COMP_LAMBDA_AND_FACTOR:
	{
		// 结合上面两种方式：先用 lambda_est 缩放 L（针对某些观测器类型），再按比例因子减少电感。
		if (conf_now->foc_observer_type >= FOC_OBSERVER_ORTEGA_LAMBDA_COMP ||
			conf_now->foc_observer_type >= FOC_OBSERVER_MXLEMMING_LAMBDA_COMP ||
			conf_now->foc_observer_type >= FOC_OBSERVER_MXV_LAMBDA_COMP ||
			conf_now->foc_observer_type >= FOC_OBSERVER_MXV_LAMBDA_COMP_LIN)
		{
			L = L * (state->lambda_est / lambda);
		}
		const float comp_fact = conf_now->foc_sat_comp * (motor->m_motor_state.i_abs_filter / conf_now->l_current_max);
		L -= L * comp_fact;
	}
	break;

	default:
		// 未启用饱和补偿，保持初始 L/lambda
		break;
	}

	// 温度补偿：若启用，则用预先计算好的温度补偿电阻替代标称电阻
	if (conf_now->foc_temp_comp)
	{
		R = motor->m_res_temp_comp;
	}

	float ld_lq_diff = conf_now->foc_motor_ld_lq_diff;
	float id = motor->m_motor_state.id;
	float iq = motor->m_motor_state.iq;

	// 根据电机的磁各向异性（saliency）调整电感：
	// 当 d/q 电流存在时，实际等效电感介于 Ld 和 Lq 之间，使用 id/iq 比例来插值
	if (fabsf(id) > 0.1 || fabsf(iq) > 0.1)
	{
		L = L - ld_lq_diff / 2.0 + ld_lq_diff * SQ(iq) / (SQ(id) + SQ(iq));
	}

	float L_ia = L * i_alpha;
	float L_ib = L * i_beta;
	const float R_ia = R * i_alpha;
	const float R_ib = R * i_beta;
	const float gamma_half = motor->m_gamma_now * 0.5;

	// 根据配置选择不同的观测器实现（Ortega、MxLemming、MXV 等）并分别更新 state
	switch (conf_now->foc_observer_type)
	{
	case FOC_OBSERVER_ORTEGA_ORIGINAL:
	{
		// Ortega 原始观测器：基于能量不等式构造的观测器。
		// err 表示观测到的磁链长度平方与期望 lambda^2 之间的差值。
		float err = SQ(lambda) - (SQ(state->x1 - L_ia) + SQ(state->x2 - L_ib));

		// 保持 err 不为正有利于收敛（参考文献）。因此如果计算为正，则夹为 0。
		if (err > 0.0)
		{
			err = 0.0;
		}

		// 状态导数（x1_dot, x2_dot）计算：包含电压驱动项、电阻压降和一个基于 err 的收敛项
		float x1_dot = v_alpha - R_ia + gamma_half * (state->x1 - L_ia) * err;
		float x2_dot = v_beta - R_ib + gamma_half * (state->x2 - L_ib) * err;

		// 积分更新状态
		state->x1 += x1_dot * dt;
		state->x2 += x2_dot * dt;
	}
	break;

	case FOC_OBSERVER_MXLEMMING:
	case FOC_OBSERVER_MXLEMMING_LAMBDA_COMP:
		// LICENCE NOTE:
		// This function deviates slightly from the BSD 3 clause licence.
		// The work here is entirely original to the MESC FOC project, and not based
		// on any appnotes, or borrowed from another project. This work is free to
		// use, as granted in BSD 3 clause, with the exception that this note must
		// be included in where this code is implemented/modified to use your
		// variable names, structures containing variables or other minor
		// rearrangements in place of the original names I have chosen, and credit
		// to David Molony as the original author must be noted.

		// MxLemming 观测器：直接基于电压—电流积分并减去电感变化项。
		// 这里使用差分 i_alpha - i_alpha_last 对电感项进行校正，从而避免积分累积错误。
		state->x1 += (v_alpha - R_ia) * dt - L * (i_alpha - state->i_alpha_last);
		state->x2 += (v_beta - R_ib) * dt - L * (i_beta - state->i_beta_last);

		if (conf_now->foc_observer_type == FOC_OBSERVER_MXLEMMING_LAMBDA_COMP)
		{
			// 若启用 lambda 补偿，则更新 lambda_est（磁链估计），并把 x1/x2 按 lambda_est 截断
			float err = SQ(state->lambda_est) - (SQ(state->x1) + SQ(state->x2));
			state->lambda_est += 0.1 * gamma_half * state->lambda_est * -err * dt;
			utils_truncate_number(&(state->lambda_est), lambda * 0.3, lambda * 2.5);

			utils_truncate_number_abs(&(state->x1), state->lambda_est);
			utils_truncate_number_abs(&(state->x2), state->lambda_est);
		}
		else
		{
			// 未启用 lambda 补偿：按标称 lambda 截断 x1/x2
			utils_truncate_number_abs(&(state->x1), lambda);
			utils_truncate_number_abs(&(state->x2), lambda);
		}

		// 对于后续的 atan2 角度计算，复用 Ortega 的代码路径，所以把电感作用项设为 0
		L_ia = 0.0;
		L_ib = 0.0;
		break;

	case FOC_OBSERVER_ORTEGA_LAMBDA_COMP:
	{
		// Ortega 的带 lambda 补偿的版本：除了更新 x1/x2，还同时估计 lambda_est。
		float err = SQ(state->lambda_est) - (SQ(state->x1 - L_ia) + SQ(state->x2 - L_ib));

		// 根据论文方法更新 lambda_est（带一个比例因子），尝试使观测到的磁链大小与估计值一致。
		state->lambda_est += 0.2 * gamma_half * state->lambda_est * -err * dt;

		// 对 lambda_est 做上下界限制，防止发散到非物理值
		utils_truncate_number(&(state->lambda_est), lambda * 0.3, lambda * 2.5);

		if (err > 0.0)
		{
			err = 0.0;
		}

		// 与原始 Ortega 类似，计算 x1_dot / x2_dot 并积分
		float x1_dot = v_alpha - R_ia + gamma_half * (state->x1 - L_ia) * err;
		float x2_dot = v_beta - R_ib + gamma_half * (state->x2 - L_ib) * err;

		state->x1 += x1_dot * dt;
		state->x2 += x2_dot * dt;
	}
	break;

	case FOC_OBSERVER_MXV:
	case FOC_OBSERVER_MXV_LAMBDA_COMP:
	case FOC_OBSERVER_MXV_LAMBDA_COMP_LIN:
		// MXV 系列观测器：最基础形式为对电压减电阻压降做积分
		state->x1 += (v_alpha - R_ia) * dt;
		state->x2 += (v_beta - R_ib) * dt;

		if (conf_now->foc_observer_type == FOC_OBSERVER_MXV_LAMBDA_COMP ||
			conf_now->foc_observer_type == FOC_OBSERVER_MXV_LAMBDA_COMP_LIN)
		{
			if (conf_now->foc_observer_type == FOC_OBSERVER_MXV_LAMBDA_COMP_LIN)
			{
				// 线性 lambda 补偿：用低通滤波器更新 lambda_est 并按该值对 x1/x2 做缩放
				float mag = NORM2_f(state->x1 - L_ia, state->x2 - L_ib);
				UTILS_LP_FAST(state->lambda_est, mag, 0.1 * gamma_half * dt * SQ(state->lambda_est));
				utils_truncate_number(&(state->lambda_est), lambda * 0.3, lambda * 2.5);

				if (mag > state->lambda_est)
				{
					state->x1 = (state->x1 / mag) * state->lambda_est;
					state->x2 = (state->x2 / mag) * state->lambda_est;
				}
			}
			else if (conf_now->foc_observer_type == FOC_OBSERVER_MXV_LAMBDA_COMP)
			{
				// 非线性 lambda 估计：类似 Ortega 的做法更新 lambda_est 并按其截断 x1/x2
				float err = SQ(state->lambda_est) - (SQ(state->x1 - L_ia) + SQ(state->x2 - L_ib));
				state->lambda_est += 0.2 * gamma_half * state->lambda_est * -err * dt;
				utils_truncate_number(&(state->lambda_est), lambda * 0.3, lambda * 2.5);

				float mag = NORM2_f(state->x1 - L_ia, state->x2 - L_ib);
				if (mag > state->lambda_est)
				{
					state->x1 = (state->x1 / mag) * state->lambda_est;
					state->x2 = (state->x2 / mag) * state->lambda_est;
				}
			}
		}
		else
		{
			// 默认情况：按标称 lambda 截断 x1/x2
			float mag = NORM2_f(state->x1 - L_ia, state->x2 - L_ib);
			if (mag > lambda)
			{
				state->x1 = (state->x1 / mag) * lambda;
				state->x2 = (state->x2 / mag) * lambda;
			}
		}
		break;

	default:
		break;
	}

	// 保存当前电流用于下次迭代的电感修正
	state->i_alpha_last = i_alpha;
	state->i_beta_last = i_beta;

	// 清理 NaN（如果有）并替换为 0
	UTILS_NAN_ZERO(state->x1);
	UTILS_NAN_ZERO(state->x2);

	// 防止观测到的磁链向量幅值过低，因为幅值过低会导致角度（atan2）非常不稳定。
	float mag = NORM2_f(state->x1, state->x2);
	if (mag < (lambda * 0.5))
	{
		// 轻微放大状态以避免幅值过低
		state->x1 *= 1.1;
		state->x2 *= 1.1;
	}

	// 输出观测到的相位（如果调用方提供指针）
	if (phase)
	{
		*phase = utils_fast_atan2(state->x2 - L_ib, state->x1 - L_ia);
	}

	// 备注：可以考虑在 dq 坐标下限制 q 分量为 0 并把 d 分量设置为 lambda，以此方式构造约束并输入给磁链估计器。
}

/*
 * foc_pll_run
 * PLL（锁相环）更新：用于将观测到的相位 `phase` 融合到内部相位 `*phase_var`，并估计角速度 `*speed_var`。
 * 方法：基本的 PI 风格 PLL，其中误差为 delta_theta，比例增益为 foc_pll_kp，积分增益为 foc_pll_ki。
 */
void foc_pll_run(float phase, float dt, float *phase_var,
				 float *speed_var, mc_configuration *conf)
{
	// 避免 NaN
	UTILS_NAN_ZERO(*phase_var);
	float delta_theta = phase - *phase_var;
	// 归一化角度到 [-pi, pi]
	utils_norm_angle_rad(&delta_theta);
	UTILS_NAN_ZERO(*speed_var);

	// 相位积分：使用当前速度和带有 delta_theta 的比例项
	*phase_var += (*speed_var + conf->foc_pll_kp * delta_theta) * dt;
	utils_norm_angle_rad((float *)phase_var);

	// 速度（积分）更新
	*speed_var += conf->foc_pll_ki * delta_theta * dt;
}

/**
 * @brief svm Space vector modulation. Magnitude must not be larger than sqrt(3)/2, or 0.866 to avoid overmodulation.
 *        See https://github.com/vedderb/bldc/pull/372#issuecomment-962499623 for a full description.
 * @param alpha voltage
 * @param beta Park transformed and normalized voltage
 * @param PWMFullDutyCycle is the peak value of the PWM counter.
 * @param tAout PWM duty cycle phase A (0 = off all of the time, PWMFullDutyCycle = on all of the time)
 * @param tBout PWM duty cycle phase B
 * @param tCout PWM duty cycle phase C
 */
/*
 * foc_svm
 * 空间矢量调制（Space Vector Modulation，SVM）实现。
 * 输入：alpha/beta 平面上的电压分量（alpha, beta），以及最大调制指数 `max_mod`，
 * PWM 计数器的峰值 `PWMFullDutyCycle`。输出为三相 PWM 占空比 tA/tB/tC 和扇区编号。
 *
 * 步骤要点：
 * 1. 根据 alpha/beta 的象限和参考线位置判定当前 SVM 扇区（1..6）。
 * 2. 计算两个基本矢量的在位时间（t1,t2 等），然后转换为三相的 PWM 比值。
 * 3. 将计算结果限制到允许的最大范围以避免过调制。
 */
void foc_svm(float alpha, float beta, float max_mod, uint32_t PWMFullDutyCycle,
			 uint32_t *tAout, uint32_t *tBout, uint32_t *tCout, uint32_t *svm_sector)
{
	uint32_t sector;

	// 根据 alpha/beta 的符号及与 1/sqrt(3) 的比较来判定扇区
	if (beta >= 0.0f)
	{
		if (alpha >= 0.0f)
		{
			// 第一象限
			if (ONE_BY_SQRT3 * beta > alpha)
			{
				sector = 2;
			}
			else
			{
				sector = 1;
			}
		}
		else
		{
			// 第二象限
			if (-ONE_BY_SQRT3 * beta > alpha)
			{
				sector = 3;
			}
			else
			{
				sector = 2;
			}
		}
	}
	else
	{
		if (alpha >= 0.0f)
		{
			// 第四象限
			if (-ONE_BY_SQRT3 * beta > alpha)
			{
				sector = 5;
			}
			else
			{
				sector = 6;
			}
		}
		else
		{
			// 第三象限
			if (ONE_BY_SQRT3 * beta > alpha)
			{
				sector = 4;
			}
			else
			{
				sector = 5;
			}
		}
	}

	// 三相 PWM 输出临时变量
	int tA, tB, tC;

	// 根据扇区不同，计算对应的基矢量占空时间并组合成三相占空比
	switch (sector)
	{

	// sector 1-2
	case 1:
	{
		// 计算两个基矢量 t1, t2（按 PWMFullDutyCycle 归一化）
		int t1 = (alpha - ONE_BY_SQRT3 * beta) * PWMFullDutyCycle;
		int t2 = (TWO_BY_SQRT3 * beta) * PWMFullDutyCycle;

		// 将基矢量时间分配到三相上（中心对称调制）
		tA = (PWMFullDutyCycle + t1 + t2) / 2;
		tB = tA - t1;
		tC = tB - t2;

		break;
	}

	// sector 2-3
	case 2:
	{
		int t2 = (alpha + ONE_BY_SQRT3 * beta) * PWMFullDutyCycle;
		int t3 = (-alpha + ONE_BY_SQRT3 * beta) * PWMFullDutyCycle;

		tB = (PWMFullDutyCycle + t2 + t3) / 2;
		tA = tB - t3;
		tC = tA - t2;

		break;
	}

	// sector 3-4
	case 3:
	{
		int t3 = (TWO_BY_SQRT3 * beta) * PWMFullDutyCycle;
		int t4 = (-alpha - ONE_BY_SQRT3 * beta) * PWMFullDutyCycle;

		tB = (PWMFullDutyCycle + t3 + t4) / 2;
		tC = tB - t3;
		tA = tC - t4;

		break;
	}

	// sector 4-5
	case 4:
	{
		int t4 = (-alpha + ONE_BY_SQRT3 * beta) * PWMFullDutyCycle;
		int t5 = (-TWO_BY_SQRT3 * beta) * PWMFullDutyCycle;

		tC = (PWMFullDutyCycle + t4 + t5) / 2;
		tB = tC - t5;
		tA = tB - t4;

		break;
	}

	// sector 5-6
	case 5:
	{
		int t5 = (-alpha - ONE_BY_SQRT3 * beta) * PWMFullDutyCycle;
		int t6 = (alpha - ONE_BY_SQRT3 * beta) * PWMFullDutyCycle;

		tC = (PWMFullDutyCycle + t5 + t6) / 2;
		tA = tC - t5;
		tB = tA - t6;

		break;
	}

	// sector 6-1
	case 6:
	{
		int t6 = (-TWO_BY_SQRT3 * beta) * PWMFullDutyCycle;
		int t1 = (alpha + ONE_BY_SQRT3 * beta) * PWMFullDutyCycle;

		tA = (PWMFullDutyCycle + t6 + t1) / 2;
		tC = tA - t1;
		tB = tC - t6;

		break;
	}
	}

	// 限幅：根据 max_mod 计算允许的最大 t 值，防止过调制和超出 PWM 计数器范围
	int t_max = PWMFullDutyCycle * (1.0 - (1.0 - max_mod) * 0.5);
	utils_truncate_number_int(&tA, 0, t_max);
	utils_truncate_number_int(&tB, 0, t_max);
	utils_truncate_number_int(&tC, 0, t_max);

	// 输出
	*tAout = tA;
	*tBout = tB;
	*tCout = tC;
	*svm_sector = sector;
}

/*
 * foc_run_pid_control_pos
 * 位置环 PID 控制器（用于位置控制模式）。该函数在每个控制周期内计算 PID 输出并把结果
 * 转换为电流设定值 `motor->m_iq_set`，由电流环执行实际驱动。
 *
 * 关键要点：
 * - 使用角度误差（考虑编码器反向设置）计算 P、I、D 分量。
 * - 对 D 分量和过程 D（基于角位置变化而非误差变化）分别进行低通滤波，减少噪声。
 * - 对 I 项进行反向饱和（anti-windup）处理，避免积分累积导致饱和。
 * - 若编码器索引未找到且非霍尔模式，则在寻找索引时输出一个有限的开环转矩。
 */
void foc_run_pid_control_pos(bool index_found, float dt, motor_all_state_t *motor)
{
	mc_configuration *conf_now = motor->m_conf;

	float angle_now = motor->m_pos_pid_now;
	float angle_set = motor->m_pos_pid_set;

	float p_term;
	float d_term;
	float d_term_proc;

	// 如果当前不是位置控制模式，则清除状态并返回
	if (motor->m_control_mode != CONTROL_MODE_POS)
	{
		motor->m_pos_i_term = 0;
		motor->m_pos_prev_error = 0;
		motor->m_pos_prev_proc = angle_now;
		motor->m_pos_d_filter = 0.0;
		motor->m_pos_d_filter_proc = 0.0;
		return;
	}

	// 计算角度误差（考虑环绕）
	float error = utils_angle_difference(angle_set, angle_now);
	float error_sign = 1.0;

	// 如果不是霍尔并且编码器被反向配置，则翻转误差符号
	if (conf_now->m_sensor_port_mode != SENSOR_PORT_MODE_HALL)
	{
		if (conf_now->foc_encoder_inverted)
		{
			error_sign = -1.0;
		}
	}

	error *= error_sign;

	// 读取 PID 参数
	float kp = conf_now->p_pid_kp;
	float ki = conf_now->p_pid_ki;
	float kd = conf_now->p_pid_kd;
	float kd_proc = conf_now->p_pid_kd_proc;

	// 如果配置了误差依赖的增益衰减，在小误差时缩小增益
	if (conf_now->p_pid_gain_dec_angle > 0.1)
	{
		float min_error = conf_now->p_pid_gain_dec_angle / conf_now->p_pid_ang_div;
		float error_abs = fabs(error);

		if (error_abs < min_error)
		{
			float scale = error_abs / min_error;
			kp *= scale;
			ki *= scale;
			kd *= scale;
			kd_proc *= scale;
		}
	}

	// P 项
	p_term = error * kp;
	// I 项积分
	motor->m_pos_i_term += error * (ki * dt);

	// 对 D 项使用“平均 dt”策略：当误差连续相等时，d_term 置零。
	motor->m_pos_dt_int += dt;
	if (error == motor->m_pos_prev_error)
	{
		d_term = 0.0;
	}
	else
	{
		d_term = (error - motor->m_pos_prev_error) * (kd / motor->m_pos_dt_int);
		motor->m_pos_dt_int = 0.0;
	}

	// 对 D 项做低通滤波以减少噪声
	UTILS_LP_FAST(motor->m_pos_d_filter, d_term, conf_now->p_pid_kd_filter);
	d_term = motor->m_pos_d_filter;

	// 过程 D 项：基于测量角位置的变化率来计算
	motor->m_pos_dt_int_proc += dt;
	if (angle_now == motor->m_pos_prev_proc)
	{
		d_term_proc = 0.0;
	}
	else
	{
		d_term_proc = -utils_angle_difference(angle_now, motor->m_pos_prev_proc) * error_sign * (kd_proc / motor->m_pos_dt_int_proc);
		motor->m_pos_dt_int_proc = 0.0;
	}

	// 过程 D 项也做低通滤波
	UTILS_LP_FAST(motor->m_pos_d_filter_proc, d_term_proc, conf_now->p_pid_kd_filter);
	d_term_proc = motor->m_pos_d_filter_proc;

	// I 项防饱和：限制 I 项大小以防止总输出超出 [-1,1]
	float p_tmp = p_term;
	utils_truncate_number_abs(&p_tmp, 1.0);
	utils_truncate_number_abs((float *)&motor->m_pos_i_term, 1.0 - fabsf(p_tmp));

	// 存储历史值供下次使用
	motor->m_pos_prev_error = error;
	motor->m_pos_prev_proc = angle_now;

	// 计算 PID 输出并限制到 [-1,1]
	float output = p_term + motor->m_pos_i_term + d_term + d_term_proc;
	utils_truncate_number(&output, -1.0, 1.0);

	// 根据是否使用霍尔/编码器以及索引是否找到来决定最终电流设定
	if (conf_now->m_sensor_port_mode != SENSOR_PORT_MODE_HALL)
	{
		if (index_found)
		{
			motor->m_iq_set = output * conf_now->l_current_max * conf_now->l_current_max_scale;
			;
		}
		else
		{
			// 在寻找编码器 index 的过程中，给一个固定的 40% 电流用来缓慢旋转电机
			motor->m_iq_set = 0.4 * conf_now->l_current_max * conf_now->l_current_max_scale;
			;
		}
	}
	else
	{
		motor->m_iq_set = output * conf_now->l_current_max * conf_now->l_current_max_scale;
		;
	}
}

/*
 * foc_run_pid_control_speed
 * 速度环 PID 控制器。根据速度设定与实际速度之间的误差计算输出电流。
 * 支持多种速度测量源（PLL、快速估计、较快估计）以及速率限制（ramp）。
 */
void foc_run_pid_control_speed(bool index_found, float dt, motor_all_state_t *motor)
{
	mc_configuration *conf_now = motor->m_conf;
	float p_term;
	float d_term;

	// 仅在速度控制模式下工作，否则清除积分/历史状态并返回
	if (motor->m_control_mode != CONTROL_MODE_SPEED)
	{
		motor->m_speed_i_term = 0.0;
		motor->m_speed_prev_error = 0.0;
		motor->m_speed_d_filter = 0.0;
		return;
	}

	// 速度设定斜坡（ramp）处理：逐步逼近目标速度
	if (conf_now->s_pid_ramp_erpms_s > 0.0)
	{
		utils_step_towards((float *)&motor->m_speed_pid_set_rpm, motor->m_speed_command_rpm, conf_now->s_pid_ramp_erpms_s * dt);
		if (!index_found)
		{
			// 若未找到编码器索引则限制最大开环 rpm
			utils_truncate_number_abs(&motor->m_speed_pid_set_rpm, conf_now->foc_openloop_rpm);
		}
		utils_truncate_number(&motor->m_speed_pid_set_rpm, conf_now->l_min_erpm, conf_now->l_max_erpm);
	}

	// 选择速度源
	float rpm = 0.0;
	switch (conf_now->s_pid_speed_source)
	{
	case S_PID_SPEED_SRC_PLL:
		rpm = RADPS2RPM_f(motor->m_pll_speed);
		break;
	case S_PID_SPEED_SRC_FAST:
		rpm = RADPS2RPM_f(motor->m_speed_est_fast);
		break;
	case S_PID_SPEED_SRC_FASTER:
		rpm = RADPS2RPM_f(motor->m_speed_est_faster);
		break;
	}

	float error = motor->m_speed_pid_set_rpm - rpm;

	// 若设定转速过低则重置状态并释放电机（不开驱动）
	if (fabsf(motor->m_speed_pid_set_rpm) < conf_now->s_pid_min_erpm)
	{
		motor->m_speed_i_term = 0.0;
		motor->m_speed_prev_error = error;
		motor->m_iq_set = 0.0;
		return;
	}

	// P、D 计算（注意有一个除以 20 的缩放因子，保留历史行为）
	p_term = error * conf_now->s_pid_kp * (1.0 / 20.0);
	d_term = (error - motor->m_speed_prev_error) * (conf_now->s_pid_kd / dt) * (1.0 / 20.0);

	// D 项低通滤波
	UTILS_LP_FAST(motor->m_speed_d_filter, d_term, conf_now->s_pid_kd_filter);
	d_term = motor->m_speed_d_filter;

	// 保存误差历史
	motor->m_speed_prev_error = error;

	// 输出与积分（输出被限制在 [-1,1]）
	float output = p_term + motor->m_speed_i_term + d_term;
	utils_truncate_number_abs(&output, 1.0);

	// 积分项反向饱和保护
	motor->m_speed_i_term += error * conf_now->s_pid_ki * dt * (1.0 / 20.0);
	utils_truncate_number_abs(&motor->m_speed_i_term, 1.0);

	if (conf_now->s_pid_ki < 1e-9)
	{
		motor->m_speed_i_term = 0.0;
	}

	// 可选：禁止制动（当不允许制动时，输出符号与速度方向冲突时置零）
	if (!conf_now->s_pid_allow_braking)
	{
		if (rpm > 20.0 && output < 0.0)
		{
			output = 0.0;
		}

		if (rpm < -20.0 && output > 0.0)
		{
			output = 0.0;
		}
	}

	// 最终转换为电流设定值（IQ）
	motor->m_iq_set = output * conf_now->lo_current_max * conf_now->l_current_max_scale;
}

/*
 * foc_correct_encoder
 * 说明：在传感器融合过程中，根据速度决定是否使用编码器角度 `enc_angle` 或观测器角度 `obs_angle`。
 * 通过一个带滞后的阈值（sl_erpm 与 5% 的滞后）在开环（观测器）和闭环（编码器）之间切换，避免频繁抖动。
 */
float foc_correct_encoder(float obs_angle, float enc_angle, float speed,
						  float sl_erpm, motor_all_state_t *motor)
{
	float rpm_abs = fabsf(RADPS2RPM_f(speed));

	// 滞后阈值 = 5% * sl_erpm
	float hyst = sl_erpm * 0.05;
	if (motor->m_using_encoder)
	{
		if (rpm_abs > (sl_erpm + hyst))
		{
			motor->m_using_encoder = false;
		}
	}
	else
	{
		if (rpm_abs < (sl_erpm - hyst))
		{
			motor->m_using_encoder = true;
		}
	}

	// 返回被选定的角度
	return motor->m_using_encoder ? enc_angle : obs_angle;
}

/*
 * foc_correct_hall
 * 使用霍尔传感器修正角度：该函数对霍尔信号进行滤波、插值和速率限制，最终返回一个可用于控制器的平滑角度。
 * 处理要点：
 * - 将霍尔的离散值（表索引）映射到 [0, 2pi]。
 * - 处理霍尔跳变：计算相邻霍尔读取之间的差值（考虑环绕），并估算每次跳变的时间间隔。
 * - 在合适的速度范围内根据估算的瞬时角速度做插值；在低速时直接使用最近的霍尔角度以避免 60 度跳变。
 * - 对霍尔角度做速率限制以减少电流环的瞬态冲击。
 */
float foc_correct_hall(float angle, float dt, motor_all_state_t *motor, int hall_val)
{
	mc_configuration *conf_now = motor->m_conf;
	// 累加当前周期到最近一次霍尔跳变的时间差，用于计算跳变速率
	motor->m_hall_dt_diff_now += dt;

	float rpm_abs = fabsf(RADPS2RPM_f(motor->m_pll_speed));
	float rad_per_sec_hall = (M_PI / 3.0) / motor->m_hall_dt_diff_last;
	float rpm_abs_hall = fabsf(RADPS2RPM_f(rad_per_sec_hall));

	// 根据全局速度阈值决定是否使用霍尔角度进行输出
	motor->m_using_hall = rpm_abs < conf_now->foc_sl_erpm;
	float angle_old = angle;

	int ang_hall_int = conf_now->foc_hall_table[hall_val];

	// 仅当霍尔映射有效时才覆盖观测器输出
	if (ang_hall_int < 201)
	{
		// 将霍尔表索引（0..200）映射到 0..2pi
		float ang_hall_now = ((float)ang_hall_int / 200.0) * 2.0 * M_PI;

		if (motor->m_ang_hall_int_prev < 0)
		{
			// 之前没有有效值，直接初始化
			motor->m_ang_hall_int_prev = ang_hall_int;
			motor->m_ang_hall = ang_hall_now;
		}
		else if (ang_hall_int != motor->m_ang_hall_int_prev)
		{
			// 发生了霍尔状态变化，计算差值并处理环绕（+/-200）
			int diff = ang_hall_int - motor->m_ang_hall_int_prev;
			if (diff > 100)
			{
				diff -= 200;
			}
			else if (diff < -100)
			{
				diff += 200;
			}

			// 只有当方向与上次的方向一致时才直接使用当前计时差，否则翻转上次的时间差方向
			if (SIGN(diff) == SIGN(motor->m_hall_dt_diff_last))
			{
				if (diff > 0)
				{
					motor->m_hall_dt_diff_last = motor->m_hall_dt_diff_now;
				}
				else
				{
					motor->m_hall_dt_diff_last = -motor->m_hall_dt_diff_now;
				}
			}
			else
			{
				motor->m_hall_dt_diff_last = -motor->m_hall_dt_diff_last;
			}

			// 新一次跳变发生，重置当前计时差累积
			motor->m_hall_dt_diff_now = 0.0;

			// 跳变发生时，认为角度位于新旧角度的中间
			int ang_avg = motor->m_ang_hall_int_prev + diff / 2;
			ang_avg %= 200;

			// 更新 m_ang_hall 为两个霍尔位的中间角度（弧度）
			motor->m_ang_hall = ((float)ang_avg / 200.0) * 2.0 * M_PI;
		}

		motor->m_ang_hall_int_prev = ang_hall_int;

		// 判断是否在允许插值的速度范围内：若速度非常低，则直接使用最近的霍尔角度
		if (RADPS2RPM_f((M_PI / 3.0) / fmaxf(fabsf(motor->m_hall_dt_diff_now),
											 fabsf(motor->m_hall_dt_diff_last))) < conf_now->foc_hall_interp_erpm)
		{
			motor->m_ang_hall = ang_hall_now;
		}
		else
		{
			// 进行插值：根据霍尔推测的角速度（rad_per_sec_hall）推进角度
			float diff = utils_angle_difference_rad(motor->m_ang_hall, ang_hall_now);
			if (fabsf(diff) < ((2.0 * M_PI) / 12.0) || SIGN(diff) != SIGN(rad_per_sec_hall))
			{
				// 若差值较小或方向与速度一致，则按速度推进（插值）
				motor->m_ang_hall += rad_per_sec_hall * dt;
			}
			else
			{
				// 若插值偏差太大，则用小步长修正，避免跳变导致的大幅突变
				motor->m_ang_hall -= diff * 0.01;
			}
		}

		utils_norm_angle_rad((float *)&motor->m_ang_hall);

		// 限制霍尔角度的最大变化速率，避免角度突变引起电流环尖峰
		float angle_step = (fmaxf(rpm_abs_hall, conf_now->foc_hall_interp_erpm) / 60.0) * 2.0 * M_PI * dt * 1.5;
		float angle_diff = utils_angle_difference_rad(motor->m_ang_hall, motor->m_ang_hall_rate_limited);
		if (fabsf(angle_diff) < angle_step)
		{
			motor->m_ang_hall_rate_limited = motor->m_ang_hall;
		}
		else
		{
			motor->m_ang_hall_rate_limited += angle_step * SIGN(angle_diff);
		}

		utils_norm_angle_rad((float *)&motor->m_ang_hall_rate_limited);

		if (motor->m_using_hall)
		{
			angle = motor->m_ang_hall_rate_limited;
		}
	}
	else
	{
		// 霍尔无效：重置 prev 并在特定情况下允许观察器覆盖（open-loop 行为）
		motor->m_ang_hall_int_prev = -1;

		if (motor->m_phase_observer_override && motor->m_state == MC_STATE_RUNNING)
		{
			angle = motor->m_phase_now_observer_override;
		}
	}

	// 在过渡区将霍尔角和观测器角用加权方式混合，得到平滑切换
	if (angle_old != angle)
	{
		float weight_hall = utils_map(rpm_abs, conf_now->foc_sl_erpm_start, conf_now->foc_sl_erpm, 1.0, 0.0);
		utils_truncate_number(&weight_hall, 0.0, 1.0);
		angle = utils_interpolate_angles_rad(angle, angle_old, weight_hall);
	}

	return angle;
}

/*
 * foc_run_fw
 * Field Weakening（磁弱化）控制：用于在高转速下通过增加负向 d 轴电流减小反电势，
 * 从而允许更高的速度或维持电压裕量。该函数计算并更新一个用于 FW 的电流设定 `m_i_fw_set`。
 */
void foc_run_fw(motor_all_state_t *motor, float dt)
{
	// 若最大 FW 电流小于有效的最小值则直接返回
	if (motor->m_conf->foc_fw_current_max < fmaxf(motor->m_conf->cc_min_current, 0.001))
	{
		return;
	}

	// 仅在运行态且处于允许的控制模式时才应用 FW（也允许在从 FW 切换到别的模式时继续进行以避免突变）
	if (motor->m_state == MC_STATE_RUNNING &&
		(motor->m_control_mode == CONTROL_MODE_CURRENT ||
		 motor->m_control_mode == CONTROL_MODE_CURRENT_BRAKE ||
		 motor->m_control_mode == CONTROL_MODE_SPEED ||
		 motor->m_i_fw_set > motor->m_conf->cc_min_current))
	{
		float fw_current_now = 0.0;
		float duty_abs = motor->m_duty_abs_filtered;

		// 当占空比超过配置的起始阈值时，按占空比线性映射到 0..foc_fw_current_max
		if (motor->m_conf->foc_fw_duty_start < 0.99 &&
			duty_abs > motor->m_conf->foc_fw_duty_start * motor->m_conf->l_max_duty)
		{
			fw_current_now = utils_map(duty_abs,
									   motor->m_conf->foc_fw_duty_start * motor->m_conf->l_max_duty,
									   motor->m_conf->l_max_duty,
									   0.0, motor->m_conf->foc_fw_current_max);

			// 当离开 FW 区域时，保留一小段时间的调制打开以避免轴间解耦不完善造成的振荡引发的突发制动
			motor->m_current_off_delay = 1.0;
		}

		// 使用斜坡时间来平滑 FW 电流的变化，避免突变
		if (motor->m_conf->foc_fw_ramp_time < dt)
		{
			motor->m_i_fw_set = fw_current_now;
		}
		else
		{
			utils_step_towards((float *)&motor->m_i_fw_set, fw_current_now,
							   (dt / motor->m_conf->foc_fw_ramp_time) * motor->m_conf->foc_fw_current_max);
		}
	}
}

/*
 * foc_hfi_adjust_angle
 * 高频注入（HFI）角度微调：接收 HFI 算法计算的角度误差 ang_err，使用一个带二阶积分器的控制结构
 * 对内部 HFI 角度进行修正，并设置 ready 标志。该功能用于在低速或零速时增强角度估计。
 */
void foc_hfi_adjust_angle(float ang_err, motor_all_state_t *motor, float dt)
{
	mc_configuration *conf = motor->m_conf;
	// 限制单次误差以避免异常值造成发散
	utils_truncate_number_abs(&ang_err, conf->foc_hfi_max_err);

	// 比例设置：这里用两个不同的积分增益（gain_int, gain_int2）共同构成一个带缓冲的积分环
	const float gain_int = 4000.0 * conf->foc_hfi_gain;
	const float gain_int2 = 10.0 * conf->foc_hfi_gain;

	// 二阶积分器的一部分累加误差（用于消除稳态偏差）
	motor->m_hfi.double_integrator += ang_err * gain_int2;
	utils_truncate_number_abs(&motor->m_hfi.double_integrator, fabsf(motor->m_speed_est_fast));

	// 使用主积分（gain_int * ang_err）与二阶积分项共同调整角度
	motor->m_hfi.angle -= dt * (gain_int * ang_err + motor->m_hfi.double_integrator);
	utils_norm_angle_rad((float *)&motor->m_hfi.angle);
	motor->m_hfi.ready = true;
}

/*
 * foc_precalc_values
 * 说明：在控制循环开始前预计算并缓存若干与电机参数相关的辅助量，以减少实时计算负担。
 * - p_lq / p_ld: q/d 轴电感（基于标称电感和差分 ld_lq_diff）
 * - p_inv_ld_lq: (1/Lq - 1/Ld) 方便在电压-电流映射中使用
 * - p_v2_v3_inv_avg_half: 平均倒数的半量并乘以 0.9（用于检测时的调整恢复）
 * - m_observer_state.lambda_est: 将观测器的初值设为配置中的磁链
 * - p_duty_norm: 归一化占空比常量，考虑过调制因子
 */
void foc_precalc_values(motor_all_state_t *motor)
{
	const mc_configuration *conf_now = motor->m_conf;
	motor->p_lq = conf_now->foc_motor_l + conf_now->foc_motor_ld_lq_diff * 0.5;
	motor->p_ld = conf_now->foc_motor_l - conf_now->foc_motor_ld_lq_diff * 0.5;
	motor->p_inv_ld_lq = (1.0 / motor->p_lq - 1.0 / motor->p_ld);
	motor->p_v2_v3_inv_avg_half = (0.5 / motor->p_lq + 0.5 / motor->p_ld) * 0.9; // 恢复检测时的调整
	// 初始化观测器的磁链估计
	motor->m_observer_state.lambda_est = conf_now->foc_motor_flux_linkage;
	// 归一化占空比系数（与 TWO_BY_SQRT3 及过调制因子相关）
	motor->p_duty_norm = TWO_BY_SQRT3 / conf_now->foc_overmod_factor;
}
