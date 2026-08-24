# VESC 6.06 从 STM32F405 移植到 AT32F435 的实施方案

## 1. 固定目标与硬约束

本工程的唯一目标是：

- MCU：`AT32F435RGT7`；
- 板级：`hwconf/72_240DHP`；
- HEXT：8 MHz；
- 当前 HCLK：288 MHz；
- 当前 PCLK1/PCLK2：144 MHz；
- 调试器：J-Link，SWD；
- 主构建命令：`make fw`；
- 调试和构建统一使用 ASCII 路径 `C:/AT32_VESC`。

禁止通过 `MCU_PORT`、芯片宏或其他构建变量在 STM32 与 AT32 之间选择。活动 Makefile、
startup、CMSIS、HAL/LLD、StdPeriph 和链接脚本只能指向 AT32。STM32 文件可暂时保留，
但只用于阅读寄存器意图和原 VESC 行为，不能进入 AT32 的源文件清单或链接产物。

当前固件从 `0x08000000` 直接通过 SWD 启动，已经恢复 VESC 逻辑 Flash/RAM 布局和
EEPROM 配置仿真；VESC Bootloader、OTA 写入和整机固件 CRC 仍未移植，不能作为可发布固件。

## 2. 移植方法：沿原 main() 逐项恢复

不再建立独立 bring-up 主程序，也不再让 `main()` 跳转到另一个“core main”。活动入口始终是
根目录 `main.c` 中的 `int main(void)`。移植以原 VESC `main()` 的初始化顺序为骨架：

1. 保留原调用顺序和模块边界；
2. 已完成底层移植并通过验证的模块，恢复其真实初始化调用和线程；
3. 尚未完成的模块暂不编译，其初始化位置在本文和活动 `main.c` 中明确标记；
4. 到达某个模块时，如果它依赖 ADC、I2C、TMR、DMA 等底层，就直接依据 AT32 手册移植
   对应寄存器流程和 ChibiOS LLD，不建立永久 stub，也不把该模块永远跳过；
5. 每批允许同时恢复多个依赖紧密的模块，但必须形成一个可独立验收的闭环；
6. 每批完成后检查 map/nm，确保没有 STM32 LLD、寄存器库或未授权模块混入；
7. VESC 已有模块必须直接在原文件、原函数和原调用链中移植：把 STM32 库调用、寄存器和
   中断语义替换为 AT32 实现，不长期维护 `xxx_at32.c` 与原 `xxx.c` 两套平行上层模块；
8. 新文件只允许出现在真正的平台边界，例如 ChibiOS AT32 HAL/LLD、startup、链接脚本或
   厂商 middleware 接口层；不得以新文件重新实现 `commands`、`comm_usb`、`mc_interface`、
   `mcpwm_foc` 等 VESC 上层模块；
9. 早期已经建立的 `comm_usb_at32.c`、`mcpwm_foc_at32.c` 只视为硬件验证样本。验证结果必须
   逐项并回原 VESC 文件，退出活动构建后不再增加功能。

独立的 `porting/at32f435_bringup` 只保留为已经通过的历史回归样本，不再添加功能、不再作为
主构建入口，也不作为后续代码的落点。

## 3. 原始文件参考策略

`documentation/reference/stm32f405` 已保存一份完整、只读的 STM32F405 原工程。以后修改
活动文件时直接按相同相对路径对照该完整快照，不再执行“逐文件首次修改前复制”，也不再维护
单独的文件备份清单。完整规则见 `documentation/reference/README.md`。

参考快照用于回答以下问题：

- 原始初始化的先后关系是什么；
- 一个线程在创建前依赖哪些模块；
- 原寄存器操作想达到什么电气和时序效果；
- AT32 实现完成后是否遗漏 VESC 原有行为。

参考文件不加入 include 路径、不加入 `CSRC`，也不允许通过宏切换为活动实现。所有实际修改
只发生在活动工程；AT32 新增的平台边界文件不在参考快照中制造同名假文件。

## 4. 原 main() 初始化拆分与当前状态

| 原 main() 顺序 | 模块/调用 | 当前状态 | 恢复前必须完成 | 本阶段验收 |
|---|---|---|---|---|
| 1 | `halInit()` | 已进入主线 | AT32 clock、PAL、SysTick、HAL LLD | HCLK 288 MHz，系统节拍正确 |
| 2 | `chSysInit()` | 已进入主线 | Cortex-M4F port、IRQ 优先级 | 多线程持续运行，节拍无漂移 |
| 3 | `INIT_BR()` / Gate enable 安全态 | 暂停 | 核对 72_240DHP 实际使能脚、极性和上电状态 | 上电和复位期间 Gate 始终关闭 |
| 4 | `HW_EARLY_INIT()` | 已在原位置恢复 | 继续随板级安全逻辑完善 | 仅执行经确认的早期安全动作 |
| 5 | `BOOT_OK_GPIO` | 待确认 | 核对目标板是否实际存在该网络 | 启动前低、初始化完成后高 |
| 6 | 启动延时 100 ms | 可直接保留 | OS 节拍稳定 | 实测约 100 ms |
| 7 | `mempools_init()` | 已实机验证 | 配置对象池和 packet buffer 已进入主线 | 分配、释放和互斥缓冲检查 |
| 8 | `events_init()` | 已实机验证 | 事件存储/去重已进入主线；终端展示随 commands 恢复 | 环形缓冲、去重和互斥检查 |
| 9 | `timer_init()` | 已实机验证 | AT32 TMR5 以 14.4 MHz、32 位向上自由运行 | 寄存器、OS 延时和阻塞延时一致 |
| 10 | `hw_init_gpio()` | 安全部分已实机验证 | LED、滤波控制、Hall、模拟输入；TMR1 启动前检查 PWM 输入安全态 | 模式、上下拉、默认电平和功率引脚安全态 |
| 11 | `conf_general_init()` | AT32 EEPROM/配置已进入主线，待实机验收 | 双 16 KiB 逻辑页映射到 2 KiB sector，CRC 失败回默认值 | 写入、复位保存、两页换页和坏 CRC 恢复 |
| 12 | `flash_helper_verify_flash_memory()` | 待移植 | 明确双 Bank、2 KiB sector 和应用边界 | 只读校验及故障路径 |
| 13 | `ledpwm_init()` | 暂停 | 定时器/PWM 资源重新分配 | LED 调光频率和占空比 |
| 14 | `mc_interface_init()` | 原 `mc_interface` 和原 `mcpwm_foc` 已进入主线 | 补全 Gate/Break、传感器后端和功率级分级验证 | 核心板仅检查无异常停机、USB 实时数据可读 |
| 15 | `commands_init()` | 已恢复握手、实时值、FOC/app 配置读写、控制与终端命令 | 检测命令仍等待完整功率级安全链 | VESC Tool 可读写 motor/app 配置，失败不返回伪成功 |
| 16 | `comm_usb_init()` | 原 VESC USB + packet + commands 调用链已实机验证 | 发布前评审 USB 描述符 | VESC Tool 枚举、重连和页面读取 |
| 17 | `app_uartcomm_*()` | appconf 对象已进入主线；应用外设后端分批恢复 | UART/PPM/ADC 应用各自底层 | 先验证 appconf USB 读写，再启动对应 app 线程 |
| 18 | `comm_can_init()` | CAN1 LLD 已实机验证，协议层暂停 | appconf、完整 comm_can 依赖尚未恢复 | 内部回环、IRQ、位时序和引脚已通过 |
| 19 | NRF/SPI | 暂停 | SPI LLD、GPIO 和设备探测 | 探测失败后正确回退 |
| 20 | LED/periodic/flash-check 线程 | 分拆恢复 | 只创建其依赖已完成的线程 | 栈余量、优先级、长期稳定性 |
| 21 | `timeout_init/configure()` | 已按默认 appconf 进入主线 | 结合功率级验证制动电流 | 超时后输出进入安全态 |
| 22 | BlackMagic | 不纳入近期计划 | AT32 调试支持 | 独立评审 |
| 23 | `shutdown_init()` | 暂停 | 板级关机电路与持电逻辑 | 关机和唤醒时序 |
| 24 | `imu_reset_orientation()` | 暂停 | I2C/SPI 和 IMU 驱动 | 方向、量程、错误恢复 |
| 25 | RS485 meter / vehicle FSM | 暂停 | UART/appconf/commands/timeout | 各自协议和状态机测试 |
| 26 | CAN boot frame | 暂停 | CAN 与 appconf | 启动通知格式正确 |
| 27 | `m_init_done = true` | 已保留 | 仅表示主初始化返回 | 不再作为每批强制探针验收项 |

“暂停”表示尚未满足依赖，绝不表示不移植；到达对应批次时应直接修改真实模块。
第 12–16 章中的 `at32_main_*`/heartbeat/failure 检查仅是历史 bring-up 记录，
从当前批次起不再作为例行验收条件；只在实际故障时再进入调试器定位。

## 5. 当前已验证的底层基础

以下结果已经在 AT32F435RGT7 核心板上通过：

- 8 MHz HEXT 经 PLL 得到 288 MHz HCLK；
- PCLK1/PCLK2 均为 144 MHz；
- AT32 CMSIS、startup、ChibiOS Cortex-M4F port、PAL 和 SysTick 正常；
- `.data` 初始化和 `.bss` 清零正确；
- ChibiOS 系统节拍与线程切换正常；
- PB5 LED 以 1 Hz、50% 占空比翻转；
- 上一安全 GPIO 批次已确认 `PA8/PA9/PA10`、`PB13/PB14/PB15` 在 TMR1 初始化前保持
  复位输入态；当前批次才在运行时自检通过后将它们切换为 TMR1 MUX1；
- 上一批验证时 `PB7`、`PC9`、`PC12`、`PD2` 保持输入态；本批将前三个确定的安全控制输出
  `PB7`、`PC9`、`PD2` 预装载为低电平后切换为推挽输出，`PC12` 继续保持输入；
- 已验证样本中 `SystemCoreClock == 288000000`、failure 为 0。
- 三 ADC 同步 ordinary 采样、DMA/DMAMUX、TMR2 触发已在核心板通过：ADC 时钟 72 MHz，
  ADC/DMA/overflow/fault 计数全部为 0，且没有造成 PWM、USB、CAN、USART3 或 OS 回归。

该基础验证已经完成，后续不再向独立 bring-up 增加功能。

## 6. 当前主线：原 VESC commands + USB/UART packet

通信主线已从早期最小解析器推进为原 VESC 模块调用链：

- ChibiOS OS、PAL 和系统节拍；
- 72_240DHP 的绿色 LED PB5；
- USART3：PB10/PB11、MUX7、115200、8-N-1、中断收发；
- VESC `comm/packet.c` 与 `util/crc.c`；
- 原 `commands_init()` 与 `commands_process_packet()`；
- 原 `comm_usb_init()`、`packet_process_byte()`、`comm_usb_send_packet()` 和发送互斥；
- `COMM_FW_VERSION`、`COMM_FW_INFO`、`COMM_ALIVE`、`COMM_GET_VALUES(_SELECTIVE)`；
- FOC motor configuration 读取/默认值、app configuration 读取/默认值和 RAM 更新；
- duty/current/brake/RPM/position/handbrake 原 VESC 控制命令已连接原 `mc_interface`；
- sample print 和 terminal sync/async 已连接原采样、终端回调链；
- 需要 Flash 持久化、BLDC 或尚未移植外设的命令仍明确拒绝或返回“尚未启用”。

`hw_72_240DHP.c` 已在后续批次改为 AT32 安全 GPIO 实现并进入构建，但 ADC 通道设置和 I2C
仍未进入该文件。ChibiOS 所需 `board.c/.h` 直接放在 `hwconf/72_240DHP`，AT32 USART LLD 放在正常的
`ChibiOS_3.0.5/os/hal/ports/AT32` 路径。不存在独立 VESC core 入口。

当前批次完成条件：

1. `make fw` 干净构建无警告；
2. ELF 中存在原 `comm_usb.o`、`comm_usb_serial.o`、`commands.o`，不存在 `comm_usb_at32.o`、
   STM32 USB LLD 或 STM32 StdPeriph；
3. J-Link 下载后主频、系统节拍、线程、LED 和安全 GPIO 检查通过；
4. USART3 启动帧完整发出，无短写、无错误中断、无空 RX 中断风暴；
5. VESC Tool 经 USB CDC 读取正确的 6.06、硬件名和 AT32 96 位 UID；重复连接、断开、重连通过。

## 7. 后续批次建议

### 批次 A：软件核心服务

恢复 `mempools_init()`、`events_init()` 及其纯软件依赖。重点验证内存池耗尽、重复释放、事件队列
溢出和线程栈余量。此批不应引入新外设。

### 批次 B：板级 GPIO 与低风险通信

把 `hw_init_gpio()` 按引脚组改为 AT32：先 LED、UART、Hall 输入和确定的安全控制脚，再移植
I2C/SPI/ICU/CAN。PB10/PB11 被 USART3 与 I2C2 复用，二者不能同时启用；必须由实际应用配置
决定所有权并验证切换流程。

### 批次 C：定时基础与配置存储

移植 `timer_init()`；随后设计 AT32 Flash 配置区、擦写和 CRC，恢复 `conf_general_init()` 与
Flash 完整性检查。AT32F435xG 为双 512 KiB Bank、2 KiB sector，禁止复用 STM32 sector 编号。

### 批次 D：电机采样时序闭环

TMR1、ADC1/2/3 和 DMA/DMAMUX 必须作为同一批设计和验证：

- TMR1 中心对齐互补 PWM、死区、刹车和更新事件；
- ADC ordinary/preempt、三 ADC 同步、校准和采样时间；
- ADCCLK 小于 80 MHz 且小于 PCLK2；
- TMR1 更新事件到 TMR2 reset，再由 TMR2 CH2 下降沿触发 ADC 的完整链路；
- DMA/DMAMUX 请求号、缓冲布局和中断；
- V0/V7 采样点和 FOC ISR 最坏执行时间。

验证顺序为：寄存器静态检查 → 示波器空载波形 → ADC 已知电压输入 → 断开功率级的完整 ISR →
低压限流电源 → 无负载电机 → 逐步增加电压和负载。

### 批次 E：上层 VESC 功能

恢复 `mc_interface_init()`、`commands_init()`、app UART、timeout、USB、CAN、IMU、shutdown、
RS485 meter 和 vehicle FSM。每个线程只能在其全部依赖通过硬件测试后创建。

### 批次 F：Bootloader 与发布布局

最后处理 Bootloader 地址、应用向量重定位、固件 CRC、升级协议、EEPROM 仿真和发布打包。
在此批完成前，`all_fw_package` 必须保持禁用。

## 8. 构建与代码审计规则

- `make/fw.mk` 固定声明 `AT32F435RGT7` 和 8 MHz HEXT，不接受平台选择变量；
- `CSRC` 是当前已验收模块的白名单；
- 未移植模块既不初始化，也不进入 `CSRC` 或模块 `.mk`；
- 每增加一批模块都进行干净构建，不依赖旧 `.o`；
- 使用 map、nm 和反汇编检查中断向量、源文件和寄存器实现；
- 查到 `stm32`、`RCC_`、`TIM_`、`PAL_STM32` 等符号时，必须判断它是未编译参考还是误入活动代码；
- AT32 与 STM32 名称相似不代表语义相同，尤其是时钟、Flash、DMA、ADC 触发和中断清除；
- 不采用 `#define TIM1 TMR1` 一类大范围兼容宏伪装移植。

## 9. 关键硬件差异

| 功能 | AT32F435 移植要求 |
|---|---|
| 时钟 | 使用 CRM/PWC/Flash divider，重算总线、定时器、ADC、USB 时钟 |
| SRAM | `0x10000000` 是首个 64 KiB SRAM 的别名，不能作为独立 CCM 与 `0x20000000` 同时分配 |
| Flash | xG 共 1 MiB，双 Bank，2 KiB sector；重新设计配置和应用边界 |
| GPIO | 使用 AT32 mux、输出类型、驱动强度和上下拉位定义 |
| TMR1 | 重新实现互补 PWM、死区、刹车、中心对齐、更新/比较事件 |
| ADC | ordinary/preempt、三 ADC 同步、触发、校准和采样时序均按 AT32 手册实现 |
| DMA | 区分 EDMA 与 DMA1/2，并正确配置 DMAMUX 请求，不复用 STM32 stream/channel 假设 |
| EXINT | 重写 SCFG 端口映射、pending 清除和向量名 |
| USB | 核对 OTGFS1 时钟、寄存器和中断，不能因地址相近而直接复用 STM32 LLD |

## 10. 每批交付记录模板

每完成一批，在本文追加：

- 恢复了原 `main()` 中哪些调用和线程；
- 新增了哪些 AT32 LLD、板级实现和源文件；
- 明确仍未编译的模块；
- 编译器版本、Flash/RAM 使用量和警告数；
- map/nm 审计结果；
- J-Link 观察变量和寄存器值；
- 示波器/串口/CAN/USB 等外部测量结果；
- 下一批开始前仍存在的风险。

文档中的“完成”只表示相应代码已经在目标硬件上通过该批规定的测试，不以“能编译”代替硬件验收。

## 11. 批次 A 实施记录：mempools + events（2026-08-21）

已在根 `main.c` 的原始初始化位置恢复 `mempools_init()` 和 `events_init()`：

- `util/mempools.c` 进入 AT32 主固件源白名单；
- `events.c` 的 30 项环形缓冲、互斥保护、200 ms 重复事件合并逻辑进入主线；
- events 的终端打印适配暂不链接，避免在 `commands_init()` 之前错误带入 terminal/commands；
- 主程序实际分配并释放一份 `app_configuration`、一份 `mc_configuration`；
- 主程序实际获取并释放普通 packet buffer 和 LispBM packet buffer；
- 主程序连续加入两个同名事件和一个不同名事件，检查重复合并后计数为 2；
- 自检失败分别使用 failure 5（mempools）和 failure 6（events）。

干净构建通过且无警告：Flash 30,852 B，RAM 18,376 B。链接图包含 `events.o` 和
`mempools.o`，没有 terminal、commands、电机、ADC、TMR1、USB、CAN、I2C、SPI 或 STM32
符号。本批仍需在目标板检查：

- `at32_main_mempools_status == 0x0F`；
- `at32_main_events_status == 0x07`；
- `at32_main_events_count == 2`；
- `at32_main_mempools_allocated == 0`（高 16 位 mcconf，低 16 位 appconf）；
- 原 OS、GPIO、USART3 和 packet 探针无回归。

目标板已确认本批全部探针正常：failure 为 0，mempools 状态为 `0x0F`，events 状态为
`0x07`，events 计数为 2，并允许进入下一批。

## 12. 批次 B/C-1 实施记录：TMR5 时间基准 + 安全板级 GPIO（2026-08-21）

本批直接恢复原 `main()` 顺序中的 `timer_init()`、`hw_init_gpio()`、`LED_RED_OFF()` 和
`LED_GREEN_OFF()`，没有建立旁路入口：

- 原 STM32 TIM5 为 14 MHz；AT32 TMRCLK1 为 288 MHz，不能整数分频得到 14 MHz；
- 选择最接近且可精确整数分频的 14.4 MHz，TMR5 `DIV=19`、`PR=0xFFFFFFFF`、向上计数；
- AT32 的 TMR5 复位后默认为 16 位；必须先调用 `tmr_32_bit_function_enable(TMR5, TRUE)`
  打开 plus mode，再写入 32 位周期；
- `timer_seconds_elapsed_since()` 按实际 14.4 MHz 换算，避免约 2.86% 时间误差；
- PB5/PB7 LED、PD2 电流滤波和 PC9 相位滤波先预装载低电平，再切换为推挽输出；
- PC6/PC7/PC8 Hall 输入配置为上拉输入；
- PA0/PA1/PA2/PA3/PA5/PA6、PC0/PC1/PC2/PC3/PC4 仅配置为模拟模式；
- 没有开启 ADC 时钟、校准、触发、DMA 或转换；
- PA8/PA9/PA10、PB13/PB14/PB15 继续保持输入，TMR1 未编译也未启动；
- PB10/PB11 继续归 USART3 所有，I2C2 不配置；PC12 继续保持输入。

干净构建通过且无警告：修正 32 位 plus mode 后 Flash 32,612 B，RAM 18,400 B。ELF 新增且仅新增所需的
`at32f435_437_tmr.o`、`timer.o` 和 AT32 化后的 `hw_72_240DHP.o`；审计未发现活动 STM32、
ADC、TMR1、I2C、CAN、USB、SPI 或电机实现。原文件已按规则备份到
`documentation/reference/stm32f405`。本批需在目标板完成第 12 节对应探针验收后才能标记完成。

首次实机测试得到 `timer_status=43`、10 ms 增量为 12,745，而 14.4 MHz 的理论增量为
144,000；`144000 mod 65536 = 12928`，同时周期检查失败，确认是 TMR5 仍处于默认 16 位模式。
已依据 AT32 V2.2.6 TMR 驱动及官方 `tmr2_32bit` 示例补上 plus mode，使能位也纳入运行时自检。

第二次实机验证全部通过：`timer_status=63`、10 ms 增量 143,816 ticks、1 ms 忙等
14,403 ticks、`hw_gpio_status=31`、failure 为 0；原 OS、mempools、events、USART3 和
packet 探针均无回归。本批标记为完成。

## 13. 批次 D-1 实施记录：CAN1 LLD + buffer + worker（2026-08-21）

本批恢复三个后续通信链共同依赖的基础模块：

- 新增 AT32 原生 ChibiOS CAN1 LLD，未复用 STM32 CAN 源码或寄存器类型；
- ChibiOS 标准 `canStart()`、`canTransmit()`、`canReceive()` 已连接到 AT32 CAN1；
- CAN1 使用 PCLK1 144 MHz，内部回环测试位速率为 500 kbit/s：
  BRP=16、同步段=1 TQ、TS1=13 TQ、TS2=4 TQ，总计 18 TQ；
- PB8/PB9 分别配置为 CAN1 RX/TX、MUX9；本批为内部回环，不依赖外部收发器；
- 过滤器 0 采用 32 位掩码模式并接收全部帧；
- CAN1 TX、RX0、RX1、SE 中断分别连接 AT32 IRQ 19、20、21、22；
- 自检发送扩展 ID `0x01ABCDE`、DLC 8 的数据帧，并校验接收 ID、类型、长度和全部载荷；
- 未修改的 VESC `util/buffer.c` 进入白名单，测试整数及 float32_auto 序列化往返；
- 未修改的 VESC `util/worker.c` 进入白名单，实际创建 worker 线程执行一次回调并等待完成。

本批没有启动 `comm_can_init()`：它仍依赖 appconf、commands、timeout 和电机接口。CAN1 当前
保持内部回环，不能对外宣称 VESC CAN 已完成。原配置 Flash/EEPROM 流程也没有编译或执行；
审计确认其 STM32 sector 1/2 布局会与当前 AT32 连续应用镜像冲突，必须先独立设计链接边界。

干净构建无警告：Flash 37,380 B，RAM 19,680 B。向量表和 nm/map 已确认 CAN1 四个 IRQ、
`can_lld.o`、`at32f435_437_can.o`、`buffer.o`、`worker.o` 进入 ELF；未发现 ADC、
TMR1、I2C、USB、SPI、电机或 STM32 活动实现。本批仍需目标板探针验收。

目标板已确认本批全部探针正常：`can_status=0xFF`、500 kbit/s、扩展 ID `0x01ABCDE`、
TX IRQ=1、RX0 IRQ=1、错误 IRQ=0，failure 为 0；同时 OS、GPIO、USART3、mempools、events、
TMR5、buffer 和 worker 探针均无回归。本批标记为完成。

## 14. 批次 D/E-1 实施记录：TMR1 互补 PWM 底座 + OTGFS1 CDC（2026-08-21）

本批仍从根 `main.c` 沿原初始化顺序接入，不建立 bring-up 或 core main。新增文件均为原工程
不存在的 AT32 实现，因此按备份规则不制造假备份：

- `motor/mcpwm_foc_at32.c`、`motor/mcpwm_foc_at32.h`；
- `comm/comm_usb_at32.c`、`comm/comm_usb_at32.h`；
- `comm/at32_usb/usb_conf.h`。

本批继续修改的既有 `main.c` 和 `make/fw.mk` 已有首次修改前备份；备份存在性和 SHA-256
已重新检查，未覆盖。`mcuconf.h`、AT32 `at32lib.mk` 本身是此前移植中新建的 AT32 文件，
同样不制造 STM32 假备份。固件包内的 USB middleware 和 CDC 类源文件保持原样直接编译。

### TMR1 PWM 范围

- TMRCLK2 为 288 MHz，DIV=0，中心对齐模式 1；
- 沿用原 VESC `timer_reinit(f_zv)` 的周期语义，`f_zv=24000`、`PR=12000`，因此六个引脚
  上的完整 PWM 周期为 12 kHz；不能把 `f_zv` 误报成引脚 PWM 频率；
- CH1/CH2/CH3 及其互补输出全部启用，初始比较值均为 6000，即三相同相 50% 测试波形；
- PA8/PA9/PA10 为 CH1/CH2/CH3，PB13/PB14/PB15 为 CH1N/CH2N/CH3N，全部使用 MUX1；
- 输出极性和 idle-state 按原 VESC TIM1 意图映射到 AT32 输出结构，不使用 STM32 类型或兼容宏；
- 480 ns 死区在 288 MHz 下按原 VESC 非线性编码算法得到 `DTC=0x85`，实际约 479.17 ns；
- Break 暂不启用，因为 `72_240DHP` 配置未声明已核实的 `HW_USE_BRK` 网络；自动输出也关闭；
- 更新预装载、通道预装载及主输出已启用，但没有 ADC 触发、DMA 或 FOC ISR；
- `main_stop_motor_and_reset()` 会先关闭 TMR1 主输出和计数器，再触发系统复位。

这只是 `mcpwm_foc` 的真实硬件底座，不代表 `mc_interface_init()` 或电机控制已经完成。当前镜像
只能在用户明确确认“未连接任何功率级”的核心板上观察波形；接回功率级前必须先完成 Gate enable、
Break、ADC/DMA/FOC 安全链以及关断状态测试。

### USB OTGFS1 CDC 范围

- 288 MHz PLL 精确除以 6 得到 48 MHz USB 时钟，时钟源明确选择 PLL；
- PA11/PA12 分别作为 DM/DP，使用 AT32 MUX10；目标板未路由 VBUS sense，因此启用
  `USB_VBUS_IGNORE`，没有错误占用 PA9；
- 使用 Firmware Library V2.2.6 原生 `at32f435_437_usb.c`、USB device core、standard request
  和 CDC class，不编译或复用 STM32/ChibiOS OTG LLD；
- OTGFS1 为 IRQ67；ChibiOS 通用向量表中的实际入口是 `Vector14C`；
- CDC 数据端点为 EP1 IN/OUT，通知端点为 EP2 IN，最大包 64 字节；
- 本批 USB 工作线程只做原始字节回显，并累计 RX/TX/忙计数，用于独立验证枚举和端点；
- 尚未把 USB 数据送入 `commands_process_packet()`，因此不能宣称 VESC Tool USB 通信完成；
- 当前沿用固件包 CDC 示例描述符 VID `0x2E3C`、PID `0x5740`。发布前必须单独评审产品 VID/PID、
  字符串和驱动策略，不能擅自把其他厂商 VID 当成正式产品标识。

干净构建通过且无警告：Flash 47,172 B，RAM 22,424 B。nm/map/反汇编确认 TMR1 原生模块、
USB 官方设备栈、CDC 类及 `Vector14C` 均进入 ELF；startup 向量偏移 `0x14C` 的值为
`0x080068C1`，正确指向 Thumb 状态的 `Vector14C`。链接图未发现 `stdperiph_stm32`、
`usb_lld.o`、`comm_usb_serial.o` 或旧 `mcpwm_foc.o`。

本批目标板验收项目为：

- `at32_main_failure == 0`、`m_init_done == true`，全部旧探针无回归；
- `at32_main_pwm_status == 0xFF`、period=12000、compare=6000、deadtime=133、output_hz=12000；
- 示波器确认六路 12 kHz、50% 互补波形，并确认上下管交越死区约 480 ns；
- `at32_main_usb_status == 0xFF`；未接 USB 时 connection state 通常为 1；
- 接入电脑后枚举为 AT32 CDC，connection state=3、configured count 至少为 1，IRQ 计数持续增加；
- 串口终端发送任意不超过 64 字节的数据应原样回显，RX/TX 字节数及 echo frame 增加，
  `at32_usb_tx_busy_count` 正常情况下保持 0；
- 拔插 USB 后系统心跳、CAN 回环、USART3、TMR5 和 PWM 不得停止。

目标板已经完成本批验收：USB 枚举、CDC 收发以及 PWM 波形均正常，用户确认识别结果中两个
错误计数实际均为 0；旧探针没有报告回归。本批标记为完成。

## 15. 批次 D-2 实施记录：三 ADC 同步采样 + DMA/DMAMUX + TMR2 触发（2026-08-21）

本批继续在根 `main.c` 的 `mc_interface_init()` 对应位置向内扩展，并直接扩充
`motor/mcpwm_foc_at32.c`，没有增加 bring-up、core main 或旁路入口。既有 `main.c`、
`hwconf/72_240DHP/hw_72_240DHP.c/.h` 的首次修改前版本均已存在于
`documentation/reference/stm32f405`，本次没有覆盖备份。`mcpwm_foc_at32.c/.h` 和 AT32
`at32lib.mk` 是移植过程中新增的 AT32 文件，不制造虚假的 STM32 备份。

### 采样结构

- 严格按原 `mcpwm_foc.c` 的实际时序移植：TMR1 更新事件作为 TRGO，TMR2 选择 IS0 并工作在
  reset subordinate mode，TMR2 CH2 在计数 1 产生下降沿，ADC1 以该下降沿启动三 ADC 常规同步转换；
- TMR1 仍保持已验证的 PR=12000、三相比较值 6000 和六路 PWM 波形，本批没有任何代码根据
  ADC 值修改 TMR1 CH1/2/3 比较寄存器；
- TMR2 DIV=0、PR=65535、CH2=1，不启用 TMR2 IRQ；目前由 DMA 完成中断证明每次完整序列搬运，
  后续 FOC 批次才恢复原 TMR2 CH2 控制中断；
- ADC 公共时钟为 HCLK/4，即 72 MHz，低于 80 MHz 上限，也低于当前 144 MHz PCLK2；
- ADC1/2/3 使用 12 位、右对齐、4-rank ordinary sequence、非 continuous 模式；只有 ADC1
  接受外部触发，ADC2/3 由双从 ADC simultaneous combine mode 同步启动；
- common DMA mode 1 每次传输一个 halfword，按“rank 优先、ADC1/2/3 交错”写入 12 项
  `ADC_Value[]`，与 72_240DHP 的既有索引完全一致；编译期检查索引或通道数被修改时直接报错；
- rank 1 为三相电压 PA0/PA1/PA2，rank 2 为三相电流 PC0/PC1/PC2，rank 3 为 PA5/PA6/PA3，
  rank 4 为 ADC1 内部 Vref、PC4 电机温度和 PC3 母线电压；
- 外部通道使用 12.5-cycle 采样，内部 Vref 使用官方例程采用的 92.5-cycle 采样；内部 Vref
  对应 AT32 ADC channel 17，不能照搬 STM32 的符号；
- 三 ADC 的 3-rank preempt current sequence 也已按原板级顺序配置，但本批明确关闭其触发边沿，
  因此不会与 ordinary/DMA 验证抢占；其触发和读取留到 FOC ISR 批次。

### DMA、中断和失效策略

- 使用 DMA1 channel 1，DMAMUX request ID 为 ADC1，外设地址为 `ADCCOM->codt`，内存与外设
  宽度均为 halfword，内存递增、循环模式、high priority、长度 12；
- DMA1 CH1 为 IRQ56，对应 ChibiOS `Vector120`；三 ADC 公共错误为 IRQ18，对应 `Vector88`；
- DMA full-transfer 中断只累计完整采样帧，不执行 FOC；DMA transfer error 或任一 ADC ordinary
  overflow 会锁存 `at32_adc_fault_latched`，停止 TMR2 和 DMA，不在验证阶段自动恢复并掩盖错误；
- 根 `main.c` 在 ADC 启动后等待 10 ms，只有 DMA 已完成、内部 Vref 非零、寄存器布局正确且所有
  错误计数为 0 才继续后面的 USB、USART3、CAN 和线程；运行中锁存错误会以 failure 13 停机；
- `main_halt()` 在 PWM 已启动时会先执行 ADC/DMA/PWM 安全停止，避免后续初始化失败时仍留下波形。

干净构建通过且无警告：Flash 51,348 B，RAM 22,504 B。ELF/map 确认
`at32f435_437_adc.o`、`at32f435_437_dma.o` 和扩展后的 `mcpwm_foc_at32.o` 进入活动镜像，旧
`mcpwm_foc.o`、STM32 StdPeriph、STM32 USB LLD 均未进入。符号地址为 `Vector88=0x080073F0`、
`Vector120=0x080073A0`、`Vector14C=0x08007910`；startup 表中对应 Thumb 入口分别为
`0x080073F1`、`0x080073A1`、`0x08007911`。

本批仍需目标板验收，未实机通过前不得标记完成。断开功率级时检查：

- `at32_main_failure == 0`、`m_init_done == true`、`at32_main_adc_status == 0xFF`；
- `at32_main_adc_clock == 72000000`、`at32_main_adc_fault == 0`、
  `at32_main_adc_error_count == 0`；
- `at32_main_adc_dma_count` 持续快速增加，正常约 24,000 次/秒；约 10 秒不停止；
  `at32_main_adc_tmr2_count` 是主循环对同步计数器的瞬时快照，通常处于 0..12000，不要求每次刷新都变化；
- `at32_main_adc_vref` 必须非零且小于 4096，典型 3.3 V VDDA 下通常在约 1500 附近，但不把
  典型值作为硬编码通过条件；
- 展开 `ADC_Value[0]` 到 `ADC_Value[11]`，全部必须位于 0..4095；内部 Vref 必须在索引 9；
- `at32_adc_dma_error_count`、`at32_adc1_overflow_count`、`at32_adc2_overflow_count`、
  `at32_adc3_overflow_count`、`at32_adc_fault_latched` 均为 0；
- 原 PWM/USB/CAN/USART3/TMR5/OS 探针无回归，六路 PWM 频率、占空比和死区不应因本批改变。

目标板已经完成本批验收。用户报告：`at32_main_adc_status=0xFF`、ADC 时钟 72 MHz、
`at32_main_adc_fault=0`、`at32_main_adc_error_count=0`，DMA error、ADC1/2/3 overflow 和
`at32_adc_fault_latched` 全部为 0；其余已验收模块没有回归。本批标记为完成。

## 16. 批次 E-2 实施记录：原 VESC USB/packet/commands 调用链（2026-08-21）

本批按“修改原模块，不建立平行上层实现”的规则收敛通信架构：

- `comm/comm_usb_at32.c` 已退出 `CSRC`，不再创建原始回显线程；文件暂留作已验证寄存器流程参考，
  后续不再增加功能；
- 直接把 AT32 OTGFS1 时钟、PA11/PA12 MUX10、官方 CDC middleware 和 `Vector14C` 中断接入
  原 `comm_usb_serial.c`；
- 保留原 `SDU1` 流对象语义，因此原 `comm_usb.c` 继续调用 `chSequentialStreamRead()` 和
  `SDU1.vmt->writet()`，没有新增另一套 VESC USB 读写 API；
- 原 `comm_usb.c` 的两个线程、环形缓冲、`packet_process_byte()`、发送互斥和 100 ms 超时策略
  已进入活动镜像；仅移除 STM32F405 专属 `.ram4` 线程栈段属性，改放 AT32 普通 SRAM；
- 原 `commands_init()` 和 `commands_process_packet()` 已恢复。当前只开放依赖已完整的
  `COMM_FW_VERSION`、`COMM_FW_INFO` 和 `COMM_ALIVE`，其他命令记录后拒绝，不返回伪造的电机、
  ADC 或配置信息；
- USART3 的原有 packet 回调也改为进入同一个 `commands_process_packet()`，USB 与 UART 不再各自
  维护一套命令解释器；
- `conf_general.h` 的核心时钟改为 288 MHz，唯一 ID 地址改为 AT32F435 官方 UID1 起始地址
  `0x1FFFF7E8`；固件版本响应返回真实 12 字节 AT32 UID；
- `hwconf/hw.h` 的设备头由 STM32 改为 AT32；固定构建明确指定唯一板级 `72_240DHP`，不增加
  STM32/AT32 选择变量。

本批首次修改前已经新增并核对以下原件备份：`conf_general.h`、`hwconf/hw.h`、
`comm/comm_usb_serial.c/.h`、`comm/comm_usb.c`、`comm/commands.c`。备份均位于
`documentation/reference/stm32f405/<原相对路径>`，后续不得覆盖。

干净构建通过且无警告：链接器报告 Flash 52,860 B、RAM0 27 KiB；`size` 报告
text=51,593、data=1,260、bss=26,932（data+bss=28,192 B）。符号与对象审计确认
`comm_usb_init()`、`comm_usb_serial_init()`、
`commands_init()`、`commands_process_packet()` 和 `Vector14C` 来自原 VESC 文件及 AT32 底层；
活动对象包含 `comm_usb.o`、`comm_usb_serial.o`、`commands.o`，不包含 `comm_usb_at32.o`。

本批只宣称“VESC Tool 传输建立并能识别固件”，不宣称所有 VESC Tool 页面已经可用。
`COMM_GET_VALUES`、电机控制和配置读写必须等待 `mc_interface`、`conf_general`、Flash/EEPROM 和
完整安全链进入主线后，再从原 `commands.c` 备份逐组恢复。

目标板验收项目：

- 上电运行约 10 秒：`at32_main_failure==0`、`m_init_done==true`、
  `at32_main_usb_status==0xFF`、`at32_usb_init_ok==1`；
- 插入 USB 后：`at32_usb_connection_state==3`、`at32_usb_configured_count>=1`，
  `at32_usb_irq_count` 持续增加；
- 在 VESC Tool 选择对应 COM 口连接，应识别固件 `6.06`、硬件名 `72_240_DHP`；此时
  `at32_commands_fw_version_requests`、`at32_commands_packets_received`、`at32_usb_rx_bytes`、
  `at32_usb_tx_bytes`、RX/TX packet 计数均应增加；
- `at32_usb_stream_timeouts==0`。正常单次握手下 `at32_usb_tx_busy_count` 应为 0；若调试暂停过
  USB 中断，该 busy 计数可能增加，但恢复运行后不得继续快速增长；
- VESC Tool 继续请求尚未恢复的 values/config 命令时，`at32_commands_unsupported_packets`
  可以增加，这是当前阶段的预期安全拒绝，不应引起 failure 或停机；
- 拔出再插入 USB，configured count 应再次增加，VESC Tool 能重新识别；主心跳、ADC/DMA、
  PWM、CAN 回环、USART3 和 TMR5 不得停止或出现新的错误计数。

## 17. 批次 F-1 实施记录：原 FOC 主线与 VESC Tool 核心页面（2026-08-21）

本批开始以“完整 VESC 主线”为目标，不再以 `at32_main_*`、failure、heartbeat
等 bring-up 变量作为常规验收项。第 12–16 章保留的探针项目只是历史记录。

已完成：

- 原 `motor/mcpwm_foc.c` 直接使用 AT32 TMR1/TMR2、ADC1/2/3、DMA1 channel 1
  和对应中断；临时 `mcpwm_foc_at32.c` 不再进入 `CSRC`；
- 原 `motor/mc_interface.c` 在固定 `72_240DHP` 目标上收敛为单电机 FOC，
  所有当前可达控制、采样、故障停机和状态查询均调用原 `mcpwm_foc_*`；
- 原 `main.c` 恢复 mempools/events/timer/GPIO/motor/commands/USB/appconf/timeout 的主顺序；
- 原 `applications/app.c` 已管理默认 appconf 和运行时 appconf；PPM、ADC app、
  NRF、IMU 等外设后端仍保留在原函数中，未移植前不启动；
- `commands.c` 已恢复 firmware info、values/selective values、motor config 读取、
  app config 读取与 `NO_STORE` RAM 更新、duty/current/brake/RPM/position/handbrake、
  sample print 和 terminal；持久 app config 命令不返回虚假成功应答；
- `terminal.c` 的常用系统、FOC、内存、线程、采样和故障命令已可达；
  BLDC 或依赖 Flash 的检测命令明确说明未启用，不伪造检测结果；
- 原 BMS 限流函数、shutdown 计时器已进入链接；AT32 WDT 替代 STM32 IWDG；
- 新增 `hwconf/72_240DHP/board_at32f435.c` 仅是 ChibiOS 平台边界文件，
  用唯一 basename 避免 GNU make 把旧 `hwconf/board.c` 错编译为 `board.o`。

本批当时仍禁止配置擦写；该限制已由第 18 章的 AT32 EEPROM/链接布局批次解除。

从零构建已通过，无编译警告和未解析符号；随后持久 appconf 失败语义修正的
增量构建同样通过。最终 Flash 133,056 B，RAM0 36,836 B，RAM4 20,000 B；`size` 为
text 131,788 B、data 1,264 B、bss 56,120 B。map 中存在
`mcpwm_foc.o`、`mc_interface.o`、`commands.o`、`app.o`、`board_at32f435.o`，不存在
`mcpwm.o`、`mcpwm_foc_at32.o`、`comm_usb_at32.o`、`hwconf/board.c` 或 `stm32_clock_init`。

本批实机验收已经完成：VESC Tool 连接、实时数据、motor/app 配置读取、Terminal 常用命令、
USB 重连和此前的基础通信测试均通过。核心板仍未连接功率级。

## 18. 批次 F-2 实施记录：AT32 Flash/RAM 布局与持久配置（2026-08-24）

本批采用以下固定物理事实和逻辑兼容原则：

- AT32F435RGT7 为 1 MiB Flash，Bank1=`0x08000000..0x0807FFFF`、
  Bank2=`0x08080000..0x080FFFFF`，物理 sector 为 2 KiB；
- 保持 VESC EEPROM A/B 的逻辑地址 `0x08004000`/`0x08008000` 和各 16 KiB 大小；
  `driver/eeprom.c` 擦除一个逻辑页时按地址连续擦除 8 个 AT32 sector，不保留任何
  `FLASH_Sector_n` 或 STM32 电压范围参数；
- 当前 `NB_OF_VAR=1740`，换页时的完整有效记录约占 6960 B，明显小于单个 16 KiB
  逻辑页，保留了足够的追加写入和换页空间；
- 保持 New App=`0x08080000`、QML=`0x080A0000`、Lisp=`0x080C0000`、
  Bootloader=`0x080E0000`，但 OTA/Bootloader 擦写尚未开放；
- 保持出厂 EOPB0 的 384 KiB SRAM + 256 KiB Zero-Wait Flash，不写 option bytes；
- 固定 64 KiB SRAM1 只通过 `0x10000000` 别名承载 `.ram4` 62 KiB 和 `.libif` 2 KiB；
  普通 SRAM 从 SRAM2 `0x20010000` 开始，长度 320 KiB；禁止再把 SRAM1 的
  `0x20000000` 别名当成独立内存；
- main/process stack、`.data/.bss`、heap、`ADC_Value[]` 和 DMA 缓冲均位于 SRAM2；
  `.ram4/.libif` 保持 `NOLOAD`，startup 只复制 `.data`、清零 `.bss`；
- linker 明确建立 `.text_fast`，当前把已迁移的 `mcpwm_foc.o`、`mc_interface.o`、
  `foc_math.o`、`encoder.o` 和 `digital_filter.o` 放入 Zero-Wait 区。后续只根据 DWT
  周期和 ISR jitter 实测继续细化，不修改 EOPB0。

原 `conf_general.c` 和 `driver/eeprom.c` 已直接改用 AT32 Flash 库；没有新增平行配置模块。
`main.c` 已按原顺序执行 `conf_general_init()`，motor/app 配置读取失败或 CRC 错误时仍走原
VESC 默认值恢复逻辑。`COMM_SET_MCCONF`、`COMM_SET_APPCONF` 和
`COMM_SET_APPCONF_NO_STORE` 已恢复；持久写入失败时不发送成功 ACK。Motor 配置写入前强制
FOC 并应用 `72_240DHP` 硬件上下限，防止上位机写入越过板级额定范围。

清洁构建无警告、无未解析符号。链接器报告：`flash_vectors=9750 B`、
`flash_fast=41972 B`、`flash_main=88216 B`、`ram0=40316 B`、`ram4=20528 B`；
EEPROM A/B 和 CRC metadata 区没有任何链接内容。符号审计确认 `g_backup=0x10000000`、
main/process stack 从 `0x20010000` 开始、`ADC_Value=0x20013924`，且活动镜像不包含
STM32 StdPeriph/Flash 符号。

本批实机验收必须分层进行：

1. 仅加载 `vesc_at32f435.elf`，不要用会整片擦除的下载设置判断配置保持性；首次启动会格式化
   EEPROM 页，这是预期行为；
2. 确认 VESC Tool 仍能连接、读取实时数据和配置，USB 可拔插重连；
3. 先只修改一个无功率风险且容易识别的 app 参数（例如 controller ID），执行写入后只按复位，
   不重新下载固件；再次连接后参数必须保持；
4. 将该参数改回原值并再次复位，验证第二次写入同样保持；
5. 再修改一个不触发电机的 motor 参数，保存、复位、回读；核心板无功率级时禁止发送 duty、
   current、RPM、position 或检测命令；
6. 连续执行多次不同配置写入并复位，观察不能出现连接丢失、回默认值或 Flash 写失败提示。

两页换页、写入中断电和坏 CRC 注入属于后续破坏性/耐久测试，需先增加可控测试入口，不能通过
调试器随意改写整片 Flash。`flash_helper.c` 的 OTA、Bootloader、固件 CRC 和 package NVM
仍是下一批任务，本批不宣称它们已经可用。

## 19. FOC 变开关频率开关与电机参数测量保护（2026-08-24）

实机已经确认电机能够旋转且通信正常。针对电阻、电感测量声音与预期不一致的问题，检查发现原
变频调度虽然在 `m_is_measurement` 置位时停止计算新目标，但没有清除测量前遗留的
`m_fsw_target`；PWM 更新路径仍可能继续应用这个旧目标，因而测量期间并未真正固定在
`foc_f_zv`。

本批直接修改原 `motor/mcpwm_foc.c`，没有增加平行电机控制文件：

- 新增编译宏 `VAR_FSW`，默认值为 `0`；仅允许取 `0` 或 `1`；
- `VAR_FSW=0` 时完全不编译转速调度状态和调度算法，`m_var_f_sw_freq` 始终跟随当前
  `conf_now->foc_f_zv`，PWM TOP、控制周期 `dt` 和延时补偿使用同一实际频率；
- `VAR_FSW=1` 时保留现有阶梯变频算法；进入电阻、电感、编码器、Hall 等检测流程后立即清除
  `m_fsw_target` 并恢复 `foc_f_zv`，定时器最终更新处也再次用 `m_is_measurement` 阻止旧目标生效；
- 初始化和配置切换时同步重置变频滤波、目标及 `m_var_f_sw_freq`，避免跨配置继承旧频率；
- 默认关闭和用 `build_args=-DVAR_FSW=1` 临时启用的两套配置均已完成从零编译。正式烧录产物
  必须再次使用默认构建生成，不能保留临时启用版本。

实机验收重点：默认 `VAR_FSW=0` 下连续执行三次电阻/电感测量，比较声音、测量结果及重复性；
测量期间应满足 `m_var_f_sw_freq == motor->m_conf->foc_f_zv`，且
`TMR1->pr == SYSTEM_CORE_CLOCK / (uint32_t)m_var_f_sw_freq`。同时复测空载转动、USB/CAN 通信和
故障停机。若声音仍异常，再记录电阻与电感各自的配置频率、`TMR1->pr`、HFI duty、采样电流峰值
和故障码，继续排查 AT32 的 HFI/ADC 采样时序；不能仅凭声音修改测量算法。
