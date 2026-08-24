/*
	Vehicle State Machine for Electric Vehicle Controller
	
	Features:
	- Gear management: P(parking), D1(50%), D2(75%), D3(100%)
	- Anti-theft: DC lock via handbrake current (33.3% of max)
	- Cruise control: PID speed loop at current speed
	- Brake pin integration with app_adc
	
	Pin assignments:
	- PB0: P gear button (active low, input pullup)
	- PA4: Gear up button (active low, input pullup)
	- PA7: Gear down button (active low, input pullup)
	- PC5: Anti-theft signal (active low, input pullup)
	- PB9: Cruise control button (active low, input pullup)
	- PB4: Brake input (active low, regenerative braking with ramp)
*/

#ifndef APP_VEHICLE_FSM_H_
#define APP_VEHICLE_FSM_H_

#include <stdbool.h>
#include <stdint.h>

// ============================================================================
// Gear Definitions
// ============================================================================

typedef enum {
	GEAR_PARKING = 0,   // P档 - 油门禁用
	GEAR_REVERSE,       // R档 - 倒车
	GEAR_DRIVE_1,       // D1 - 低速档 50%
	GEAR_DRIVE_2,       // D2 - 中速档 75%
	GEAR_DRIVE_3        // D3 - 高速档 100%
} vehicle_gear_t;

// ============================================================================
// Vehicle State
// ============================================================================

typedef enum {
	VEHICLE_STATE_PARKING = 0,   // P档锁定，油门无效
	VEHICLE_STATE_DRIVE,         // 正常行驶
	VEHICLE_STATE_REVERSE,       // 倒车模式
	VEHICLE_STATE_CRUISE,        // 巡航模式
	VEHICLE_STATE_ANTITHEFT      // 防盗锁定（最高优先级）
} vehicle_state_t;

// ============================================================================
// Public Functions
// ============================================================================

void app_vehicle_fsm_start(void);
void app_vehicle_fsm_stop(void);
bool app_vehicle_fsm_is_running(void);

// State query functions (for RS485 meter and other modules)
vehicle_gear_t app_vehicle_fsm_get_gear(void);
vehicle_state_t app_vehicle_fsm_get_state(void);
bool app_vehicle_fsm_is_output_allowed(void);
bool app_vehicle_fsm_is_cruise_active(void);
float app_vehicle_fsm_get_cruise_speed(void);
bool app_vehicle_fsm_is_antitheft_active(void);
float app_vehicle_fsm_get_current_scale(void);  // Gear-based current scale: D1=0.5, D2=0.75, D3=1.0
float app_vehicle_fsm_get_erpm_limit(void);      // Gear-based ERPM limit (0 = no limit)
bool app_vehicle_fsm_is_reverse(void);           // True when in reverse gear
bool app_vehicle_fsm_get_brake_state(void);     // True while brake is active or still ramping down

#endif /* APP_VEHICLE_FSM_H_ */
