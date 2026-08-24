/*
	Vehicle State Machine Implementation
	
	Controls gear shifting, anti-theft, cruise control for electric vehicle.
	Works alongside app_adc (throttle) and app_rs485_meter (display).
	
	Priority order (highest first):
	1. Anti-theft (PC5 low) - DC lock with 33.3% handbrake current
	2. P gear - throttle disabled completely
	3. Cruise control - PID speed loop
	4. Normal drive - throttle via app_adc with gear-based current limiting
*/

#include "app_vehicle_fsm.h"
#include "app.h"
#include "ch.h"
#include "hal.h"
#include "mc_interface.h"
#include "utils_math.h"
#include "timeout.h"
#include "hw.h"
#include <math.h>

// ============================================================================
// Pin Configuration
// ============================================================================

#define PIN_P_GEAR_PORT         GPIOB
#define PIN_P_GEAR_PIN          0

#define PIN_GEAR_UP_PORT        GPIOA
#define PIN_GEAR_UP_PIN         4

#define PIN_GEAR_DOWN_PORT      GPIOA
#define PIN_GEAR_DOWN_PIN       7

#define PIN_ANTITHEFT_PORT      GPIOC
#define PIN_ANTITHEFT_PIN       5

#define PIN_CRUISE_PORT         GPIOB
#define PIN_CRUISE_PIN          9

#define PIN_BRAKE_PORT          GPIOB
#define PIN_BRAKE_PIN           4

// ============================================================================
// Configuration Constants
// ============================================================================

#define FSM_UPDATE_HZ           100     // 100Hz update rate (10ms)
#define DEBOUNCE_MS             50      // Button debounce time
#define DEBOUNCE_TICKS          (DEBOUNCE_MS * FSM_UPDATE_HZ / 1000)

// Brake ramp times (seconds)
#define BRAKE_RAMP_TIME_APPLY   0.1f    // 100ms to apply full brake
#define BRAKE_RAMP_TIME_RELEASE 0.1f    // 100ms to release brake

// Minimum ERPM to actually send brake current (below this, interlock only)
#define BRAKE_MIN_ERPM          200.0f

// Gear current scale factors
#define GEAR_D1_SCALE           0.75f   // D1: 75% current
#define GEAR_D2_SCALE           0.80f   // D2: 80% current
#define GEAR_D3_SCALE           1.00f   // D3: 100% current
#define GEAR_REVERSE_SCALE      0.30f   // R: 30% current

// Gear ERPM limits (0 = no limit, uses config l_max_erpm)
#define GEAR_D1_MAX_ERPM        6900.0f // D1: max 6900 ERPM
#define GEAR_D2_MAX_ERPM        13800.0f // D2: max 13800 ERPM
#define GEAR_D3_MAX_ERPM        0.0f    // D3: no limit
#define GEAR_REVERSE_MAX_ERPM   1500.0f // R: max 1500 ERPM

// ERPM limit fade-out start ratio (current starts decreasing at this fraction of limit)
#define ERPM_LIMIT_START_RATIO  0.9f

// Anti-theft handbrake current ratio
#define ANTITHEFT_HANDBRAKE_RATIO  0.333f  // 33.3% of max current

// Cruise control throttle change threshold to cancel
#define CRUISE_CANCEL_THROTTLE_DELTA  0.05f

// Long-press duration for reverse mode (seconds)
#define REVERSE_LONG_PRESS_TIME 2.0f
#define REVERSE_LONG_PRESS_TICKS ((uint16_t)(REVERSE_LONG_PRESS_TIME * FSM_UPDATE_HZ))

// ============================================================================
// Button Debouncer
// ============================================================================

typedef struct {
	bool raw;          // Current raw reading
	bool stable;       // Debounced stable state
	bool pressed;      // Rising edge (just pressed)
	bool released;     // Falling edge (just released)
	uint8_t counter;   // Debounce counter
} button_t;

static void button_update(button_t *btn, bool reading) {
	if (reading != btn->raw) {
		btn->raw = reading;
		btn->counter = 0;
	} else if (btn->counter < DEBOUNCE_TICKS) {
		btn->counter++;
	}

	btn->pressed = false;
	btn->released = false;

	if (btn->counter >= DEBOUNCE_TICKS) {
		if (btn->raw && !btn->stable) {
			btn->pressed = true;   // Rising edge: just pressed
		} else if (!btn->raw && btn->stable) {
			btn->released = true;  // Falling edge: just released
		}
		btn->stable = btn->raw;
	}
}

// ============================================================================
// Private Variables
// ============================================================================

static THD_WORKING_AREA(fsm_thread_wa, 1024);
static THD_FUNCTION(fsm_thread, arg);

static volatile bool stop_now = true;
static volatile bool is_running = false;

// State
static volatile vehicle_gear_t current_gear = GEAR_PARKING;
static volatile vehicle_state_t current_state = VEHICLE_STATE_PARKING;

// Cruise control
static volatile bool cruise_active = false;
static volatile float cruise_rpm = 0.0f;
static volatile float cruise_throttle_at_engage = 0.0f;

// Anti-theft
static volatile bool antitheft_active = false;

// Independent gear-based current scale (NOT touching mcconf->l_current_max_scale)
// This is applied by app_adc before sending current commands.
static volatile float gear_current_scale = 0.50f;  // Start in D1

// Gear-based ERPM limit (0 = no FSM limit, use config value)
static volatile float gear_erpm_limit = GEAR_D1_MAX_ERPM;

// Reverse mode
static volatile bool reverse_active = false;
static uint16_t cruise_hold_counter = 0;  // Counts how long cruise button is held

// Brake state
static volatile bool brake_active = false;
static float brake_regen_current = 0.0f;  // Ramped brake current (not volatile, only used in FSM thread)
static bool brake_was_braking = false;     // True while brake commands are being sent

// Buttons
static button_t btn_p_gear = {0};
static button_t btn_gear_up = {0};
static button_t btn_gear_down = {0};
static button_t btn_cruise = {0};
static button_t btn_antitheft = {0};

// ============================================================================
// Private Function Prototypes
// ============================================================================

static void fsm_apply_gear_limits(void);
static void fsm_enter_parking(void);
static void fsm_exit_parking(void);
static void fsm_engage_cruise(void);
static void fsm_cancel_cruise(void);

// ============================================================================
// Public Functions
// ============================================================================

void app_vehicle_fsm_start(void) {
	if (is_running) {
		return;
	}

	// Configure all button pins as input with pull-up
	// This will override any previous configuration (SPI, CAN, etc.)
	palSetPadMode(PIN_P_GEAR_PORT, PIN_P_GEAR_PIN, PAL_MODE_INPUT_PULLUP);
	palSetPadMode(PIN_GEAR_UP_PORT, PIN_GEAR_UP_PIN, PAL_MODE_INPUT_PULLUP);
	palSetPadMode(PIN_GEAR_DOWN_PORT, PIN_GEAR_DOWN_PIN, PAL_MODE_INPUT_PULLUP);
	palSetPadMode(PIN_ANTITHEFT_PORT, PIN_ANTITHEFT_PIN, PAL_MODE_INPUT_PULLUP);
	palSetPadMode(PIN_CRUISE_PORT, PIN_CRUISE_PIN, PAL_MODE_INPUT_PULLUP);
	palSetPadMode(PIN_BRAKE_PORT, PIN_BRAKE_PIN, PAL_MODE_INPUT_PULLUP);

	// Start in P gear with D1 current limit
	current_gear = GEAR_PARKING;
	current_state = VEHICLE_STATE_PARKING;
	gear_current_scale = GEAR_D1_SCALE;
	cruise_active = false;
	antitheft_active = false;
	app_disable_output(-1);  // Disable throttle output in P gear

	// Lock motor: reject all motor commands, keep PWM off
	mc_interface_release_motor();
	mc_interface_lock();

	stop_now = false;
	chThdCreateStatic(fsm_thread_wa, sizeof(fsm_thread_wa),
			NORMALPRIO, fsm_thread, NULL);
}

void app_vehicle_fsm_stop(void) {
	stop_now = true;
	while (is_running) {
		chThdSleepMilliseconds(1);
	}

	gear_current_scale = 1.0f;
	mc_interface_unlock();
	app_disable_output(0);
}

bool app_vehicle_fsm_is_running(void) {
	return is_running;
}

vehicle_gear_t app_vehicle_fsm_get_gear(void) {
	return current_gear;
}

vehicle_state_t app_vehicle_fsm_get_state(void) {
	return current_state;
}

bool app_vehicle_fsm_is_output_allowed(void) {
	return (current_state != VEHICLE_STATE_PARKING &&
	        current_state != VEHICLE_STATE_ANTITHEFT);
}

bool app_vehicle_fsm_is_cruise_active(void) {
	return cruise_active;
}

float app_vehicle_fsm_get_cruise_speed(void) {
	return cruise_rpm;
}

bool app_vehicle_fsm_is_antitheft_active(void) {
	return antitheft_active;
}

float app_vehicle_fsm_get_current_scale(void) {
	return gear_current_scale;
}

float app_vehicle_fsm_get_erpm_limit(void) {
	return gear_erpm_limit;
}

bool app_vehicle_fsm_is_reverse(void) {
	return reverse_active;
}

bool app_vehicle_fsm_get_brake_state(void) {
	return brake_active || brake_was_braking;
}

// ============================================================================
// Private Functions
// ============================================================================

static void fsm_apply_gear_limits(void) {
	switch (current_gear) {
	case GEAR_REVERSE:
		gear_current_scale = GEAR_REVERSE_SCALE;
		gear_erpm_limit = GEAR_REVERSE_MAX_ERPM;
		break;
	case GEAR_DRIVE_1:
		gear_current_scale = GEAR_D1_SCALE;
		gear_erpm_limit = GEAR_D1_MAX_ERPM;
		break;
	case GEAR_DRIVE_2:
		gear_current_scale = GEAR_D2_SCALE;
		gear_erpm_limit = GEAR_D2_MAX_ERPM;
		break;
	case GEAR_DRIVE_3:
		gear_current_scale = GEAR_D3_SCALE;
		gear_erpm_limit = GEAR_D3_MAX_ERPM;
		break;
	default:
		gear_current_scale = GEAR_D1_SCALE;
		gear_erpm_limit = GEAR_D1_MAX_ERPM;
		break;
	}
}

static void fsm_enter_parking(void) {
	current_gear = GEAR_PARKING;
	current_state = VEHICLE_STATE_PARKING;

	// Exit reverse if active
	reverse_active = false;

	// Cancel cruise if active
	if (cruise_active) {
		fsm_cancel_cruise();
	}

	// Disable throttle output (app_adc will skip control commands)
	app_disable_output(-1);

	// Release motor (shuts down PWM completely) then lock to reject
	// ALL subsequent motor commands. This ensures no current flows
	// and no PWM is active in P gear.
	mc_interface_release_motor();
	mc_interface_lock();
}

static void fsm_exit_parking(void) {
	current_state = VEHICLE_STATE_DRIVE;

	// Keep whatever gear was selected (user can shift in P gear)
	// If still GEAR_PARKING, default to D1
	if (current_gear == GEAR_PARKING) {
		current_gear = GEAR_DRIVE_1;
	}

	// Unlock motor so commands are accepted again
	mc_interface_unlock();

	// Re-enable throttle output
	app_disable_output(0);

	// Apply current gear's limits
	fsm_apply_gear_limits();
}

static void fsm_engage_cruise(void) {
	float rpm = mc_interface_get_rpm();

	// Only engage cruise if vehicle is moving at reasonable speed
	if (fabsf(rpm) < 500.0f) {
		return;
	}

	cruise_active = true;
	cruise_rpm = rpm;
	cruise_throttle_at_engage = app_adc_get_decoded_level();
	current_state = VEHICLE_STATE_CRUISE;
}

static void fsm_cancel_cruise(void) {
	cruise_active = false;
	cruise_rpm = 0.0f;

	if (current_state == VEHICLE_STATE_CRUISE) {
		current_state = VEHICLE_STATE_DRIVE;
	}
}

// ============================================================================
// Main Thread
// ============================================================================

static THD_FUNCTION(fsm_thread, arg) {
	(void)arg;

	chRegSetThreadName("VehicleFSM");
	is_running = true;

	systime_t sleep_time = CH_CFG_ST_FREQUENCY / FSM_UPDATE_HZ;
	if (sleep_time == 0) sleep_time = 1;

	while (!stop_now) {
		chThdSleep(sleep_time);

		// ================================================================
		// 1. Read all buttons (active low → invert)
		// ================================================================
		button_update(&btn_p_gear,    !palReadPad(PIN_P_GEAR_PORT, PIN_P_GEAR_PIN));
		button_update(&btn_gear_up,   !palReadPad(PIN_GEAR_UP_PORT, PIN_GEAR_UP_PIN));
		button_update(&btn_gear_down, !palReadPad(PIN_GEAR_DOWN_PORT, PIN_GEAR_DOWN_PIN));
		button_update(&btn_antitheft, !palReadPad(PIN_ANTITHEFT_PORT, PIN_ANTITHEFT_PIN));
		button_update(&btn_cruise,    !palReadPad(PIN_CRUISE_PORT, PIN_CRUISE_PIN));

		// ================================================================
		// 1.5 Brake handling (HIGHEST PRIORITY - works in ALL states)
		//     PB4 active low → regenerative braking with ramp
		//     Both apply and release are ramped to prevent current spikes
		// ================================================================
		{
			bool brake_pin_now = !palReadPad(PIN_BRAKE_PORT, PIN_BRAKE_PIN);
			brake_active = brake_pin_now;

			const volatile mc_configuration *mcconf_brk = mc_interface_get_configuration();
			float dt = (float)sleep_time / (float)CH_CFG_ST_FREQUENCY;

			if (brake_pin_now) {
				// Applying brake: ramp towards l_current_min (negative = regen)
				float brake_target = mcconf_brk->l_current_min;
				float brake_ramp_step = fabsf(brake_target) * (dt / BRAKE_RAMP_TIME_APPLY);
				utils_step_towards(&brake_regen_current, brake_target, brake_ramp_step);
			} else {
				// Releasing brake: ramp towards 0
				// Use the current brake value to calculate step size (target is 0)
				if (fabsf(brake_regen_current) > 0.01f) {
					float brake_ramp_step = fabsf(mcconf_brk->l_current_min) * (dt / BRAKE_RAMP_TIME_RELEASE);
					utils_step_towards(&brake_regen_current, 0.0f, brake_ramp_step);
				} else {
					brake_regen_current = 0.0f;
				}
			}

			// Send brake current command while ramping (both apply AND release)
			if (fabsf(brake_regen_current) > 0.01f) {
				// Always maintain interlock (block throttle/cruise)
				brake_was_braking = true;

				// Cancel cruise if braking
				if (cruise_active) {
					fsm_cancel_cruise();
				}

				// Only send brake current if ERPM is above threshold,
				// otherwise just hold the interlock without energizing motor
				if (fabsf(mc_interface_get_rpm()) >= BRAKE_MIN_ERPM) {
					mc_interface_lock_override_once();
					mc_interface_set_brake_current(fabsf(brake_regen_current));
					timeout_reset();
				}
			} else if (brake_was_braking) {
				// Ramp finished and pin released: stop sending brake commands
				brake_was_braking = false;
				mc_interface_lock_override_once();
				mc_interface_release_motor();
			}
		}

		// ================================================================
		// 2. Anti-theft check (HIGHEST PRIORITY)
		//    PC5 low = anti-theft active → handbrake DC lock
		// ================================================================
		if (btn_antitheft.stable) {
			if (!antitheft_active) {
				antitheft_active = true;
				current_state = VEHICLE_STATE_ANTITHEFT;

				// Cancel cruise
				if (cruise_active) {
					fsm_cancel_cruise();
				}

				// Disable normal throttle
				app_disable_output(-1);
			}

			// Apply handbrake: 33.3% of l_current_max
			// Use lock_override_once to bypass the P-gear motor lock
			const volatile mc_configuration *mcconf = mc_interface_get_configuration();
			float hb_current = mcconf->l_current_max * ANTITHEFT_HANDBRAKE_RATIO;
			mc_interface_lock_override_once();
			mc_interface_set_handbrake(hb_current);

			// Skip all other processing while anti-theft is active
			continue;
		} else {
			if (antitheft_active) {
				// Anti-theft just deactivated
				antitheft_active = false;

				// Unlock first so release_motor inside fsm_enter_parking works
				mc_interface_unlock();
				mc_interface_release_motor();

				// Return to parking state (will re-lock motor)
				fsm_enter_parking();
			}
		}

		// ================================================================
		// 3. Gear shifting (works in ALL states, including P gear)
		//    In P gear, gear changes take effect when exiting P.
		// ================================================================
		if (btn_gear_up.pressed && !reverse_active) {
			// Cancel cruise on gear change
			if (cruise_active) {
				fsm_cancel_cruise();
			}

			switch (current_gear) {
			case GEAR_PARKING:
				current_gear = GEAR_DRIVE_1;  // P → D1
				break;
			case GEAR_DRIVE_1:
				current_gear = GEAR_DRIVE_2;
				break;
			case GEAR_DRIVE_2:
				current_gear = GEAR_DRIVE_3;
				break;
			default:
				break;
			}
			fsm_apply_gear_limits();
		}

		if (btn_gear_down.pressed && !reverse_active) {
			// Cancel cruise on gear change
			if (cruise_active) {
				fsm_cancel_cruise();
			}

			switch (current_gear) {
			case GEAR_DRIVE_3:
				current_gear = GEAR_DRIVE_2;
				break;
			case GEAR_DRIVE_2:
				current_gear = GEAR_DRIVE_1;
				break;
			case GEAR_PARKING:
				current_gear = GEAR_DRIVE_1;  // P → D1
				break;
			default:
				break;
			}
			fsm_apply_gear_limits();
		}

		// ================================================================
		// 4. P gear button handling
		//    Toggle: if driving → enter P; if P → exit to current gear
		// ================================================================
		if (btn_p_gear.pressed) {
			if (current_state == VEHICLE_STATE_PARKING) {
				// Exit parking → current gear (D1/D2/D3)
				fsm_exit_parking();
			} else {
				// Enter parking from any drive state
				fsm_enter_parking();
			}
		}

		// Also allow brake pin to unlock P gear
		if (current_state == VEHICLE_STATE_PARKING && brake_active) {
			fsm_exit_parking();
		}

		// ================================================================
		// 5. Cruise control / Reverse mode
		//    Short press: toggle cruise control
		//    Long press (2s): toggle reverse mode (only from standstill)
		// ================================================================

		// Track how long cruise button is held
		if (btn_cruise.stable) {
			if (cruise_hold_counter < REVERSE_LONG_PRESS_TICKS + 1) {
				cruise_hold_counter++;
			}
		} else {
			cruise_hold_counter = 0;
		}

		// Long press detected: toggle reverse mode
		if (cruise_hold_counter == REVERSE_LONG_PRESS_TICKS) {
			if (reverse_active) {
				// Exit reverse → back to D1
				reverse_active = false;
				current_gear = GEAR_DRIVE_1;
				current_state = VEHICLE_STATE_DRIVE;
				fsm_apply_gear_limits();
			} else if (current_state == VEHICLE_STATE_DRIVE &&
					   fabsf(mc_interface_get_rpm()) < 500.0f) {
				// Enter reverse only at standstill
				reverse_active = true;
				current_gear = GEAR_REVERSE;
				current_state = VEHICLE_STATE_REVERSE;
				fsm_apply_gear_limits();

				// Cancel cruise if active
				if (cruise_active) {
					fsm_cancel_cruise();
				}
			}
			// Increment once more so this block doesn't fire again
			cruise_hold_counter++;
		}

		// Short press (released before long-press threshold): cruise toggle
		if (btn_cruise.released && cruise_hold_counter < REVERSE_LONG_PRESS_TICKS) {
			if (reverse_active) {
				// Exit reverse on any short press of cruise button
				reverse_active = false;
				current_gear = GEAR_DRIVE_1;
				current_state = VEHICLE_STATE_DRIVE;
				fsm_apply_gear_limits();
			} else if (cruise_active) {
				// Already cruising → cancel
				fsm_cancel_cruise();
			} else if (current_state == VEHICLE_STATE_DRIVE) {
				// Engage cruise
				fsm_engage_cruise();
			}
		}

		// Cruise active: check cancel conditions and apply PID speed
		if (cruise_active) {
			// Cancel conditions:
			// a) Brake pin - already handled above in brake section

			// b) Throttle increased beyond engage point → cancel cruise
			//    Throttle decrease is OK (rider releasing throttle while cruising)
			float current_throttle = app_adc_get_decoded_level();
			if (current_throttle > cruise_throttle_at_engage + CRUISE_CANCEL_THROTTLE_DELTA) {
				fsm_cancel_cruise();
				continue;
			}

			// c) P gear pressed (handled above)

			// Apply cruise: set PID speed
			mc_interface_set_pid_speed(cruise_rpm);
			timeout_reset();
		}

		// Reverse active: apply reverse direction via negative current
		// (handled in app_adc via app_vehicle_fsm_is_reverse())
	}

	is_running = false;
}
