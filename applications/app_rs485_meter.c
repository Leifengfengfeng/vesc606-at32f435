/*
	RS485 Meter Communication Implementation
	
	This module implements RS485 protocol for electric vehicle dashboard meter.
	Features:
	- Handles initialization queries with fixed responses
	- Provides real-time status (speed, current, gear, temperatures)
	- Reads brake state from app_adc module (PB4 pin detection)
	- Automatically manages RS485 DE/RE direction control
	
	Note: Brake detection is handled by app_adc module. Make sure app_adc
	      is started before using brake functionality.
*/

#include "app_rs485_meter.h"
#include "app_vehicle_fsm.h"
#include "app.h"
#include "ch.h"
#include "hal.h"
#include "hw.h"
#include "mc_interface.h"
#include "utils.h"
#include "at32f435_437_crm.h"
#include "at32f435_437_usart.h"
#include <string.h>
#include <math.h>

// ============================================================================
// Hardware Configuration
// ============================================================================

// UART1 on PB6(TX), PB7(RX)
#define RS485_UART              SD1
#define RS485_TX_PORT           GPIOB
#define RS485_TX_PIN            6
#define RS485_RX_PORT           GPIOB
#define RS485_RX_PIN            7
#define RS485_GPIO_AF           GPIO_MUX_7

// DE/RE control on PB5
#define RS485_DE_PORT           GPIOB
#define RS485_DE_PIN            5

// Buffer sizes
#define RX_BUFFER_SIZE          128
#define TX_BUFFER_SIZE          128

// ============================================================================
// Private Types
// ============================================================================

typedef struct {
	uint8_t data[32];
	uint8_t len;
	uint8_t index;
} RxBuffer;

// ============================================================================
// Private Variables
// ============================================================================

static THD_WORKING_AREA(rs485_thread_wa, 2048);
static THD_FUNCTION(rs485_thread, arg);

static volatile bool thread_is_running = false;
static volatile bool uart_is_running = false;

static SerialConfig uart_cfg = {
	RS485_BAUDRATE,
	0,
	AT32_USART_CTRL2_STOP2_BITS,
	0
};

static RxBuffer rx_buffer;

// Fixed query commands and responses
typedef struct {
	const uint8_t *cmd;
	uint8_t cmd_len;
	const uint8_t *resp;
	uint8_t resp_len;
} QueryPattern;

// Query patterns - complete frame matching
static const uint8_t query1_cmd[] = {0x68, 0x20, 0xDF, 0x68, 0x01, 0x01, 0x34, 0x05, 0x16};
static const uint8_t query1_resp[] = {0x68, 0x20, 0xDF, 0x68, 0x81, 0x01, 0x58, 0xA9, 0x16};

static const uint8_t query2_cmd[] = {0x68, 0x20, 0xDF, 0x68, 0x01, 0x01, 0x35, 0x06, 0x16};
static const uint8_t query2_resp[] = {0x68, 0x20, 0xDF, 0x68, 0x81, 0x10, 0x88, 0x83, 0x78, 0x63, 0x65, 0x8C, 0x65, 0x64, 0x88, 0x83, 0x78, 0x63, 0x65, 0x86, 0x64, 0x63, 0x98, 0x16};

static const uint8_t query3_cmd[] = {0x68, 0x20, 0xDF, 0x68, 0x01, 0x01, 0x37, 0x08, 0x16};
static const uint8_t query3_resp[] = {0x68, 0x20, 0xDF, 0x68, 0x81, 0x01, 0x56, 0xA7, 0x16};

static const uint8_t query4_cmd[] = {0x68, 0x20, 0xDF, 0x68, 0x01, 0x01, 0x36, 0x07, 0x16};
static const uint8_t query4_resp[] = {0x68, 0x20, 0xDF, 0x68, 0x81, 0x10, 0x80, 0x88, 0x83, 0x66, 0x67, 0x7E, 0x65, 0x75, 0x68, 0x64, 0x69, 0x63, 0x63, 0x65, 0x67, 0x67, 0x3E, 0x16};

static const uint8_t config_cmd[] = {0x68, 0x20, 0xDF, 0x68, 0x05, 0x02, 0x37, 0xD4, 0xE1, 0x16};
static const uint8_t config_resp[] = {0x68, 0x20, 0xDF, 0x68, 0x85, 0x01, 0x02, 0x57, 0x16};

static const uint8_t diag_cmd[] = {0x68, 0x20, 0xDF, 0x68, 0x02, 0x02, 0x3F, 0x35, 0x47, 0x16};
static const uint8_t diag_resp[] = {0x68, 0x20, 0xDF, 0x68, 0x82, 0x04, 0x33, 0x33, 0x33, 0x35, 0x23, 0x16};

static const uint8_t status_cmd[] = {0x68, 0x20, 0xDF, 0x68, 0x02, 0x02, 0x38, 0x3B, 0x46, 0x16};

static const QueryPattern query_patterns[] = {
	{query1_cmd, sizeof(query1_cmd), query1_resp, sizeof(query1_resp)},
	{query2_cmd, sizeof(query2_cmd), query2_resp, sizeof(query2_resp)},
	{query3_cmd, sizeof(query3_cmd), query3_resp, sizeof(query3_resp)},
	{query4_cmd, sizeof(query4_cmd), query4_resp, sizeof(query4_resp)},
	{config_cmd, sizeof(config_cmd), config_resp, sizeof(config_resp)},
	{diag_cmd, sizeof(diag_cmd), diag_resp, sizeof(diag_resp)}
};

#define NUM_QUERY_PATTERNS (sizeof(query_patterns) / sizeof(QueryPattern))

// ============================================================================
// Private Function Prototypes
// ============================================================================

static void rs485_de_enable(void);
static void rs485_de_disable(void);
static void send_raw_frame(const uint8_t *data, uint8_t len);
static void send_status_frame(void);
static void process_received_buffer(void);
static uint8_t encode_byte(uint8_t value);

// ============================================================================
// Public Functions
// ============================================================================

void app_rs485_meter_start(void) {
	if (thread_is_running) {
		return;
	}

	// Enable GPIOB clock using standard library function
	crm_periph_clock_enable(CRM_GPIOB_PERIPH_CLOCK, TRUE);
	
	// Configure DE/RE pin as output (initially disabled - receive mode)
	palSetPadMode(RS485_DE_PORT, RS485_DE_PIN, PAL_MODE_OUTPUT_PUSHPULL);
	palClearPad(RS485_DE_PORT, RS485_DE_PIN);

	// Configure UART pins
	palSetPadMode(RS485_TX_PORT, RS485_TX_PIN,
			PAL_MODE_ALTERNATE(RS485_GPIO_AF) | PAL_AT32_PULL_UP);
	palSetPadMode(RS485_RX_PORT, RS485_RX_PIN,
			PAL_MODE_ALTERNATE(RS485_GPIO_AF) | PAL_AT32_PULL_UP);

	// Start UART
	sdStart(&RS485_UART, &uart_cfg);
	uart_is_running = true;

	// Start processing thread
	chThdCreateStatic(rs485_thread_wa, sizeof(rs485_thread_wa),
			NORMALPRIO, rs485_thread, NULL);
	thread_is_running = true;
}

void app_rs485_meter_stop(void) {
	if (!thread_is_running) {
		return;
	}

	thread_is_running = false;
	uart_is_running = false;

	chThdSleepMilliseconds(100);

	sdStop(&RS485_UART);
}

bool app_rs485_meter_is_running(void) {
	return thread_is_running;
}

// ============================================================================
// Private Functions - Hardware Control
// ============================================================================

static void rs485_de_enable(void) {
	// Force set pad mode again to ensure it's configured
	palSetPadMode(RS485_DE_PORT, RS485_DE_PIN, PAL_MODE_OUTPUT_PUSHPULL);
	palSetPad(RS485_DE_PORT, RS485_DE_PIN);
	chThdSleepMicroseconds(50); // Delay for transceiver switching
}

static void rs485_de_disable(void) {
	// Wait for last byte transmission to complete
	while (usart_flag_get(USART1, USART_TDC_FLAG) == RESET) {
	}
	palClearPad(RS485_DE_PORT, RS485_DE_PIN);
}

// ============================================================================
// Private Functions - Protocol Encoding
// ============================================================================

static uint8_t encode_byte(uint8_t value) {
	return value + RS485_DATA_OFFSET;
}

// ============================================================================
// Private Functions - Frame Transmission
// ============================================================================

static void send_raw_frame(const uint8_t *data, uint8_t len) {
	if (!uart_is_running || len == 0) {
		return;
	}
	
	rs485_de_enable();
	
	// Send each byte using TXE flag
	for (uint8_t i = 0; i < len; i++) {
		while (usart_flag_get(USART1, USART_TDBE_FLAG) == RESET) {
		}
		usart_data_transmit(USART1, data[i]);
	}
	
	rs485_de_disable();
}

static void send_status_frame(void) {
	// Dynamic status response based on controller state
	// Frame: 68 20 DF 68 82 0C [12 data bytes] [checksum] 16
	uint8_t frame[20];
	uint8_t idx = 0;
	
	// Frame header
	frame[idx++] = 0x68;
	frame[idx++] = 0x20;
	frame[idx++] = 0xDF;
	frame[idx++] = 0x68;
	frame[idx++] = 0x82;  // Read response
	frame[idx++] = 0x0C;  // 12 bytes data
	
	// Get controller state
	mc_fault_code fault = mc_interface_get_fault();
	bool is_locked = (fault != FAULT_CODE_NONE);
	
	// Get real-time data

	float speed = mc_interface_get_speed();
	float curr_rate = mc_interface_get_tot_current_filtered() / mc_interface_get_configuration()->l_current_max;
	// Get gear from vehicle FSM
	uint8_t gear;
	vehicle_gear_t fsm_gear = app_vehicle_fsm_get_gear();
	switch (fsm_gear) {
	case GEAR_REVERSE:  gear = 0x33; break;  // R = 0
	case GEAR_DRIVE_1:  gear = 0x34; break;  // D1 = 1
	case GEAR_DRIVE_2:  gear = 0x35; break;  // D2 = 2
	case GEAR_DRIVE_3:  gear = 0x36; break;  // D3 = 3
	default:            gear = 0x34; break;
	}
	//68 20 DF 68 82 0C 63 59 6F 34 33 4D 33 33 33 33 33 33 6E 16 
	// Data bytes (example mapping based on user description)
	frame[idx++] = 0x63;  // Fixed byte 0
	frame[idx++] = 0x59;  // Fixed byte 1
	frame[idx++] = 0x6F;  // Fixed byte 2
	frame[idx++] = gear;  // Byte 3: Gear (33=0, 34=1, 35=2, 36=3)
	frame[idx++] = 0x33;  // Byte 4: Voltage (placeholder)
	frame[idx++] = 0x4D;
	frame[idx++] = curr_rate >= 0 ? 0x33 : 0x32;
	frame[idx++] = encode_byte((uint8_t)(127 * curr_rate));  // Byte 5: Current (33 + current)
	frame[idx++] = 0x33;
	frame[idx++] = encode_byte((uint8_t)(8 * speed));  // Byte 6: Speed (33 + rpm/100)

	// Status byte 7: P gear status (0x33=P gear locked, 0x3B=unlocked/driving)
	bool in_parking = (app_vehicle_fsm_get_gear() == GEAR_PARKING);
	frame[idx++] = in_parking ? 0x33 : 0x3B;
	
	// Temperatures (fixed for now)
	frame[idx++] = 0x33;  // Temp 1

	// Calculate checksum: sum from frame[0] to frame[idx-1], then & 0xFF
	uint16_t checksum = 0;
	for (uint8_t i = 0; i < idx; i++) {
		checksum += frame[i];
	}
	frame[idx++] = (uint8_t)(checksum & 0xFF);
	
	// Frame tail
	frame[idx++] = 0x16;
	
	send_raw_frame(frame, idx);
}

// ============================================================================
// Private Functions - Frame Processing
// ============================================================================

static void process_received_buffer(void) {
	// Check for status read command
	if (rx_buffer.len == sizeof(status_cmd) &&
	    memcmp(rx_buffer.data, status_cmd, sizeof(status_cmd)) == 0) {
		send_status_frame();
		return;
	}
	
	// Check against all query patterns
	for (uint8_t i = 0; i < NUM_QUERY_PATTERNS; i++) {
		if (rx_buffer.len == query_patterns[i].cmd_len &&
		    memcmp(rx_buffer.data, query_patterns[i].cmd, query_patterns[i].cmd_len) == 0) {
			// Exact match - send fixed response
			send_raw_frame(query_patterns[i].resp, query_patterns[i].resp_len);
			return;
		}
	}
}

// ============================================================================
// Main Thread
// ============================================================================

static THD_FUNCTION(rs485_thread, arg) {
	(void)arg;
	
	chRegSetThreadName("RS485 Meter");
	
	// Initialize rx buffer
	rx_buffer.len = 0;
	rx_buffer.index = 0;
	
	uint32_t last_rx_time = 0;
	bool frame_skip = false;  // True = current frame is not for us, discard bytes
	
	while (thread_is_running) {
		if (uart_is_running) {
			msg_t result = sdGetTimeout(&RS485_UART, TIME_IMMEDIATE);
			
			if (result != MSG_TIMEOUT) {
				uint8_t byte = (uint8_t)result;
				uint32_t current_time = chVTGetSystemTimeX();
				
				// Reset buffer if timeout (new frame starts)
				if (current_time - last_rx_time > MS2ST(10)) {
					rx_buffer.len = 0;
					rx_buffer.index = 0;
					frame_skip = false;
				}
				last_rx_time = current_time;
				
				// If this frame is not addressed to us, skip all bytes
				// until frame ends (0x16) or timeout resets
				if (frame_skip) {
					if (byte == 0x16) {
						frame_skip = false;
					}
					continue;
				}
				
				// Add byte to buffer
				if (rx_buffer.len < sizeof(rx_buffer.data)) {
					rx_buffer.data[rx_buffer.len++] = byte;
					
					// After receiving byte 2 (address byte), check if
					// this frame is addressed to us (0x20).
					// Frame format: 68 [ADDR] [ADDR_COMP] 68 ...
					if (rx_buffer.len == 2 && byte != RS485_DEVICE_ADDR) {
						// Not our address — skip rest of this frame
						rx_buffer.len = 0;
						rx_buffer.index = 0;
						frame_skip = true;
						continue;
					}
					
					// Check if we received a complete frame (ends with 0x16)
					if (byte == 0x16 && rx_buffer.len >= 9) {
						process_received_buffer();
						rx_buffer.len = 0;
						rx_buffer.index = 0;
					}
				} else {
					// Buffer overflow - reset
					rx_buffer.len = 0;
					rx_buffer.index = 0;
				}
			}
		}
		
		chThdSleepMilliseconds(1);
	}
}
