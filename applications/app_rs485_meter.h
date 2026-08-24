/*
	RS485 Meter Communication for Electric Vehicle Dashboard
	
	Protocol: Custom RS485 protocol with 0x33 offset encoding
	Hardware: USART1 (PB6-TX, PB7-RX), PB5-DE/RE control
	Baudrate: 9600 bps, 8N1
	
	This module handles communication with electric vehicle dashboard meter
	displaying speed, current, gear position, and system status.
*/

#ifndef APP_RS485_METER_H_
#define APP_RS485_METER_H_

#include "conf_general.h"

// Configuration
#define RS485_BAUDRATE          9600
#define RS485_DEVICE_ADDR       0x20
#define RS485_ADDR_CHECK        0xDF  // 0x20 XOR 0xFF

// Frame delimiters
#define RS485_FRAME_HEAD        0x68
#define RS485_FRAME_TAIL        0x16

// Data encoding offset
#define RS485_DATA_OFFSET       0x33

// Function codes
#define RS485_FUNC_QUERY        0x01  // Query/Set request
#define RS485_FUNC_QUERY_RESP   0x81  // Query/Set response
#define RS485_FUNC_READ         0x02  // Read data request
#define RS485_FUNC_READ_RESP    0x82  // Read data response
#define RS485_FUNC_CONFIG       0x05  // Config system
#define RS485_FUNC_CONFIG_RESP  0x85  // Config response

// Query types
#define RS485_QUERY_TYPE1       0x01  // Controller type
#define RS485_QUERY_TYPE2       0x02  // Version info
#define RS485_QUERY_TYPE3       0x04  // Other param 1
#define RS485_QUERY_TYPE4       0x03  // Other param 2

// Read addresses
#define RS485_READ_STATUS       0x05  // Status data (12 bytes)
#define RS485_READ_DIAG         0x0C  // Diagnostic data (4 bytes)

// Status byte indices (in decoded 12-byte array)
#define STATUS_IDX_MOS_TEMP     0   // MOS temperature (°C)
#define STATUS_IDX_MCU_TEMP     1   // MCU temperature (°C)
#define STATUS_IDX_MOTOR_TEMP   2   // Motor temperature (°C)
#define STATUS_IDX_GEAR         3   // Gear position (0=R, 1-3=D1-D3)
#define STATUS_IDX_MODE         4   // Mode flag (0x00=normal, 0xFF=regen)
#define STATUS_IDX_CONFIG_ID    5   // Config ID (fixed 0x1A)
#define STATUS_IDX_RESERVED1    6   // Reserved (0x00)
#define STATUS_IDX_CURRENT      7   // Current (signed, A)
#define STATUS_IDX_SPEED        8   // Speed (km/h)
#define STATUS_IDX_RESERVED2    9   // Reserved (0x00)
#define STATUS_IDX_STATE        10  // State (0x08=standby, 0x00=run)
#define STATUS_IDX_RESERVED3    11  // Reserved (0x00)

// Gear positions (RS485 protocol values)
#define RS485_GEAR_REVERSE            0x00
#define RS485_GEAR_DRIVE_1            0x01
#define RS485_GEAR_DRIVE_2            0x02
#define RS485_GEAR_DRIVE_3            0x03

// State flags
#define STATE_RUNNING           0x00
#define STATE_STANDBY           0x08
#define STATE_LOCKED            0x0B

// Fixed version string (16 chars)
#define VERSION_STRING          "VESC_CTRL_V6.02 "

// Public functions
void app_rs485_meter_start(void);
void app_rs485_meter_stop(void);
bool app_rs485_meter_is_running(void);

#endif /* APP_RS485_METER_H_ */
