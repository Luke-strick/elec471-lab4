#ifndef LAB4_CONFIG_H
#define LAB4_CONFIG_H

#define TEST_MODE 1       // 1: loopback CAN and replay of CAN_data.h
#define FAULT_INJECTION 0 // 1: serial commands that inject faults

#define SPI_CS_PIN 9
#define LAMP_PIN LED_BUILTIN

#define CAN_ID_INPUTS 0x512      // throttle, brake, one-pedal mode from the simulator
#define CAN_ID_HAZARD_ITEM 0x513 // single-byte hazard request (item definition)
#define CAN_ID_HAZARD_DBC 0x514  // hazard request (DBC)
#define CAN_ID_DISPLAY 0x101     // failure text (item definition)
#define CAN_ID_DASH 0x513        // failure text on the dash message (DBC)
#define ACCEPT_ID_COUNT 3
#define CAN_STD_ID_MASK 0x7FF
#define CAN_FILTER_SLOTS 6
#define CAN_MASK_SLOTS 2

#define IDX_THROTTLE 0
#define IDX_BRAKE 1
#define IDX_ONE_PEDAL 5
#define INPUTS_MIN_LEN 6
#define DISPLAY_LEN 8
#define CAN_RX_MAX_PER_CYCLE 4

#define PCT_MAX 100
#define ONE_PEDAL_MAX 1
#define ONE_PEDAL_THROTTLE_PCT 30

#define CONTROL_PERIOD_MS 10
#define RX_TIMEOUT_MS 40
#define FLASH_HALF_PERIOD_MS 500
#define MISMATCH_LIMIT_MS 30
#define WATCHDOG_LIMIT_MS 20
#define DISPLAY_RESEND_MS 1000
#define FAILSAFE_POLL_TICKS 1       // fail-safe task wake-up period when Control does not release it
#define FAILSAFE_MUTEX_WAIT_TICKS 1 // longest wait for the CAN bus before skipping a send
#define LOG_PERIOD_MS 250
#define HANG_MS 100
#define TEST_HOLD_MS 1000
#define FLASH_HALF_PERIOD_CYCLES (FLASH_HALF_PERIOD_MS / CONTROL_PERIOD_MS)
#define WATCHDOG_FLASH_EXPIRIES (FLASH_HALF_PERIOD_MS / WATCHDOG_LIMIT_MS)

#define TIMER1_PRESCALER 64
#define TIMER1_OCR (F_CPU / TIMER1_PRESCALER / (1000UL / CONTROL_PERIOD_MS) - 1)
#define TIMER3_PRESCALER 64
#define TIMER3_OCR (F_CPU / TIMER3_PRESCALER / (1000UL / WATCHDOG_LIMIT_MS) - 1)

#define F_BRAKE_RANGE (1 << 0)
#define F_THROTTLE_RANGE (1 << 1)
#define F_ONEPEDAL_RANGE (1 << 2)
#define F_TIMEOUT (1 << 3)
#define F_COMPLEMENT (1 << 4)
#define F_MONITOR (1 << 5)
#define F_WATCHDOG (1 << 6)

#define INJECT_BRAKE_BIT 'b' // corrupt the stored brake value once
#define INJECT_HANG 'h'      // stall the control task once
#define INJECT_INVERT 'm'    // drive the inverted lamp value
#define INJECT_DROP_RX 't'   // discard every received frame

#define INV(x) ((uint8_t)~(x))

#endif
