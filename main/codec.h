/*
 * SPDX-FileCopyrightText: 2010-2024 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: CC0-1.0
 */

/* Pure CAN wire codec + control value transitions. No ESP-IDF/FreeRTOS
 * includes on purpose — host-testable via test/test_codec.c. Shared value
 * types live here; buttheat.h layers the queue-dependent types on top. */

#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef int32_t rotary_value_t;

typedef uint8_t ac_temp_t;  // 0 = LO; 1 = 16.5; 2 = 17; ...; 30=31; 31=31.5; 32=HI
#define AC_TEMP_HI 32
#define AC_TEMP_MAX 31
#define AC_TEMP_MIN 1
#define AC_TEMP_LO 0
// ac to degrees: (val / 2) + 16

typedef uint8_t fan_speed_t;
#define FAN_SPEED_UNKNOWN 0
// fan-off requires special handling
#define FAN_SPEED_OFF 0
#define FAN_SPEED_MIN 1
#define FAN_SPEED_MAX 7

// Airflow direction from 0x29D byte[2]: (upper_nibble >> 1)
// Raw upper nibble: 0=face, 2=face+feet, 4=feet, 6=feet+windshield, 8=windshield, E=off
typedef enum {
    AIRFLOW_FACE = 0,            // head/face vents
    AIRFLOW_FACE_FEET = 1,      // face + feet
    AIRFLOW_FEET = 2,            // feet only
    AIRFLOW_FEET_WINDSHIELD = 3, // feet + windshield defrost
    AIRFLOW_WINDSHIELD = 4,      // windshield only (defrost)
    AIRFLOW_OFF = 7,             // AC off (raw 0xE >> 1)
} airflow_dir_t;
#define AIRFLOW_FROM_CAN(b)  ((airflow_dir_t)((b) >> 5))  // extract from 0x29D byte[2]

// positive 1..3: heater, negative -1..-3: fan
typedef int8_t butt_temp_t;

typedef enum {
    MASSAGE_MODE_WAVES = 0,
    MASSAGE_MODE_DOTS = 1,
    MASSAGE_MODE_GENERAL = 2,
    MASSAGE_MODE_SHOULDER = 3,
    MASSAGE_MODE_WAIST = 4,
} massage_mode_t;

// Massage state. Layout is provisional and will change once the real CAN
// payload is decoded; do not rely on bit positions for wire serialization.
typedef struct {
    uint8_t intensity : 2;  // 0=off, 1..3
    uint8_t mode      : 3;  // massage_mode_t
    uint8_t _pad      : 3;
} __attribute__((packed)) massage_t;
#define MASSAGE_IS_OFF(m) ((m).intensity == 0)

typedef union {
    ac_temp_t ac;
    fan_speed_t fan;
    airflow_dir_t airflow;
    butt_temp_t butt;
    massage_t massage;
    uint8_t _max; // for simpler equality check
} union_temp_t;

typedef enum {
    HANDLER_TYPE_AC,
    HANDLER_TYPE_FAN,
    HANDLER_TYPE_AIRFLOW,
    HANDLER_TYPE_BUTTHEAT,
    HANDLER_TYPE_MASSAGE,
} handler_type_t;

/* ------------------------- CAN status decoding ---------------------------- */

// 0x2D1 data[1]: LLRRllrr — L/R heater level 0..3, l/r seat fan 0..3.
// Fan wins over heat per side; returned fan levels are negative.
void codec_decode_heater(uint8_t b, butt_temp_t *left, butt_temp_t *right);

// 0x385: data[4] bit7 = two-zone active, bits 1-6 = left temp; data[6] bits 0-5
// = right temp; data[1] bit5 = controller ack ("value just changed"), bits 0-2
// = fan speed.
void codec_decode_ac(const uint8_t data[8], ac_temp_t *ac_left, ac_temp_t *ac_right,
                     bool *twozone, bool *ack, fan_speed_t *fan);

// 0x29D data[2] upper nibble → airflow_dir_t.
airflow_dir_t codec_decode_airflow(uint8_t b);

/* ------------------- CAN control frame encoding --------------------------- */
/* Each fills only its frame's meaningful bytes of an 8-byte buffer whose
 * other bytes the TX task owns. */

// 0x36D layout (reverse-engineered by probing; note it differs from status
// frame 0x2D1):
// byte[1] = LL?RR?ll: bits 7-6 left heat, bits 4-3 right heat,
//   bits 1-0 LEFT fan level; bits 5 and 2 are no-ops.
// byte[2] = rr______: bits 7-6 RIGHT fan level (1..3); bit 5 (the default
//   0x20) is NOT required for fan control — kept only to match the stock
//   unit's frames; bits 4-0 inert.
// Fan wins over heat when both are set for a side (confirmed both sides).
void codec_encode_heater(butt_temp_t left, butt_temp_t right, uint8_t data[8]);

// 0x1EE: byte[2] = (1+temp)<<2 for left; byte[3] = ((1+temp)<<2)|2 for right
// (XXX: is that |2 needed?). The opposite side's byte is reset to no-change
// (0 resp. 2).
void codec_encode_ac(bool leftside, ac_temp_t t, uint8_t data[8]);

// 0x367 byte[7]: 1..7 = speed, 0x40 = fan off, 0 = no change (reset is the
// TX task's job after transmitting).
void codec_encode_fan(fan_speed_t speed, uint8_t data[8]);

// 0x1ED byte[1] = 3 + slot.
void codec_encode_seatmem(int slot, uint8_t data[8]);

/* --------------------- control value transitions -------------------------- */

// Apply an encoder rotation/click delta to a control's value (clamping,
// cycling). Returns false for HANDLER_TYPE_MASSAGE (show-only — caller
// skips display/CAN emit).
bool codec_apply_input(handler_type_t type, union_temp_t *value, rotary_value_t diff);
