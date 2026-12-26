#ifndef GREENCONTROL_CONFIG_H
#define GREENCONTROL_CONFIG_H

/* 1 = isolated single motor on CAN1. 0 = CAN1 left and CAN2 right.
 * Topology never changes in response to a controller timeout. */
#ifndef GC_SINGLE_BENCH
#define GC_SINGLE_BENCH 1
#endif
#if GC_SINGLE_BENCH != 0 && GC_SINGLE_BENCH != 1
#error Invalid GreenControl topology
#endif
/* CAN2 only. Confirm PCB before using dual mode. */
#ifndef GC_CAN2_RX_PIN
#define GC_CAN2_RX_PIN 12
#endif
#if GC_CAN2_RX_PIN != 12 && GC_CAN2_RX_PIN != 5
#error Choose PB12/PB13 or PB5/PB6
#endif
/* Retain the October vehicle polarity on the mirrored left motor. */
#define GC_CAN1_SIGN (GC_SINGLE_BENCH ? 1 : -1)
#define GC_CAN2_SIGN 1

/* Shared by STM32 and the ESP32 raw-frame monitor. One documented MCU. */
#define GC_REQUEST_ID 0x0CFF0103UL
#define GC_INFO1_ID   0x18FF11F0UL
#define GC_INFO2_ID   0x18FF12F0UL
#define GC_INFO3_ID   0x18FF13F0UL
#define GC_PERIOD_MS 10U
#define GC_FAST_TIMEOUT_MS 50U
#define GC_SLOW_TIMEOUT_MS 300U

/* Zero here means uncommissioned (OFF only), never "unlimited" on the bus.
 * Configure all three from the actual motor, controller and installation. */
#ifndef GC_MAX_RPM
#define GC_MAX_RPM 0
#endif
#ifndef GC_LIMIT_NM
#define GC_LIMIT_NM 0
#endif
#ifndef GC_LIMIT_KW
#define GC_LIMIT_KW 0
#endif
#if GC_MAX_RPM < 0 || GC_MAX_RPM > 12000 || GC_LIMIT_NM < 0 || GC_LIMIT_NM > 5000 || GC_LIMIT_KW < 0 || GC_LIMIT_KW > 255
#error Invalid GreenControl limits
#endif
/* Set only after confirmation of 0x12 direct enable, polarity and gear. */
#ifndef GC_DIRECT_SPEED_CONFIRMED
#define GC_DIRECT_SPEED_CONFIRMED 0
#endif
#define GC_CONFIGURED (GC_DIRECT_SPEED_CONFIRMED == 1 && GC_MAX_RPM > 0 && GC_LIMIT_NM > 0 && GC_LIMIT_KW > 0)
#endif
