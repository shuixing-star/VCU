#ifndef GREENCONTROL_H
#define GREENCONTROL_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* GreenControl MCU V.2, Intel byte order. The caller handles CAN IDs and DLC. */
typedef enum { GC_OFF = 0, GC_TORQUE = 1, GC_SPEED = 2 } gc_mode_t;
typedef enum { GC_N = 0, GC_D = 1, GC_R = 2 } gc_gear_t;

typedef struct {
    gc_mode_t mode;
    bool enable;
    int16_t rpm;         /* speed target or positive speed limit */
    int16_t torque_nm;   /* torque target or positive torque limit */
    uint8_t power_kw;
    gc_gear_t gear;
} gc_command_t;

typedef struct {
    uint8_t controller_state, major, minor, fault_level, life;
    uint16_t upper_nm;
    int32_t lower_nm;
    uint8_t motor_number, motor_state;
    int16_t motor_temperature_c, controller_temperature_c;
    int32_t torque_nm, speed_rpm;
    uint16_t bus_v, resolver_tenths;
    int32_t bus_a;
    uint8_t fault_count, fault_code;
} gc_feedback_t;

bool gc_pack(const gc_command_t *cmd, uint8_t data[8]);
void gc_unpack_1(const uint8_t data[8], gc_feedback_t *fb);
void gc_unpack_2(const uint8_t data[8], gc_feedback_t *fb);
void gc_unpack_3(const uint8_t data[8], gc_feedback_t *fb);

#ifdef __cplusplus
}
#endif
#endif
