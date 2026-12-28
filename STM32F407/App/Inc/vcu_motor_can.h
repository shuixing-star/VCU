#ifndef VCU_MOTOR_CAN_H
#define VCU_MOTOR_CAN_H

#include <stdbool.h>
#include <stdint.h>

#ifdef VCU_GREENCONTROL
#include "greencontrol.h"
#else
#include "mx_can_protocol.h"
#endif
#include "vcu_can_port.h"
#include "vcu_motor_config.h"

#define VCU_MOTOR_COUNT 2U
#ifdef VCU_GREENCONTROL
#define VCU_ACTIVE_MOTORS (GC_SINGLE_BENCH ? 1U : 2U)
#else
#define VCU_ACTIVE_MOTORS 2U
#define VCU_VEHICLE_RPM_DEADZONE 200
#define VCU_MOTOR_LEFT_COMMAND_ID VCU_MOTOR_LEFT_DRIVER_RECEIVE_ID
#define VCU_MOTOR_LEFT_ELECTRICAL_STATUS_ID VCU_MOTOR_LEFT_DRIVER_SEND_ID
#define VCU_MOTOR_LEFT_STATE_STATUS_ID \
        (VCU_MOTOR_LEFT_DRIVER_SEND_ID + \
         VCU_MOTOR_SECOND_STATUS_ID_OFFSET)

#define VCU_MOTOR_RIGHT_COMMAND_ID VCU_MOTOR_RIGHT_DRIVER_RECEIVE_ID
#define VCU_MOTOR_RIGHT_ELECTRICAL_STATUS_ID VCU_MOTOR_RIGHT_DRIVER_SEND_ID
#define VCU_MOTOR_RIGHT_STATE_STATUS_ID \
        (VCU_MOTOR_RIGHT_DRIVER_SEND_ID + \
         VCU_MOTOR_SECOND_STATUS_ID_OFFSET)
#endif

typedef enum {
    VCU_MOTOR_LEFT = 0,
    VCU_MOTOR_RIGHT = 1
} vcu_motor_index_t;

typedef struct {
    bool has_status;
    bool has_electrical_status;
    bool has_state_status;
    bool heartbeat_seen;
    bool heartbeat_advanced;
    uint32_t electrical_status_id;
    uint32_t state_status_id;
    uint32_t command_id;
    uint32_t status_frame_count;
    uint32_t electrical_status_frame_count;
    uint32_t state_status_frame_count;
    uint32_t last_status_ms;
    uint32_t last_electrical_status_ms;
    uint32_t last_state_status_ms;
    uint32_t last_heartbeat_change_ms;
    uint8_t last_heartbeat;
    int8_t direction_sign;
#ifdef VCU_GREENCONTROL
    bool has_detail;
    uint32_t last_detail_ms;
    gc_feedback_t gc;
    /* Common units exported to the existing VCU gateway. */
    struct {
        int16_t speed_rpm, controller_temperature_c;
        uint16_t supply_voltage_decivolts;
        uint8_t fault_code;
    } status;
#else
    mx_can_status_t status;
#endif
} vcu_motor_controller_state_t;

typedef struct {
    bool initialized;
    uint32_t ignored_frame_count;
    uint32_t tx_failure_count;
    vcu_motor_controller_state_t controller[VCU_MOTOR_COUNT];
    uint32_t last_tx_count[VCU_MOTOR_COUNT];
    uint8_t last_tx_data[VCU_MOTOR_COUNT][8];
} vcu_motor_can_state_t;

bool vcu_motor_can_init(void);
bool vcu_motor_can_process_frame(const vcu_can_port_frame_t *frame,
                                 uint32_t now_ms);
bool vcu_motor_can_get_state(vcu_motor_can_state_t *state);
bool vcu_motor_can_controller_recent(
        const vcu_motor_controller_state_t *controller,
        uint32_t now_ms,
        uint32_t timeout_ms);
bool vcu_motor_can_send_targets(int16_t left_target,
                                int16_t right_target,
                                bool enable);
#ifdef VCU_GREENCONTROL
/* Last completed speed command on all active buses. */
typedef enum {
    GC_STOPPED,
    GC_ENABLE_REQUESTED,
    GC_ENABLED_ZERO,
    GC_TRACKING
} gc_speed_stage_t;
gc_speed_stage_t gc_speed_stage(void);
int16_t gc_sent_vehicle_rpm(unsigned index);
bool gc_response_failed(uint32_t now);
bool gc_controller_fault(const vcu_motor_controller_state_t *c);
#else
bool vcu_motor_can_send_brake(uint16_t left_current_a, uint16_t right_current_a);
bool vcu_motor_can_send_reset(void);
#endif

#endif
