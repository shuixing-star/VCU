#include "vcu_motor_can.h"
#include "greencontrol_ramp.h"
#include <limits.h>
#include <string.h>

static vcu_motor_can_state_t motors;
static gc_speed_stage_t stage;
static uint32_t stage_since_ms;
static int16_t sent_vehicle_rpm[VCU_MOTOR_COUNT];

int16_t gc_sent_vehicle_rpm(unsigned index)
{
    return stage == GC_TRACKING && index < VCU_ACTIVE_MOTORS ? sent_vehicle_rpm[index] : 0;
}

gc_speed_stage_t gc_speed_stage(void)
{
    return stage;
}

bool vcu_motor_can_init(void)
{
    unsigned i;
    memset(&motors, 0, sizeof(motors));
    stage = GC_STOPPED;
    for (i = 0; i < VCU_ACTIVE_MOTORS; ++i) {
        vcu_motor_controller_state_t *c = &motors.controller[i];
        c->command_id = GC_REQUEST_ID;
        c->state_status_id = GC_INFO1_ID;
        c->electrical_status_id = GC_INFO2_ID;
        c->direction_sign = i ? GC_CAN2_SIGN : GC_CAN1_SIGN;
    }
    motors.initialized = vcu_can_port_init();
    return motors.initialized;
}

bool vcu_motor_can_get_state(vcu_motor_can_state_t *out)
{
    if (!out) return false;
    *out = motors;
    return true;
}

bool gc_controller_fault(const vcu_motor_controller_state_t *c)
{
    const gc_feedback_t *f = &c->gc;
    /* Allow self-check, enabled, speed and torque-limited speed only. */
    return f->fault_level || f->fault_code || f->fault_count ||
           !(f->controller_state <= 2U || f->controller_state == 4U) ||
           !(f->motor_state == 1U || f->motor_state == 2U ||
             f->motor_state == 4U || f->motor_state == 6U) ||
           f->speed_rpm > INT16_MAX;
}

bool vcu_motor_can_controller_recent(const vcu_motor_controller_state_t *c,
                                     uint32_t now, uint32_t timeout)
{
    const uint32_t fast = timeout < GC_FAST_TIMEOUT_MS ? timeout : GC_FAST_TIMEOUT_MS;
    return c && c->has_status &&
           now - c->last_state_status_ms <= fast &&
           now - c->last_electrical_status_ms <= fast &&
           now - c->last_heartbeat_change_ms <= fast &&
           now - c->last_detail_ms <= GC_SLOW_TIMEOUT_MS;
}

bool vcu_motor_can_process_frame(const vcu_can_port_frame_t *frame, uint32_t now)
{
    vcu_motor_controller_state_t *c;
    gc_feedback_t *f;
    if (!frame || !frame->extended_id || frame->remote_frame ||
        frame->bus < 1U || frame->bus > VCU_ACTIVE_MOTORS ||
        (frame->id != GC_INFO1_ID && frame->id != GC_INFO2_ID &&
         frame->id != GC_INFO3_ID)) return false;
    if (frame->data_length != 8U) {
        ++motors.ignored_frame_count;
        return true;
    }
    c = &motors.controller[frame->bus - 1U];
    f = &c->gc;
    if (frame->id == GC_INFO1_ID) {
        gc_unpack_1(frame->data, f);
        if (!c->heartbeat_seen || now - c->last_state_status_ms > GC_FAST_TIMEOUT_MS) {
            c->heartbeat_seen = true;
            c->heartbeat_advanced = false;
        } else if (f->life == (uint8_t)(c->last_heartbeat + 1U)) {
            /* 255 -> 0 is valid. A gap sets a new baseline without refreshing
             * the watchdog until the next sequential pair arrives. */
            c->heartbeat_advanced = true;
            c->last_heartbeat_change_ms = now;
        }
        c->last_heartbeat = f->life;
        c->last_state_status_ms = now;
        c->has_state_status = true;
        ++c->state_status_frame_count;
    } else if (frame->id == GC_INFO2_ID) {
        gc_unpack_2(frame->data, f);
        /* No K2 200 rpm dead zone on the low-speed bench. */
        c->status.speed_rpm = f->speed_rpm > INT16_MAX ? 0 :
                              (int16_t)(f->speed_rpm * c->direction_sign);
        c->status.controller_temperature_c = f->controller_temperature_c;
        c->last_electrical_status_ms = now;
        c->has_electrical_status = true;
        ++c->electrical_status_frame_count;
    } else {
        gc_unpack_3(frame->data, f);
        c->status.supply_voltage_decivolts = f->bus_v > UINT16_MAX / 10U ?
                                             UINT16_MAX : (uint16_t)(10U * f->bus_v);
        c->status.fault_code = f->fault_code;
        c->last_detail_ms = now;
        c->has_detail = true;
    }
    ++c->status_frame_count;
    c->has_status = c->has_detail && c->has_state_status &&
                    c->has_electrical_status && c->heartbeat_advanced;
    c->last_status_ms = c->last_state_status_ms;
    if (now - c->last_electrical_status_ms > now - c->last_status_ms)
        c->last_status_ms = c->last_electrical_status_ms;
    if (now - c->last_heartbeat_change_ms > now - c->last_status_ms)
        c->last_status_ms = c->last_heartbeat_change_ms;
    if (now - c->last_detail_ms > now - c->last_status_ms)
        c->last_status_ms = c->last_detail_ms;
    return true;
}

static bool in_speed_mode(const gc_feedback_t *f)
{
    return f->controller_state == 2U || f->controller_state == 4U;
}

bool gc_response_failed(uint32_t now)
{
    unsigned i;
    if (stage == GC_ENABLE_REQUESTED || stage == GC_ENABLED_ZERO)
        return now - stage_since_ms > GC_STAGE_TIMEOUT_MS;
    if (stage == GC_TRACKING) {
        for (i = 0; i < VCU_ACTIVE_MOTORS; ++i) {
            if (motors.last_tx_data[i][6] != GC_N &&
                !in_speed_mode(&motors.controller[i].gc)) return true;
        }
    }
    return false;
}

static bool startup_confirmed(const vcu_motor_controller_state_t *c, uint32_t now)
{
    /* Only an advancing info 1 received after this step's TXOK can confirm it. */
    if (c->last_heartbeat_change_ms != c->last_state_status_ms ||
        now - c->last_state_status_ms >= now - stage_since_ms) return false;
    return stage == GC_ENABLE_REQUESTED ? c->gc.controller_state == 1U :
                                         in_speed_mode(&c->gc);
}

bool vcu_motor_can_send_targets(int16_t left, int16_t right, bool enable)
{
    const uint32_t now = vcu_can_port_now_ms();
    const int16_t targets[2] = { left, right };
    vcu_can_port_frame_t frames[2] = {0};
    const gc_speed_stage_t previous_stage = stage;
    int16_t pending_rpm[VCU_MOTOR_COUNT] = {0};
    gc_speed_stage_t next = GC_STOPPED;
    unsigned i;
    gc_gear_t gears[2] = {GC_N, GC_N};
    bool reverse = false;
    bool confirmed = true;

    if (!motors.initialized) return false;
    if (enable && (left || (!GC_SINGLE_BENCH && right))) {
        if (!GC_CONFIGURED || gc_response_failed(now)) return false;
        next = stage == GC_STOPPED ? GC_ENABLE_REQUESTED :
               stage == GC_ENABLE_REQUESTED ? GC_ENABLED_ZERO : GC_TRACKING;
        for (i = 0; i < VCU_ACTIVE_MOTORS; ++i) {
            const vcu_motor_controller_state_t *c = &motors.controller[i];
            const int32_t rpm = (int32_t)c->direction_sign * targets[i];
            const uint8_t previous = motors.last_tx_data[i][6] & 0x0fU;
            if (rpm < -GC_MAX_RPM || rpm > GC_MAX_RPM ||
                !vcu_motor_can_controller_recent(c, now, GC_FAST_TIMEOUT_MS) ||
                gc_controller_fault(c)) {
                stage = GC_STOPPED;
                return false;
            }
            /* Use the requested direction even in the zero-rpm startup frames. */
            gears[i] = rpm > 0 ? GC_D : rpm < 0 ? GC_R : GC_N;
            if (gears[i] == GC_N) continue;
            if (gears[i] != previous) {
                if (previous != GC_N) reverse = true;
                next = GC_ENABLE_REQUESTED;
            } else if ((stage == GC_ENABLE_REQUESTED || stage == GC_ENABLED_ZERO) &&
                       !startup_confirmed(c, now)) {
                confirmed = false;
            }
        }
        if (!confirmed && next != GC_ENABLE_REQUESTED) next = stage;
        /* A sign change cannot carry drive permission into the opposite gear. */
        if (reverse) next = GC_STOPPED;
    }
    stage = GC_STOPPED;
    for (i = 0; i < VCU_ACTIVE_MOTORS; ++i) {
        const vcu_motor_controller_state_t *c = &motors.controller[i];
        gc_command_t cmd = {0};
        if (next != GC_STOPPED && gears[i] != GC_N) {
            cmd.enable = true;
            cmd.gear = gears[i];
            if (next != GC_ENABLE_REQUESTED) {
                cmd.mode = GC_SPEED;
                cmd.torque_nm = GC_LIMIT_NM;
                cmd.power_kw = GC_LIMIT_KW;
            }
            if (next == GC_TRACKING) {
                const int16_t from = previous_stage == GC_TRACKING ? sent_vehicle_rpm[i] : 0;
                pending_rpm[i] = gc_next_rpm(from, targets[i], GC_ACCEL_STEP_RPM,
                                            GC_DECEL_STEP_RPM);
                cmd.rpm = (int16_t)(c->direction_sign * pending_rpm[i]);
            }
        }
        frames[i].bus = (uint8_t)(i + 1U);
        frames[i].extended_id = true;
        frames[i].id = GC_REQUEST_ID;
        frames[i].data_length = 8U;
        if (!gc_pack(&cmd, frames[i].data)) return false;
    }
    if (!vcu_can_port_send_motors(&frames[0], GC_SINGLE_BENCH ? NULL : &frames[1])) {
        ++motors.tx_failure_count;
        return false;
    }
    for (i = 0; i < VCU_ACTIVE_MOTORS; ++i) {
        /* Only successful submissions may advance the ramp. */
        sent_vehicle_rpm[i] = pending_rpm[i];
        ++motors.last_tx_count[i];
        memcpy(motors.last_tx_data[i], frames[i].data, 8);
    }
    if (next != previous_stage) stage_since_ms = vcu_can_port_now_ms();
    stage = next;
    return true;
}
