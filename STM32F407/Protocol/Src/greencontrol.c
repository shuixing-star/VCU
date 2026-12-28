#include "greencontrol.h"

static uint16_t get16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

static void put16(uint8_t *p, uint16_t value)
{
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
}

bool gc_pack(const gc_command_t *cmd, uint8_t data[8])
{
    if (!cmd || !data || (unsigned)cmd->mode > GC_SPEED ||
        (unsigned)cmd->gear > GC_R || cmd->rpm < -12000 ||
        cmd->torque_nm < -5000) {
        return false;
    }
    if (cmd->mode == GC_OFF) {
        /* 0x00 = disabled in N. 0x10 = enable with direction but no demand. */
        if (cmd->rpm || cmd->torque_nm || cmd->power_kw ||
            cmd->enable != (cmd->gear != GC_N)) return false;
    } else if (!cmd->enable) {
        return false;
    }
    if (cmd->mode == GC_SPEED &&
        ((cmd->rpm > 0 && cmd->gear != GC_D) ||
         (cmd->rpm < 0 && cmd->gear != GC_R))) return false;
    /* Active discharge and both brake fields remain zero.
     * 600 V bench captures use 00 in request byte 7. LIFE is in info 1. */
    data[0] = (uint8_t)cmd->mode | (cmd->enable ? 0x10U : 0U);
    put16(data + 1, (uint16_t)(12000L + cmd->rpm));
    put16(data + 3, (uint16_t)(5000L + cmd->torque_nm));
    data[5] = cmd->power_kw;
    data[6] = (uint8_t)cmd->gear;
    data[7] = 0U;
    return true;
}

void gc_unpack_1(const uint8_t d[8], gc_feedback_t *f)
{
    f->controller_state = d[0] & 15U;
    f->major = (d[0] >> 4) & 3U;
    f->minor = d[0] >> 6;
    f->fault_level = d[1] & 7U;
    f->upper_nm = get16(d + 2);
    f->lower_nm = (int32_t)get16(d + 4) - 5000;
    f->life = d[7];
}

void gc_unpack_2(const uint8_t d[8], gc_feedback_t *f)
{
    f->motor_number = d[0] >> 4;
    f->motor_state = d[1] & 7U;
    f->motor_temperature_c = (int16_t)d[2] - 40;
    f->controller_temperature_c = (int16_t)d[3] - 40;
    f->torque_nm = (int32_t)get16(d + 4) - 5000;
    f->speed_rpm = (int32_t)get16(d + 6) - 12000;
}

void gc_unpack_3(const uint8_t d[8], gc_feedback_t *f)
{
    f->bus_v = get16(d);
    f->bus_a = (int32_t)get16(d + 2) - 1000;
    f->fault_count = d[4];
    f->fault_code = d[5];
    f->resolver_tenths = get16(d + 6);
}
