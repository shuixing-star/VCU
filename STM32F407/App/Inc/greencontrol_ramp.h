#ifndef GREENCONTROL_RAMP_H
#define GREENCONTROL_RAMP_H

#include <stdint.h>

/* One scheduled request, using the last successfully sent vehicle rpm.
 * OFF and reversal never stretch an old drive request into another tick. */
static inline int16_t gc_next_rpm(int16_t previous, int16_t target,
                                  uint16_t rise_step, uint16_t fall_step)
{
    const int32_t from = previous < 0 ? -(int32_t)previous : previous;
    const int32_t to = target < 0 ? -(int32_t)target : target;
    int32_t value = to;
    if (target == 0 || (int32_t)previous * target < 0) return 0;
    if (to > from + rise_step) value = from + rise_step;
    if (to < from - fall_step) value = from - fall_step;
    return (int16_t)(target < 0 ? -value : value);
}
#endif
