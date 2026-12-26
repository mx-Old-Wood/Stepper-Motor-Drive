#include "EncoderMotion.h"

static int32_t Motion_WrapDelta(int32_t now, int32_t last, int32_t cycle)
{
    int32_t delta = now - last;

    if (delta > cycle / 2)
        delta -= cycle;
    else if (delta < -cycle / 2)
        delta += cycle;
    
    return delta;
}

void Motion_UpdatePosition(ENCODER_MOTION *encoder, uint16_t angle)
{
    int32_t delta;
    if (!encoder -> started)
    {
        encoder -> last_angle = angle;
        encoder -> position = 0;
        encoder -> history[0] = 0;
        encoder -> head = 0;
        encoder -> count = 0;
        encoder -> started = 1;
        return;
    }

    delta = Motion_WrapDelta(angle, encoder -> last_angle, MOTION_CPR);
    encoder -> position += delta;
    encoder -> last_angle = angle;
    encoder -> head = (uint8_t)((encoder -> head) + 1) % MOTION_HISTORY;
    encoder -> history[encoder -> head] = encoder -> position;
    if (encoder -> count < MOTION_HISTORY - 1)
        encoder -> count++;
}

uint8_t Motion_GetRPM(const ENCODER_MOTION *encoder, uint8_t delta_ms, float *rpm)
{
    uint8_t old;
    int32_t dp;
    if (!rpm || !delta_ms || encoder -> count < delta_ms || encoder -> need_reset)
        return 0;
    
    old = (encoder -> head + MOTION_HISTORY - delta_ms) % MOTION_HISTORY;
    dp = encoder -> position - encoder -> history[old];
    *rpm = (float)dp * 60000.0f / (MOTION_CPR * delta_ms);
    
    return 1;
}
