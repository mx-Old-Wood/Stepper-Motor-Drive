#ifndef __ENCODER_MOTION__
#define __ENCODER_MOTION_H__

#include <stdint.h>

#define MOTION_CPR          16384
#define MOTION_HISTORY      21U
#define MOTION_MAX_GAP_MS   5U

typedef struct
{
    int32_t position;
    int32_t history[MOTION_HISTORY];

    uint32_t last_ms;
    uint16_t last_angle;

    uint8_t head;
    uint8_t count;
    uint8_t started;
    uint8_t need_reset;
} ENCODER_MOTION;

void Motion_UpdatePosition(ENCODER_MOTION *encoder, uint16_t angle);
uint8_t Motion_GetRPM(const ENCODER_MOTION *encoder, uint8_t delta_ms, float *rpm);

#endif
