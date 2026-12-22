#ifndef ENCODER_H
#define ENCODER_H

#include "main.h"

// #define ENC_PPR 2000
// #define ENC_RES (4 * ENC_PPR)
#define ENC_QUADRATURE_FACTOR 4U

typedef struct 
{
    TIM_HandleTypeDef *htim;
    uint32_t  cpr;
    uint32_t  offset;

    int32_t   count;
    int32_t   count_prev;
    uint32_t  time_prev;

    float    angle_deg;
    float    angle_rad;
    float    speed;
} Encoder_t;

HAL_StatusTypeDef Encoder_Init(Encoder_t *encoder,
                               TIM_HandleTypeDef *htim,
                               uint32_t ppr);

int32_t Encoder_GetCount(const Encoder_t *encoder);

float Encoder_GetAngleDeg(const Encoder_t *encoder);

float Encoder_GetAngleRad(const Encoder_t *encoder);

float Encoder_GetSpeed(const Encoder_t *encoder);

void Encoder_Reset(Encoder_t *encoder);

void Encoder_Update(Encoder_t *encoder);

#endif