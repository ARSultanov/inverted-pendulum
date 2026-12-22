#include "encoder.h"

#define ENC_PI 3.14159265358979323846f

HAL_StatusTypeDef Encoder_Init(Encoder_t *encoder,
                               TIM_HandleTypeDef *htim,
                               uint32_t ppr) 
{
    if (encoder == NULL) return HAL_ERROR;
    if (htim == NULL) return HAL_ERROR;
    if (ppr == 0) return HAL_ERROR;
    HAL_StatusTypeDef enc_status = HAL_TIM_Encoder_Start(htim, TIM_CHANNEL_ALL);
    if (enc_status != HAL_OK) return enc_status;
    encoder->htim = htim;
    encoder->cpr  = ENC_QUADRATURE_FACTOR * ppr;
    Encoder_Reset(encoder);
    return HAL_OK;
}

int32_t Encoder_GetCount(const Encoder_t *encoder) {
    return encoder->count;
}

float Encoder_GetAngleDeg(const Encoder_t *encoder) {
    return encoder->angle_deg;
}

float Encoder_GetAngleRad(const Encoder_t *encoder) {
    return encoder->angle_rad;
}

float Encoder_GetSpeed(const Encoder_t *encoder) {
    return encoder->speed;
}

void Encoder_Reset(Encoder_t *encoder) {
    encoder->offset     = __HAL_TIM_GET_COUNTER(encoder->htim);
    encoder->count      = 0;
    encoder->count_prev = 0;
    encoder->time_prev  = HAL_GetTick();
    encoder->angle_deg  = 0.0f;
    encoder->angle_rad  = 0.0f;
    encoder->speed      = 0.0f;
}

void Encoder_Update(Encoder_t *encoder) {
    uint32_t time_now   = HAL_GetTick();
    uint32_t dt         = time_now - encoder->time_prev;

    uint32_t current_counter_value = __HAL_TIM_GET_COUNTER(encoder->htim);
    encoder->count = (int32_t)(current_counter_value - (encoder->offset));

    encoder->angle_deg = encoder->count * 360.0f / encoder->cpr;
    encoder->angle_rad = encoder->count * 2.0f * ENC_PI / encoder->cpr;

    if (dt == 0U) return;

    float    dt_sec     = dt * 0.001f;
    int32_t delta_count = (int32_t)((uint32_t)encoder->count - (uint32_t)encoder->count_prev);

    encoder->speed = (delta_count * 2.0f * ENC_PI)/(encoder->cpr * dt_sec);
    
    encoder->count_prev = encoder->count;
    encoder->time_prev = time_now;
}