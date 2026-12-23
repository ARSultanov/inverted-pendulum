#ifndef RAIL_H
#define RAIL_H

#include "main.h"

// После MX_TIM16_Init(), один раз при включении.
void Rail_Init(void);

// Для совместной работы с Encoder_Update() в основном цикле.
// Rail_Update возвращает HAL_BUSY в движении, HAL_OK в конце или HAL_ERROR.
void Rail_StartCalibration(void);
HAL_StatusTypeDef Rail_Update(void);

#define TO_MOTOR  (-1)
#define FROM_MOTOR  1

// Вызывать из main после настройки GPIO и включения драйвера.
// 1 — успешно, 0 — ошибка. Каретка останется у дальнего концевика.
int rail_calibrate(void);

// Запустить один импульс STEP. 1 — запущен, 0 — таймер занят или шаг запрещён.
// Вызывать из main. Координата меняется после фронта STEP.
int rail_step(int direction);

// Координата и длина хода в импульсах STEP. -1 означает «неизвестно».
int32_t rail_position(void);
int32_t rail_length(void);

#endif

