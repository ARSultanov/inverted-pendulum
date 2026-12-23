#include "rail.h"

// LS1 у двигателя, LS2 на другом конце. Как в SensorTest, 0 = сработал.
#define DIR_TO_MOTOR GPIO_PIN_RESET
#define MAX_STEPS 125000    // предел поиска, уточнить под длину рельса
#define RELEASE_STEPS 800   // предел отъезда от нажатого датчика

static int32_t position = -1;
static int32_t length = -1;
static int32_t steps;
static int released;
static enum { IDLE, LEAVE_LS1, FIND_LS1, FIND_LS2 } stage;

static int motor_pressed(void)
{
    return HAL_GPIO_ReadPin(LS1_OUT_GPIO_Port, LS1_OUT_Pin) == GPIO_PIN_RESET;
}

static int far_pressed(void)
{
    return HAL_GPIO_ReadPin(LS2_OUT_GPIO_Port, LS2_OUT_Pin) == GPIO_PIN_RESET;
}

void Rail_Init(void)
{
    // OPM останавливает таймер после одного периода.
    // CH1 остаётся внутри таймера, на PB6 выведен только CH1N.
    TIM16->CR1 |= TIM_CR1_OPM;
    TIM16->EGR = TIM_EGR_UG;
    TIM16->SR = 0;
    TIM16->CCER |= TIM_CCER_CC1E | TIM_CCER_CC1NE;
    TIM16->BDTR |= TIM_BDTR_MOE;
}

static int pending_direction;

// CC1IF устанавливается на переднем фронте STEP и остаётся до сброса.
static void count_step(void)
{
    if (pending_direction != 0 && (TIM16->SR & TIM_SR_CC1IF)) {
        if (position >= 0) {
            position += pending_direction;
        }
        pending_direction = 0;
    }
}

static int motor_busy(void)
{
    int running = (TIM16->CR1 & TIM_CR1_CEN) != 0;
    count_step();
    return running;
}

static void pulse(int direction)
{
    GPIO_PinState level = DIR_TO_MOTOR;
    if (direction == FROM_MOTOR) {
        level = (DIR_TO_MOTOR == GPIO_PIN_RESET) ? GPIO_PIN_SET : GPIO_PIN_RESET;
    }
    HAL_GPIO_WritePin(DIR_GPIO_Port, DIR_Pin, level);

    // Таймер сам поднимет STEP через 500 мкс и опустит через 1000 мкс.
    pending_direction = direction;
    TIM16->SR = 0;
    TIM16->CR1 |= TIM_CR1_CEN;
}

static uint32_t press_time;
static int confirming;

void Rail_StartCalibration(void)
{
    position = -1;
    length = -1;
    steps = 0;
    released = 0;
    confirming = 0;
    stage = motor_pressed() ? LEAVE_LS1 : FIND_LS1;
}

static HAL_StatusTypeDef stop_error(void)
{
    position = -1;
    stage = IDLE;
    return HAL_ERROR;
}

// За один вызов делаем максимум один шаг, чтобы main успевал читать энкодер.
HAL_StatusTypeDef Rail_Update(void)
{
    if (stage == IDLE) {
        return length >= 0 ? HAL_OK : HAL_ERROR;
    }

    if (motor_busy()) {
        return HAL_BUSY;
    }

    int near = motor_pressed();
    int far = far_pressed();
    if (near && far) {
        return stop_error();
    }

    // Если стартовали на LS1, сначала выйдем из его зоны.
    if (stage == LEAVE_LS1) {
        if (!near) {
            stage = FIND_LS1;
            steps = 0;
            return HAL_BUSY;
        }
        if (steps >= RELEASE_STEPS) {
            return stop_error();
        }
        pulse(FROM_MOTOR);
        steps++;
        return HAL_BUSY;
    }

    int to_motor = (stage == FIND_LS1);
    int target = to_motor ? near : far;
    int other = to_motor ? far : near;

    // Второй датчик может быть нажат только в начале отъезда.
    if (!other) {
        released = 1;
    } else if (released || steps >= RELEASE_STEPS) {
        return stop_error();
    }

    // На время проверки датчика шаги не выдаём. Энкодер продолжает работать.
    if (confirming && !target) {
        return stop_error();
    }
    if (target) {
        if (!confirming) {
            press_time = HAL_GetTick();
            confirming = 1;
            return HAL_BUSY;
        }
        if (HAL_GetTick() - press_time < 5U) {
            return HAL_BUSY;
        }
        confirming = 0;
        if (to_motor) {
            position = 0;
            steps = 0;
            released = 0;
            stage = FIND_LS2;
            return HAL_BUSY;
        }
        length = position;
        stage = IDLE;
        return HAL_OK;
    }

    if (steps >= MAX_STEPS) {
        return stop_error();
    }
    pulse(to_motor ? TO_MOTOR : FROM_MOTOR);
    steps++;
    return HAL_BUSY;
}

int rail_calibrate(void)
{
    Rail_StartCalibration();
    while (Rail_Update() == HAL_BUSY) {
        // Упрощённый вызов для отдельной проверки без энкодера.
    }
    return length >= 0;
}

int rail_step(int direction)
{
    if (motor_busy() || length < 0 || (direction != TO_MOTOR && direction != FROM_MOTOR)) {
        return 0;
    }
    if (direction == TO_MOTOR && (position == 0 || motor_pressed())) {
        return 0;
    }
    if (direction == FROM_MOTOR && (position == length || far_pressed())) {
        return 0;
    }
    pulse(direction);
    return 1;
}

int32_t rail_position(void)
{
    count_step();
    return position;
}

int32_t rail_length(void)
{
    return length;
}
