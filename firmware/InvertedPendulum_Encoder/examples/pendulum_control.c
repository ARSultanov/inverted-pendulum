// Учебный пример для main.c. В сборку прошивки пока не включён.
// После Rail_Init() и Encoder_Init() вызывать Control_Update() из while (1).
// button = 1 один раз на каждое нажатие B1. Время now_us в микросекундах.
#include "rail.h"
#include "encoder.h"
#include <math.h>

#define PI 3.14159265f
#define STEP_M 0.0000125f   // 40 мм за оборот / 3200 импульсов
#define ANGLE_SIGN 1       // если при наклоне вправо угол убывает, поставить -1

// Единственная недостающая функция привода. Задаёт частоту STEP в Гц.
// Знак задаёт направление, плюс от двигателя, 0 останавливает генерацию.
// Каждый фактический импульс должен учитываться в rail_position().
// При активном концевике привод обязан запрещать шаги в его сторону.
extern void Motor_SetStepRate(float hz);

enum Mode { WAIT_START, CALIBRATE, CENTER, WAIT_ROD, SWING, BALANCE, STOP };
static enum Mode mode = WAIT_START;
static int32_t center;
static uint32_t last_us;
static float prev_x, prev_angle, omega;

static float limit(float value, float max)
{
    if (value > max) return max;
    if (value < -max) return -max;
    return value;
}

// Угол в диапазоне от -пи до +пи. Вверху 0, внизу +/-пи.
static float wrap(float angle)
{
    return atan2f(sinf(angle), cosf(angle));
}

// Раскачка по энергии из HTML. Результат в м/с².
static float swing_up(float x, float v, float angle, float w)
{
    float length = 2.0f * 0.32f / 3.0f;
    float c = cosf(angle);
    float deficit = 9.81f * (1.0f - c) - 0.5f * length * w * w;
    float kick = tanhf(2.0f * w * c);

    // Первый толчок, когда стержень неподвижен внизу.
    if (fabsf(w) < 0.08f && c < -0.98f) kick = 1.0f;
    return -0.8f * deficit * kick - 40.0f * x - 5.0f * v;
}

// u = -K * [x, v, угол, скорость вращения].
// Здесь знак минус уже учтён. Коэффициенты рассчитаны функцией lqr из HTML
// для L = 0.32 м, h = 0.025 с, Q = diag(6, 3, 48, 4), R = 0.6.
static float balance(float x, float v, float angle, float w)
{
    return 2.43997f * x + 3.68452f * v + 30.66494f * angle + 4.87123f * w;
}

void Control_Update(Encoder_t *rod, uint32_t now_us, int button)
{
    // 1. Первое нажатие B1 запускает поиск обоих концов рельса.
    if (mode == WAIT_START || mode == STOP) {
        if (button) {
            Rail_StartCalibration();
            mode = CALIBRATE;
        }
        return;
    }

    if (mode == CALIBRATE) {
        HAL_StatusTypeDef status = Rail_Update();
        if (status == HAL_ERROR) mode = STOP;
        if (status == HAL_OK) {
            center = rail_length() / 2;
            mode = CENTER;
        }
        return;
    }

    // 2. Калибровка закончилась на дальнем конце. Едем к середине.
    int32_t steps = rail_position();
    if (mode == CENTER) {
        if (steps <= center) {
            mode = WAIT_ROD;
        } else if (HAL_GPIO_ReadPin(LS1_OUT_GPIO_Port, LS1_OUT_Pin) == GPIO_PIN_RESET) {
            mode = STOP;
        } else {
            rail_step(TO_MOTOR);
        }
        return;
    }

    // 3. Дождаться, пока стержень спокойно висит вниз, и нажать B1 ещё раз.
    // Энкодер запоминает низ. При чтении прибавляем пи для отсчёта от верха.
    if (mode == WAIT_ROD) {
        if (button) {
            Encoder_Reset(rod);
            prev_angle = PI;
            prev_x = 0.0f;
            omega = 0.0f;
            last_us = now_us;
            mode = SWING;
        }
        return;
    }

    // 4. Во время движения B1 или любой концевик останавливает привод.
    if (button || steps <= 0 || steps >= rail_length() ||
        HAL_GPIO_ReadPin(LS1_OUT_GPIO_Port, LS1_OUT_Pin) == GPIO_PIN_RESET ||
        HAL_GPIO_ReadPin(LS2_OUT_GPIO_Port, LS2_OUT_Pin) == GPIO_PIN_RESET) {
        Motor_SetStepRate(0);
        mode = STOP;
        return;
    }

    // 5. Считаем состояние примерно 240 раз в секунду, как в HTML.
    uint32_t elapsed = now_us - last_us;
    if (elapsed < 4167U) return;
    float dt = elapsed * 0.000001f;
    last_us = now_us;

    Encoder_Update(rod);
    float x = (steps - center) * STEP_M;
    float v = (x - prev_x) / dt;
    float angle = wrap(PI + ANGLE_SIGN * Encoder_GetAngleRad(rod));
    float slope = wrap(angle - prev_angle) / dt;
    omega = 0.5f * (omega + slope);
    prev_x = x;
    prev_angle = angle;

    // 6. Вблизи верха ловим стержень. При падении снова раскачиваем.
    if (mode == SWING && fabsf(angle) < 24.6f * PI / 180.0f && fabsf(omega) < 4.5f)
        mode = BALANCE;
    if (mode == BALANCE && fabsf(angle) > 0.65f)
        mode = SWING;

    float acceleration;
    if (mode == SWING)
        acceleration = swing_up(x, v, angle, omega);
    else
        acceleration = balance(x, v, angle, omega);

    // 7. Ускорение -> скорость -> частота STEP. Ограничения из симулятора.
    float target_speed = limit(v + acceleration * dt, 3.0f);
    float speed = v + limit(target_speed - v, 20.0f * dt);
    Motor_SetStepRate(speed / STEP_M);
}
