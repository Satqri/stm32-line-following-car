/* 星火一号 STM32Cube HAL 示例。接线取自暂定方案，采用前请核对下列配置。 */
#include "car_port.h"
#include "stm32f4xx_hal.h"
#include <math.h>

extern ADC_HandleTypeDef hadc1;
extern TIM_HandleTypeDef htim12;

typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
    int clear_level, blocked_level;  /* 分别记录无遮挡、放入障碍时的 0/1。-1 为未测 */
} Probe;

static const Probe left_probe  = {GPIOG, GPIO_PIN_5, -1, -1};
static const Probe front_probe = {GPIOG, GPIO_PIN_6, -1, -1};
static const Probe right_probe = {GPIOG, GPIO_PIN_7, -1, -1};

/* 按车体从左到右填写通道及各自实测的底色、黑线 ADC 值。两值相同表示未标定。 */
static const struct {
    uint32_t channel;
    uint16_t floor_ref, black_ref;
} line_channels[] = {
    {ADC_CHANNEL_2, 0, 0}, {ADC_CHANNEL_3, 0, 0}, {ADC_CHANNEL_4, 0, 0},
    {ADC_CHANNEL_5, 0, 0}, {ADC_CHANNEL_6, 0, 0}
};

/* 示例驱动为每轮两根方向线、一路高有效 PWM，两轮共用高有效 STBY。 */
typedef struct {
    uint32_t pwm_channel;
    uint16_t in1, in2;     /* 暂定两根方向线均在 GPIOG */
    bool inverted;         /* 架空测试时若该轮正指令向后转，将这项改为 true */
} Wheel;

static const Wheel left_wheel  = {TIM_CHANNEL_1, GPIO_PIN_0, GPIO_PIN_1, false};
static const Wheel right_wheel = {TIM_CHANNEL_2, GPIO_PIN_2, GPIO_PIN_3, false};
#define STANDBY_PIN GPIO_PIN_4  /* GPIOG */

uint32_t car_port_now_ms(void)
{
    return HAL_GetTick();
}

static CarObstacle read_probe(const Probe *probe)
{
    if (!probe->port ||
        !((probe->clear_level == 1 && probe->blocked_level == 0) ||
          (probe->clear_level == 0 && probe->blocked_level == 1)))
        return CAR_UNKNOWN;

    int level = HAL_GPIO_ReadPin(probe->port, probe->pin) == GPIO_PIN_SET ? 1 : 0;
    return level == probe->blocked_level ? CAR_BLOCKED : CAR_CLEAR;
}

/* ADC1 为本模块独占，软件触发、单次单通道转换，每次替换序列的第 1 项。 */
static bool read_adc(uint32_t channel, uint16_t *raw)
{
    ADC_ChannelConfTypeDef config = {0};
    config.Channel = channel;
    config.Rank = 1;
    config.SamplingTime = ADC_SAMPLETIME_84CYCLES;
    if (HAL_ADC_ConfigChannel(&hadc1, &config) != HAL_OK ||
        HAL_ADC_Start(&hadc1) != HAL_OK)
        return false;

    bool ready = HAL_ADC_PollForConversion(&hadc1, 2) == HAL_OK;
    if (ready) *raw = (uint16_t)HAL_ADC_GetValue(&hadc1);
    return HAL_ADC_Stop(&hadc1) == HAL_OK && ready;
}

bool car_port_read(CarInput *input)
{
    if (!input) return false;
    CarInput frame = {0};
    frame.count = sizeof line_channels / sizeof line_channels[0];
    if (frame.count < 2 || frame.count > CAR_MAX_LINE_CHANNELS) return false;
    for (size_t i = 0; i < frame.count; ++i) {
        uint16_t raw;
        if (!read_adc(line_channels[i].channel, &raw) ||
            !car_line_strength(raw, line_channels[i].floor_ref,
                               line_channels[i].black_ref, &frame.line[i]))
            return false;
    }
    frame.left  = read_probe(&left_probe);
    frame.front = read_probe(&front_probe);
    frame.right = read_probe(&right_probe);
    *input = frame;
    return true;
}

static void write_wheel(const Wheel *wheel, float speed)
{
    if (wheel->inverted) speed = -speed;
    float magnitude = speed < 0.0f ? -speed : speed;
    if (magnitude > 1.0f) magnitude = 1.0f;
    uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim12) + 1u;
    uint32_t compare = (uint32_t)(magnitude * (float)period + 0.5f);
    /* TIM12 的比较寄存器为 16 位。 */
    if (compare > UINT16_MAX) compare = UINT16_MAX;
    HAL_GPIO_WritePin(GPIOG, wheel->in1, speed > 0.0f ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOG, wheel->in2, speed < 0.0f ? GPIO_PIN_SET : GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&htim12, wheel->pwm_channel, compare);
}

void car_port_set_wheels(CarWheels wheels)
{
    if (!isfinite(wheels.left) || !isfinite(wheels.right))
        wheels = (CarWheels){0.0f, 0.0f};
    bool moving = wheels.left != 0.0f || wheels.right != 0.0f;
    if (!moving) HAL_GPIO_WritePin(GPIOG, STANDBY_PIN, GPIO_PIN_RESET);
    write_wheel(&left_wheel, wheels.left);
    write_wheel(&right_wheel, wheels.right);
    if (moving) HAL_GPIO_WritePin(GPIOG, STANDBY_PIN, GPIO_PIN_SET);
}
