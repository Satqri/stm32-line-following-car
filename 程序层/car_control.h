#ifndef CAR_CONTROL_H
#define CAR_CONTROL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* 从车头朝前看，通道按从左到右的顺序排列，按等间距安装。 */
#define CAR_MAX_LINE_CHANNELS 8u

typedef enum {
    CAR_UNKNOWN = 0, CAR_CLEAR, CAR_BLOCKED
} CarObstacle;

typedef struct {
    size_t count;                          /* 有效通道数，2 至 8 */
    uint16_t line[CAR_MAX_LINE_CHANNELS];  /* 0 表示底色，1000 表示黑线 */
    CarObstacle left, front, right;        /* 每个方向的本次观测 */
} CarInput;

typedef struct {
    float left, right;    /* 左右轮指令均在 [-1, 1]，正值前进，0 停止 */
} CarWheels;

typedef enum {
    CAR_FOLLOW, CAR_WAIT, CAR_BYPASS, CAR_REJOIN, CAR_SEARCH, CAR_STOPPED
} CarMode;

/* 调用方分配一个实例，读取 mode 可观察运行状态，其余字段由算法维护。 */
typedef struct {
    CarMode mode;
    uint32_t entered_ms, last_step_ms, first_seen_ms;
    float previous_error;
    bool have_error, confirming, left_original_line;
    int last_line_side, bypass_side;  /* -1 向左，+1 向右，0 尚无方向 */
    unsigned phase;
    CarWheels wheels;
} CarControl;

/* 单路标定，可处理黑线读数高、低两种极性。黑白参考相同则返回 false。 */
bool car_line_strength(uint16_t raw, uint16_t floor_ref, uint16_t black_ref,
                       uint16_t *strength);

/* 有可辨认的线时写入偏差（最左 -1，正中 0，最右 +1）并返回 true。
   返回 false 时不写 error。 */
bool car_line_error(const uint16_t *line, size_t count, float *error);

/* 上电或手动重新开始时调用，now_ms 为单调递增的毫秒计数，允许回绕。 */
void car_control_init(CarControl *car, uint32_t now_ms);

/* 每次消费一帧新数据，返回本周期的轮指令。读取失败时传 NULL。
   car 须指向已初始化的实例。CAR_STOPPED 锁定零输出，直到显式重新初始化。 */
CarWheels car_control_step(CarControl *car, const CarInput *input, uint32_t now_ms);

#endif
