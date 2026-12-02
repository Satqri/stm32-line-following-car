#include "car_control.h"

/* 低速试车起点。速度为归一化指令，时间单位为 ms，Kd 按秒计算。 */
static const float cruise = 0.32f, kp = 0.30f, kd = 0.002f;
static const float turn_speed = 0.24f, bypass_speed = 0.32f, seek_speed = 0.22f;
static const float rise_per_second = 2.5f;
enum {
    MIN_PEAK = 450, MIN_CONTRAST = 220, NOISE_BAND = 100,
    MAX_STEP_MS = 100, SETTLE_MS = 150, CONFIRM_MS = 30,
    SEARCH_LIMIT_MS = 1600, REJOIN_LIMIT_MS = 2800
};
static const CarWheels stop = {0.0f, 0.0f};

/* 固定障碍物、局部直线赛道。转向符号相对已选的绕行侧，左右共用一张表。 */
static const struct {
    uint32_t ms;
    int turn;
} bypass_path[] = {
    {500,  1},   /* 朝空侧原地转约 45 度 */
    {1500, 0},   /* 斜向驶离黑线 */
    {500, -1},   /* 转回与原线大致平行 */
    {1450, 0},   /* 通过障碍物侧面 */
    {500, -1}    /* 朝原线斜转，随后直行寻线 */
};

typedef enum { BAD_FRAME, FLOOR, AMBIGUOUS, VISIBLE } LineReading;

static float clip(float x, float low, float high)
{
    if (x < low) return low;
    if (x > high) return high;
    return x;
}

bool car_line_strength(uint16_t raw, uint16_t floor_ref, uint16_t black_ref,
                       uint16_t *strength)
{
    if (!strength || floor_ref == black_ref) return false;
    float fraction = ((float)raw - floor_ref) / ((float)black_ref - floor_ref);
    *strength = (uint16_t)(1000.0f * clip(fraction, 0.0f, 1.0f) + 0.5f);
    return true;
}

static LineReading locate(const uint16_t *line, size_t n, float *error)
{
    if (!line || n < 2 || n > CAR_MAX_LINE_CHANNELS) return BAD_FRAME;
    uint16_t low = 1000, high = 0;
    for (size_t i = 0; i < n; ++i) {
        if (line[i] > 1000) return BAD_FRAME;
        if (line[i] < low) low = line[i];
        if (line[i] > high) high = line[i];
    }
    if (high < MIN_PEAK) return FLOOR;
    if (high - low < MIN_CONTRAST) return AMBIGUOUS;

    /* 去掉共同底色和小幅噪声后求重心，偏差与通道数无关。 */
    float weighted = 0.0f, total = 0.0f;
    for (size_t i = 0; i < n; ++i) {
        int weight = (int)line[i] - (int)low - NOISE_BAND;
        if (weight > 0) {
            float position = 2.0f * (float)i / (float)(n - 1) - 1.0f;
            weighted += position * (float)weight;
            total += (float)weight;
        }
    }
    *error = weighted / total;   /* MIN_CONTRAST > NOISE_BAND，至少一项有权重 */
    return VISIBLE;
}

bool car_line_error(const uint16_t *line, size_t count, float *error)
{
    return error && locate(line, count, error) == VISIBLE;
}

void car_control_init(CarControl *car, uint32_t now_ms)
{
    *car = (CarControl){ .mode = CAR_FOLLOW, .entered_ms = now_ms,
                         .last_step_ms = now_ms };
}

static void enter(CarControl *car, CarMode mode, uint32_t now)
{
    car->mode = mode;
    car->entered_ms = now;
    car->confirming = false;
    car->have_error = false;  /* 重获黑线的首帧只算比例项 */
}

static CarWheels halt(CarControl *car, uint32_t now)
{
    enter(car, CAR_STOPPED, now);
    return stop;
}

static CarWheels pivot(int side, float speed)
{
    return (CarWheels){(float)side * speed, -(float)side * speed};
}

static CarObstacle side_reading(const CarInput *in, int side)
{
    return side < 0 ? in->left : in->right;
}

static CarWheels follow(CarControl *car, float error, uint32_t dt_ms)
{
    float turn = kp * error;
    if (car->have_error && dt_ms > 0)
        turn += kd * (error - car->previous_error) * (1000.0f / (float)dt_ms);
    turn = clip(turn, -cruise, cruise);  /* 正常循迹时内侧轮最多减到零 */
    car->previous_error = error;
    car->have_error = true;
    if (error < -0.05f || error > 0.05f || car->last_line_side == 0)
        car->last_line_side = error > 0.0f ? 1 : -1;
    return (CarWheels){cruise + turn, cruise - turn};
}

static CarWheels choose_bypass(CarControl *car, const CarInput *in, uint32_t now)
{
    if (now - car->entered_ms < SETTLE_MS) return stop;
    if (in->front == CAR_CLEAR) {
        enter(car, CAR_FOLLOW, now);
        return stop;
    }
    if (in->left != CAR_CLEAR && in->right != CAR_CLEAR) return stop;
    car->bypass_side = in->left == CAR_CLEAR ? -1 : 1;
    car->phase = 0;
    car->left_original_line = false;
    enter(car, CAR_BYPASS, now);
    return stop;
}

static CarWheels bypass(CarControl *car, const CarInput *in, LineReading line,
                        uint32_t now)
{
    if (line == FLOOR) car->left_original_line = true;
    /* 仅最初的转出动作允许车头仍看见原障碍。 */
    if (car->phase != 0 && in->front == CAR_BLOCKED) return halt(car, now);
    if (now - car->entered_ms >= bypass_path[car->phase].ms) {
        ++car->phase;
        car->entered_ms = now;
        if (car->phase == sizeof bypass_path / sizeof bypass_path[0]) {
            enter(car, CAR_REJOIN, now);
            return stop;
        }
    }
    int direction = bypass_path[car->phase].turn * car->bypass_side;
    if (direction == 0) {
        if (in->front == CAR_BLOCKED) return halt(car, now);
        return (CarWheels){bypass_speed, bypass_speed};
    }
    if (side_reading(in, direction) != CAR_CLEAR) return halt(car, now);
    return pivot(direction, turn_speed);
}

static CarWheels find_line(CarControl *car, const CarInput *in, LineReading line,
                           float error, uint32_t now)
{
    bool rejoin = car->mode == CAR_REJOIN;
    uint32_t limit = rejoin ? REJOIN_LIMIT_MS : SEARCH_LIMIT_MS;
    if (now - car->entered_ms >= limit) return halt(car, now);
    if (rejoin && in->front == CAR_BLOCKED) return halt(car, now);
    if (rejoin && line == FLOOR) car->left_original_line = true;

    if (line == VISIBLE && (!rejoin || car->left_original_line)) {
        /* 一见线先停，连续确认后交回 PD，避免低速横穿窄线。 */
        if (!car->confirming) {
            car->confirming = true;
            car->first_seen_ms = now;
        }
        if (now - car->first_seen_ms >= CONFIRM_MS) {
            enter(car, CAR_FOLLOW, now);
            return follow(car, error, 0);
        }
        return stop;
    }
    car->confirming = false;
    if (rejoin) return (CarWheels){seek_speed, seek_speed};
    if (car->last_line_side && side_reading(in, car->last_line_side) == CAR_CLEAR)
        return pivot(car->last_line_side, seek_speed);
    return stop;     /* 上电尚未见线或搜索侧不明时，原地等候 */
}

static float ramp(float previous, float target, float rise)
{
    if (target == 0.0f || previous * target < 0.0f) return 0.0f;
    if (target > 0.0f) return clip(target, 0.0f, previous + rise);
    return clip(target, previous - rise, 0.0f);
}

CarWheels car_control_step(CarControl *car, const CarInput *in, uint32_t now)
{
    uint32_t dt = now - car->last_step_ms;
    car->last_step_ms = now;
    float error = 0.0f;
    LineReading line = in ? locate(in->line, in->count, &error) : BAD_FRAME;
    CarWheels target = stop;

    if (line == BAD_FRAME || (in->front != CAR_CLEAR && in->front != CAR_BLOCKED)
        || dt > MAX_STEP_MS) {
        target = halt(car, now);
    } else {
        if ((car->mode == CAR_FOLLOW || car->mode == CAR_SEARCH)
            && in->front == CAR_BLOCKED)
            enter(car, CAR_WAIT, now);
        if (car->mode == CAR_FOLLOW && line != VISIBLE)
            enter(car, CAR_SEARCH, now);

        switch (car->mode) {
        case CAR_FOLLOW: target = follow(car, error, dt); break;
        case CAR_WAIT:   target = choose_bypass(car, in, now); break;
        case CAR_BYPASS: target = bypass(car, in, line, now); break;
        case CAR_REJOIN:
        case CAR_SEARCH: target = find_line(car, in, line, error, now); break;
        case CAR_STOPPED: break;
        }
    }
    float rise = rise_per_second * (float)dt / 1000.0f;
    car->wheels.left = ramp(car->wheels.left, target.left, rise);
    car->wheels.right = ramp(car->wheels.right, target.right, rise);
    return car->wheels;
}
