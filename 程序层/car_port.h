#ifndef CAR_PORT_H
#define CAR_PORT_H

#include "car_control.h"

/* 以下三个接口留给星火一号的板级工程实现。 */
uint32_t car_port_now_ms(void);

/* 填充一帧新鲜且一致的观测。读失败或只有过期数据时返回 false。
   未安装或尚未测到的方向填 CAR_UNKNOWN。数字循迹输入可直接映射为 0/1000。 */
bool car_port_read(CarInput *input);

/* 同时更新两个轮子的归一化驱动指令。两轮正值都表示车体向前。
   有编码器时可映射为目标轮速，无编码器时可映射为开环驱动量。 */
void car_port_set_wheels(CarWheels wheels);

#endif
