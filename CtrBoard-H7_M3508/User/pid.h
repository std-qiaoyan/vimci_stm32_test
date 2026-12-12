#ifndef __PID_H__
#define __PID_H__

#include <stdint.h>

/**
 * @brief  通用位置式 PID
 * @note   积分项带限幅和条件积分抗饱和, 微分作用在测量值上(避免目标突变冲击)
 */
typedef struct
{
    float kp;           /* 比例系数 */
    float ki;           /* 积分系数, 单位 1/s */
    float kd;           /* 微分系数, 单位 s */
    float integral;     /* 积分累加值(已乘 ki) */
    float prev_meas;    /* 上一次测量值, 用于微分 */
    float out_min;      /* 输出下限 */
    float out_max;      /* 输出上限 */
    float out;          /* 最近一次输出 */
    uint8_t initialized;/* 微分项是否已初始化 */
} PID_t;

void  PID_Init(PID_t *pid, float kp, float ki, float kd, float out_min, float out_max);
void  PID_Reset(PID_t *pid);
float PID_Update(PID_t *pid, float target, float meas, float dt);

#endif /* __PID_H__ */
