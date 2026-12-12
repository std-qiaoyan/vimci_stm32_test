#ifndef __BSP_FDCAN_H__
#define __BSP_FDCAN_H__

#include "main.h"
#include "fdcan.h"

#define hcan_t FDCAN_HandleTypeDef

/* M3508/C620 反馈帧(0x201~0x204)解析结果 */
typedef struct
{
    int16_t  angle;       /* 机械角度 0~8191 */
    int16_t  speed;       /* 转速, rpm */
    int16_t  current;     /* 实际转矩电流, ±16384 对应 ±20A */
    uint8_t  temp;        /* 温度, ℃ */
    uint8_t  online;      /* 至少收到过一帧反馈 */
    uint32_t last_tick;   /* 最近一次收到反馈的时刻(ms) */
} M3508_Feedback;

extern volatile M3508_Feedback g_m3508[4];

void bsp_can_init(void);
void can_filter_init(void);
uint8_t fdcanx_send_data(hcan_t *hfdcan, uint16_t id, uint8_t *data, uint32_t len);
uint8_t fdcanx_receive(hcan_t *hfdcan, uint16_t *rec_id, uint8_t *buf);
void m3508_send_current(hcan_t *hfdcan, const int16_t current[4]);

#endif /* __BSP_FDCAN_H__ */
