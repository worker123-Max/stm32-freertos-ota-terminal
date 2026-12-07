#ifndef __MODBUS_MASTER_H
#define __MODBUS_MASTER_H

#include "stdint.h"

/* 温湿度原始值（放大100倍） */
typedef struct {
    int16_t  temperature;   /* 温度，除以100得摄氏度，可为负数 */
    uint16_t humidity;      /* 湿度，除以100得百分比 */
    uint8_t  valid;         /* 1=本次读取成功 */
} TH_Data;

/* 初始化：PA2/PA3(USART2) + PB0 做 RS485 模块 EN 方向脚 */
void Modbus_RS485_Init(void);

/* 通用读寄存器：addr=从机地址, reg=起始寄存器, num=寄存器个数, regs=结果(16位原始值) */
uint8_t Modbus_ReadRegs(uint8_t addr, uint16_t reg, uint8_t num, uint16_t *regs);

/* 读地址1温湿度变送器：寄存器0000=温度(int16 ÷100)，0001=湿度(uint16 ÷100) */
uint8_t Modbus_ReadTempHumi(TH_Data *data);

/* 倾角数据（从机算好，放大100倍） */
typedef struct {
    int16_t pitch;      /* 俯仰角，除以100得度 */
    int16_t roll;       /* 横滚角，除以100得度 */
    uint8_t valid;      /* 1=本次读取成功 */
} Angle_Data;

/* 读地址2 从机：0000=Pitch×100，0001=Roll×100（角度由从机算好） */
uint8_t Modbus_ReadAngle(Angle_Data *data);

/* Debug: last response byte count and first 8 bytes */
extern uint8_t g_mb_rx_cnt;
extern uint8_t g_mb_rx[8];

#endif
