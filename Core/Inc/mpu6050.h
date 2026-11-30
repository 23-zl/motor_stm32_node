#ifndef MPU6050_H
#define MPU6050_H

#include "main.h"

uint8_t MPU6050_Init(void);              /* 返回 0 表示有寄存器写入失败 */
uint8_t MPU6050_ReadReg(uint8_t reg);
uint8_t MPU6050_WhoAmI(void);            /* 0x68=真 MPU6050，其它为兼容片 */
uint8_t MPU6050_IsGenuine(void);         /* 1=真 MPU6050，0=兼容片(MPU6500系列) */
uint16_t MPU6050_ReadFifoCount(void);
HAL_StatusTypeDef MPU6050_ReadFifo(uint8_t *buf, uint16_t len);      /* 阻塞读，推荐 */
HAL_StatusTypeDef MPU6050_ReadFifoDMA(uint8_t *buf, uint16_t len);   /* DMA 读，备用 */
HAL_StatusTypeDef MPU6050_ReadAccel(uint8_t *buf);                   /* 直读加速度 6 字节 */
void MPU6050_ResetFifo(void);                                        /* FIFO 溢出后复位 */
int16_t MPU6050_ReadTempRaw(void);                                   /* 温度原始 LSB */
int16_t MPU6050_LastTempRaw(void);                                   /* 上次读到的原始值 */
float MPU6050_ReadTemp(void);

#endif
