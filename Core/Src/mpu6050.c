/*
 * mpu6050.c — 配置加速度传感器，把三轴读数拿回来
 *
 * 这个芯片只负责报"现在各轴加速度是多少"，它不知道什么叫故障。
 * 判断故障是后面 features.c 的事。
 *
 * 读数据有两条路：正常时从芯片自带的 FIFO 批量读；FIFO 卡住/溢出了就复位
 * 它，还不行就直接读加速度寄存器兜底。函数基本按一次采样的调用顺序排。
 */
#include "mpu6050.h"
#include "app_config.h"

extern I2C_HandleTypeDef hi2c1;

/* 温度校准偏置（℃，正=加）。若实测系统偏高/偏低，改 app_config.h 里的
 * TEMP_CAL_OFFSET 即可，不必动公式。 */

/* 写寄存器（带重试）：I2C 偶发错误时不至于把整条初始化链废掉 */
/* 作用：往芯片的 reg 地址写一个字节，失败重来 3 次；返回 1 成功 0 失败 */
static uint8_t write_reg(uint8_t reg, uint8_t val)
{
    // I2C 偶尔会抽风失败，最多重写 3 次，别让一次抖动毁掉整个初始化
    for (uint8_t i = 0; i < 3; i++) {
        // 往芯片的 reg 地址写 1 个字节 val
        if (HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, reg,
                              I2C_MEMADD_SIZE_8BIT, &val, 1, 100) == HAL_OK) {
            return 1;   // 写成功
        }
        HAL_Delay(2);   // 失败歇 2ms 再来
    }
    return 0;           // 三次都失败，报告"没写成"
}

/* 作用：从芯片的 reg 地址读一个字节回来 */
uint8_t MPU6050_ReadReg(uint8_t reg)
{
    uint8_t v = 0xFF;   // 默认 0xFF，读失败时看得出来
    HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &v, 1, 100);
    return v;           // 从芯片的 reg 地址读回 1 个字节
}

/* WHO_AM_I 正常应为 0x68；市面上的 GY-521 常见 MPU6500(0x70)/MPU9250(0x71)
 * 及国产兼容片(0x72/0x73/0x74)等，寄存器基本兼容但温度公式不同。 */
uint8_t MPU6050_WhoAmI(void)
{
    return MPU6050_ReadReg(0x75);
}

/* 芯片类型：1 = 真 MPU6050，0 = 兼容片（按 MPU6500 系列处理） */
static uint8_t s_is_mpu6050 = 1;
static int16_t s_lastTempRaw = 0;

uint8_t MPU6050_IsGenuine(void)
{
    return s_is_mpu6050;
}

/* 作用：上电配置这颗芯片——软复位、唤醒、设采样率/量程/FIFO；返回是否全部写成功 */
uint8_t MPU6050_Init(void)
{
    uint8_t ok = 1;     // 一路 &= 下来，只要有一个寄存器写失败就变 0

    HAL_Delay(50);      // 上电后等芯片稳定
    // 先问问它是真 MPU6050 还是兼容片，后面温度公式不一样
    s_is_mpu6050 = (MPU6050_WhoAmI() == 0x68) ? 1 : 0;
    /* 1) 软复位：清掉上电/上次运行遗留的状态（包括可能还开着的 SLEEP） */
    write_reg(0x6B, 0x80);
    HAL_Delay(100);     // 复位完等它缓过来

    /* 2) 唤醒 + 内部 8MHz 时钟 */
    ok &= write_reg(0x6B, 0x00);
    HAL_Delay(10);
    // 下面一条条设：采样率、滤波、量程、FIFO、中断
    ok &= write_reg(0x19, 0x01); /* 采样率 1kHz/(1+1)=500Hz */
    ok &= write_reg(0x1A, 0x01); /* DLPF 184Hz */
    ok &= write_reg(0x1C, 0x18); /* ±16g，2048 LSB/g */
    ok &= write_reg(0x23, 0x08); /* ACCEL_FIFO_EN：加速度写 FIFO */
    ok &= write_reg(0x38, 0x00); /* 关闭 MPU 中断（已改轮询 FIFO 方案） */
    ok &= write_reg(0x37, 0x00); /* INT 高电平有效推挽 */
    ok &= write_reg(0x6A, 0x40); /* USER_CTRL.FIFO_EN */
    return ok;          // 1=全部配置成功，0=有失败的
}

/* 作用：问芯片 FIFO 里现在攒了多少字节数据 */
uint16_t MPU6050_ReadFifoCount(void)
{
    uint8_t buf[2] = {0, 0};    // FIFO 计数是 2 字节
    if (HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, 0x72,
                         I2C_MEMADD_SIZE_8BIT, buf, 2, 100) != HAL_OK) {
        return 0;               // 读失败就当 FIFO 是空的
    }
    // 两个字节拼成一个数：高字节在前
    return (uint16_t)((buf[0] << 8) | buf[1]);
}

/* 复位 FIFO：MPU6050 的 FIFO 只有 1024 字节（500Hz 下约 340ms 数据），
 * 一旦溢出，器件会停止写入 FIFO 直到被复位——表现为"之后再也读不到样本"。
 * USER_CTRL(0x6A).FIFO_RESET 位自清零。 */
void MPU6050_ResetFifo(void)
{
    write_reg(0x6A, 0x44);   /* FIFO_EN | FIFO_RESET：带复位位写一次 */
    HAL_Delay(2);            // 复位位是这个芯片自己清的，等它清完
    write_reg(0x6A, 0x40);   /* 只保留 FIFO_EN：重新把 FIFO 打开 */
}

/* 阻塞读 FIFO：每 10ms 只有几十字节（@400kHz 约 1ms），比 DMA 环形模式可靠得多。
 * F1 HAL 的 I2C+DMA 环形模式存在"返回 HAL_OK 但数据为空"的隐患。 */
HAL_StatusTypeDef MPU6050_ReadFifo(uint8_t *buf, uint16_t len)
{
    return HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, 0x74,
                            I2C_MEMADD_SIZE_8BIT, buf, len, 100);
}

/* 保留 DMA 版本：若后续要验证 DMA 方案可切回（配合 HAL_I2C_MemRxCpltCallback） */
HAL_StatusTypeDef MPU6050_ReadFifoDMA(uint8_t *buf, uint16_t len)
{
    return HAL_I2C_Mem_Read_DMA(&hi2c1, MPU6050_ADDR, 0x74,
                                I2C_MEMADD_SIZE_8BIT, buf, len);
}

/* 读加速度原始值 0x3B~0x40（AX/AY/AZ 各 2 字节，大端）。FIFO 异常时的兜底通路。 */
HAL_StatusTypeDef MPU6050_ReadAccel(uint8_t *buf)
{
    return HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, 0x3B,
                            I2C_MEMADD_SIZE_8BIT, buf, 6, 100);
}

/* 温度原始值（0x41/0x42 大端 int16），校准与诊断用 */
int16_t MPU6050_ReadTempRaw(void)
{
    uint8_t buf[2] = {0, 0};
    HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, 0x41,
                     I2C_MEMADD_SIZE_8BIT, buf, 2, 100);
    s_lastTempRaw = (int16_t)((buf[0] << 8) | buf[1]);
    return s_lastTempRaw;
}

/* 作用：把上次读到的温度原始值取出来（不重新读芯片，省一次 I2C） */
int16_t MPU6050_LastTempRaw(void)
{
    return s_lastTempRaw;
}

/* 作用：读温度并按芯片型号换算成摄氏度 */
float MPU6050_ReadTemp(void)
{
    int16_t raw = MPU6050_ReadTempRaw();    // 先读芯片给的温度原始数
    float t;
    // 不同芯片的转换公式不一样，前面 Init 里已经认出来是哪种了
    if (s_is_mpu6050) {
        t = raw / 340.0f + 36.53f;      /* 真 MPU6050 */
    } else {
        t = raw / 333.87f + 21.0f;      /* MPU6500/9250 及兼容片 */
    }
    return t + TEMP_CAL_OFFSET;         /* 实测偏差用此常量一次性修正 */
}
