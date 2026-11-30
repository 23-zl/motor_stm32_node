/*
 * oled.c — 驱动板子上那块小屏幕，显示温度和三轴振动值
 *
 * 和云端网页没关系，这是本地显示，断电就灭。DisplayTask 每 500ms 调一次
 * OLED_Update() 刷新整屏。底下几个函数是往屏幕写命令、写像素、画字符这些
 * 脏活，最上面的 OLED_Update 才是给别人用的。
 */
#include "oled.h"
#include "oledfont.h"
#include <stdio.h>
#include <string.h>

extern I2C_HandleTypeDef hi2c1;

#define OLED_ADDR 0x78 // 0x3C << 1（个别模块是 0x7A，屏不亮时可尝试改这里）


/* 作用：给屏幕写一个命令字节（比如开显示、设对比度） */
void OLED_WR_CMD(uint8_t cmd) {
    uint8_t buf[2] = {0x00, cmd};
    HAL_I2C_Master_Transmit(&hi2c1, OLED_ADDR, buf, 2, 100);
}

/* 批量写数据：用 Mem_Write 把控制字节 0x40 当作"寄存器地址"，
 * 一条 I2C 事务写 len 个字节，比逐字节快一个数量级 */
static void OLED_WR_DATA_BATCH(const uint8_t *data, uint16_t len) {
    HAL_I2C_Mem_Write(&hi2c1, OLED_ADDR, 0x40, I2C_MEMADD_SIZE_8BIT,
                      (uint8_t *)data, len, 100);
}

/* 设置光标位置 (x:0-127, y:0-7页) */
void OLED_SetPos(uint8_t x, uint8_t y) {
    OLED_WR_CMD(0xB0 + y);
    OLED_WR_CMD(((x & 0xF0) >> 4) | 0x10);
    OLED_WR_CMD((x & 0x0F) | 0x00);
}


/* 作用：上电时给屏幕发一串配置命令，把它初始化好 */
void OLED_Init(void) {
    HAL_Delay(100);
    OLED_WR_CMD(0xAE); // 关闭显示
    OLED_WR_CMD(0xD5); // 设置时钟分频
    OLED_WR_CMD(0x80);
    OLED_WR_CMD(0xA8); // 设置多路复用率
    OLED_WR_CMD(0x3F);
    OLED_WR_CMD(0xD3); // 设置显示偏移
    OLED_WR_CMD(0x00);
    OLED_WR_CMD(0x40); // 设置起始行
    OLED_WR_CMD(0x8D); // 电荷泵设置
    OLED_WR_CMD(0x14); // 开启电荷泵
    OLED_WR_CMD(0x20); // 设置内存地址模式
    OLED_WR_CMD(0x00);
    OLED_WR_CMD(0xA1); // 段重定向设置
    OLED_WR_CMD(0xC8); // 扫描方向设置
    OLED_WR_CMD(0xDA); // 设置COM引脚硬件配置
    OLED_WR_CMD(0x12);
    OLED_WR_CMD(0x81); // 设置对比度
    OLED_WR_CMD(0xCF);
    OLED_WR_CMD(0xD9); // 设置预充电周期
    OLED_WR_CMD(0xF1);
    OLED_WR_CMD(0xDB); // 设置VCOMH
    OLED_WR_CMD(0x40);
    OLED_WR_CMD(0xA4); // 全局显示开启
    OLED_WR_CMD(0xA6); // 设置显示方式(正常)
    OLED_WR_CMD(0xAF); // 开启显示
    OLED_Clear();
}

/* 作用：把整屏写全 0，也就是熄灭所有像素 */
void OLED_Clear(void) {
    static const uint8_t zeros[128] = {0};   /* const 进 Flash，不占 RAM */
    uint8_t i;
    for (i = 0; i < 8; i++) {
        OLED_WR_CMD(0xB0 + i);
        OLED_WR_CMD(0x00);
        OLED_WR_CMD(0x10);
        OLED_WR_DATA_BATCH(zeros, 128);
    }
}

/* 显示一个字符 (size: 16) */
void OLED_ShowChar(uint8_t x, uint8_t y, uint8_t chr, uint8_t size) {
    uint8_t c = chr - ' ';
    if (size == 16) {
        if (c > 94) c = 0;   /* 防越界：字库只覆盖 ASCII 0x20~0x7E */
        OLED_SetPos(x, y);
        OLED_WR_DATA_BATCH(&F8X16[c * 16], 8);
        OLED_SetPos(x, y + 1);
        OLED_WR_DATA_BATCH(&F8X16[c * 16 + 8], 8);
    }
}

/* 作用：从 (x,y) 起连续显示一串字符，逐个调用 OLED_ShowChar */
void OLED_ShowString(uint8_t x, uint8_t y, const char *str, uint8_t size) {
    uint8_t j = 0;
    while (str[j] != '\0') {
        OLED_ShowChar(x + j * 8, y, str[j], size);
        j++;
        if (x + j * 8 > 120) break;
    }
}

/* 注意：不再每帧全屏 Clear（原来每 500ms 做约 2000 次 I2C 事务，太慢且抢锁）。
 * 改为固定宽度格式化，直接覆盖旧字符，效果等同清屏。
 * 全部用整数格式化（不依赖浮点 printf，省任务栈）。
 * spin：转圈符索引，帧刷新时肉眼可见；valid：是否已有真实数据，0 时显示 '!'。 */
void OLED_Update(int16_t temp_x10, uint16_t mg_x, uint16_t mg_y, uint16_t mg_z,
                 uint8_t spin, uint8_t valid) {
    static const char spin_chars[4] = {'|', '/', '-', '\\'};
    char buf[20];
    char sign = '+';
    int t = temp_x10;

    if (t < 0) { sign = '-'; t = -t; }

    snprintf(buf, sizeof(buf), "%c%d.%dC %c", sign, t / 10, t % 10,
             valid ? spin_chars[spin & 3] : '!');
    OLED_ShowString(0, 0, buf, 16);

    snprintf(buf, sizeof(buf), "Xrms:%4u mg", (unsigned)mg_x);
    OLED_ShowString(0, 2, buf, 16);

    snprintf(buf, sizeof(buf), "Yrms:%4u mg", (unsigned)mg_y);
    OLED_ShowString(0, 4, buf, 16);

    snprintf(buf, sizeof(buf), "Zrms:%4u mg", (unsigned)mg_z);
    OLED_ShowString(0, 6, buf, 16);
}
