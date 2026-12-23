/*
 * LPC2623 压力通道配置回归：直接编译真实驱动 LPC2623_rateset()，模拟 I2C。
 *
 * 重点确认诊断固件使用的 4 Hz、8 倍过采样确实编码为 PSR_CFG=0x23：
 *   bit[6:4] = 010 表示 4 Hz，bit[2:0] = 011 表示 8 倍过采样。
 * 速率单位 Hz，过采样为倍数。
 *
 * 说明：驱动源文件依赖板级 app_public_config.h / hw_gpio.h，主机回归只需
 * rateset 这一条路径，因此跳过该头的主体，仅提供 GPIO 类型占位和 I2C 桩。
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "types.h"

typedef int GPIO_PinTypeDef;          /* hw_gpio.h 只用于函数声明，主机侧占位 */
void WaitMs(u32 ms);

#define _APP_PUBLIC_CONFIG_H_         /* 跳过板级配置头主体 */
#include "../../telink_b85m_platform_src1015/demo/vendor/Robin_24G_Car/board/PressSen_Lpc2623.c"

static u8 last_reg;
static u8 last_value;
static unsigned writes;

u8 i2c_write_reg_s2(u8 reg, u8 value)
{
	last_reg = reg;
	last_value = value;
	writes++;
	return 0;
}

u8 i2c_read_reg_s2(u8 reg, u8 *value)
{
	(void)reg;
	if (value) {
		*value = 0;
	}
	return 0;
}

u8 i2c_read_regs_s2(u8 reg, u8 *buf, u8 len)
{
	(void)reg;
	if (buf) {
		memset(buf, 0, len);
	}
	return 0;
}

void WaitMs(u32 ms)
{
	(void)ms;
}

int main(void)
{
	writes = 0;
	LPC2623_rateset(PRESSURE_SENSOR, 4, 8);
	assert(writes == 1);
	assert(last_reg == REG_PSR_CFG);
	assert(last_value == 0x23);
	printf("PASS lpc2623 config: PRS_CFG=0x%02X (4 Hz, 8x oversampling)\n",
		   last_value);
	return 0;
}
