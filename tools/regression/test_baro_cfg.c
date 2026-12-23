/*
 * LPC2623 配置回读主机回归。
 *
 * 只提供 i2c_read_reg_s2，若实现误走 s1 会在链接期失败；同时检查寄存器
 * 地址、逐项成功标志和失败时固定 0xFF。
 * 配置寄存器中 0x63/0x80 为压力/温度采样率与过采样组合，0x07 为
 * 连续测量模式位；单项 I2C 失败时该项必须显示 0xFF，不能回退成默认值。
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "BaroMeasure.h"
#include "FlightConfig.h"
#include "PressSen_Lpc2623.h"

static u8 cfg_fail[3];
static u8 cfg_seen[3];
static u8 cfg_calls;
static u8 reg_values[3] = {0x63, 0x80, 0x07};

u8 LPC2623_CheckId(void) { return 0; }
void LPC2623_rateset(u8 sensor, u8 rate, u8 oversampling)
{
	(void)sensor; (void)rate; (void)oversampling;
}
void LPC2623_start_continuous(u8 mode) { (void)mode; }
u8 LPC2623_ReadReady(u8 *bits) { *bits = 0; return 0; }
u8 LPC2623_ReadRaw(s32 *value) { *value = 1000000; return 1; }
u8 LPC2623_ReadTempRaw(s32 *value) { *value = 93000; return 0; }
u8 LPC2623_ReadCalibration(u8 block[LPC2623_CALIB_BYTES], u8 *cfg)
{
	memset(block, 0, LPC2623_CALIB_BYTES);
	*cfg = 3;
	return 0;
}

u8 i2c_read_reg_s2(u8 reg, u8 *value)
{
	u8 idx;
	if (reg == 0x06) idx = 0;
	else if (reg == 0x07) idx = 1;
	else if (reg == 0x08) idx = 2;
	else return 1;
	cfg_seen[idx] = 1;
	cfg_calls++;
	if (cfg_fail[idx]) {
		*value = 0x00;
		return 1;
	}
	*value = reg_values[idx];
	return 0;
}

int main(void)
{
	BaroMeasureConfig cfg;

	BaroMeasure_Init(0);
	BaroMeasure_GetConfig(&cfg);
	assert(cfg_calls == 3);
	assert(cfg_seen[0] && cfg_seen[1] && cfg_seen[2]);
	assert(cfg.prs_ok && cfg.tmp_ok && cfg.meas_ok);
	assert(cfg.prs_cfg == 0x63 && cfg.tmp_cfg == 0x80
		   && (cfg.meas_cfg & 0x07) == 0x07);

	// 单项失败不能把默认值当成有效回读，只有该项置 0xFF 且 ok=0。
	memset(cfg_fail, 0, sizeof(cfg_fail));
	cfg_fail[1] = 1;
	BaroMeasure_Init(0);
	BaroMeasure_GetConfig(&cfg);
	assert(cfg.prs_ok && !cfg.tmp_ok && cfg.meas_ok);
	assert(cfg.prs_cfg == 0x63 && cfg.tmp_cfg == 0xFF
		   && cfg.meas_cfg == 0x07);

	memset(cfg_fail, 0, sizeof(cfg_fail));
	cfg_fail[0] = 1;
	cfg_fail[2] = 1;
	BaroMeasure_Init(0);
	BaroMeasure_GetConfig(&cfg);
	assert(!cfg.prs_ok && cfg.tmp_ok && !cfg.meas_ok);
	assert(cfg.prs_cfg == 0xFF && cfg.tmp_cfg == 0x80
		   && cfg.meas_cfg == 0xFF);

	printf("PASS baro cfg: s2 read 0x06/0x07/0x08, per-reg fail -> 0xFF\n");
	return 0;
}
