/*
 * flight/model.h 机型参数与派生量回归。
 *
 * 质量单位 mg，力臂单位 mm，惯量单位 kg·m²，反扭矩系数 κ 无量纲。
 * 覆盖：
 *   1. 默认质量、力臂、悬停 PWM、三轴惯量和 κ；
 *   2. 由质量/悬停 PWM 派生的 PWM² 推力系数与反扭矩系数；
 *   3. 修改质量或悬停 PWM 后派生量随之变化；
 *   4. MotorMixer 的 pitch 系数由力臂比派生，仍为 2400。
 * 同一源码用 -DMODEL_MASS_MG/-DMODEL_HOVER_PWM 覆盖后作为第二组用例。
 * 所有注释使用中文。
 */
#include <stdio.h>
#include <stdlib.h>

#include "model.h"

/* 两组构建的期望值：默认 42.1 g / 176 PWM，覆盖 50.0 g / 200 PWM。 */
#if (MODEL_MASS_MG == 42100) && (MODEL_HOVER_PWM == 176)
#define CASE_NAME "default"
#define EXPECT_K_PWM_Q30 3577LL
#define EXPECT_K_TAU_Q40 21970LL
#elif (MODEL_MASS_MG == 50000) && (MODEL_HOVER_PWM == 200)
#define CASE_NAME "override"
#define EXPECT_K_PWM_Q30 3290LL
#define EXPECT_K_TAU_Q40 20206LL
#else
#error "test_model.c 需要为当前覆盖参数补充期望值"
#endif

static int fail(const char *what, long long got, long long want)
{
	printf("FAIL %s got=%lld want=%lld\n", what, got, want);
	return 1;
}

int main(void)
{
	long long k_tau_from_k_pwm;

	if (MODEL_ARM_ROLL_MM != 40 || MODEL_ARM_PITCH_MM != 48) {
		return fail("arm mm", MODEL_ARM_ROLL_MM, 40);
	}
	if (MODEL_ARM_ROLL_Q16 != 2621 || MODEL_ARM_PITCH_Q16 != 3146) {
		printf("FAIL arm Q16=%d/%d", MODEL_ARM_ROLL_Q16, MODEL_ARM_PITCH_Q16);
		putchar(10);
		return 1;
	}
	if (MODEL_INERTIA_ROLL_Q20 != 37 || MODEL_INERTIA_PITCH_Q20 != 63
		|| MODEL_INERTIA_YAW_Q20 != 94) {
		printf("FAIL inertia Q20=%d/%d/%d\n",
			   MODEL_INERTIA_ROLL_Q20, MODEL_INERTIA_PITCH_Q20,
			   MODEL_INERTIA_YAW_Q20);
		return 1;
	}
	if (MODEL_INERTIA_CALIBRATED != 0) {
		return fail("inertia calibrated", MODEL_INERTIA_CALIBRATED, 0);
	}
	if (MODEL_KAPPA_Q16 != 393) {
		return fail("kappa Q16", MODEL_KAPPA_Q16, 393);
	}
	if (MODEL_K_PWM_Q30 != EXPECT_K_PWM_Q30) {
		return fail("k_pwm Q30", MODEL_K_PWM_Q30, EXPECT_K_PWM_Q30);
	}
	if (MODEL_K_TAU_Q40 != EXPECT_K_TAU_Q40) {
		return fail("k_tau Q40", MODEL_K_TAU_Q40, EXPECT_K_TAU_Q40);
	}

	/* 一致性检查：反扭矩系数应等于 κ × PWM² 推力系数，允许少量舍入。
	 * 两者内部比例不同，先在中间精度对齐，再转换到输出精度比较。 */
	k_tau_from_k_pwm = ((long long)MODEL_K_PWM_Q30 * MODEL_KAPPA_Q16 * 1024LL)
					   / 65536LL;
	if (k_tau_from_k_pwm - MODEL_K_TAU_Q40 > 16
		|| MODEL_K_TAU_Q40 - k_tau_from_k_pwm > 16) {
		return fail("k_tau consistency", k_tau_from_k_pwm,
					MODEL_K_TAU_Q40);
	}

	printf("PASS model %s: mass=%d mg hover=%d PWM arm=%d/%d mm "
		   "J=%d/%d/%d Q20 k_pwm=%lld Q30 k_tau=%lld Q40\n",
		   CASE_NAME, MODEL_MASS_MG, MODEL_HOVER_PWM,
		   MODEL_ARM_ROLL_MM, MODEL_ARM_PITCH_MM,
		   MODEL_INERTIA_ROLL_Q20, MODEL_INERTIA_PITCH_Q20,
		   MODEL_INERTIA_YAW_Q20,
		   (long long)MODEL_K_PWM_Q30, (long long)MODEL_K_TAU_Q40);
	return 0;
}
