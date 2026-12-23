#include "FlightConfig.h"
#include "BaroVerticalEstimate.h"
#include "BaroFit.h"
#include "FlightTuning.h"
#include "BaroVerticalAlpha.h"

/* 与 BaroHb 相同的状态位定义；估计器只关心零点已建立、样本有效和
 * 过期恢复这三种状态。 */
#define BVE_FLAG_ZERO       0x01u
#define BVE_FLAG_VALID      0x02u
#define BVE_FLAG_RECOVER    0x08u

#define BVE_WINDOW          C_VERTICAL_VZ_WINDOW_POINTS
#define BVE_MAX_AGE_TICKS   ((u32)C_BARO_MAX_AGE_MS * FLIGHT_TICKS_PER_MS)
/* 正常气压采样周期约 15.6 ms；允许两倍周期用于调度抖动，
 * 超过后不再把旧高度灌入 5 ms 网格。 */
#define BVE_SAMPLE_GAP_TICKS \
	((2u * CLOCK_SYS_CLOCK_HZ) / C_BARO_SAMPLE_HZ)

/* 窗口上限取 150 点：此时最小二乘分母与换算比例的余数乘积仍在
 * 32 位无符号范围内，不会溢出。控制拍必须是 200 Hz，
 * 这样相邻高度点恰好隔 5 ms。 */
#if FLIGHT_LOOP_HZ != 200 || BVE_WINDOW < 2u || BVE_WINDOW > 150u
#error "垂向估计需要 200 Hz 控制拍和 2 至 150 点窗口"
#endif

static s16 s_height_ring[BVE_WINDOW]; // 最近若干拍的高度，相对首点，单位 mm
static BaroFit s_fit;                 // 相对毫米高度的滑动拟合累加量
static s32 s_origin_mm;               // 环形窗口的参考高度，单位 mm
static u8 s_head;                     // 环形缓冲区写指针
static u8 s_count;                    // 窗口内已有点数，最大 BVE_WINDOW

static s32 s_h_q16;                   // 低通后的高度，65536 表示 1 m，向上为正
static s32 s_vz_q16;                  // 拟合垂速，65536 表示 1 m/s，向上为正
static s32 s_h_rem;                   // 高度低通每拍舍入余数，单位 1/65536 m
static s32 s_hb_q16;                  // 最近一次 HB 输入，单位同 s_h_q16
static u8 s_have;                     // 是否已经对齐过首个有效高度
static u8 s_pending;                  // 是否有尚未被 Step 消费的新 HB
static u8 s_sample_flags;             // 新 HB 附带的状态位
static u8 s_have_last;                // 是否已有上一有效 HB
static u8 s_stale;                    // 1=超过允许采样间隔，窗口已停止推进
static u32 s_last_sample_tick;        // 最近有效 HB 的 24 MHz 时间戳
static u32 s_last_step_tick;          // 上次成功推进高度的 24 MHz 时间戳
static u32 s_last_seq;                // 最近有效 HB 的序号，用于去重

/* 高度一阶低通推进一步：h ← h + α·(HB - h)。
 * α 由 FlightTuning.h 的截止频率生成，9509 表示 0.1451（约 5 Hz），
 * 每拍更新一次（200 Hz）。差值按高/低 16 位拆开相乘，避免
 * “差值×α”在 32 位中间量溢出；s_h_rem 保存被截断的小数部分。 */
static void bve_height_step(void)
{
	const u32 alpha = C_VERTICAL_HEIGHT_ALPHA_Q16; // 65536 表示 1.0
	s32 diff = s_hb_q16 - s_h_q16;
	u8 neg = diff < 0;
	u32 mag = neg ? (u32)(-(diff + 1)) + 1u : (u32)diff;
	u32 low_product = (mag & 0xFFFFu) * alpha;    // 低 16 位差值乘系数
	u32 rem = (u32)(s_h_rem < 0 ? -s_h_rem : s_h_rem)
		+ (low_product & 0xFFFFu);                // 累加上一拍的小数余数
	s32 step = (s32)((mag >> 16) * alpha + (low_product >> 16) + (rem >> 16));

	s_h_rem = (s32)(rem & 0xFFFFu);               // 只保留不足 1 的余数
	if (neg) s_h_rem = -s_h_rem;
	s_h_q16 += neg ? -step : step;
}

/* 清空拟合窗口和垂速；窗口中断、控制拍跳变或无效样本时调用。
 * 高度 s_h_q16 本身保留，等下一次有效样本或恢复时重新对齐。 */
static void bve_reset_fit(void)
{
	s_head = 0;
	s_count = 0;
	s_fit = (BaroFit){0};
	s_vz_q16 = 0;
}

// 复位高度、低通余数和拟合窗口；上电和无效气压样本时使用。
static void bve_reset(void)
{
	s_h_q16 = 0;
	s_h_rem = 0;
	s_have = 0;
	s_stale = 0;
	bve_reset_fit();
}

/* 把当前高度压入毫米滑动窗口，窗口每 5 ms 增加一点。
 * 高度先按四舍五入从 1/65536 m 转成整毫米；窗口元素是相对首点的毫米值，
 * 用 16 位有符号数保存，所以相对高度必须落在 ±32767 mm 内。 */
static void bve_push_height(void)
{
	s32 whole = s_h_q16 / 65536;             // 整数米
	s32 frac = s_h_q16 % 65536;              // 小数部分，单位 1/65536 m
	s32 height_mm = whole * 1000
		+ (frac * 1000 + (frac < 0 ? -32768 : 32768)) / 65536;
	s32 sample = height_mm - s_origin_mm;    // 相对窗口首点的毫米高度

	if (!s_count || sample < -32768 || sample > 32767) {
		/* 首个点，或相对高度超出 16 位毫米范围：以当前高度重新开始窗口，
		 * 避免截断后拟合出错误斜率。 */
		bve_reset_fit();
		s_origin_mm = height_mm;
		sample = 0;
	}
	if (s_count == BVE_WINDOW) {
		/* 窗口已满：替换最旧点，其余点的拟合权重整体减一。 */
		BaroFit_Replace(&s_fit, BVE_WINDOW, s_height_ring[s_head], sample);
	} else {
		/* 窗口未满：新点追加到下标 s_count。 */
		BaroFit_Append(&s_fit, s_count, sample);
		s_count++;
	}
	s_height_ring[s_head] = (s16)sample;
	if (++s_head == BVE_WINDOW) s_head = 0;

	if (s_count == BVE_WINDOW) {
		/* 斜率以 200 Hz 采样，scale=1200 直接把相对毫米/拍换成 mm/s；
		 * 再四舍五入成 65536 表示 1 m/s 的整数。 */
		s32 mm_s = BaroFit_Slope(&s_fit, BVE_WINDOW, 1200u);
		s32 rem = mm_s % 1000;
		s_vz_q16 = (mm_s / 1000) * 65536
			+ (rem * 65536 + (rem < 0 ? -500 : 500)) / 1000;
	}
}

// 上电复位：清空高度、拟合窗口、去重时间戳和所有状态标志。
void BaroVerticalEstimate_Init(void)
{
	bve_reset();
	s_hb_q16 = 0;
	s_origin_mm = 0;
	s_pending = 0;
	s_sample_flags = 0;
	s_have_last = 0;
	s_last_sample_tick = 0;
	s_last_step_tick = 0;
	s_last_seq = 0;
}

// 缓存一个新的 HB 供后续控制拍消费；同一序号或同一时间戳重复送达时
// 直接忽略，避免同一气压样本被重复计入拟合窗口。
void BaroVerticalEstimate_OnSample(u32 sample_tick, u32 seq, s32 hb_q16,
								   u8 hb_flags)
{
	if (s_have_last
		&& (seq == s_last_seq || sample_tick == s_last_sample_tick)) {
		return;
	}
	s_have_last = 1;
	s_last_seq = seq;
	s_last_sample_tick = sample_tick;
	s_hb_q16 = hb_q16;
	s_sample_flags = hb_flags;
	s_pending = 1;
}

void BaroVerticalEstimate_Step(u32 now)
{
	u8 align = 0;
	u32 dt;

	if (s_pending) {
		s_pending = 0;
		/* 零点未建立或样本无效时不能用于高度，直接清空状态。 */
		if ((s_sample_flags & (BVE_FLAG_ZERO | BVE_FLAG_VALID))
			!= (BVE_FLAG_ZERO | BVE_FLAG_VALID)) {
			bve_reset();
			return;
		}
		align = !s_have || (s_sample_flags & BVE_FLAG_RECOVER)
				|| s_stale;
	}
	/* 最近有效样本超过 2.5 s 未更新：气压链路已过期，清空状态。 */
	if ((u32)(now - s_last_sample_tick) > BVE_MAX_AGE_TICKS) {
		bve_reset();
		return;
	}
	/* 超过允许的采样间隔：停止把最后高度继续推进 5 ms 拟合网格。
	 * 保留已有窗口和垂速值，但 GetControl 标记为陈旧，防止把
	 * “最后高度重复 200 次”拟合出的 0 m/s 当成有效实测垂速。 */
	if ((u32)(now - s_last_sample_tick) > BVE_SAMPLE_GAP_TICKS) {
		s_stale = 1;
		return;
	}
	if (align) {
		/* 首个有效样本、恢复标志或断流恢复：从当前 HB 重填窗口。 */
		bve_reset_fit();
		s_h_q16 = s_hb_q16;
		s_h_rem = 0;
		s_have = 1;
		s_stale = 0;
	} else {
		if (s_stale || !s_have) return;
		dt = now - s_last_step_tick;
		if (!dt) return;
		/* 跳拍打断拟合所需的 5 ms 网格，从当前拍重填窗口。 */
		if (dt < FLIGHT_PERIOD_TICKS / 2u
			|| dt > FLIGHT_PERIOD_TICKS + FLIGHT_PERIOD_TICKS / 2u) {
			bve_reset_fit();
		}
		bve_height_step();
	}
	bve_push_height();
	s_last_step_tick = now;
}

u8 BaroVerticalEstimate_GetControl(u32 now, s32 *h_q16, s32 *vz_q16,
								   u32 *sample_tick)
{
	if (h_q16) *h_q16 = s_h_q16;
	if (vz_q16) *vz_q16 = s_vz_q16;
	if (sample_tick) *sample_tick = s_last_sample_tick;
	return !s_stale && s_count == BVE_WINDOW
		&& (u32)(now - s_last_sample_tick) <= BVE_MAX_AGE_TICKS;
}

#ifdef FLIGHT_HOST_TEST
s32 BaroVerticalEstimate_GetHeightAlphaQ16(void)
{
	return C_VERTICAL_HEIGHT_ALPHA_Q16;
}
#endif
