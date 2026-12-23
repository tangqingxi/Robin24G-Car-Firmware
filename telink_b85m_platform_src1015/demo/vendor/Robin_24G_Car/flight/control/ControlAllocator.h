#ifndef CONTROL_ALLOCATOR_H
#define CONTROL_ALLOCATOR_H

#include <types.h>

/*
 * 十字型机架控制分配。
 *
 * 输入：
 *   总推力 T_d，沿机体向上方向，单位 N；
 *   三轴目标力矩，按横滚、俯仰、偏航排列，单位 N·m。
 *
 * 输出：
 *   四路带符号目标推力，顺序为前、后、左、右，单位 N。
 *   T_d 和力矩都不限幅，四路请求也不裁剪或重新分配。
 *   valid=1 表示输入与运算有效；
 *   feasible=1 表示四路请求都在当前推力模型范围内。
 *   负推力或超过单路模型上限时保留请求值，但 feasible=0。
 *   输入无效、模型参数非法或结果无法表示时，四路清零且 valid=0。
 *
 * 分配矩阵（Lr、Lp 为滚转/俯仰力臂，κ 为反扭矩与推力之比）：
 *   [ T  ]   [  1    1    1    1  ] [ f_front ]
 *   [ τx ] = [  0    0    Lr  -Lr ] [ f_rear  ]
 *   [ τy ]   [ Lp  -Lp    0    0  ] [ f_left  ]
 *   [ τz ]   [ -κ   -κ    κ    κ  ] [ f_right ]
 *
 * 解析解：
 *   f_front = T/4 + τy/(2×Lp) − τz/(4×κ)
 *   f_rear  = T/4 − τy/(2×Lp) − τz/(4×κ)
 *   f_left  = T/4 + τx/(2×Lr) + τz/(4×κ)
 *   f_right = T/4 − τx/(2×Lr) + τz/(4×κ)
 *
 * 整数字段与物理量的关系：
 *   总推力和四路推力整数除以 65536 得到 N，整数 65536 表示 1.0 N；
 *   三轴力矩整数除以 1048576 得到 N·m，整数 1049 约表示 0.001 N·m。
 */

typedef struct __attribute__((aligned(4))) {
	s32 thrust_q16[4];      // 前、后、左、右四路目标推力，单位 N
	u8 valid;               // 1=输入和运算有效
	u8 feasible;            // 1=四路请求都在推力模型范围内
} ControlAllocatorOutput;

/*
 * 每个控制拍调用一次。
 *   total_q16    总推力，单位 N；负值无效，零有效
 *   tau_q20      三轴目标力矩，单位 N·m
 *   input_valid  1=总推力和力矩来自同一有效控制拍
 *   out          四路目标推力；失败时清零并置 valid=feasible=0
 */
void ControlAllocator_Update(s32 total_q16, const s32 tau_q20[3],
							 u8 input_valid, ControlAllocatorOutput *out);

#endif /* CONTROL_ALLOCATOR_H */
