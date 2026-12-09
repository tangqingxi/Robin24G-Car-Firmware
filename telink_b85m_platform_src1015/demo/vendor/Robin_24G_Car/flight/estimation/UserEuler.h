//********************************************************************
/*
 * UserEuler.h
 *
 *  姿态估计（定点四元数互补滤波）+ 台架姿态估计唯一配置来源
 *
 *  估计器流水线：
 *    1) 上电先用连续静止的加速度求初始横滚/俯仰，偏航置 0；
 *    2) 运行中陀螺梯形积分推进四元数；
 *    3) 加速度模长可信时，用“预测重力方向 × 实测重力方向”叉积做比例纠正；
 *    4) 每拍归一化，异常时保留上一拍 q 并返回 0。
 *
 *  说明：
 *    - 当前实飞基线使用 FlightLoop 的 200 Hz 调度，Euler_Update 使用相邻
 *      有效样本的实际 tick 间隔积分，不假定固定 5 ms；
 *    - 旧版欧拉角积分、ATAN_LUT 与旧姿态解算入口已删除，本文件只有一套四元数估计；
 *    - 全部使用 32 位整数（Q15 四元数、Q10 rad/s、mg 加速度），
 *      因为 TC32 工具链没有 libgcc/软浮点，float 无法链接；
 *    - 坐标约定：机体 FRD（+X 前、+Y 右、+Z 下），四元数 q=[w,x,y,z] 表示
 *      "机体 FRD → 局部水平系 H"的旋转；H 的 Z 轴向下、X 轴取上电时的机头方向，
 *      相对偏航从 0 开始；正放静止时 FRD 加速度约 (0,0,-1g)。
 */
//********************************************************************
#ifndef VENDOR_ROBIN_24G_CAR_USEREULER_H_
#define VENDOR_ROBIN_24G_CAR_USEREULER_H_
//********************************************************************
// 姿态数值参数统一由 FlightTuning.h 提供；本文件只保留结构和接口。
// 当前姿态估计路径固定启用；飞行控制/台架入口由 FlightConfig.h 的
// C_FLIGHT_CONTROL_EN、C_MAINT_269A_EN、C_RC_BRINGUP_EN 选择。
//********************************************************************
#include "FlightTuning.h"

//********************************************************************
// 定点类型
//********************************************************************
typedef signed int    att_i32;
typedef unsigned int  att_u32;
typedef unsigned char att_u8;
typedef unsigned short att_u16;

#define ATT_Q15_ONE   32768     // Q15 的 1.0

// 四元数姿态估计器状态
// 状态被 Euler_* 以指针整块访问；类型基址对齐到 4 字节，t_ms 放到两个 u8 之前，
// 避免 -fpack-struct 把 32 位时间戳放到奇数偏移。
typedef struct __attribute__((aligned(4))) {
	att_i32 q[4];              // 四元数 w, x, y, z（Q15）
	att_i32 gyro_prev[3];      // 上一拍角速度（Q10 rad/s），用于梯形积分
	att_i32 dq_rem[4];         // Δq 整数截断的余数（1/10000 LSB）
	att_i32 trap_rem[3];       // 梯形平均的余数（1/2 Q10），避免负数取整偏置
	att_u32 t_ms;              // 最近一次有效更新时刻（毫秒）
	att_u8  have_prev;         // 是否已有一拍角速度
	att_u8  ready;             // 姿态是否已就绪
} euler_q_t;

//********************************************************************
// 接口
//********************************************************************
void Euler_Reset(euler_q_t *m);

// 用静止样本的平均加速度初始化横滚/俯仰（偏航置 0，允许斜放、倒放启动）
// acc_mg: 机体 FRD 三轴加速度，单位 mg（1g = 1000）
// 返回 1 成功、0 失败（模长过小）
att_u8 Euler_InitFromAccel(euler_q_t *m, const att_i32 acc_mg[3], att_u32 t_ms);

// 单次更新：陀螺梯形积分 + 加速度比例纠偏
//   acc_mg   : 校准（并低通）后的机体 FRD 加速度，单位 mg
//   gyro_q10 : 扣零偏后的机体 FRD 角速度，单位 Q10 rad/s
//   dt_100us : 与上一有效样本的实际时间差，单位 0.1ms
// 加速度模长过小时只跳过纠偏，陀螺仍然照常积分
att_u8 Euler_Update(euler_q_t *m, const att_i32 acc_mg[3], const att_i32 gyro_q10[3],
                    att_i32 dt_100us, att_u32 t_ms);

#if C_ATT_KP_BENCH
/* 带显式 Q15 Kp 的同款更新：0.5/1.0/2.0 为 16384/32768/65536。
 * Kp=2.0 的乘积在函数内部用 64 位中间量，参数和状态仍为 32 位。 */
att_u8 Euler_UpdateKp(euler_q_t *m, const att_i32 acc_mg[3], const att_i32 gyro_q10[3],
                      att_i32 dt_100us, att_u32 t_ms, att_i32 kp_q15);
#endif

// 陀螺原始计数 → Q10 rad/s（先按 1/64 LSB 扣掉零偏，再乘移）
//   raw_lsb : 已经映射到 FRD 的原始计数
//   bias_q6 : 实测零偏，单位 1/64 LSB（例如 -1.1552 LSB → -74）
//   rem     : 每轴换算余数（调用者保持），把舍入丢掉的小数带到下一拍，
//             长期平均既不偏正也不偏负；静置时偏航不会一点点漂走
att_i32 Euler_GyroToQ10(att_i32 raw_lsb, att_i32 bias_q6, att_i32 *rem);

// 启动静止判定：这一拍是否可以计入"连续静止窗口"
//   acc_mg/gyr_q10 为校准后的值；prev_acc/have_prev 用于检查相邻样本的跳变
//   返回 1 静止、0 不静止（移动、倾斜过大或读数跳变）
att_u8 Euler_IsStill(const att_i32 acc_mg[3], const att_i32 gyr_q10[3],
                     const att_i32 prev_acc[3], att_u8 have_prev);

// 从四元数取欧拉角（单位 0.01 度）
//   右侧下沉横滚为正、抬头俯仰为正、俯视顺时针偏航为正
void Euler_GetEulerDeg100(const euler_q_t *m, att_i32 *roll, att_i32 *pitch, att_i32 *yaw);

// 只取偏航角（单位 0.01 度），用于偏航杆/回中锁存，不计算横滚和俯仰。
att_i32 Euler_GetYawDeg100(const euler_q_t *m);

//********************************************************************
#endif /* VENDOR_ROBIN_24G_CAR_USEREULER_H_ */
//********************************************************************
