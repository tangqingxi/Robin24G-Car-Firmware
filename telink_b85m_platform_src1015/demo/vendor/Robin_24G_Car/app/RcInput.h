#ifndef RC_INPUT_H
#define RC_INPUT_H

// 一包遥控数据的解码结果。
// packet_valid=0 可能是全零心跳或原始通道越界；无论哪种，key 都已经消费，
// 急停/解锁事件不会因为摇杆数据无效而丢失。
// 事件按值返回；cmd 位于偏移 12，结构体基址显式对齐到 4 字节。
typedef struct __attribute__((aligned(4))) {
	unsigned char packet_valid; // 1=四路原始通道均在有效范围并已更新 cmd
	unsigned char heartbeat;    // 1=全零心跳包，只刷新链路和按键
	unsigned short key;         // 遥控按键位图，0001/0002/0004 见 FlightSafety
	unsigned short raw[4];      // 原始通道：油门/旋转/前后/左右（0x0400..0x1C00）
	int cmd[4];                 // 解码杆量：油门/偏航/俯仰/横滚，满行程 ±307
} RcInputEvent;

// 两个 32 位时间戳放在结构体最前，避免 -fpack-struct 把 pkt_tick/link_tick
// 挤到非 4 字节偏移。时间戳单位均为系统 tick，由 clock_time() 给出。
typedef struct __attribute__((aligned(4))) {
	unsigned int pkt_tick;      // 最近一次有效摇杆包的到达时刻
	unsigned int link_tick;     // 最近一次任意遥控包的到达时刻
	int cmd[4];                 // 最近一次有效解码杆量，油门/偏航/俯仰/横滚
	unsigned short key;         // 最近一包按键值
	unsigned char cmd_ok;       // 1=摇杆数据未超过 200 ms 指令超时
	unsigned char link;         // 1=链路未超过 500 ms 失联超时
	unsigned char have_pkt;     // 1=收到过有效摇杆包，可判断指令超时
	unsigned char have_link;    // 1=收到过任意包，可判断链路超时
} RcInput;

void RcInput_Init(RcInput *rc);

// 解析一包原始遥控数据并刷新链路状态。raw 参数顺序为油门、旋转、前后、左右；
// 只有四路都在有效范围且不是全零心跳时才更新 cmd 并置 packet_valid=1。
RcInputEvent RcInput_OnPacket(RcInput *rc, unsigned short thr,
							  unsigned short rot, unsigned short fb,
							  unsigned short lr, unsigned short key,
							  unsigned int now);

// 每个控制拍调用，用当前 tick 检查指令超时（200 ms）和链路超时（500 ms）。
void RcInput_UpdateTimeouts(RcInput *rc, unsigned int now);

#endif /* RC_INPUT_H */
