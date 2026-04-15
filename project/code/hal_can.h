// filepath: hal_can.h
// CAN 分量逻辑层 - CAN 通信抽象
// 用于处理 CAN FD 数据收发和消息解析

#ifndef __HAL_CAN_H__
#define __HAL_CAN_H__

#include "zf_common_headfile.h"
#define CAN_DEBUG_PRINTF 1 // 1为开启CAN调试信息输出，0为关闭
// ================================ CAN 消息定义 ================================

typedef struct
{
    uint32_t id;     // CAN 消息 ID
    uint8_t dlc;     // 数据长度 4位(二进制表示，限1-8)
    uint8_t data[8]; // 数据内容(支持0-8字节)
} can_frame_t;

// ================================ 函数声明 ================================

// CAN 初始化
// 功能: 初始化 CAN 硬件，设置波特率，使能中断
// 返回: 0 成功，-1 失败
int32_t hal_can_init(void);

// CAN 发送数据
// 参数:
//   - frame: CAN 数据帧指针
// 返回: 0 成功，-1 失败
int32_t hal_can_send(can_frame_t *frame);

// CAN 接收数据 (非阻塞)
// 参数:
//   - frame: CAN 数据帧指针，接收数据
// 返回: 1 有新数据，0 无数据，-1 错误
int32_t hal_can_receive(can_frame_t *frame);

// // CAN 接收运动控制命令
// // 返回: 1 有新命令，0 无新命令，-1 错误
// int32_t hal_can_receive_motion_cmd(void);

// CAN 获取最后接收的错误码
// 返回: 错误码 (0 无错, >0 有错)
uint32_t hal_can_get_error(void);

// CAN 清除接收缓冲区
void hal_can_clear_rx_buffer(void);

// 测量HFCLK2频率的函数，单位Hz，can总线频率一般即为HFCLK2的频率
uint32_t Check_CLK_HF2(void);

uint8 can_send_motion(int16 distance_x, int16 distance_y);

void hal_canfd_rx_callback(bool bRxFifoMsg, uint8_t u8MsgBufOrRxFifoNum, cy_stc_canfd_msg_t *pstcCanFDmsg);

#endif // __HAL_CAN_H__
