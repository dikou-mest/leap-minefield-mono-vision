/*
  本文件用于放置小车工程的引脚与配置宏定义
  注意：中文注释请以 GB2312 保存（编辑器可能需手动设置编码）
  如果官方 SDK / 库中已有对应外设引脚宏，请在此处用注释标明并使用库中的宏。
  下面先给出占位的引脚宏，实际引脚由用户最终分配。
*/
#ifndef _APP_CONFIG_H_
#define _APP_CONFIG_H_

// ============================= CAN 通信配置 =============================
// CAN 使用由 SDK 提供的 canfd 驱动
#define CAN_BAUDRATE 500000 // CAN 波特率 500kbps

// CAN 外设时钟 (PCLK_CAN) — 设置为实际 CAN 外设时钟频率（Hz）。
// 80 MHz（HFCLK2 = 80 MHz），可根据 M0 / BSP 时钟配置修改。
#define PCLK_CAN 80000000UL // HFCLK2 = 80 MHz

// can 驱动使用的通道(查阅数据手册,p12.0,p12.1对应can0_channel2)
#define CAN_PORT CY_CANFD0_2_TYPE
#define CAN_GPIO_PRT12 GPIO_PRT12 // 用于GPIO初始化
#define CAN_TX_PIN 0              // 表示在基地址CY_CANFD0_2_TYPE上的P3 端口(即P3_0)
#define CAN_RX_PIN 1
#define CAN_TX_HSIOM HSIOM_SEL_ACT_9        // CAN TX 引脚的 HSIOM 选择 (ACT#9 num:21)查阅芯片手册可得
#define CAN_RX_HSIOM HSIOM_SEL_ACT_9        // CAN RX 引脚的 HSIOM 选择 ,选择引脚复用功能
#define CAN0_IRQn                           // 使能can0中断8
#define CAN_USE_ISR CPUIntIdx0_IRQn         // CAN中断接收所映射的中断线(挂载到cpu0总线上)
#define CAN_IRQN canfd_0_interrupts0_2_IRQn // CAN中断向量配置
// CAN 消息 ID 定义 (使用 11 位标准 CAN ID)
#define CAN_MSG_ID_MOTION_CMD 0x100   // 运动控制指令 (飞控 -> 车)
#define CAN_MSG_ID_CALLBACK_CMD 0x101 // 运动状态反馈 (车 -> 飞控)
// ============================= CAN 通信配置 =============================

#endif
