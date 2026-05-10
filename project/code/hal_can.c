#include "hal_can.h"
#include "app_config.h"
// ================================ CAN 接收缓冲区 ================================
#define CAN_RX_BUFFER_SIZE 16

// static uint32_t *get_tx_buffer_address(uint8_t buf_index, cy_stc_canfd_tx_buffer_t **out_buffer);

static can_frame_t can_rx_buffer[CAN_RX_BUFFER_SIZE];
static uint16_t can_rx_head = 0;    // 写指针
static uint16_t can_rx_tail = 0;    // 读指针
static uint32_t can_error_flag = 0; // 错误标志

void can0_ch2_isr(void);                    // CAN0 接收中断服务函数声明
void (*can_isr_func[1])() = {can0_ch2_isr}; // 定义函数指针，用于注册接收回调

// ================ CAN 固定过滤器 (项目用到的两个 ID) =================
// 用于过滤其余消息，只接收与自己id匹配的消息，存入Rx 缓冲区 0，减少 CPU 负担
static const cy_stc_id_filter_t hal_can_std_filters[] =
    {
        CANFD_CONFIG_STD_ID_FILTER_CLASSIC_RXBUFF(CAN_MSG_ID_MOTION_CMD, 0),
        CANFD_CONFIG_STD_ID_FILTER_CLASSIC_RXBUFF(CAN_MSG_ID_CALLBACK_CMD, 0),
};

/**
 * @brief 初始化硬件抽象层CAN控制器
 *
 * 配置CAN外设的寄存器参数，canGPIO引脚，包括波特率设置、过滤器配置和中断使能。
 * 该函数会执行硬件自检并进入正常工作模式。
 *
 * @return int32_t 状态返回值
 *         = 0  : 初始化成功
 *         < 0  : 错误码（具体见hal_can_err.h定义）
 *                - CAN_ERR_HW_FAILURE  硬件自检失败
 *                - CAN_ERR_CONFIG      参数配置错误
 */
int32_t hal_can_init(void)
{
    // ====================== CAN GPIO引脚 使能 ======================
    cy_stc_gpio_pin_config_t CAN_TX_PIN_CONFIG =
        {
            .outVal = 1,
            .driveMode = CY_GPIO_DM_STRONG_IN_OFF,
            .hsiom = CAN_TX_HSIOM,
            .intEdge = CY_GPIO_INTR_DISABLE,
            .vtrip = CY_GPIO_VTRIP_CMOS,
            .slewRate = CY_GPIO_SLEW_FAST,
            .driveSel = CY_GPIO_DRIVE_FULL,
            .vregEn = 0,
            .ibufMode = 0,
        };

    cy_stc_gpio_pin_config_t CAN_RX_PIN_CONFIG =
        {
            .outVal = 0,
            .driveMode = CY_GPIO_DM_HIGHZ,
            .hsiom = CAN_RX_HSIOM,
            .intEdge = CY_GPIO_INTR_DISABLE,
            .vtrip = CY_GPIO_VTRIP_CMOS,
            .slewRate = CY_GPIO_SLEW_FAST,
            .driveSel = CY_GPIO_DRIVE_FULL,
            .vregEn = 0,
            .ibufMode = 1,
        };

    Cy_GPIO_Pin_Init(CAN_GPIO_PRT12, CAN_TX_PIN, &CAN_TX_PIN_CONFIG);
    Cy_GPIO_Pin_Init(CAN_GPIO_PRT12, CAN_RX_PIN, &CAN_RX_PIN_CONFIG);
    // ====================== CAN GPIO引脚 使能 ======================

    // ====================== CAN FD 时钟使能 ======================
    Cy_SysClk_PeriphAssignDivider(PCLK_CANFD0_CLOCK_CAN2, CY_SYSCLK_DIV_8_BIT, 0u);
    Cy_SysClk_PeriphSetDivider(Cy_SysClk_GetClockGroup(PCLK_CANFD0_CLOCK_CAN2), CY_SYSCLK_DIV_8_BIT, 0u, 9u);
    Cy_SysClk_PeriphEnableDivider(Cy_SysClk_GetClockGroup(PCLK_CANFD0_CLOCK_CAN2), CY_SYSCLK_DIV_8_BIT, 0u);

    Cy_CANFD_ClockInit(CAN_PORT, 0u, CY_CANFD_CLOCK_SOURCE_MAIN);

    printf("CAN Port Address: 0x%08lx\n", (uint32_t)CAN_PORT);

    // ====================== CAN FD 时钟使能 ======================

    // 使用 SDK 的配置结构体
    cy_stc_canfd_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));

    // Callback 配置（暂时不使用）
    cfg.txCallback = NULL;
    cfg.rxCallback = NULL;
    cfg.rxFifoWithTopCallback = NULL;
    cfg.statusCallback = NULL;
    cfg.errorCallback = NULL;

    // 基本模式配置
    cfg.canFDMode = false; // 经典 CAN 模式

    // 波特率配置 (500kbps)
    // PCLK_CAN = 8MHz (80MHz / 10 分频)
    // 目标：500kbps = 8MHz / (prescaler × TQ_total)
    // TQ_total = 1(SYNC_SEG) + 13(TSEG1) + 2(TSEG2) = 16
    // prescaler = 8,000,000 / (500,000 × 16) = 1
    cfg.bitrate.prescaler = 1u;     // 预分频
    cfg.bitrate.timeSegment1 = 13u; // TSEG1
    cfg.bitrate.timeSegment2 = 2u;  // TSEG2
    cfg.bitrate.syncJumpWidth = 1u; // SJW

    // Tx/Rx 缓冲区配置
    cfg.noOfTxBuffers = 8u;                             // 8 个发送缓冲区(用于不同id缓存区域)
    cfg.noOfRxBuffers = 0u;                             // 0 个接收缓冲区（我们用 FIFO）
    cfg.txBufferDataSize = CY_CANFD_BUFFER_DATA_SIZE_8; // 每个缓存区为8字节
    cfg.rxBufferDataSize = CY_CANFD_BUFFER_DATA_SIZE_8;

    // Rx FIFO 配置（使用 FIFO 0）
    cfg.rxFifo0DataSize = CY_CANFD_BUFFER_DATA_SIZE_8;
    cfg.rxFifo0Config.mode = CY_CANFD_FIFO_MODE_BLOCKING;
    cfg.rxFifo0Config.watermark = 0u;
    cfg.rxFifo0Config.numberOfFifoElements = 16u; // 16 个元素

    // Rx FIFO 1 不使用
    cfg.rxFifo1DataSize = CY_CANFD_BUFFER_DATA_SIZE_8;
    cfg.rxFifo1Config.numberOfFifoElements = 0u;

    // -------------------- 过滤器配置 --------------------
    cfg.sidFilterConfig.numberOfSIDFilters = sizeof(hal_can_std_filters) / sizeof(hal_can_std_filters[0]); // 过滤器数量为2
    cfg.sidFilterConfig.sidFilter = hal_can_std_filters;                                                   // 用到的两个过滤器

    cfg.extidFilterConfig.numberOfEXTIDFilters = 0; //  无扩展帧(使用标准can，发送帧为标准帧(11位id))
    cfg.extidFilterConfig.extidFilter = NULL;       // 无扩展帧相关过滤器配置

    // 全局过滤器: 拒收不匹配的帧（只接收上面配置的 ID）
    cfg.globalFilterConfig.nonMatchingFramesStandard = CY_CANFD_REJECT_NON_MATCHING;
    cfg.globalFilterConfig.nonMatchingFramesExtended = CY_CANFD_REJECT_NON_MATCHING;

    // 调用 SDK 初始化函数（这会自动配置 Message RAM）
    cy_en_canfd_status_t init_status = Cy_CANFD_Init(CAN_PORT, &cfg);
    printf("Cy_CANFD_Init status: %d\n", init_status);

    // 等待初始化完成
    system_delay_ms(10);

    // 验证配置
    printf("=== Final Config Check ===\n");
    printf("CCCR=0x%08lx\n", CAN_PORT->M_TTCAN.unCCCR.u32Register);
    printf("NBTP=0x%08lx\n", CAN_PORT->M_TTCAN.unNBTP.u32Register);
    printf("TXBC=0x%08lx\n", CAN_PORT->M_TTCAN.unTXBC.u32Register);
    printf("TXESC=0x%08lx (TBDS=%lu)\n",
           CAN_PORT->M_TTCAN.unTXESC.u32Register,
           (CAN_PORT->M_TTCAN.unTXESC.u32Register >> 16) & 0x07);
    printf("RXESC=0x%08lx\n", CAN_PORT->M_TTCAN.unRXESC.u32Register);
    printf("=========================\n");

    // 等待初始化完成
    system_delay_ms(10);

    // 中断配置
    cy_stc_sysint_irq_t can_irq_cfg;
    can_irq_cfg.sysIntSrc = CAN_IRQN;
    can_irq_cfg.intIdx = CAN_USE_ISR;
    can_irq_cfg.isEnabled = true;
    interrupt_init(&can_irq_cfg, can0_ch2_isr, 1);

    return 0;
}
// ================================ CAN 发送 ================================
int32_t hal_can_send(can_frame_t *frame)
{
    static uint8 buf = 0;
    cy_en_canfd_status_t status;
    cy_stc_canfd_msg_t txMsg;

    if (frame == NULL)
    {
        return -1;
    }

    if (frame->id > 0x7FFu)
    {
        return -1;
    }

    if (frame->dlc > 8)
    {
        return -1;
    }

    memset(&txMsg, 0, sizeof(txMsg));
    txMsg.canFDFormat = false;
    txMsg.idConfig.extended = false;
    txMsg.idConfig.identifier = frame->id;
    txMsg.dataConfig.dataLengthCode = frame->dlc;
    memcpy((uint8_t *)txMsg.dataConfig.data, frame->data, frame->dlc);

    // 获取正确的缓冲区地址
    uint32_t *tx_buf = Cy_CANFD_CalcTxBufAdrs(CAN_PORT, buf);
    if (CAN_DEBUG_PRINTF)
    {
        printf("Buffer address: 0x%08lX\n", (uint32_t)tx_buf); // 当前缓存区地址位置
        printf("Before: Data0=0x%08lX, Data1=0x%08lX\n", ((uint32_t *)tx_buf)[2], ((uint32_t *)tx_buf)[3]);
    }
    // 使用 SDK 函数写入并发送
    status = Cy_CANFD_UpdateAndTransmitMsgBuffer(CAN_PORT, buf, &txMsg);

    // 立即读取验证
    if (CAN_DEBUG_PRINTF)
        printf("After: Data0=0x%08lX, Data1=0x%08lX\n", ((uint32_t *)tx_buf)[2], ((uint32_t *)tx_buf)[3]);
    buf = (buf + 1) % 8; // tx为8缓存区(0-7)
    /*
    tx缓存区格式:
    ((uint32_t *)tx_buf)[0] = T0 寄存器 (包含 ID、RTR、XTD 等)
    ((uint32_t *)tx_buf)[1] = T1 寄存器 (包含 DLC、BRS、FDF 等)
    ((uint32_t *)tx_buf)[2] = 数据 word 0 (data[0-3])
    ((uint32_t *)tx_buf)[3] = 数据 word 1 (data[4-7])
    ((uint32_t *)tx_buf)[4] ~ [7] = 保留 (8 字节模式下不使用)
    */

    // 检查 TXBRP 是否被设置
    uint32_t txbrp_after = CAN_PORT->M_TTCAN.unTXBRP.u32Register;
    if (CAN_DEBUG_PRINTF)
        printf("TXBRP after: 0x%08lX\n", txbrp_after); // txbrp_after置1表示等待发送即写入成功,置0则表示空闲,即写入失败

    if (status == CY_CANFD_SUCCESS && (txbrp_after != 0))
    {
        if (CAN_DEBUG_PRINTF)
            printf("Buffer %d TX request successful!\n", buf);
        return 0;
    }
    else
    {
        if (CAN_DEBUG_PRINTF)
            printf("Buffer %d TX request FAILED! (status=%d, TXBRP bit=%lu)\n",
                   buf, status, (txbrp_after >> 0) & 1UL); // state为0则为发送成功
        return -1;
    }
}

// ================================ CAN 接收数据 ================================
int32_t hal_can_receive(can_frame_t *frame)
{
    if (frame == NULL)
    {
        return -1;
    }

    // 检查缓冲区是否有数据
    if (can_rx_head == can_rx_tail)
    {
        return 0; // 无新数据
    }

    // 复制数据
    memcpy(frame, &can_rx_buffer[can_rx_tail], sizeof(can_frame_t));

    // 更新读指针，每个指针是一帧can数据(包括id,dlc,data)
    can_rx_tail = (can_rx_tail + 1) % CAN_RX_BUFFER_SIZE;

    return 1; // 有新数据
}

// ================================ CAN 接收运动控制命令(轮询模式) ================================
int32_t hal_can_receive_motion_cmd(void)
{
    // if (&motion_state == NULL)
    // {
    //     return -1;
    // }

    // can_frame_t frame;
    // int32_t ret = hal_can_receive(&frame);

    // if (ret <= 0)
    // {
    //     return ret; // 无数据或错误
    // }

    // // 检查是否是运动控制命令
    // if (frame.id != CAN_MSG_ID_MOTION_CMD)
    // {
    //     return 0; // 不是目标消息
    // }

    // // 复制数据
    // if (frame.dlc >= sizeof(motion_state_t))
    // {
    //     // 将获取的数据赋值给motion_state结构体(具体商量完协议，解包后见)
    // }

    return 0; // 数据长度不符
}

// ================================ CAN 错误处理 ================================
uint32_t hal_can_get_error(void)
{
    uint32_t err = can_error_flag;
    can_error_flag = 0; // 清除错误标志
    return err;
}

// ================================ CAN 清除缓冲区 ================================
void hal_can_clear_rx_buffer(void)
{
    can_rx_head = 0;
    can_rx_tail = 0;
}

// ================================ CAN 驱动回调 (内部实现) ================================
void hal_canfd_rx_callback(bool bRxFifoMsg, uint8_t u8MsgBufOrRxFifoNum, cy_stc_canfd_msg_t *pstcCanFDmsg)
{
    if (pstcCanFDmsg == NULL)
        return;

    can_frame_t frame;
    frame.id = pstcCanFDmsg->idConfig.identifier; // 11位id
    frame.dlc = pstcCanFDmsg->dataConfig.dataLengthCode;
    if (frame.dlc > 8) // 数据长度限制8字节
        frame.dlc = 8;

    memcpy(frame.data, (uint8_t *)pstcCanFDmsg->dataConfig.data, frame.dlc);
    // 数据位于frame.data中，长度为frame.dlc

    // 将收到的数据写入环形缓冲区（ISR 上下文）
    can_rx_buffer[can_rx_head] = frame;
    can_rx_head = (can_rx_head + 1) % CAN_RX_BUFFER_SIZE;

    if (can_rx_head == can_rx_tail)
    {
        // 缓冲区溢出 -> 丢弃最旧数据并标记错误
        can_error_flag |= 0x01;
        can_rx_tail = (can_rx_tail + 1) % CAN_RX_BUFFER_SIZE;
    }
}

uint32_t Check_CLK_HF2(void) // 测量HFCLK2频率的函数，单位Hz，can总线频率一般即为HFCLK2的频率
{
    cy_stc_base_clk_freq_t freqInfo =
        {
            .clk_imo_freq = CY_CLK_IMO_FREQ_HZ,
            .clk_ext_freq = CY_CLK_EXT_FREQ_HZ,
            .clk_eco_freq = CY_CLK_ECO_FREQ_HZ,
            .clk_ilo0_freq = CY_CLK_HVILO0_FREQ_HZ,
            .clk_ilo1_freq = CY_CLK_HVILO1_FREQ_HZ,
            .clk_wco_freq = CY_CLK_WCO_FREQ_HZ,
        };

    cy_en_sysclk_status_t retVal;
    retVal = Cy_SysClk_InitGetFreqParams(&freqInfo);
    uint32_t freq;
    Cy_SysClk_GetHfClkFrequency(CY_SYSCLK_HFCLK_2, &freq); // 单位 Hz
    return freq;
}
// ================================ CAN 中断回调 (用户补充) ================================
// 模板代码如下: (保留，以便用户参考如何在没有 PDL 回调时读取消息)
//
// void CAN_Channel0_IRQHandler(void)
// {
//     can_frame_t frame;
//     uint32_t msg_id;
//     uint8_t msg_len;
//     uint8_t msg_data[8];
//
//     // 调用 SDK 函数读取 CAN 消息
//     // cy_canfd_receive(CAN_CHANNEL_0, &msg_id, msg_data, &msg_len);
//
//     if(...收到新消息...) {
//         frame.id = msg_id;
//         frame.dlc = msg_len;
//         memcpy(frame.data, msg_data, msg_len);
//
//         // 存储到缓冲区
//         can_rx_buffer[can_rx_head] = frame;
//         can_rx_head = (can_rx_head + 1) % CAN_RX_BUFFER_SIZE;
//
//         if (can_rx_head == can_rx_tail) {
//             can_error_flag |= 0x01;  // 缓冲区溢出错误
//             can_rx_tail = (can_rx_tail + 1) % CAN_RX_BUFFER_SIZE;
//         }
//     }
// }

uint8 can_send_motion(int16 distance_x, int16 distance_y)
{
    char str_distance_x[3] = {0}, str_distance_y[3] = {0};
    uint8 send_date[8] = {0};

    if (distance_x < 0)
    {
        send_date[0] = '1';
        distance_x = -distance_x;
    }
    else if (distance_x >= 0)
    {
        send_date[0] = '0';
    }

    if (distance_y < 0)
    {
        send_date[4] = '1';
        distance_y = -distance_y;
    }
    else if (distance_y >= 0)
    {
        send_date[4] = '0';
    }

    func_uint_to_str(str_distance_x, distance_x);
    func_uint_to_str(str_distance_y, distance_y);

    if (distance_x < 10)
    {
        send_date[1] = '0';
        send_date[2] = '0';
        send_date[3] = str_distance_x[0];
    }
    else if (distance_x >= 10 && distance_x < 100)
    {
        send_date[1] = '0';
        send_date[2] = str_distance_x[0];
        send_date[3] = str_distance_x[1];
    }
    else
    {
        send_date[1] = str_distance_x[0];
        send_date[2] = str_distance_x[1];
        send_date[3] = str_distance_x[2];
    }

    if (distance_y < 10)
    {
        send_date[5] = '0';
        send_date[6] = '0';
        send_date[7] = str_distance_y[0];
    }
    else if (distance_y >= 10 && distance_y < 100)
    {
        send_date[5] = '0';
        send_date[6] = str_distance_y[0];
        send_date[7] = str_distance_y[1];
    }
    else
    {
        send_date[5] = str_distance_y[0];
        send_date[6] = str_distance_y[1];
        send_date[7] = str_distance_y[2];
    }
    // printf("send_date:%s\r\n", send_date);

    can_frame_t can_tx_frame = {
        .id = CAN_MSG_ID_MOTION_CMD,
        .dlc = 8}; // 发送数据为x_dis:125,y_dis:020
    memcpy(can_tx_frame.data, send_date, 8);

    // uint32 psr_before = CAN_PORT->M_TTCAN.unPSR.u32Register;
    // uint32 ecr_before = CAN_PORT->M_TTCAN.unECR.u32Register;

    // // TEC 发送错误计数 ,REC 接收错误计数 ,LEC最后错误类型(全0则表示无错误)
    // printf("TEC=%3lu, REC=%3lu, LEC=%lu \r\n",
    //        (ecr_before & 0xFF),
    //        (ecr_before >> 16) & 0xFF,
    //        (psr_before & 0x07));

    int8 ret = hal_can_send(&can_tx_frame); // 发送数据

    if (ret == 0)
    {
        return 1;
    }
    else
    {
        return 0;
    }
}
