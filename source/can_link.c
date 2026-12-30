/* ============================================================================
 * CAN 链路层 (HC32F460 CAN, 2.0B 扩展帧, 1Mbps)
 * ----------------------------------------------------------------------------
 * 只负责硬件、中断、原始帧收发队列、总线恢复和诊断计数。
 * 分帧/命令字/ID 规则全部在协议适配层(can_proto_*.c)。
 * ========================================================================== */
#include "main.h"
#include "can_link.h"
#include <string.h>

/* 发送环形缓冲 */
static can_frame_t       s_txRing[CAN_TX_RING_SIZE];
static volatile uint16_t s_txHead;
static volatile uint16_t s_txTail;
static volatile uint8_t  s_txBusy;

/* 接收队列(中断填充, 主循环消费) */
static can_frame_t       s_rxQueue[CAN_RX_QUEUE_SIZE];
static volatile uint16_t s_rxHead;
static volatile uint16_t s_rxTail;

static volatile uint32_t s_lastRxMs;
static volatile uint8_t  s_busOff;
static volatile can_link_accept_fn_t s_accept;

/* 诊断计数 */
static volatile uint8_t  s_dbgIsr;
static volatile uint8_t  s_dbgRx;
static volatile uint8_t  s_dbgDlc;
static volatile uint32_t s_dbgLastId;

static void can_tx_kick(void);
static void can_hw_config(void);

/* ================= 发送 ================= */
static void can_tx_kick(void)
{
    stc_can_tx_frame_t tx;
    can_frame_t *f;

    if ((s_txBusy != 0U) || (s_txHead == s_txTail)) {
        return;
    }

    f = &s_txRing[s_txHead];
    memset(&tx, 0, sizeof(tx));
    tx.u32ID = f->u32Id & CAN_EXT_ID_MASK;
    tx.IDE   = 1U;
    tx.DLC   = f->u8Dlc;
    memcpy(tx.au8Data, f->au8Data, f->u8Dlc);

    s_txBusy = 1U;
    if (CAN_FillTxFrame(CM_CAN, CAN_TX_BUF_PTB, &tx) != LL_OK) {
        s_txBusy = 0U;
        return;                            /* PTB 忙, 等发送完成中断再取 */
    }
    CAN_StartTx(CM_CAN, CAN_TX_REQ_PTB);
    s_txHead = (uint16_t)((s_txHead + 1U) % CAN_TX_RING_SIZE);
}

void can_link_tx_frame(uint32_t u32Id, const uint8_t *data, uint8_t dlc)
{
    uint32_t primask = __get_PRIMASK();
    uint16_t next;

    __disable_irq();                       /* 与 TX 完成中断互斥访问 TX 环/PTB */
    next = (uint16_t)((s_txTail + 1U) % CAN_TX_RING_SIZE);
    if (next == s_txHead) {
        __set_PRIMASK(primask);
        return;                            /* 缓冲满, 丢弃 */
    }
    s_txRing[s_txTail].u32Id = u32Id;
    s_txRing[s_txTail].u8Dlc = (dlc > 8U) ? 8U : dlc;
    memset(s_txRing[s_txTail].au8Data, 0, 8U);
    memcpy(s_txRing[s_txTail].au8Data, data, s_txRing[s_txTail].u8Dlc);
    s_txTail = next;
    can_tx_kick();
    __set_PRIMASK(primask);
}

void can_link_task(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    can_tx_kick();
    __set_PRIMASK(primask);
}

void can_link_clear_tx(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    s_txHead = 0U;
    s_txTail = 0U;
    s_txBusy = 0U;
    __set_PRIMASK(primask);
}

/* ================= 接收 ================= */
uint8_t can_link_rx_pop(can_frame_t *f)
{
    if (s_rxTail == s_rxHead) {
        return 0U;
    }
    *f = s_rxQueue[s_rxTail];
    s_rxTail = (uint16_t)((s_rxTail + 1U) % CAN_RX_QUEUE_SIZE);
    return 1U;
}

void can_link_flush_rx(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    s_rxTail = s_rxHead;
    __set_PRIMASK(primask);
}

void can_link_set_accept(can_link_accept_fn_t fn)
{
    s_accept = fn;
}

uint32_t can_link_last_rx_ms(void)
{
    return s_lastRxMs;
}

void can_link_mark_rx(void)
{
    s_lastRxMs = SysTick_GetTick();
}

/* ================= 中断 ================= */
static void can_irq_handler(void)
{
    s_dbgIsr++;

    if (CAN_GetStatus(CM_CAN, CAN_FLAG_RX) == SET) {
        stc_can_rx_frame_t rx;

        /* 先清挂起标志再取帧: 若取完最后帧后又有新帧到达, 它的 RX 标志不会
         * 被我们这次清理误清掉, 下一次中断能正常处理。 */
        CAN_ClearStatus(CM_CAN, CAN_FLAG_RX);
        while (CAN_GetRxFrame(CM_CAN, &rx) == LL_OK) {
            uint32_t id = rx.u32ID | ((rx.IDE != 0U) ? (1UL << 31U) : 0UL);

            s_dbgRx++;
            s_dbgLastId = rx.u32ID;
            s_dbgDlc    = rx.DLC;

            /* 心跳计时与入队都只针对本机节点/广播; 其他节点报文不占本机队列,
             * 避免队列被无关帧灌满后把 0x04 停止帧丢掉。 */
            if ((s_accept == 0) || (s_accept(id) != 0U)) {
                uint16_t next = (uint16_t)((s_rxHead + 1U) % CAN_RX_QUEUE_SIZE);
                s_lastRxMs = SysTick_GetTick();
                if (next != s_rxTail) {
                    s_rxQueue[s_rxHead].u32Id = id;
                    s_rxQueue[s_rxHead].u8Dlc = (rx.DLC > 8U) ? 8U : rx.DLC;
                    memcpy(s_rxQueue[s_rxHead].au8Data, rx.au8Data, s_rxQueue[s_rxHead].u8Dlc);
                    s_rxHead = next;
                }
            }
        }
    }

    if (CAN_GetStatus(CM_CAN, CAN_FLAG_PTB_TX) == SET) {
        CAN_ClearStatus(CM_CAN, CAN_FLAG_PTB_TX);
        s_txBusy = 0U;
        can_tx_kick();
    }

    /* CAN_FLAG_BUS_ERR 只是普通总线错误(BEIF), 不能当 Bus-Off 处理;
     * 真正的 Bus-Off 用 CFG_STAT.BUSOFF(CAN_FLAG_BUS_OFF), 由 can_link_busoff_take 检测。 */
    CAN_ClearStatus(CM_CAN, CAN_FLAG_RX_BUF_OVF | CAN_FLAG_BUS_ERR |
                            CAN_FLAG_ARBITR_LOST | CAN_FLAG_ERR_INT |
                            CAN_FLAG_RX_BUF_FULL | CAN_FLAG_RX_BUF_WARN);
}

uint8_t can_link_busoff_take(void)
{
    if ((s_busOff == 0U) &&
        (CAN_GetStatus(CM_CAN, CAN_FLAG_BUS_OFF) == SET)) {
        s_busOff = 1U;
    }
    if (s_busOff == 0U) {
        return 0U;
    }
    s_busOff = 0U;
    return 1U;
}

/* ================= 诊断 ================= */
void can_link_get_debug(can_link_debug_t *dbg)
{
    dbg->isr       = s_dbgIsr;
    dbg->rx        = s_dbgRx;
    dbg->last_dlc  = s_dbgDlc;
    dbg->last_id   = s_dbgLastId;
    dbg->rtie      = CM_CAN->RTIE;
    dbg->rtif      = CM_CAN->RTIF;
    dbg->rctrl     = CM_CAN->RCTRL;
    dbg->acfen     = CM_CAN->ACFEN;
    dbg->cfg_stat  = CM_CAN->CFG_STAT;
    dbg->tecnt     = CM_CAN->TECNT;
    dbg->recnt     = CM_CAN->RECNT;
    dbg->rstf0_lo  = (uint8_t)(CM_RMU->RSTF0);
    dbg->rstf0_hi  = (uint8_t)(CM_RMU->RSTF0 >> 8);
}

/* ================= 初始化 ================= */
static void can_hw_config(void)
{
    stc_can_init_t          stcCanInit;
    stc_can_filter_config_t stcFilter;

    LL_PERIPH_WE(LL_PERIPH_FCG);
    FCG_Fcg1PeriphClockCmd(FCG1_PERIPH_CAN, ENABLE);
    LL_PERIPH_WP(LL_PERIPH_FCG);

    (void)CAN_StructInit(&stcCanInit);

    /* 1Mbps: fCAN=8M, 1TQ=125ns, 8TQ/bit, 采样点 75% */
    stcCanInit.stcBitCfg.u32Prescaler = 1U;
    stcCanInit.stcBitCfg.u32TimeSeg1  = 6U;
    stcCanInit.stcBitCfg.u32TimeSeg2  = 2U;
    stcCanInit.stcBitCfg.u32SJW       = 2U;

    stcCanInit.u8WorkMode       = CAN_WORK_MD_NORMAL;
    stcCanInit.u8SelfAck        = CAN_SELF_ACK_DISABLE;
    stcCanInit.u8RxWarnLimit    = 8U;
    stcCanInit.u8ErrorWarnLimit = 15U;
    stcCanInit.u8RxOvfMode      = CAN_RX_OVF_SAVE_NEW;   /* 溢出时覆盖最旧 */

    /* 全收滤波器(与 app/router 一致):
     *   MASK 位 = 1 表示"该位不参与比较", 所以全收要写 0x1FFFFFFF, 写 0 只能收到 ID=0!
     *   CODE 里带帧类型位 0x3<<29 = 扩展帧。
     */
    stcFilter.u32ID     = (0x3UL << 29U);              /* 扩展帧, ID = 0 */
    stcFilter.u32IDMask = 0x1FFFFFFFUL;                /* 29 位 ID 全部不比较 */
    stcFilter.u32IDType = CAN_ID_EXT;
    stcCanInit.pstcFilter      = &stcFilter;
    stcCanInit.u16FilterSelect = CAN_FILTER1;

    (void)CAN_Init(CM_CAN, &stcCanInit);

    CAN_IntCmd(CM_CAN, CAN_INT_RX | CAN_INT_PTB_TX | CAN_INT_BUS_ERR, ENABLE);
}

void can_link_recover(void)
{
    can_hw_config();
    s_busOff = 0U;
}

void can_link_init(void)
{
    stc_irq_signin_config_t irqCfg;

    s_txHead = 0U;
    s_txTail = 0U;
    s_txBusy = 0U;
    s_rxHead = 0U;
    s_rxTail = 0U;
    s_busOff = 0U;
    s_dbgIsr = 0U;
    s_dbgRx = 0U;
    s_dbgDlc = 0U;
    s_dbgLastId = 0U;

    can_hw_config();

    irqCfg.enIntSrc    = INT_SRC_CAN_INT;
    irqCfg.enIRQn      = INT008_IRQn;
    irqCfg.pfnCallback = can_irq_handler;
    (void)INTC_IrqSignIn(&irqCfg);

    NVIC_ClearPendingIRQ(INT008_IRQn);
    NVIC_SetPriority(INT008_IRQn, DDL_IRQ_PRIO_01);
    NVIC_EnableIRQ(INT008_IRQn);

    s_lastRxMs = SysTick_GetTick();
}
