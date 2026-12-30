#include "uart.h"

/* ==================== 实例(USART1 = 步进电机) ==================== */
static uart_tx_buf_t g_uart0_tx_buf = {.head = 0, .tail = 0};
static uart_rx_buf_t g_uart0_rx_buf = {.head = 0, .tail = 0};
static uart_t      g_uart0;
static volatile uart_stats_t s_uart0_stats;
static volatile bool s_uart0_ready;

#define UART_RX_ERRORS (USART_FLAG_OVERRUN | USART_FLAG_FRAME_ERR | USART_FLAG_PARITY_ERR)

/* ==================== 通用框架 ==================== */

/* 环形队列保留一格。检查空间后整帧写入，最后一次性发布 tail。
 * 临界区内不等待硬件，只有 TXE 中断可以写 TDR、推进 head。 */
static bool tx_enqueue(const uart_t *u, const uint8_t *data, uint16_t len, bool start)
{
    uint32_t primask = __get_PRIMASK();
    uint32_t tail;
    uint32_t free_bytes;
    uint16_t i;
    bool ok = false;

    __disable_irq();
    if (((u != &g_uart0) || s_uart0_ready) && (data != NULL) && (len != 0U)) {
        tail = u->t_buf->tail;
        free_bytes = (u->t_buf->head - tail - 1U) & (UART_BUF_TX_MAX - 1U);
        if (len <= free_bytes) {
            for (i = 0U; i < len; i++) {
                u->t_buf->dat[tail] = (char)data[i];
                tail = BUF_NEXT(tail, u->t_buf->dat);
            }
            u->t_buf->tail = tail;
            if (start) {
                u->start_tx();
            }
            ok = true;
        }
    }
    if (!ok && (u == &g_uart0)) {
        s_uart0_stats.tx_fail++;
    }
    __set_PRIMASK(primask);
    return ok;
}

static bool buf_write_1B_no_tx(const uart_t *u, char c)
{
    return tx_enqueue(u, (const uint8_t *)&c, 1U, false);
}

/* 入缓冲并启动发送 */
static bool buf_write_char(const uart_t *u, char c)
{
    return tx_enqueue(u, (const uint8_t *)&c, 1U, true);
}

/* 发送字符串 */
static void buf_write_s(const uart_t *u, const char *str)
{
    uint16_t len = 0U;
    while ((str != NULL) && (len < UART_BUF_TX_MAX) && (str[len] != '\0')) {
        len++;
    }
    (void)tx_enqueue(u, (const uint8_t *)str, len, true);
}

/* 发送指定长度数据 */
static void buf_write_n(const uart_t *u, const uint8_t *str, uint16_t n)
{
    (void)tx_enqueue(u, str, n, true);
}

/* 从接收缓冲读取一字节; 空则返回 (uint16_t)-1 */
static uint16_t buf_read_c(const uart_t *u)
{
    uint8_t c;
    if (u->r_buf->head == u->r_buf->tail) {
        return (uint16_t)-1;
    }
    c = (uint8_t)u->r_buf->dat[u->r_buf->head];
    u->r_buf->head = BUF_NEXT(u->r_buf->head, u->r_buf->dat);
    return c;
}

static bool t_buf_empty_check(const uart_t *u)
{
    return (u->t_buf->head == u->t_buf->tail) ? true : false;
}

static bool r_buf_empty_check(const uart_t *u)
{
    return (u->r_buf->head == u->r_buf->tail) ? true : false;
}

/* ==================== 硬件层(LL 库) ====================
 * USART1: PA03 = RX(FUNC_33) / PA04 = TX(FUNC_32), 已在 main.c App_PortCfg 配置
 * EI/RI/TI 走共享中断 -> INT136_IRQn
 * 注意: 下面三个中断函数名必须与 DDL 弱符号一致, 不能改名!
 */

/* HC32F460 的 PE/FE/ORE 由 CR1 清错位清除。共享中断使用先前的 SR
 * 快照派发 EI/RI，出错时丢弃该字节，RI 再查 RXNE 避免重复入队。 */
void USART1_RxError_IrqHandler(void)
{
    uint32_t flags = CM_USART1->SR & UART_RX_ERRORS;

    if (flags == 0U) {
        return;
    }
    (void)USART_ReadData(CM_USART1);
    USART_ClearStatus(CM_USART1, flags);
    if ((flags & USART_FLAG_OVERRUN) != 0U) {
        s_uart0_stats.rx_overrun++;
    }
    if ((flags & USART_FLAG_FRAME_ERR) != 0U) {
        s_uart0_stats.rx_frame++;
    }
    if ((flags & USART_FLAG_PARITY_ERR) != 0U) {
        s_uart0_stats.rx_parity++;
    }
}

/* 接收完成中断: 读 RDR 存入接收缓冲 */
void USART1_RxFull_IrqHandler(void)
{
    uint8_t  c;
    uint32_t tail;

    if ((CM_USART1->SR & UART_RX_ERRORS) != 0U) {
        USART1_RxError_IrqHandler();
        return;
    }
    if (USART_GetStatus(CM_USART1, USART_FLAG_RX_FULL) == SET) {
        c    = (uint8_t)USART_ReadData(CM_USART1);
        tail = BUF_NEXT(g_uart0.r_buf->tail, g_uart0.r_buf->dat);
        if (tail != g_uart0.r_buf->head) {
            g_uart0.r_buf->dat[g_uart0.r_buf->tail] = (char)c;
            g_uart0.r_buf->tail = tail;
        } else {
            s_uart0_stats.rx_overflow++;
        }
    }
}

/* 发送空中断: 从发送缓冲取数据写 TDR; 缓冲空则关 TXE 中断 */
void USART1_TxEmpty_IrqHandler(void)
{
    uint32_t head;

    if (g_uart0.t_buf->head == g_uart0.t_buf->tail) {
        USART_FuncCmd(CM_USART1, USART_INT_TX_EMPTY, DISABLE);
    } else {
        head = g_uart0.t_buf->head;
        USART_WriteData(CM_USART1, (uint8_t)g_uart0.t_buf->dat[head]);
        g_uart0.t_buf->head = BUF_NEXT(head, g_uart0.t_buf->dat);
    }
}

static void uart_suspend_handle(void)
{
}

/* 包括首字节在内的所有出队操作均由 TXE 中断完成。 */
static void start_tx(void)
{
    USART_FuncCmd(CM_USART1, USART_INT_TX_EMPTY, ENABLE);
    if (USART_GetStatus(CM_USART1, USART_FLAG_TX_EMPTY) == SET) {
        /* TXE 在使能前已经置位时也能起发。共享 IRQ 会复查 TXE 和 TXEIE。 */
        NVIC_SetPendingIRQ(INT136_IRQn);
    }
}

/* 硬件初始化 */
static bool hw_init(void)
{
    stc_usart_uart_init_t stcUartInit;
    float32_t f32Err;

    /* 1. 使能 USART1 时钟 */
    LL_PERIPH_WE(LL_PERIPH_FCG);
    FCG_Fcg1PeriphClockCmd(FCG1_PERIPH_USART1, ENABLE);
    LL_PERIPH_WP(LL_PERIPH_FCG);

    /* 2. GPIO 复用已在 main.c App_PortCfg 配置 */

    /* 3. 配置 USART1: 8bit / 1停止位 / 无校验 / 115200(无硬件流控) */
    USART_DeInit(CM_USART1);
    (void)USART_UART_StructInit(&stcUartInit);
    stcUartInit.u32Baudrate = g_uart0.baud;
    if (USART_UART_Init(CM_USART1, &stcUartInit, &f32Err) != LL_OK) {
        return false;
    }

    /* 4. 使能 TX / RX 功能 */
    (void)USART_ReadData(CM_USART1);
    USART_ClearStatus(CM_USART1, UART_RX_ERRORS);
    USART_FuncCmd(CM_USART1, USART_TX | USART_RX, ENABLE);

    /* 5. 配置共享中断(USART1 接收/发送 -> INT136)并启用 NVIC */
    (void)INTC_ShareIrqCmd(INT_SRC_USART1_RI, ENABLE);
    (void)INTC_ShareIrqCmd(INT_SRC_USART1_TI, ENABLE);
    (void)INTC_ShareIrqCmd(INT_SRC_USART1_EI, ENABLE);
    NVIC_SetPriority(INT136_IRQn, DDL_IRQ_PRIO_01);
    NVIC_EnableIRQ(INT136_IRQn);

    /* 6. 使能接收中断(RIE 同时覆盖接收完成与接收错误) */
    USART_FuncCmd(CM_USART1, USART_INT_RX, ENABLE);
    return true;
}

/* ==================== 初始化接口 ==================== */
void uart_init(uart_t *u)
{
    u->buf_write_1B_no_tx = buf_write_1B_no_tx;
    u->buf_write_char     = buf_write_char;
    u->buf_write_s        = buf_write_s;
    u->buf_write_n        = buf_write_n;
    u->buf_read_c         = buf_read_c;
    u->t_buf_empty_check  = t_buf_empty_check;
    u->r_buf_empty_check  = r_buf_empty_check;
}

/* ==================== 应用层便捷接口 ==================== */
void uart_send_str(uart_idx_t idx, const char *str)
{
    if (idx == UART_IDX_0) {
        buf_write_s(&g_uart0, str);
    }
}

void uart_send_data(uart_idx_t idx, const uint8_t *data, uint16_t len)
{
    (void)uart_try_send_data(idx, data, len);
}

uint8_t uart_try_send_data(uart_idx_t idx, const uint8_t *data, uint16_t len)
{
    if (idx != UART_IDX_0) {
        return 0U;
    }
    return tx_enqueue(&g_uart0, data, len, true) ? 1U : 0U;
}

uint8_t uart_tx_empty(uart_idx_t idx)
{
    if ((idx != UART_IDX_0) || !s_uart0_ready ||
        (g_uart0_tx_buf.head != g_uart0_tx_buf.tail)) {
        return 0U;
    }
    return (USART_GetStatus(CM_USART1, USART_FLAG_TX_CPLT) == SET) ? 1U : 0U;
}

void uart_get_stats(uart_idx_t idx, uart_stats_t *out)
{
    uint32_t primask;

    if (out == NULL) {
        return;
    }
    if (idx != UART_IDX_0) {
        *out = (uart_stats_t){0};
        return;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    *out = s_uart0_stats;
    __set_PRIMASK(primask);
}

int16_t uart_recv_byte(uart_idx_t idx)
{
    uint16_t c;
    if ((idx == UART_IDX_0) && s_uart0_ready) {
        c = g_uart0.buf_read_c(&g_uart0);
        return (c == (uint16_t)-1) ? -1 : (int16_t)c;
    }
    return -1;
}
uint16_t uart_rx_count(uart_idx_t idx)
{
    if ((idx == UART_IDX_0) && s_uart0_ready) {
        return (uint16_t)((g_uart0.r_buf->tail - g_uart0.r_buf->head) &
                          (UART_BUF_RX_MAX - 1U));
    }
    return 0U;
}

uint16_t uart_recv(uart_idx_t idx, uint8_t *dst, uint16_t len)
{
    uint16_t n = 0U;
    int16_t  c;

    while (n < len) {
        c = uart_recv_byte(idx);
        if (c < 0) {
            break;
        }
        dst[n++] = (uint8_t)c;
    }
    return n;
}

void uart_driver_init(void)
{
    uint32_t primask = __get_PRIMASK();

    /* 防止查询超时触发的串口重置截断正在发送的停车指令。 */
    __disable_irq();
    if (s_uart0_ready) {
        if (uart_tx_empty(UART_IDX_0) == 0U) {
            s_uart0_stats.tx_reset_busy++;
            __set_PRIMASK(primask);
            return;
        }
        s_uart0_ready = false;
        USART_FuncCmd(CM_USART1, USART_INT_TX_EMPTY | USART_INT_RX, DISABLE);
    }
    __set_PRIMASK(primask);

    g_uart0_tx_buf.head = 0U;
    g_uart0_tx_buf.tail = 0U;
    g_uart0_rx_buf.head = 0U;
    g_uart0_rx_buf.tail = 0U;

    g_uart0.h_usart = CM_USART1;
    g_uart0.baud     = 115200U;
    g_uart0.bit      = 8U;
    g_uart0.stop     = 1U;
    g_uart0.t_buf    = &g_uart0_tx_buf;
    g_uart0.r_buf    = &g_uart0_rx_buf;
    g_uart0.start_tx = start_tx;
    g_uart0.uart_suspend_handle = uart_suspend_handle;

    uart_init(&g_uart0);
    s_uart0_ready = hw_init();
}
