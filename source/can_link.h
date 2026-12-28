#ifndef __CAN_LINK_H__
#define __CAN_LINK_H__

/* ============================================================================
 * CAN 链路层: 硬件、中断、原始帧收发队列、总线恢复、诊断计数
 * ----------------------------------------------------------------------------
 * 这里不关心消息语义和分帧格式(那是协议适配层的事), 只提供:
 *   - 收: 中断把原始帧放进队列, 上层用 can_link_rx_pop() 取
 *   - 发: 上层用 can_link_tx_frame() 把一帧(<=8 字节)放进发送环
 * 头文件不依赖 HC32 头文件, 方便在 PC 上做协议层单元测试(替换本文件实现)。
 * ========================================================================== */
#include <stdint.h>

#define CAN_TX_RING_SIZE        (64U)
#define CAN_RX_QUEUE_SIZE       (48U)

typedef struct {
    uint32_t u32Id;             /* bit31=扩展帧标记, 低 29 位为 ID */
    uint8_t  u8Dlc;
    uint8_t  au8Data[8];
} can_frame_t;

typedef struct {
    uint8_t  isr;
    uint8_t  rx;
    uint8_t  last_dlc;
    uint32_t last_id;
    uint8_t  rtie;
    uint8_t  rtif;
    uint8_t  rctrl;
    uint8_t  acfen;
    uint8_t  cfg_stat;
    uint8_t  tecnt;
    uint8_t  recnt;
    uint8_t  rstf0_lo;
    uint8_t  rstf0_hi;
} can_link_debug_t;

typedef uint8_t (*can_link_accept_fn_t)(uint32_t u32Id);

void     can_link_init(void);
void     can_link_task(void);

uint8_t  can_link_rx_pop(can_frame_t *f);
void     can_link_flush_rx(void);
void     can_link_tx_frame(uint32_t u32Id, const uint8_t *data, uint8_t dlc);

uint8_t  can_link_busoff_take(void);
void     can_link_recover(void);
void     can_link_clear_tx(void);

void     can_link_set_accept(can_link_accept_fn_t fn);
uint32_t can_link_last_rx_ms(void);
void     can_link_mark_rx(void);

void     can_link_get_debug(can_link_debug_t *dbg);

#endif /* __CAN_LINK_H__ */
