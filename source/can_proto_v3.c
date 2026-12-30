/* ============================================================================
 * CAN 协议 v3 适配层 (与 Eclipse/app/CANv3.txt 一一对应)
 * ----------------------------------------------------------------------------
 * 帧格式: [CMD][SEQ(bit7=MORE,bit6..0=序号)][LEN][DATA 最多 5 字节]
 * 设备ID : 上位机->设备 0x10000000|节点号(广播 0x10000000)
 *          设备->上位机 0x00000100|节点号
 * 本文件只有"线上字节 <-> 语义"的编解码, 不包含任何业务状态机。
 * ========================================================================== */
#include "can_proto.h"
#include "can_proto_if.h"
#include "can_proto_v3.h"
#include "can_link.h"
#include <string.h>

/* 发送序号 / 补偿量序号(设备主动帧) */
static uint8_t s_txSeq;
static uint8_t s_compSeq;

/* 多帧重组状态 */
static uint8_t s_rxMsg[CANP_MSG_MAX];
static uint8_t s_rxCmd;
static uint8_t s_rxSeq;
static uint8_t s_rxExpect;
static uint8_t s_rxGot;
static uint8_t s_rxActive;
static uint32_t s_rxId;                  /* 当前重组消息绑定的完整 CAN ID */
static uint32_t s_rxLastMs;              /* 上一帧处理时刻(帧间超时) */
#define CANP_RX_TIMEOUT_MS      (1000U)

static uint8_t v3_next_seq(void)
{
    s_txSeq = (uint8_t)((s_txSeq + 1U) & CANP_SEQ_MASK);
    return s_txSeq;
}

static void v3_put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)v;
}

static uint8_t v3_id_is_mine(uint32_t id)
{
    id &= ~(1UL << 31U);               /* 去掉中断里打的"扩展帧"标记位 */
    if (id == CANP_ID_HOST_BCAST) {
        return 1U;
    }
    if (id == CANP_ID_HOST_TO(CANP_NODE_ADDR)) {
        return 1U;
    }
    return 0U;
}

/* 发送一条消息: 自动按 5 字节/帧拆分 */
static void v3_tx_msg(uint8_t cmd, uint8_t seq, const uint8_t *p, uint8_t len)
{
    uint8_t frame[8];
    uint8_t off = 0U;
    uint8_t chunk;

    if (len > CANP_MSG_MAX) {
        return;
    }
    do {
        chunk = (uint8_t)(((uint8_t)(len - off) > CANP_FRAME_DATA) ?
                          CANP_FRAME_DATA : (uint8_t)(len - off));
        frame[0] = cmd;
        frame[1] = (uint8_t)((seq & CANP_SEQ_MASK) |
                             (((off + chunk) < len) ? CANP_SEQ_MORE : 0U));
        frame[2] = len;
        if (chunk != 0U && p != NULL) {
            memcpy(&frame[3], &p[off], chunk);
        }
        can_link_tx_frame(CANP_ID_DEV(CANP_NODE_ADDR), frame,
                          (uint8_t)(CANP_HDR_SIZE + chunk));
        off = (uint8_t)(off + chunk);
    } while (off < len);
}

/* 线上命令字 -> 语义命令 */
static uint8_t v3_map_cmd(uint8_t wire)
{
    switch (wire) {
        case CANP_C_INFO:      return CAN_CMD_INFO;
        case CANP_C_PING:      return CAN_CMD_PING;
        case CANP_C_TASK:      return CAN_CMD_TASK;
        case CANP_C_STOP:      return CAN_CMD_STOP;
        case CANP_C_FAULT_CLR: return CAN_CMD_FAULT_CLR;
        case CANP_C_STATUS:    return CAN_CMD_STATUS;
        case CANP_C_RECAL:     return CAN_CMD_RECAL;
        case CANP_C_COMP_GET:  return CAN_CMD_COMP_GET;
        case CANP_C_GOZERO:    return CAN_CMD_GOZERO;
        case CANP_C_CALIB:     return CAN_CMD_CALIB;
        case CANP_C_DEBUG:     return CAN_CMD_DEBUG;
        default:               return CAN_CMD_NONE;
    }
}

/* 喂一帧原始数据: 多帧重组后回调语义消息
 * 校验每帧数据长度与 MORE 位是否与首帧 LEN 推算一致:
 * 丢帧/重复帧(例如丢了末帧后又重发首帧)时会把当前重组作废并从新首帧重来,
 * 避免把错位数据拼成完整消息派发。
 */
static void v3_feed(uint32_t u32Id, const uint8_t *data, uint8_t dlc,
                    can_on_msg_fn_t on_msg)
{
    uint8_t cmd;
    uint8_t seq;
    uint8_t len;
    uint8_t n;
    uint8_t more;
    uint8_t remain;
    uint8_t needN;
    uint8_t needMore;
    uint8_t copyN;

    if ((v3_id_is_mine(u32Id) == 0U) || (dlc < CANP_HDR_SIZE)) {
        return;
    }
    cmd  = data[0];
    seq  = data[1];
    len  = data[2];
    more = (uint8_t)(seq & CANP_SEQ_MORE);
    seq  = (uint8_t)(seq & CANP_SEQ_MASK);

    if (len > CANP_MSG_MAX) {
        s_rxActive = 0U;
        return;
    }
    n = (uint8_t)(dlc - CANP_HDR_SIZE);
    if (n > CANP_FRAME_DATA) {
        n = CANP_FRAME_DATA;
    }

    /* 半包超时: 长时间没有后续帧就丢弃, 避免旧半包和新消息拼接 */
    if ((s_rxActive != 0U) &&
        ((can_link_last_rx_ms() - s_rxLastMs) > CANP_RX_TIMEOUT_MS)) {
        s_rxActive = 0U;
    }

    /* 同一条消息的续帧必须: 完整 CAN ID/CMD/SEQ/LEN 都一致, 且本帧长度/MORE 与首帧推算一致
     * (允许 DLC 补齐的多余字节, 只取 needN 个有效数据) */
    if ((s_rxActive != 0U) && (u32Id == s_rxId) && (cmd == s_rxCmd) &&
        (seq == s_rxSeq) && (len == s_rxExpect)) {
        remain   = (uint8_t)(s_rxExpect - s_rxGot);
        needN    = (remain > CANP_FRAME_DATA) ? CANP_FRAME_DATA : remain;
        needMore = (remain > needN) ? CANP_SEQ_MORE : 0U;
        if ((n < needN) || (more != needMore)) {
            s_rxActive = 0U;               /* 不是合法续帧(重复首帧等): 作废重来 */
        }
    } else {
        s_rxActive = 0U;
    }

    if (s_rxActive == 0U) {
        /* 新消息首帧: 至少携带 min(5, LEN) 字节, 且 MORE 与剩余长度一致 */
        needN    = (len > CANP_FRAME_DATA) ? CANP_FRAME_DATA : len;
        needMore = (len > needN) ? CANP_SEQ_MORE : 0U;
        if ((n < needN) || (more != needMore)) {
            return;                        /* 畸形帧/残帧: 丢弃 */
        }
        s_rxActive = 1U;
        s_rxCmd    = cmd;
        s_rxSeq    = seq;
        s_rxExpect = len;
        s_rxGot    = 0U;
        s_rxId     = u32Id;
    }
    s_rxLastMs = can_link_last_rx_ms();
    copyN = needN;

    if (((uint16_t)s_rxGot + (uint16_t)copyN) > s_rxExpect) {
        s_rxActive = 0U;
        return;
    }
    if (copyN != 0U) {
        memcpy(&s_rxMsg[s_rxGot], &data[CANP_HDR_SIZE], copyN);
        s_rxGot = (uint8_t)(s_rxGot + copyN);
    }

    if (more == 0U) {
        uint8_t semantic;
        s_rxActive = 0U;
        if (s_rxGot == s_rxExpect) {
            semantic = v3_map_cmd(s_rxCmd);
            if ((semantic != CAN_CMD_NONE) && (on_msg != NULL)) {
                can_msg_t m;
                m.cmd = semantic;
                m.seq = s_rxSeq;
                m.len = s_rxExpect;
                if (s_rxExpect != 0U) {
                    memcpy(m.data, s_rxMsg, s_rxExpect);
                }
                on_msg(&m);
            }
        }
    }
}

static void v3_send_ack(uint8_t seq, uint8_t result, uint8_t n, uint8_t idx)
{
    uint8_t d[3];
    d[0] = result;
    d[1] = n;
    d[2] = idx;
    v3_tx_msg(CANP_R_TASK_ACK, seq, d, 3U);
}

static void v3_send_done(uint8_t seq, uint8_t result, uint8_t done, uint8_t slot)
{
    uint8_t d[3];
    d[0] = result;
    d[1] = done;
    d[2] = slot;
    v3_tx_msg(CANP_R_TASK_DONE, seq, d, 3U);
}

static void v3_send_info(uint8_t seq, const can_info_t *info)
{
    uint8_t d[8];
    d[0] = info->ver;
    d[1] = info->fw_major;
    d[2] = info->fw_minor;
    d[3] = info->slot_total;
    d[4] = info->state;
    d[5] = info->fault;
    d[6] = info->node;
    d[7] = info->cap;
    v3_tx_msg(CANP_R_INFO, seq, d, 8U);
}

static void v3_send_status(uint8_t seq, const can_status_t *st)
{
    uint8_t d[8];
    d[0] = st->state;
    d[1] = st->fault;
    d[2] = st->slot_total;
    d[3] = st->cur_no;
    v3_put_u16(&d[4], st->pos_01mm);
    d[6] = st->q_cnt;
    d[7] = st->done_cnt;
    v3_tx_msg(CANP_R_STATUS, seq, d, 8U);
}

static void v3_send_ping(uint8_t seq, uint8_t state, uint8_t fault)
{
    uint8_t d[2];
    d[0] = state;
    d[1] = fault;
    v3_tx_msg(CANP_R_PING, seq, d, 2U);
}

static void v3_send_comp(const can_comp_t *c)
{
    uint8_t d[8];
    d[0] = s_compSeq++;
    d[1] = c->dec;
    v3_put_u16(&d[2], (uint16_t)c->a_001mm);
    v3_put_u16(&d[4], (uint16_t)c->b_ppm);
    d[6] = c->max_r;
    d[7] = c->valid_cnt;
    v3_tx_msg(CANP_R_COMP, v3_next_seq(), d, 8U);
}

static void v3_send_points(uint8_t n, const int16_t *pos_01mm)
{
    uint8_t d[2U + (CAN_POINT_MAX * 2U)];
    uint8_t i;

    if (n > CAN_POINT_MAX) {
        n = CAN_POINT_MAX;
    }
    d[0] = CANP_PT_CAL;
    d[1] = n;
    for (i = 0U; i < n; i++) {
        v3_put_u16(&d[2U + (i * 2U)], (uint16_t)pos_01mm[i]);
    }
    v3_tx_msg(CANP_R_POINT, v3_next_seq(), d, (uint8_t)(2U + (n * 2U)));
}

static void v3_send_event(uint8_t ev, uint8_t res, uint8_t detail)
{
    uint8_t d[3];
    d[0] = ev;
    d[1] = res;
    d[2] = detail;
    v3_tx_msg(CANP_R_EVENT, v3_next_seq(), d, 3U);
}

static void v3_send_fault(uint8_t code, uint8_t lv, uint8_t src, uint16_t param)
{
    uint8_t d[5];
    d[0] = code;
    d[1] = lv;
    d[2] = src;
    v3_put_u16(&d[3], param);
    v3_tx_msg(CANP_R_FAULT, v3_next_seq(), d, 5U);
}

static void v3_send_gozero(uint8_t seq, uint8_t result)
{
    uint8_t d[3];
    d[0] = result;
    d[1] = 0U;
    d[2] = 0U;
    v3_tx_msg(CANP_R_GOZERO, seq, d, 3U);
}

static void v3_send_recal(uint8_t seq, uint8_t stage, uint8_t result)
{
    uint8_t d[2];
    d[0] = stage;
    d[1] = result;
    v3_tx_msg(CANP_R_RECAL, seq, d, 2U);
}

static void v3_send_calib(uint8_t seq, uint8_t stage, uint8_t result)
{
    uint8_t d[2];
    d[0] = stage;
    d[1] = result;
    v3_tx_msg(CANP_R_CALIB, seq, d, 2U);
}

static void v3_send_clear(uint8_t seq, uint8_t result)
{
    v3_tx_msg(CANP_R_CLR_ACK, seq, &result, 1U);
}

static void v3_send_debug(const uint8_t *d, uint8_t len)
{
    v3_tx_msg(CANP_R_DEBUG, v3_next_seq(), d, len);
}

static void v3_reset(void)
{
    s_txSeq    = 0U;
    s_compSeq  = 0U;
    s_rxActive = 0U;
    s_rxGot    = 0U;
    s_rxExpect = 0U;
    s_rxCmd    = 0U;
    s_rxSeq    = 0U;
    s_rxId     = 0U;
    s_rxLastMs = 0U;
}

const can_proto_ops_t can_proto_v3 = {
    "v3",
    v3_reset,
    v3_id_is_mine,
    v3_feed,
    v3_send_ack,
    v3_send_done,
    v3_send_info,
    v3_send_status,
    v3_send_ping,
    v3_send_comp,
    v3_send_points,
    v3_send_event,
    v3_send_fault,
    v3_send_gozero,
    v3_send_recal,
    v3_send_calib,
    v3_send_clear,
    v3_send_debug
};
