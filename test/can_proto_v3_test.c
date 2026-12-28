/* ============================================================================
 * can_proto_v3.c 主机端单元测试
 * ----------------------------------------------------------------------------
 * 用抓包日志(app/1.txt、app/7.txt、app/8.txt)里提取的真实报文作为黄金用例,
 * 验证拆分后 v3 适配层的"线上字节"与拆分前完全一致。
 * 编译: gcc -std=c11 -Wall -Wextra -Isource test/can_proto_v3_test.c ^
 *            source/can_proto_v3.c -o build/can_proto_v3_test.exe
 * ========================================================================== */
#include <stdio.h>
#include <string.h>
#include "can_types.h"
#include "can_proto_if.h"
#include "can_proto_v3.h"
#include "can_link.h"

static can_frame_t g_tx[64];
static int g_tx_n;

/* 替换链路层的发送实现, 只做记录 */
void can_link_tx_frame(uint32_t u32Id, const uint8_t *data, uint8_t dlc)
{
    if (g_tx_n < (int)(sizeof(g_tx) / sizeof(g_tx[0]))) {
        g_tx[g_tx_n].u32Id  = u32Id;
        g_tx[g_tx_n].u8Dlc  = (dlc > 8U) ? 8U : dlc;
        memset(g_tx[g_tx_n].au8Data, 0, 8U);
        memcpy(g_tx[g_tx_n].au8Data, data, g_tx[g_tx_n].u8Dlc);
        g_tx_n++;
    }
}

static int g_fail;
static int g_pass;

static void check(int cond, const char *what)
{
    if (cond) {
        g_pass++;
    } else {
        g_fail++;
        printf("FAIL: %s\n", what);
    }
}

/* 把设备发出的多帧重新拼成一条消息: [cmd][seq][len][payload...] */
static int reassemble(const can_frame_t *f, int n, uint32_t *id,
                      uint8_t *out, int outsz)
{
    int i;
    uint8_t cmd = 0U;
    uint8_t seq = 0U;
    uint8_t len = 0U;
    int got = 0;

    if (n <= 0) {
        return -1;
    }
    for (i = 0; i < n; i++) {
        uint8_t s;
        if (f[i].u8Dlc < 3U) {
            return -1;
        }
        if (i == 0) {
            cmd = f[i].au8Data[0];
            seq = f[i].au8Data[1] & 0x7FU;
            len = f[i].au8Data[2];
            if (outsz < (int)len + 3) {
                return -1;
            }
            out[0] = cmd;
            out[1] = seq;
            out[2] = len;
        } else {
            s = f[i].au8Data[1] & 0x7FU;
            if ((s != seq) || (f[i].au8Data[0] != cmd)) {
                return -1;
            }
        }
        memcpy(&out[3 + got], &f[i].au8Data[3], (size_t)(f[i].u8Dlc - 3U));
        got += (int)(f[i].u8Dlc - 3U);
    }
    *id = f[0].u32Id;
    return got;
}

/* ---------- 接收方向: 线上字节 -> 语义命令 ---------- */
static can_msg_t g_last_msg;
static int g_msg_cnt;

static void on_msg(const can_msg_t *m)
{
    g_last_msg = *m;
    g_msg_cnt++;
}

static void feed_payload(uint32_t id, uint8_t cmd, uint8_t seq,
                         const uint8_t *pl, uint8_t len)
{
    uint8_t frame[8];
    uint8_t off = 0U;
    uint8_t chunk;

    do {
        chunk = (uint8_t)(((uint8_t)(len - off) > 5U) ? 5U : (uint8_t)(len - off));
        frame[0] = cmd;
        frame[1] = (uint8_t)((seq & 0x7FU) | (((off + chunk) < len) ? 0x80U : 0U));
        frame[2] = len;
        if (chunk != 0U) {
            memcpy(&frame[3], &pl[off], chunk);
        }
        can_proto_v3.feed(id, frame, (uint8_t)(3U + chunk), on_msg);
        off = (uint8_t)(off + chunk);
    } while (off < len);
}

static void test_decode(void)
{
    /* 日志 7.txt 真实报文: 10000002 03 00 05 04 03 04 5E 61 (4 工位任务) */
    const uint8_t task_pl[] = {0x04, 0x03, 0x04, 0x5E, 0x61};
    uint8_t long_pl[51];
    int i;

    check(can_proto_v3.id_is_mine(0x10000000UL) != 0U, "id broadcast accepted");
    check(can_proto_v3.id_is_mine(0x10000001UL) != 0U, "id node1 accepted");
    check(can_proto_v3.id_is_mine(0x10000002UL) == 0U, "id node2 ignored");
    check(can_proto_v3.id_is_mine(0x10000001UL | (1UL << 31U)) != 0U,
          "id with ext flag accepted");

    g_msg_cnt = 0;
    feed_payload(0x10000001UL, 0x03U, 0x00U, task_pl, 5U);
    check(g_msg_cnt == 1, "decode: one task message");
    check(g_last_msg.cmd == CAN_CMD_TASK, "decode: cmd TASK");
    check(g_last_msg.seq == 0U, "decode: seq 0");
    check(g_last_msg.len == 5U, "decode: len 5");
    check(memcmp(g_last_msg.data, task_pl, 5U) == 0, "decode: task payload");

    /* 日志真实报文: 05 00 00 (清故障, 0 填充) */
    g_msg_cnt = 0;
    {
        const uint8_t f[] = {0x05, 0x00, 0x00};
        can_proto_v3.feed(0x10000001UL, f, 3U, on_msg);
    }
    check(g_msg_cnt == 1, "decode: clear fault message");
    check(g_last_msg.cmd == CAN_CMD_FAULT_CLR, "decode: cmd FAULT_CLR");
    check(g_last_msg.len == 0U, "decode: clear len 0");

    /* 多帧(50 工位, 51 字节, 11 帧): 语义装配 */
    long_pl[0] = 50U;
    for (i = 0; i < 50; i++) {
        long_pl[1 + i] = (uint8_t)(i + 1);
    }
    g_msg_cnt = 0;
    feed_payload(0x10000001UL, 0x03U, 0x07U, long_pl, 51U);
    check(g_msg_cnt == 1, "decode multi-frame: one message");
    check(g_last_msg.cmd == CAN_CMD_TASK, "decode multi-frame: cmd");
    check(g_last_msg.seq == 7U, "decode multi-frame: seq");
    check(g_last_msg.len == 51U, "decode multi-frame: len");
    check(memcmp(g_last_msg.data, long_pl, 51U) == 0, "decode multi-frame: payload");

    /* 未知命令忽略 */
    g_msg_cnt = 0;
    {
        const uint8_t f[] = {0x0EU, 0x00, 0x00};
        can_proto_v3.feed(0x10000001UL, f, 3U, on_msg);
    }
    check(g_msg_cnt == 0, "decode: unknown cmd ignored");
}

/* ---------- 发送方向: 语义 -> 线上字节 (与日志黄金报文比对) ---------- */
static void test_encode(void)
{
    uint8_t buf[80];
    uint32_t id = 0U;
    int n;

    /* reset 后主动帧序号从 1 开始; 应答类沿用请求 seq 且不消耗序号 */
    can_proto_v3.reset();
    g_tx_n = 0;
    can_proto_v3.send_ack(0x00U, CAN_ACK_OK, 4U, 0U);
    n = reassemble(g_tx, g_tx_n, &id, buf, (int)sizeof(buf));
    check((g_tx_n == 1) && (n == 3) && (id == 0x101U), "ack: 1 frame/id 0x101");
    /* 日志: 83 00 03 00 04 00 */
    check((n == 3) && (buf[0] == 0x83U) && (buf[1] == 0x00U) && (buf[2] == 0x03U) &&
          (buf[3] == 0x00U) && (buf[4] == 0x04U) && (buf[5] == 0x00U),
          "ack: golden bytes 83 00 03 00 04 00");

    g_tx_n = 0;
    can_proto_v3.send_done(0x00U, CAN_DONE_OK, 4U, 0x61U);
    n = reassemble(g_tx, g_tx_n, &id, buf, (int)sizeof(buf));
    /* 日志: 84 00 03 00 04 61 */
    check((n == 3) && (buf[0] == 0x84U) && (buf[1] == 0x00U) && (buf[2] == 0x03U) &&
          (buf[3] == 0x00U) && (buf[4] == 0x04U) && (buf[5] == 0x61U),
          "done: golden bytes 84 00 03 00 04 61");

    g_tx_n = 0;
    can_proto_v3.send_clear(0x00U, CAN_CLR_OK);
    n = reassemble(g_tx, g_tx_n, &id, buf, (int)sizeof(buf));
    /* 日志: 85 00 01 00 */
    check((n == 1) && (buf[0] == 0x85U) && (buf[1] == 0x00U) && (buf[3] == 0x00U),
          "clear: golden bytes 85 00 01 00");

    /* 补偿量: 日志 1E 01 00 39 FF F6 04 0A (compSeq 第 0 字节除外) */
    g_tx_n = 0;
    {
        can_comp_t c;
        c.dec = 1U;
        c.a_001mm = 57;
        c.b_ppm = -10;
        c.max_r = 4U;
        c.valid_cnt = 10U;
        can_proto_v3.send_comp(&c);
    }
    n = reassemble(g_tx, g_tx_n, &id, buf, (int)sizeof(buf));
    check((n == 8) && (buf[0] == 0x8AU) && (buf[1] == 1U) && (buf[2] == 0x08U),
          "comp: cmd/seq(1)/len 8");
    check((buf[4] == 0x01U) && (buf[5] == 0x00U) && (buf[6] == 0x39U) &&
          (buf[7] == 0xFFU) && (buf[8] == 0xF6U) && (buf[9] == 0x04U) &&
          (buf[10] == 0x0AU),
          "comp: golden fields 01 00 39 FF F6 04 0A");

    /* 事件: 日志 88 1C 03 03 00 00, 主动序号顺序 2 */
    g_tx_n = 0;
    can_proto_v3.send_event(CAN_EV_CAL_START, 0U, 0U);
    n = reassemble(g_tx, g_tx_n, &id, buf, (int)sizeof(buf));
    check((n == 3) && (buf[0] == 0x88U) && (buf[1] == 2U) && (buf[2] == 0x03U) &&
          (buf[3] == 0x03U) && (buf[4] == 0x00U) && (buf[5] == 0x00U),
          "event: golden 03 00 00 with next seq 2");

    /* 故障: 日志 89 2B 05 01 03 03 0C C0 (过流 L3 3264mA) */
    g_tx_n = 0;
    can_proto_v3.send_fault(CAN_F_OVERCURRENT, CAN_LV_FATAL, CAN_SRC_POWER, 0x0CC0U);
    n = reassemble(g_tx, g_tx_n, &id, buf, (int)sizeof(buf));
    check((n == 5) && (buf[0] == 0x89U) && (buf[1] == 3U) && (buf[2] == 0x05U) &&
          (buf[3] == 0x01U) && (buf[4] == 0x03U) && (buf[5] == 0x03U) &&
          (buf[6] == 0x0CU) && (buf[7] == 0xC0U),
          "fault: golden 01 03 03 0C C0 with next seq 3");

    /* 去 0 点应答 seq 回显 */
    g_tx_n = 0;
    can_proto_v3.send_gozero(0x12U, CAN_GZ_ACCEPT);
    n = reassemble(g_tx, g_tx_n, &id, buf, (int)sizeof(buf));
    check((n == 3) && (buf[0] == 0x8BU) && (buf[1] == 0x12U) &&
          (buf[3] == 0x00U) && (buf[4] == 0x00U) && (buf[5] == 0x00U),
          "gozero: echo seq, [result,0,0]");

    g_tx_n = 0;
    can_proto_v3.send_ping(0x22U, CAN_ST_MOVING, CAN_F_POSITION);
    n = reassemble(g_tx, g_tx_n, &id, buf, (int)sizeof(buf));
    check((n == 2) && (buf[0] == 0x82U) && (buf[1] == 0x22U) &&
          (buf[3] == CAN_ST_MOVING) && (buf[4] == CAN_F_POSITION),
          "ping: echo seq, [state,fault]");

    g_tx_n = 0;
    can_proto_v3.send_recal(0x05U, CAN_RECAL_ACCEPT, 0U);
    n = reassemble(g_tx, g_tx_n, &id, buf, (int)sizeof(buf));
    check((n == 2) && (buf[0] == 0x87U) && (buf[1] == 0x05U) &&
          (buf[3] == CAN_RECAL_ACCEPT) && (buf[4] == 0x00U), "recal: [stage,result]");

    g_tx_n = 0;
    can_proto_v3.send_calib(0x06U, CAN_CAL_ACCEPT, 0U);
    n = reassemble(g_tx, g_tx_n, &id, buf, (int)sizeof(buf));
    check((n == 2) && (buf[0] == 0x8DU) && (buf[1] == 0x06U) &&
          (buf[3] == CAN_CAL_ACCEPT) && (buf[4] == 0x00U), "calib: [stage,result]");

    /* 信息应答 8 字节 -> 2 帧 */
    g_tx_n = 0;
    {
        can_info_t info;
        memset(&info, 0, sizeof(info));
        info.ver = 3U; info.fw_major = 1U; info.fw_minor = 0U;
        info.slot_total = 100U; info.node = 1U; info.cap = 0x0FU;
        info.state = CAN_ST_IDLE; info.fault = 0U;
        can_proto_v3.send_info(0x09U, &info);
    }
    n = reassemble(g_tx, g_tx_n, &id, buf, (int)sizeof(buf));
    check((g_tx_n == 2) && (n == 8) && (buf[0] == 0x81U) && (buf[1] == 0x09U) &&
          (buf[2] == 0x08U) && (buf[3] == 3U) && (buf[4] == 1U) &&
          (buf[5] == 0U) && (buf[6] == 100U) && (buf[7] == CAN_ST_IDLE) &&
          (buf[8] == 0U) && (buf[9] == 1U) && (buf[10] == 0x0FU),
          "info: 8 bytes over 2 frames");

    /* 状态应答 */
    g_tx_n = 0;
    {
        can_status_t st;
        st.state = CAN_ST_IDLE; st.fault = 0U; st.slot_total = 100U;
        st.cur_no = 3U; st.pos_01mm = 100U; st.q_cnt = 0U; st.done_cnt = 4U;
        can_proto_v3.send_status(0x0AU, &st);
    }
    n = reassemble(g_tx, g_tx_n, &id, buf, (int)sizeof(buf));
    check((g_tx_n == 2) && (n == 8) && (buf[0] == 0x86U) && (buf[1] == 0x0AU) &&
          (buf[3] == 0x00U) && (buf[4] == 0x00U) && (buf[5] == 100U) &&
          (buf[6] == 3U) && (buf[7] == 0x00U) && (buf[8] == 0x64U) &&
          (buf[9] == 0U) && (buf[10] == 4U), "status: 8 bytes over 2 frames");

    /* 凸点位置 4 点(10 字节) -> 2 帧 */
    g_tx_n = 0;
    {
        const int16_t pos[4] = {1234, -56, 2741, 0};
        can_proto_v3.send_points(4U, pos);
    }
    n = reassemble(g_tx, g_tx_n, &id, buf, (int)sizeof(buf));
    check((g_tx_n == 2) && (n == 10) && (buf[0] == 0x8CU) && (buf[2] == 10U) &&
          (buf[3] == 0x01U) && (buf[4] == 4U) &&
          (buf[5] == 0x04U) && (buf[6] == 0xD2U) &&
          (buf[7] == 0xFFU) && (buf[8] == 0xC8U) &&
          (buf[9] == 0x0AU) && (buf[10] == 0xB5U) &&
          (buf[11] == 0x00U) && (buf[12] == 0x00U),
          "points: sub=1,n=4,10 bytes over 2 frames");

    /* 10 个凸点(22 字节) -> 5 帧 */
    g_tx_n = 0;
    {
        int16_t pos[10];
        uint8_t i;
        for (i = 0U; i < 10U; i++) {
            pos[i] = (int16_t)(100 + i * 10);
        }
        can_proto_v3.send_points(10U, pos);
    }
    n = reassemble(g_tx, g_tx_n, &id, buf, (int)sizeof(buf));
    check((g_tx_n == 5) && (n == 22) && (buf[0] == 0x8CU) && (buf[2] == 22U) &&
          (buf[3] == 1U) && (buf[4] == 10U) && (buf[5] == 0x00U) && (buf[6] == 0x64U),
          "points: 10 pts = 22 bytes over 5 frames");

    /* 调试帧 32 字节 -> 7 帧 */
    g_tx_n = 0;
    {
        uint8_t dbg[32];
        uint8_t i;
        for (i = 0U; i < 32U; i++) {
            dbg[i] = i;
        }
        can_proto_v3.send_debug(dbg, 32U);
    }
    n = reassemble(g_tx, g_tx_n, &id, buf, (int)sizeof(buf));
    check((g_tx_n == 7) && (n == 32) && (buf[0] == 0x8FU) && (buf[2] == 32U) &&
          (buf[3] == 0U) && (buf[34] == 31U), "debug: 32 bytes over 7 frames");
}

int main(void)
{
    test_decode();
    test_encode();
    printf("can_proto_v3_test: %d passed, %d failed\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
