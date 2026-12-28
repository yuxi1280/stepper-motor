#ifndef __CAN_PROTO_IF_H__
#define __CAN_PROTO_IF_H__

/* ============================================================================
 * CAN 协议适配层接口
 * ----------------------------------------------------------------------------
 * 业务层(can_app.c)只通过本接口收发语义消息/应答; 具体线格式由协议实现提供。
 * 换协议(或同时保留多套)只需要实现 can_proto_ops_t 并调用 can_proto_select()。
 * ========================================================================== */
#include "can_types.h"

typedef struct can_proto_ops_s {
    const char *name;

    /* 上电/切换协议时调用: 清内部序号和接收重组状态 */
    void (*reset)(void);

    /* 判断收到的 29 位帧 ID 是否发给本机(可为 NULL, 表示全部接收) */
    uint8_t (*id_is_mine)(uint32_t u32Id);

    /* 喂一帧原始数据; 凑齐一条完整消息后回调 on_msg(语义化命令) */
    void (*feed)(uint32_t u32Id, const uint8_t *data, uint8_t dlc,
                 can_on_msg_fn_t on_msg);

    /* ---- 设备 -> 上位机 应答/上报 ---- */
    void (*send_ack)(uint8_t seq, uint8_t result, uint8_t n, uint8_t idx);
    void (*send_done)(uint8_t seq, uint8_t result, uint8_t done, uint8_t slot);
    void (*send_info)(uint8_t seq, const can_info_t *info);
    void (*send_status)(uint8_t seq, const can_status_t *st);
    void (*send_ping)(uint8_t seq, uint8_t state, uint8_t fault);
    void (*send_comp)(const can_comp_t *c);
    void (*send_points)(uint8_t n, const int16_t *pos_01mm);
    void (*send_event)(uint8_t ev, uint8_t res, uint8_t detail);
    void (*send_fault)(uint8_t code, uint8_t lv, uint8_t src, uint16_t param);
    void (*send_gozero)(uint8_t seq, uint8_t result);
    void (*send_recal)(uint8_t seq, uint8_t stage, uint8_t result);
    void (*send_calib)(uint8_t seq, uint8_t stage, uint8_t result);
    void (*send_clear)(uint8_t seq, uint8_t result);
    void (*send_debug)(const uint8_t *d, uint8_t len);
} can_proto_ops_t;

/* 选择当前使用的协议(默认 v3); 传 NULL 恢复默认 */
void can_proto_select(const can_proto_ops_t *ops);
const can_proto_ops_t *can_proto_active(void);

#endif /* __CAN_PROTO_IF_H__ */
