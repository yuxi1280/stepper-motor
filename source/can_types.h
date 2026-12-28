#ifndef __CAN_TYPES_H__
#define __CAN_TYPES_H__

/* ============================================================================
 * EPS CAN 内部语义类型 (业务层与线协议解耦)
 * ----------------------------------------------------------------------------
 * 这里定义的是"设备要表达什么", 不包含任何线上字节(命令字/帧格式/ID)。
 * 具体怎么编码由 can_proto_*.c 适配器负责, 换协议只改适配器。
 * ========================================================================== */
#include <stdint.h>

/* ---- 本机节点号(1~3), 三块板只需要改这一处 ---- */
#ifndef CAN_NODE_ADDR
#define CAN_NODE_ADDR           (1U)
#endif

/* ---- 能力/规模 ---- */
#define CAN_DEV_VER             (3U)
#define CAN_DEV_FW_MAJOR        (1U)
#define CAN_DEV_FW_MINOR        (0U)
#define CAN_SLOT_TOTAL          (100U)
#define CAN_SLOT_MIN            (1U)
#define CAN_SLOT_MAX            (100U)
#define CAN_TASK_N_MAX          (50U)
#define CAN_TASK_QUEUE_MAX      (3U)
#define CAN_POINT_MAX           (16U)
#define CAN_MSG_MAX             (64U)
#define CAN_PING_TIMEOUT_MS     (3000U)     /* 上位机心跳超时 */

#define CAN_CAP_SERVO           (1U << 0)
#define CAN_CAP_COMP            (1U << 1)
#define CAN_CAP_RECAL           (1U << 2)
#define CAN_CAP_QUEUE           (1U << 3)
#define CAN_CAP_ALL             (CAN_CAP_SERVO | CAN_CAP_COMP | CAN_CAP_RECAL | CAN_CAP_QUEUE)

/* ---- 上位机命令(语义) ---- */
#define CAN_CMD_NONE            (0U)
#define CAN_CMD_INFO            (1U)
#define CAN_CMD_PING            (2U)
#define CAN_CMD_TASK            (3U)
#define CAN_CMD_STOP            (4U)
#define CAN_CMD_FAULT_CLR       (5U)
#define CAN_CMD_STATUS          (6U)
#define CAN_CMD_RECAL           (7U)
#define CAN_CMD_COMP_GET        (8U)
#define CAN_CMD_GOZERO          (9U)
#define CAN_CMD_CALIB           (10U)
#define CAN_CMD_DEBUG           (11U)

/* ---- 设备状态 ---- */
#define CAN_ST_IDLE             (0U)
#define CAN_ST_SELFCHECK        (1U)
#define CAN_ST_HOMING           (2U)
#define CAN_ST_CALIB            (3U)
#define CAN_ST_MOVING           (4U)
#define CAN_ST_SERVO            (5U)
#define CAN_ST_FAULT            (6U)

/* ---- 故障等级 ---- */
#define CAN_LV_WARN             (1U)
#define CAN_LV_ERR              (2U)
#define CAN_LV_FATAL            (3U)

/* ---- 故障码 ---- */
#define CAN_F_OVERCURRENT       (1U)
#define CAN_F_MOTOR_PWR         (2U)
#define CAN_F_MOTOR_STALL       (3U)
#define CAN_F_HOME_TIMEOUT      (4U)
#define CAN_F_SERVO_NOACK       (5U)
#define CAN_F_COMM_LOST         (6U)
#define CAN_F_SELFTEST          (7U)
#define CAN_F_BELT_DEV          (8U)
#define CAN_F_PARAM             (9U)
#define CAN_F_POSITION          (10U)
#define CAN_F_OVERTEMP          (11U)

/* ---- 故障来源 ---- */
#define CAN_SRC_MOTOR           (1U)
#define CAN_SRC_SERVO           (2U)
#define CAN_SRC_POWER           (3U)
#define CAN_SRC_COMM            (4U)
#define CAN_SRC_BELT            (5U)
#define CAN_SRC_SYSTEM          (6U)

/* ---- 任务应答结果 ---- */
#define CAN_ACK_OK              (0U)
#define CAN_ACK_QUEUE_FULL      (1U)
#define CAN_ACK_PARAM           (2U)
#define CAN_ACK_CALIBRATING     (3U)

/* ---- 任务完成结果 ---- */
#define CAN_DONE_OK             (0U)
#define CAN_DONE_HOME_FAIL      (1U)
#define CAN_DONE_MOVE_FAIL      (2U)
#define CAN_DONE_SERVO_FAIL     (3U)
#define CAN_DONE_SLOT_ERR       (4U)
#define CAN_DONE_STOPPED        (5U)
#define CAN_DONE_FAULT          (6U)
#define CAN_DONE_RESET          (7U)
#define CAN_DONE_PARK_FAIL      (8U)

/* ---- 去 0 点结果 ---- */
#define CAN_GZ_ACCEPT           (0U)
#define CAN_GZ_ARRIVED          (1U)
#define CAN_GZ_FAIL             (2U)
#define CAN_GZ_BUSY             (3U)
#define CAN_GZ_CALIBRATING      (4U)

/* ---- 清故障结果 ---- */
#define CAN_CLR_OK              (0U)
#define CAN_CLR_FAIL            (1U)

/* ---- 重标定结果 ---- */
#define CAN_RECAL_ACCEPT        (0U)
#define CAN_RECAL_DONE          (1U)
#define CAN_RECAL_FAIL          (2U)
#define CAN_RECAL_CALIBRATING   (3U)

/* ---- 主动校准结果 ---- */
#define CAN_CAL_ACCEPT          (0U)
#define CAN_CAL_DONE            (1U)
#define CAN_CAL_FAIL            (2U)

/* ---- 事件 ---- */
#define CAN_EV_SELF_START       (1U)
#define CAN_EV_SELF_DONE        (2U)
#define CAN_EV_CAL_START        (3U)
#define CAN_EV_CAL_DONE         (4U)
#define CAN_EV_SELF_ABORT       (5U)
#define CAN_EV_PASS_START       (6U)
#define CAN_EV_PASS_DONE        (7U)
#define CAN_EV_RETURN0          (8U)

/* ---- 自检阶段 ---- */
#define CAN_PH_HOME             (1U)
#define CAN_PH_READ_DATA        (2U)
#define CAN_PH_CALIB            (3U)

/* ---- 补偿判定 ---- */
#define CAN_CMP_OK              (0U)
#define CAN_CMP_ZERO_FIXED      (1U)
#define CAN_CMP_BELT_FIXED      (2U)
#define CAN_CMP_ZERO_ALARM      (3U)
#define CAN_CMP_BELT_ALARM      (4U)
#define CAN_CMP_MEAS_BAD        (5U)

/* ---- 点位子类型 ---- */
#define CAN_PT_CAL              (1U)

/* ---- 语义消息(线协议 -> 业务) ---- */
typedef struct {
    uint8_t cmd;
    uint8_t seq;
    uint8_t len;
    uint8_t data[CAN_MSG_MAX];
} can_msg_t;

/* ---- 业务 -> 线协议的应答数据 ---- */
typedef struct {
    uint8_t ver;
    uint8_t fw_major;
    uint8_t fw_minor;
    uint8_t slot_total;
    uint8_t state;
    uint8_t fault;
    uint8_t node;
    uint8_t cap;
} can_info_t;

typedef struct {
    uint8_t  state;
    uint8_t  fault;
    uint8_t  slot_total;
    uint8_t  cur_no;
    uint16_t pos_01mm;
    uint8_t  q_cnt;
    uint8_t  done_cnt;
} can_status_t;

typedef struct {
    uint8_t dec;
    int16_t a_001mm;
    int16_t b_ppm;
    uint8_t max_r;
    uint8_t valid_cnt;
} can_comp_t;

/* ---- 协议层 -> 业务层的完整消息回调 ---- */
typedef void (*can_on_msg_fn_t)(const can_msg_t *m);

#endif /* __CAN_TYPES_H__ */
