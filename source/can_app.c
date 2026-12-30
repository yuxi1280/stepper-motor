/* ============================================================================
 * EPS 执行设备 CAN 业务层 (协议无关)
 * ----------------------------------------------------------------------------
 *  1) 开机自动自检: 回零 -> 读已存凸点/补偿 -> 无数据才标定, 异常立即停止
 *  2) 一包 1~50 个乱序工位 -> 收到即回 ACK, 内部就近排序 -> 每个工位到位后
 *     自动执行固定舵机动作 -> 整包只回 1 条完成
 *  3) 运行中新任务回复已收到并排队(最多 3 个), 失败立即中断并上报
 *  4) PING 心跳, 连续丢失(3s) -> 故障上报 + 停机
 *  5) 补偿量每次更新自动上报, 超上限只报不补偿
 *  6) 故障分级: L3 急停(步进失能 + 舵机释放), 清故障后自动单次慢速回零
 *
 * 收发/分帧/线上命令字全部在协议适配层(can_proto_*.c), 本文件只做业务。
 * ========================================================================== */
#include "can.h"
#include "can_link.h"
#include "can_proto_if.h"
#include "can_proto_v3.h"
#include "motor.h"
#include "lc.h"
#include "servo.h"
#include "check.h"
#include "uart.h"
#include <string.h>

/* 当前选中的协议适配器 */
static const can_proto_ops_t *s_proto;

/* 调试计数(0x8F 上报用, 其余链路计数从链路层取) */
static volatile uint8_t  s_dbgAcc;
static volatile uint8_t  s_dbgDis;
static uint32_t          s_dbgT0;

static void can_rx_process(void);
static void can_servo_delay(uint32_t ms);
static uint8_t can_stop_now(void);
static uint8_t can_station_limit_tripped(void);
static void can_report_home_fail(void);

/* ================= 设备状态 ================= */
static uint8_t s_state = CAN_ST_IDLE;
static uint8_t s_fault;
static uint8_t s_faultLv;
static uint8_t s_commLost;
static uint8_t s_bootDone;
static uint8_t s_inIdle;                    /* 1=正在阻塞动作的 can_idle 服务里派发命令 */
static uint8_t s_blockStarts;              /* 同批已排队的旧指令不能撤销停止或清故障联锁 */
static uint8_t s_userStop;                  /* 1=收到 0x04 用户停止, 自动流程不得清掉 */
static uint8_t s_lastFaultCode;
static uint8_t s_lastFaultLv;
static uint16_t s_lastFaultParam;
static uint32_t s_lastFaultMs;
/* 硬件待恢复不等于可以启动。只有 0x05 排队一次回零，0x04/L3 可取消。 */
static uint8_t s_restorePending;          /* 尚未完成驱动恢复，单独不会触发运动 */
static uint8_t s_clearHomePending;        /* 本批收完后消费一次 */
static uint8_t s_zeroValid;

/* 主动校准状态 */
static uint8_t  s_calibRun;               /* 1=主动校准进行中 */
static uint32_t s_calibT0;                /* 校准周期计时起点(SysTick tick) */

/* ================= 任务队列 ================= */
typedef struct {
    uint8_t seq;                          /* 上位机本次任务的 SEQ, 0x84 回显 */
    uint8_t n;
    uint8_t slot[CAN_TASK_N_MAX];
} can_task_item_t;

static can_task_item_t s_queue[CAN_TASK_QUEUE_MAX];
static uint8_t s_qHead;
static uint8_t s_qTail;
static uint8_t s_qCnt;

/* ================= 执行状态机 ================= */
#define EXEC_IDLE       (0U)
#define EXEC_NEXT       (1U)
#define EXEC_WAIT       (2U)
#define EXEC_SETTLE     (3U)
#define EXEC_SERVO      (4U)
#define EXEC_DONE       (5U)

static uint8_t  s_exec = EXEC_IDLE;
static uint8_t  s_curSlot[CAN_TASK_N_MAX];
static uint8_t  s_curN;
static uint8_t  s_curIdx;
static uint8_t  s_curSeq;
static uint8_t  s_curNo;                  /* 当前工位号 */
static uint8_t  s_doneCnt;
static uint8_t  s_result;
static uint8_t  s_lastSlot;               /* 上一次到达的工位, 就近排序起点 */
static uint32_t s_moveT0;
static uint32_t s_moveMinMs;              /* 本次运动理论最短时间 */
static uint32_t s_settleT0;
static int32_t  s_targetPulse;            /* 本次目标脉冲 */
static int32_t  s_lastPulse;              /* 上一次到达的脉冲(算行程用) */
static int32_t  s_lastPos;                /* 最近一次成功读到的位置，运动中查询状态使用缓存 */
static int32_t  s_zeroRef;                /* 回零位在 0x32 坐标系里的读数(真正的 0 点) */
static int32_t  s_moveStart;              /* 下发运动时的位置 */
static int32_t  s_moveWant;               /* 本次该走的脉冲数(带符号) */
static uint16_t s_doneAtMove;             /* 下发运动时的 9F 到位计数 */
static uint8_t  s_doneSeen;               /* 本轮运动是否已因 9F 触发过一次位置复核 */
static uint32_t s_posChkMs;               /* 上次位置核对时刻 */
static uint32_t s_moveTmo;                /* 本次运动超时时间(硬超时) */
static uint32_t s_progMs;                 /* 执行器最近一次有实质进展的时刻(看门狗用) */
static uint32_t s_noMoveT0;               /* 位置开始"停在出发位置"的时刻(0=已在动) */

/* 工位定位失败。01~03 保留原 0x89 参数，E2/EE 只采信 FD 的应答。 */
#define MOVE_PRECHECK      0x01U
#define MOVE_TIMEOUT       0x02U
#define MOVE_NO_PROGRESS   0x03U
#define MOVE_TX_FAILED     0x04U
#define MOVE_LIMIT_HIT     0x05U
#define MOVE_LIMIT_HELD    0x06U
static uint8_t s_moveLimitAtStart, s_moveFdSent, s_moveReadMiss;
static int32_t s_moveRawStart;
static uint8_t s_moveDebug[28] = { 2U }; /* 最近一次工位失败，清故障、回零也不覆盖 */
static uint8_t s_moveDebugPending;

/* ================= 协议切换 ================= */
void can_proto_select(const can_proto_ops_t *ops)
{
    s_proto = ops;
    if ((ops != NULL) && (ops->reset != NULL)) {
        ops->reset();                      /* 切换协议时清序号和重组状态 */
    }
    can_link_set_accept((ops != NULL) ? ops->id_is_mine : NULL);
}

const can_proto_ops_t *can_proto_active(void)
{
    return s_proto;
}

static const can_proto_ops_t *can_proto(void)
{
    if (s_proto == NULL) {
        s_proto = &can_proto_v3;           /* 未选择时默认 v3 */
    }
    return s_proto;
}

/* 工位号 -> 皮带行程 mm */
static uint32_t can_slot_mm(uint8_t slot)
{
    return (uint32_t)POS_FIRST_MM + ((uint32_t)(slot - 1U) * (uint32_t)POS_STEP_MM);
}

/* 理论最短运动时间(ms): |位移| / 最高速 * 1.4 + 启动余量 */
static uint32_t can_move_min_ms(int32_t dist)
{
    uint32_t pulses = (uint32_t)((dist < 0) ? -dist : dist);
    uint32_t v      = ((uint32_t)POS_RPM * (uint32_t)MOTOR_PULSES_PER_REV) / 60U;
    uint32_t ms;

    if (v == 0U) {
        v = 32000U;
    }
    ms  = (pulses * 1000U) / v;
    ms  = (ms * CAN_MOVE_EXTRA_PCT) / 100U;
    ms += CAN_MOVE_START_MS;
    if (ms < CAN_MOVE_MIN_MS) {
        ms = CAN_MOVE_MIN_MS;
    }
    if (ms > CAN_MOVE_TIMEOUT_MS) {
        ms = CAN_MOVE_TIMEOUT_MS;
    }
    return ms;
}

/* 读位置(带重试 + 清缓冲)。
 * 电机上一动作结束会主动发 0x9F 到位帧, 舵机动作那 2 秒里没人收,
 * 直接读 0x32 会碰上残留字节 -> 解析错位 -> 读失败 ->
 * 不发电磁指令 -> 表现成"走到一半停住"。这里先等字节收完再清, 失败重试 3 次。
 */
static int32_t can_read_pos(void)
{
    int32_t cur;
    uint8_t i;

    for (i = 0U; i < 3U; i++) {
        DDL_DelayMS(10U);
        motor_flush_rx();
        cur = motor_read_input_pulses(MOTOR_RX_TIMEOUT_MS);
        if (cur != MOTOR_ERR_TIMEOUT) {
            return cur;
        }
    }
    return MOTOR_ERR_TIMEOUT;
}

/* 只读检查。自动动作不能清掉驱动已锁存的保护或重新使能。 */
static uint8_t can_driver_ready(void)
{
    uint16_t faults;
    if (can_stop_now() != 0U) {
        return 0U;
    }
    faults = motor_read_faults();
    return ((faults & MOTOR_FLT_FAIL_MASK) == 0U) ? 1U : 0U;
}

/* 运动前把舵机臂收回中位: 只发一次回中指令并等行程时间, 不回读(开环)。
 * 返回 1=指令已完整发出且等待期间未停止; 0=发送失败或收到停止。 */
static uint8_t can_servo_retract(void)
{
    uint32_t ms  = (uint32_t)SERVO_CENTER_TIME_MS + (uint32_t)SERVO_CMD_GAP_MS;
    uint32_t err;

    can_idle();
    if (can_stop_now() != 0U) {
        return 0U;
    }
    servo_move((uint16_t)SERVO_PWM_MID, (uint16_t)SERVO_CENTER_TIME_MS);
    err = servo_tx_error_take();
    if (err != 0U) {
        s_fault   = CAN_F_SERVO_NOACK;
        s_faultLv = CAN_LV_ERR;
        can_report_fault(CAN_F_SERVO_NOACK, CAN_LV_ERR, CAN_SRC_SERVO, (uint16_t)err);
        return 0U;
    }
    /* 等待期间保持 CAN 服务、过流采样, 并尽快响应停止 */
    while ((ms-- > 0U) && (can_stop_now() == 0U)) {
        can_idle();
        check_task();
        /* 已在工位上时，回中期间的限位不能被下一次回程误当作零点。 */
        if ((s_exec == EXEC_NEXT) && (s_curIdx != 0U) && !can_stop_now() &&
            can_station_limit_tripped()) {
            return 0U;
        }
        DDL_DelayMS(1U);
    }
    if (can_stop_now() != 0U) {
        return 0U;
    }
    return 1U;
}

/* 阻塞等待时继续处理停止命令。调用者已经切入独占动作状态。 */
static uint8_t can_wait_safe(uint32_t duration)
{
    uint32_t t0 = SysTick_GetTick();
    for (;;) {
        can_idle();
        if (can_stop_now() != 0U) {
            return 0U;
        }
        if ((SysTick_GetTick() - t0) >= duration) {
            return 1U;
        }
        DDL_DelayMS(1U);
    }
}

/* 等 TC（包括最后一个停止位）并留帧间隔。不能在 FE 还在路上时复位串口。 */
static uint8_t can_motor_gap(void)
{
    uint32_t t0 = SysTick_GetTick();
    while (uart_tx_empty(UART_IDX_0) == 0U) {
        if (((SysTick_GetTick() - t0) >= MOTOR_HOME_TX_TIMEOUT_MS) || (can_wait_safe(1U) == 0U)) {
            return 0U;
        }
    }
    return can_wait_safe(MOTOR_HOME_FRAME_GAP_MS);
}

/* 只读校验，失败只允许重置 MCU 串口，不清驱动保护、不恢复扭矩。 */
uint8_t can_serial_recover(void)
{
    uint8_t i;
    for (i = 0U; i < 2U; i++) {
        if (can_motor_gap() == 0U) {
            return 0U;
        }
        if (i != 0U) {
            uart_driver_init();
            if (can_wait_safe(10U) == 0U) {
                return 0U;
            }
        }
        if ((motor_read_input_pulses(MOTOR_RX_TIMEOUT_MS) != MOTOR_ERR_TIMEOUT) &&
            (can_driver_ready() != 0U)) {
            return can_wait_safe(0U);
        }
    }
    return 0U;
}

/* 仅在成功回零后记录基准。读取失败或中止时不能以旧值/0 兜底。 */
static uint8_t can_capture_base(int32_t *zeroRef)
{
    uint8_t i;
    for (i = 0U; i < 2U; i++) {
        if (can_wait_safe(200U) == 0U) {
            break;
        }
        if (lc_set_base() != 0U) {
            int32_t base = lc_get_base();
            if ((can_wait_safe(0U) != 0U) && (base >= -MOTOR_HOME_ZERO_TOL_PULSE) &&
                (base <= MOTOR_HOME_ZERO_TOL_PULSE)) {
                *zeroRef = base;
                s_lastPos = base;
                return 1U;
            }
            break;
        }
    }
    motor_home_fail_return((can_stop_now() != 0U) ? MOTOR_HOME_ERR_ABORT : MOTOR_HOME_ERR_POS);
    return 0U;
}

/* 返回 0 表示已下发或无需移动。只有已验证原点正向去工位才允许离开限位。 */
static uint8_t can_move_to(int32_t target, uint16_t rpm, uint8_t acc, uint8_t station)
{
    int32_t cur;
    int32_t d;

    s_moveFdSent = s_moveLimitAtStart = s_moveReadMiss = 0U;
    s_moveStart = s_moveRawStart = MOTOR_ERR_TIMEOUT;
    s_moveWant = 0;
    s_moveT0 = SysTick_GetTick();
    if (can_driver_ready() == 0U) {
        return MOVE_PRECHECK;
    }

    cur = can_read_pos();
    /* 0x32 是外部输入。拒绝超出机构行程的读数，避免差值溢出或反向长距离运动。 */
    if ((cur == MOTOR_ERR_TIMEOUT) || (cur < (s_zeroRef - CAN_POS_TOL_PULSE)) ||
        (cur > s_zeroRef + motor_mm_to_pulse(can_slot_mm(CAN_SLOT_MAX)) +
               CAN_POS_TOL_PULSE + LC_COMP_MAX_PULSE) ||
        (can_motor_gap() == 0U)) {
        return MOVE_PRECHECK;
    }
    d = target - cur;
    s_moveStart = cur;                     /* 记下出发位置 */
    s_lastPos   = cur;                     /* 最近一次有效位置 */
    s_moveWant  = d;                       /* 记下"该走多少脉冲" */
    if ((station != 0U) && (d != 0)) {
        /* 36 只用于诊断，不能用单圈角度替代 32 的行程判定。 */
        s_moveRawStart = motor_read_position_raw(MOTOR_HOME_RX_TIMEOUT_MS);
        if ((motor_last_tx_ok() == 0U) || (can_motor_gap() == 0U)) {
            return MOVE_PRECHECK;
        }
    }
    if (can_stop_now() != 0U) {
        return MOVE_PRECHECK;
    }
    s_moveLimitAtStart = motor_limit_is_active();
    if ((s_moveLimitAtStart != 0U) &&
        ((station == 0U) || (s_zeroValid == 0U) || (s_lastSlot != 0U) ||
         (d <= 0) || (cur < s_zeroRef - LC_ZERO_TOL_PULSE) ||
         (cur > s_zeroRef + LC_ZERO_TOL_PULSE))) {
        return MOVE_LIMIT_HIT;
    }
    (void)motor_limit_take_hit();
    s_doneAtMove = g_motor_done_cnt;       /* 记下出发时的到位计数 */
    s_doneSeen   = 0U;
    s_posChkMs   = SysTick_GetTick();
    s_noMoveT0   = 0U;
    s_moveTmo    = CAN_MOVE_TIMEOUT_MS;
    s_progMs     = SysTick_GetTick();
    g_motor_last_reply = 0U;
    if (d > 0) {
        motor_move(0, (uint32_t)d, rpm, acc, MOTOR_MODE_REL_CUR, 0U);
    } else if (d < 0) {
        motor_move(1, (uint32_t)(-d), rpm, acc, MOTOR_MODE_REL_CUR, 0U);
    } else {
        return 0U;                         /* 已在目标位置，没有新的 FD */
    }
    if (motor_last_tx_ok() == 0U) {
        return MOVE_TX_FAILED;
    }
    s_moveFdSent = 1U;
    if (s_moveLimitAtStart != 0U) {
        motor_limit_begin_departure(s_curNo);
    }
    return 0U;
}

/* 到位判定: 当前坐标必须落在目标坐标 ±容差 内(保留方向, 不能取绝对值)。
 * 短行程容差自动缩为 want/2, 避免 want<=TOL 时电机没动也被判到位。 */
static uint8_t can_pos_in_window(int32_t cur, int32_t target, int32_t wantSigned)
{
    int64_t err  = (int64_t)cur - target;
    int32_t want = (wantSigned < 0) ? -wantSigned : wantSigned;
    int32_t tol  = (int32_t)CAN_POS_TOL_PULSE;

    if (want < (2 * tol)) {
        tol = want / 2;
    }
    return ((err >= -tol) && (err <= tol)) ? 1U : 0U;
}

/* 舵机等待: 阻塞, 但同时解析舵机应答和电机应答。
 * 电机每完成一个动作都会主动发 4 字节 0x9F 到位帧, 这 2 秒里如果没人收,
 * 下一动作前的 motor_flush_rx() 就会把它清掉 -> 9F 计数永远是 0 ->
 * 到位判定只能靠不稳的读位置 -> 频繁 0x0A。
 */
/* 阻塞期间的"服务": 收 CAN 并派发(查询类照样应答) + 跑两个串口任务。
 * 带重入保护: 在 can_idle 内部又触发阻塞时不重复递归。
 */
void can_idle(void)
{
    static uint8_t s_busy = 0U;

    if (s_busy != 0U) {
        return;
    }
    s_busy = 1U;
    s_inIdle = 1U;
    can_rx_process();                      /* 上位机的 PING/状态/调试 都能回 */
    motor_rx_task();                       /* 收驱动的 9F 到位帧 / ACK */
    servo_rx_task();                       /* 收舵机应答 */
    s_inIdle = 0U;
    s_busy = 0U;
}

/* 是否必须"立刻、绝对停止": L3 故障(过流/急停/掉电) 或 0x04 停止请求。
 * 所有阻塞动作(can_servo_delay / can_servo_cycle / can_return_zero / can_start_park)
 * 都要在循环里查它, 保证 L3/0x04 之后不会再继续运动、走去下一个工位或回 0。
 */
static uint8_t can_stop_now(void)
{
    if ((s_faultLv >= CAN_LV_FATAL) || (s_userStop != 0U)) {
        return 1U;
    }
    return app_abort_active();
}

static void can_put_i32(uint8_t *p, int32_t value)
{
    uint32_t v = (uint32_t)value;
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)v;
}

/* 只保留工位失败时的读数。先停车，再决定是否可以补读 36，不等诊断再急停。 */
static void can_fail_station(uint8_t reason)
{
    uint32_t elapsed = SysTick_GetTick() - s_moveT0;
    uint8_t limit = (reason == MOVE_LIMIT_HIT) || (reason == MOVE_LIMIT_HELD);
    uint8_t p[sizeof(s_moveDebug)] = { 2U };
    uint8_t stopQueued;

    motor_stop();
    stopQueued = motor_last_tx_ok();
    s_zeroValid = 0U;
    p[1] = s_curNo;
    p[2] = reason;
    p[3] = s_moveFdSent ? motor_fd_reply() : 0U;
    p[4] = s_moveLimitAtStart | (motor_limit_is_active() << 1) |
           ((s_moveLimitAtStart && s_moveFdSent && motor_limit_bounced()) << 2) |
           (s_moveFdSent << 3);
    p[5] = s_moveReadMiss;
    if (elapsed > UINT16_MAX) elapsed = UINT16_MAX;
    p[6] = (uint8_t)(elapsed >> 8);
    p[7] = (uint8_t)elapsed;
    can_put_i32(p + 8, s_moveWant);
    can_put_i32(p + 12, s_moveStart);
    can_put_i32(p + 16, s_moveStart == MOTOR_ERR_TIMEOUT ? MOTOR_ERR_TIMEOUT : s_lastPos);
    can_put_i32(p + 20, s_moveRawStart);
    can_put_i32(p + 24, MOTOR_ERR_TIMEOUT);
    if (!stopQueued) {
        can_raise_fault(CAN_F_MOTOR_PWR, CAN_LV_FATAL, CAN_SRC_MOTOR,
                        (uint16_t)(MOTOR_HOME_ERR_TX << 8));
    } else if (limit != 0U) {
        can_raise_fault(CAN_F_HOME_TIMEOUT, CAN_LV_FATAL, CAN_SRC_MOTOR,
                        (uint16_t)(MOTOR_HOME_ERR_LIMIT << 8));
    } else if (!can_motor_gap()) {
        /* 若 04/L3 已抢占，则沿用它的完成帧。真正的 TX 超时直接失能。 */
        if (!can_stop_now()) {
            can_raise_fault(CAN_F_MOTOR_PWR, CAN_LV_FATAL, CAN_SRC_MOTOR,
                            (uint16_t)(MOTOR_HOME_ERR_TX << 8));
        } else {
            s_exec = EXEC_IDLE;
            s_state = (s_faultLv >= CAN_LV_FATAL) ? CAN_ST_FAULT : CAN_ST_IDLE;
        }
    } else {
        can_raise_fault(CAN_F_POSITION, CAN_LV_ERR, CAN_SRC_MOTOR, reason);
        s_result = CAN_DONE_MOVE_FAIL;
        s_exec = EXEC_DONE;
        if (s_moveFdSent) {
            can_put_i32(p + 24, motor_read_position_raw(MOTOR_HOME_RX_TIMEOUT_MS));
        }
    }
    /* can_motor_gap 会派发查询；只在全部字段写完后才替换上一次记录。 */
    memcpy(s_moveDebug, p, sizeof(p));
    s_moveDebugPending = 1U;
}

/* 主循环可能已经发过 FE：无论方向都要消费事件，不能在意外停车后推料。 */
static uint8_t can_station_limit_tripped(void)
{
    uint8_t hit;
    motor_limit_task();
    hit = motor_limit_take_hit();
    if ((hit != 0U) || (!motor_limit_departing() && motor_limit_is_active())) {
        can_fail_station(hit == MOTOR_LIMIT_NOT_RELEASED ? MOVE_LIMIT_HELD : MOVE_LIMIT_HIT);
        return 1U;
    }
    return 0U;
}

static uint8_t can_station_interrupted(void)
{
    uint8_t reply;
    if (can_station_limit_tripped()) {
        return 1U;
    }
    reply = motor_fd_reply();
    if (s_moveFdSent && ((reply == 0xE2U) || (reply == 0xEEU))) {
        can_fail_station(reply);
        return 1U;
    }
    return 0U;
}

static void can_servo_delay(uint32_t ms)
{
    while (ms-- > 0U) {
        if (can_stop_now() != 0U) {
            break;                         /* L3/停止: 立即退出, 不再发后续舵机指令 */
        }
        can_idle();                        /* 舵机动作 2 秒里也保持通讯 */
        check_task();                      /* 推/回中是电流最大时刻, 这里保持过流检测 */
        if ((s_exec == EXEC_SERVO) && !can_stop_now() && can_station_limit_tripped()) {
            break;
        }
        DDL_DelayMS(1U);
    }
}

/* 一个完整舵机动作: 推出 -> 保持 -> 回中 -> 稳定(全程阻塞)
 * 返回 1=完整做完 0=中途被 L3/0x04 打断 2=舵机指令发送失败 */
static uint8_t can_servo_cycle(void)
{
    uint32_t err;

    can_idle();                                              /* 先处理挂起的停止帧 */
    if ((can_stop_now() != 0U) || (can_station_interrupted() != 0U)) {
        return 0U;
    }
    servo_move((uint16_t)CAN_SERVO_PUSH_PWM, (uint16_t)CAN_SERVO_PUSH_MS);
    err = servo_tx_error_take();
    if (err != 0U) {
        s_fault   = CAN_F_SERVO_NOACK;
        s_faultLv = CAN_LV_ERR;
        can_report_fault(CAN_F_SERVO_NOACK, CAN_LV_ERR, CAN_SRC_SERVO, (uint16_t)err);
        return 2U;
    }
    can_servo_delay(CAN_SERVO_PUSH_MS + CAN_SERVO_GAP_MS);   /* 等推到位 */
    if (can_stop_now() != 0U) {
        return 0U;
    }
    can_servo_delay(CAN_SERVO_HOLD_MS);                      /* 推到位保持 */
    if (can_stop_now() != 0U) {                              /* 保持结束先判停止再回中 */
        return 0U;
    }

    servo_move((uint16_t)CAN_SERVO_MID_PWM, (uint16_t)CAN_SERVO_BACK_MS);
    err = servo_tx_error_take();
    if (err != 0U) {
        s_fault   = CAN_F_SERVO_NOACK;
        s_faultLv = CAN_LV_ERR;
        can_report_fault(CAN_F_SERVO_NOACK, CAN_LV_ERR, CAN_SRC_SERVO, (uint16_t)err);
        return 2U;
    }
    can_servo_delay(CAN_SERVO_BACK_MS + CAN_SERVO_GAP_MS);   /* 等回中到位 */
    if (can_stop_now() != 0U) {
        return 0U;
    }
    can_servo_delay(CAN_SERVO_SETTLE_MS);                    /* 回中后稳定 */
    if (can_stop_now() != 0U) {                              /* 稳定结束再判一次 */
        return 0U;
    }
    return 1U;
}

/* 任务停车和标定回程统一发一次 FD。轮询限位不受位置核对周期限制。
 * 标定必须确认触限，普通任务允许只到已知的 0 坐标，不再自动追加寻限位。 */
static uint8_t can_return_zero(uint8_t requireLimit)
{
    uint32_t t0, now, lastPoll, lastMove;
    int32_t pos, ref;
    uint8_t err = MOTOR_HOME_ERR_TIMEOUT;
    uint8_t atZero = 0U, detail;

    motor_home_begin_return();
    if (can_stop_now() != 0U) {
        err = MOTOR_HOME_ERR_ABORT;
        goto fail;
    }
    if (motor_limit_is_active() != 0U) {
        if (!requireLimit && (s_lastSlot != 0U)) {
            err = MOTOR_HOME_ERR_LIMIT;
            goto fail;
        }
        motor_stop();
        return motor_limit_finish();
    }
    s_targetPulse = s_zeroRef;
    uint8_t startError = can_move_to(s_zeroRef, POS_RPM, POS_ACC, 0U);
    if (startError != 0U) {
        if ((startError == MOVE_LIMIT_HIT) && (requireLimit || (s_lastSlot == 0U))) {
            motor_stop();
            return motor_limit_finish();
        }
        err = (startError == MOVE_LIMIT_HIT) ? MOTOR_HOME_ERR_LIMIT :
              (startError == MOVE_TX_FAILED) ? MOTOR_HOME_ERR_TX : MOTOR_HOME_ERR_POS;
        goto fail;
    }
    t0 = SysTick_GetTick();
    lastPoll = lastMove = t0;
    ref = s_moveStart;
    for (;;) {
        if (motor_limit_is_active() != 0U) {
            motor_stop();
            return motor_limit_finish();
        }
        can_idle();
        if (can_stop_now() != 0U) {
            err = MOTOR_HOME_ERR_ABORT;
            goto fail;
        }
        if (s_moveFdSent && ((motor_fd_reply() == 0xE2U) || (motor_fd_reply() == 0xEEU))) {
            err = MOTOR_HOME_ERR_DRIVER;
            goto fail;
        }
        now = SysTick_GetTick();
        if ((now - t0) >= CAN_MOVE_TIMEOUT_MS) {
            goto fail;
        }
        if ((now - lastPoll) >= 100U) {
            lastPoll = now;
            pos = motor_read_input_pulses(MOTOR_HOME_RX_TIMEOUT_MS);
            if (motor_limit_is_active() != 0U) {
                motor_stop();
                return motor_limit_finish();
            }
            if (s_moveFdSent && ((motor_fd_reply() == 0xE2U) || (motor_fd_reply() == 0xEEU))) {
                err = MOTOR_HOME_ERR_DRIVER;
                goto fail;
            }
            if (pos == MOTOR_ERR_TIMEOUT) {
                err = MOTOR_HOME_ERR_POS;
                goto fail;
            } else {
                s_lastPos = pos;
                if (can_pos_in_window(pos, s_zeroRef, s_moveWant) != 0U) {
                    if (++atZero >= 3U) {
                        /* 到了坐标但开关未闭合时，不能据此重设基准。 */
                        if (requireLimit != 0U) {
                            err = MOTOR_HOME_ERR_LIMIT;
                            goto fail;
                        }
                        motor_stop();
                        /* 与轮间停车共用静止判据，单次非零不能确认停车或直接判死。 */
                        return motor_verify_return_stop(s_zeroRef, &detail);
                    }
                } else {
                    atZero = 0U;
                }
                if (((int64_t)pos - ref > MOTOR_NO_MOVE_TOL_PULSE) ||
                    ((int64_t)ref - pos > MOTOR_NO_MOVE_TOL_PULSE)) {
                    ref = pos;
                    lastMove = now;
                } else if ((now - lastMove) >= MOTOR_NO_MOVE_MS) {
                    err = MOTOR_HOME_ERR_NOMOVE;
                    goto fail;
                }
            }
        }
        DDL_DelayMS(1U);
    }

fail:
    motor_stop();
    motor_home_fail_return((can_stop_now() != 0U) ? MOTOR_HOME_ERR_ABORT : err);
    return 0U;
}

static void can_start_park(void)
{
    uint8_t ok;
    if (can_servo_retract() == 0U) {
        if (can_stop_now() == 0U) {
            s_result = CAN_DONE_SERVO_FAIL;
            s_exec = EXEC_DONE;
        } else {
            s_exec = EXEC_IDLE;
        }
        s_state = (s_faultLv >= CAN_LV_FATAL) ? CAN_ST_FAULT : CAN_ST_IDLE;
        return;
    }
    s_state = CAN_ST_MOVING;
    ok = can_return_zero(0U);
    if ((ok != 0U) && (motor_home_last_limit() != 0U)) {
        ok = can_capture_base(&s_zeroRef);
    }
    if (ok == 0U) {
        s_zeroValid = 0U;
        if (can_stop_now() == 0U) {
            s_result = CAN_DONE_PARK_FAIL;
            can_report_home_fail();
        }
    } else {
        s_lastSlot = 0U;
        s_lastPulse = s_zeroRef;
    }
    s_progMs = SysTick_GetTick();
    s_state = (s_faultLv >= CAN_LV_FATAL) ? CAN_ST_FAULT : CAN_ST_IDLE;
    /* L3 和 0x04 已发完成帧。 */
    s_exec = (can_stop_now() != 0U) ? EXEC_IDLE : EXEC_DONE;
}

/* 工位间距离(单位: 工位), a=0 视为 1 号位 */
static uint8_t can_slot_dist(uint8_t a, uint8_t b)
{
    if (a == 0U) {
        a = 1U;
    }
    return (a > b) ? (uint8_t)(a - b) : (uint8_t)(b - a);
}

/* 就近排序: 从 from 出发, 每次挑剩余里最近的(贪心, N<=50) */
static void can_sort_slots(uint8_t *s, uint8_t n, uint8_t from)
{
    uint8_t i, j, best, tmp;

    for (i = 0U; i < n; i++) {
        best = i;
        for (j = (uint8_t)(i + 1U); j < n; j++) {
            if (can_slot_dist(from, s[j]) < can_slot_dist(from, s[best])) {
                best = j;
            }
        }
        if (best != i) {
            tmp = s[i];
            s[i] = s[best];
            s[best] = tmp;
        }
        from = s[i];
    }
}

/* ================= 上报 ================= */
void can_report_comp(void)
{
    const lc_check_t *c = lc_get_check();
    can_comp_t out;
    int32_t a100;
    int32_t r100;
    uint8_t dec;

    a100 = (c->a * 3) / 2;                 /* 脉冲 -> 0.01mm */
    r100 = (c->max_r * 3) / 2;
    if (a100 > 32767)  { a100 = 32767; }
    if (a100 < -32768) { a100 = -32768; }
    if (r100 > 255)    { r100 = 255; }
    if (r100 < 0)      { r100 = 0; }

    dec = c->decision;
    if (dec > CAN_CMP_MEAS_BAD) {
        dec = CAN_CMP_MEAS_BAD;           /* 0xFE 未保存参考位 -> 测量无效 */
    }
    if (c->valid_cnt == 0U) {
        dec = CAN_CMP_MEAS_BAD;           /* 本次没做扫描, 不能声称"正常" */
    }

    out.dec       = dec;
    out.a_001mm   = (int16_t)a100;
    out.b_ppm     = (int16_t)c->b_ppm;
    out.max_r     = (uint8_t)r100;
    out.valid_cnt = c->valid_cnt;
    can_proto()->send_comp(&out);

    /* 超上限: 只报不补偿(3=零点异常 / 4=皮带明显异常) */
    if ((dec == CAN_CMP_ZERO_ALARM) || (dec == CAN_CMP_BELT_ALARM)) {
        int32_t b = (c->b_ppm < 0) ? -c->b_ppm : c->b_ppm;
        can_report_fault(CAN_F_BELT_DEV, CAN_LV_WARN, CAN_SRC_BELT,
                         (uint16_t)((b > 65535) ? 65535 : b));
    }
}

/* 凸点位置记录完之后(标定完成 / 开机读 Flash)上报全部点位.
 * 单位 0.1mm, 相对本次回零位, int16 负数补码
 */
void can_report_points(void)
{
    int16_t pos[CAN_POINT_MAX];
    uint8_t n = lc_point_count();
    uint8_t i;
    int32_t mm10;

    if (n > CAN_POINT_MAX) {
        n = CAN_POINT_MAX;
    }
    for (i = 0U; i < n; i++) {
        if (lc_point_get((uint8_t)(i + 1U), &mm10) == 0U) {
            mm10 = 0;
        }
        if (mm10 > 32767)  { mm10 = 32767; }
        if (mm10 < -32768) { mm10 = -32768; }
        pos[i] = (int16_t)mm10;
    }
    can_proto()->send_points(n, pos);
}

void can_report_event(uint8_t ev, uint8_t res, uint8_t detail)
{
    can_proto()->send_event(ev, res, detail);
}

void can_report_fault(uint8_t code, uint8_t lv, uint8_t src, uint16_t param)
{
    uint32_t now = SysTick_GetTick();

    /* 2s 内完全相同的故障(码/等级/参数)才去重; 参数变化或隔一段时间后重报,
     * 避免周期校准等重复告警被旧故障码永久吞掉。 */
    if ((code != 0U) && (code == s_lastFaultCode) && (lv == s_lastFaultLv) &&
        (param == s_lastFaultParam) && ((now - s_lastFaultMs) < 2000U)) {
        return;
    }
    s_lastFaultCode  = code;
    s_lastFaultLv    = lv;
    s_lastFaultParam = param;
    s_lastFaultMs    = now;

    can_proto()->send_fault(code, lv, src, param);
}

/* 调试信息(诊断快照, 仅在 0x0F 查询或调试开关打开时上报) */
void can_report_debug(void)
{
    uint8_t d[32];
    uint8_t mst;
    uint8_t mhs;
    can_link_debug_t dbg;

    if ((s_inIdle != 0U) || (s_exec != EXEC_IDLE)) {
        mst = motor_home_last_status();
        mhs = motor_home_last_home_status();
    } else {
        mst = motor_read_status(10U);
        mhs = motor_read_home_status(10U);
    }
    can_link_get_debug(&dbg);

    d[0]  = dbg.isr;
    d[1]  = dbg.rx;
    d[2]  = s_dbgAcc;
    d[3]  = s_dbgDis;
    d[4]  = dbg.rtie;
    d[5]  = dbg.rtif;
    d[6]  = dbg.rctrl;
    d[7]  = dbg.acfen;
    d[8]  = dbg.cfg_stat;
    d[9]  = dbg.tecnt;
    d[10] = dbg.recnt;
    d[11] = (uint8_t)(dbg.last_id >> 24);
    d[12] = (uint8_t)(dbg.last_id >> 16);
    d[13] = (uint8_t)(dbg.last_id >> 8);
    d[14] = (uint8_t)(dbg.last_id);
    d[15] = dbg.last_dlc;
    d[16] = g_servo_st.last_reply;          /* 0=无应答 1=#OK! 2=位置回读 */
    d[17] = (uint8_t)(g_servo_st.position >> 8);
    d[18] = (uint8_t)(g_servo_st.position);
    d[19] = (uint8_t)g_servo_ok_cnt;        /* 收到的 #OK! 次数(低 8 位) */

    /* 步进驱动诊断 + 上次复位原因 */
    d[20] = g_motor_last_reply;             /* 最近返回码: 02=ACK 9F=到位 E2/EE=失步/参数错 */
    d[21] = (uint8_t)g_motor_err_cnt;       /* 收到 E2/EE 次数 */
    d[22] = (uint8_t)g_motor_done_cnt;      /* 收到 9F 到位次数 */
    d[23] = (uint8_t)((uint32_t)s_moveWant >> 24);
    d[24] = (uint8_t)((uint32_t)s_moveWant >> 16);
    d[25] = (uint8_t)((uint32_t)s_moveWant >> 8);
    d[26] = (uint8_t)((uint32_t)s_moveWant);/* 最近一次下发的位移(脉冲) */
    d[27] = dbg.rstf0_lo;                   /* 上次复位原因(低字节) */
    d[28] = dbg.rstf0_hi;
    d[29] = mst;                            /* 0x3A 电机状态: bit3堵转保护 bit2堵转 bit0使能 */
    d[30] = mhs;                            /* 0x3B 回零状态: bit5过流 bit4过热 bit3回零失败 */
    d[31] = s_zeroValid;                    /* 1=零点有效 0=需重新回零 */

    can_proto()->send_debug(d, 32U);
}

/* 0F seq 01 01 请求只读快照。保留零载荷 0F 的原始 32 字节格式。 */
static void can_report_home_debug(void)
{
    uint8_t d[16];
    uint16_t f = motor_home_last_faults();
    uart_stats_t u;
    uart_get_stats(UART_IDX_0, &u);
    d[0] = 1U;
    d[1] = motor_home_last_stage();
    d[2] = motor_home_last_error();
    d[3] = (uint8_t)(f >> 8);
    d[4] = (uint8_t)f;
    d[5] = motor_home_last_status();
    d[6] = motor_home_last_home_status();
    d[7] = motor_home_last_limit();
    d[8] = motor_limit_is_active();
    d[9] = s_zeroValid;
    d[10] = (uint8_t)u.tx_fail;
    d[11] = (uint8_t)u.rx_overrun;
    d[12] = (uint8_t)u.rx_frame;
    d[13] = (uint8_t)u.rx_parity;
    d[14] = (uint8_t)u.rx_overflow;
    d[15] = (uint8_t)u.tx_reset_busy;
    can_proto()->send_debug(d, (uint8_t)sizeof(d));
}

/* 0F seq 01 03：独立保留最近一次离开零点的记录，读取不会占用步进串口。 */
static void can_report_departure_debug(void)
{
    const motor_departure_t *r = motor_limit_last_departure();
    uint8_t d[12] = {
        3U, r->slot, r->status, r->bounced,
        (uint8_t)(r->first_ms >> 8), (uint8_t)r->first_ms,
        (uint8_t)(r->stable_ms >> 8), (uint8_t)r->stable_ms
    };
    can_put_i32(d + 8, r->delta);
    can_proto()->send_debug(d, (uint8_t)sizeof(d));
}

/* ================= 急停 / 故障 ================= */
/* 队列里已经回过 0x83(OK) 的排队任务统一补发 0x84, 避免上位机一直等完成帧 */
static void can_drain_queue_done(uint8_t result)
{
    while (s_qCnt != 0U) {
        uint8_t q[3];
        q[0] = result;
        q[1] = 0U;
        q[2] = 0U;
        can_proto()->send_done(s_queue[s_qHead].seq, q[0], q[1], q[2]);
        s_qHead = (uint8_t)((s_qHead + 1U) % CAN_TASK_QUEUE_MAX);
        s_qCnt--;
    }
    s_qHead = 0U;
    s_qTail = 0U;
}

void can_estop(void)
{
    uint32_t t0;
    motor_stop();
    s_clearHomePending = 0U;
    app_abort_calib();
    s_zeroValid = 0U;
    servo_release();
    /* FE 优先，等待移位寄存器发完后再发失能，不在急停栈内派发 CAN。 */
    t0 = SysTick_GetTick();
    while ((uart_tx_empty(UART_IDX_0) == 0U) &&
           ((SysTick_GetTick() - t0) < MOTOR_HOME_TX_TIMEOUT_MS)) {
        DDL_DelayMS(1U);
    }
    DDL_DelayMS(MOTOR_HOME_FRAME_GAP_MS);
    motor_enable(0U);

    if (s_exec != EXEC_IDLE) {
        uint8_t d[3];
        d[0] = (s_result == CAN_DONE_PARK_FAIL) ? CAN_DONE_PARK_FAIL : CAN_DONE_FAULT;
        d[1] = s_doneCnt;
        d[2] = s_curNo;
        can_proto()->send_done(s_curSeq, d[0], d[1], d[2]);
    }
    can_drain_queue_done(CAN_DONE_FAULT);
    s_exec = EXEC_IDLE;
    s_lastSlot = 0U;
}

void can_raise_fault(uint8_t code, uint8_t lv, uint8_t src, uint16_t param)
{
    if (s_faultLv >= CAN_LV_FATAL) {
        return;
    }
    s_fault   = code;
    s_faultLv = lv;

    /* 驱动保护/回零/位置类故障 -> 零点不可信, 必须重新回零 */
    if ((lv >= CAN_LV_FATAL) ||
        (code == CAN_F_MOTOR_PWR) || (code == CAN_F_MOTOR_STALL) ||
        (code == CAN_F_HOME_TIMEOUT) || (code == CAN_F_POSITION)) {
        s_zeroValid = 0U;
    }

    can_report_fault(code, lv, src, param);

    if (lv >= CAN_LV_FATAL) {
        can_estop();
        s_state = CAN_ST_FAULT;
    } else if (lv >= CAN_LV_ERR) {
        /* L2: 停当前任务, 设备仍可接单 */
        if (s_exec != EXEC_IDLE) {
            s_result = CAN_DONE_FAULT;
            s_exec   = EXEC_DONE;
            s_state  = CAN_ST_FAULT;
        }
    } else {
        /* L1: 只报 */
    }
}

uint8_t can_fault_code(void) { return s_fault; }
uint8_t can_is_fault(void)   { return (s_fault != 0U) ? 1U : 0U; }

/* 读取失败占 PARAM bit15，原因只占 bit14..8，驱动已知保护位放低字节。 */
static uint8_t can_home_fault_code(void)
{
    uint8_t e = motor_home_last_error();
    uint16_t f = motor_home_last_faults();
    if ((e == MOTOR_HOME_ERR_DRIVER) || (e == MOTOR_HOME_ERR_TX)) {
        return ((f & (MOTOR_FLT_OVERCURR | MOTOR_FLT_OVERTEMP | MOTOR_FLT_STALL)) != 0U)
               ? CAN_F_MOTOR_STALL : CAN_F_MOTOR_PWR;
    }
    if ((e == MOTOR_HOME_ERR_NOSTOP) || (e == MOTOR_HOME_ERR_POS)) {
        return CAN_F_POSITION;
    }
    return CAN_F_HOME_TIMEOUT;
}

static void can_report_home_fail(void)
{
    uint8_t e = motor_home_last_error();
    uint16_t param = motor_home_last_faults() | ((uint16_t)e << 8);
    s_zeroValid = 0U;
    if ((can_stop_now() == 0U) && (e != MOTOR_HOME_ERR_ABORT)) {
        can_raise_fault(can_home_fault_code(), CAN_LV_FATAL, CAN_SRC_MOTOR, param);
    }
}

/* ================= 接收 ================= */
static void can_dispatch(uint8_t cmd, uint8_t seq, const uint8_t *d, uint8_t len);

/* 协议层解出一条完整消息 -> 业务派发 */
static void can_on_msg(const can_msg_t *m)
{
    s_dbgDis++;
    can_dispatch(m->cmd, m->seq, m->data, m->len);
}

static void can_rx_process(void)
{
    can_frame_t f;
    const can_proto_ops_t *p = can_proto();

    while (can_link_rx_pop(&f) != 0U) {
        if ((p->id_is_mine != NULL) && (p->id_is_mine(f.u32Id) == 0U)) {
            continue;
        }
        s_dbgAcc++;
        if (p->feed != NULL) {
            p->feed(f.u32Id, f.au8Data, f.u8Dlc, can_on_msg);
        }
    }
}

/* ================= 命令处理 ================= */
static void can_reply_info(uint8_t seq)
{
    can_info_t info;

    info.ver        = CAN_DEV_VER;
    info.fw_major   = CAN_DEV_FW_MAJOR;
    info.fw_minor   = CAN_DEV_FW_MINOR;
    info.slot_total = CAN_SLOT_TOTAL;
    info.state      = s_state;
    info.fault      = s_fault;
    info.node       = CAN_NODE_ADDR;
    info.cap        = CAN_CAP_ALL;
    can_proto()->send_info(seq, &info);
}

static void can_reply_status(uint8_t seq)
{
    can_status_t st;
    int32_t  pulse = ((s_inIdle != 0U) || (s_exec != EXEC_IDLE)) ? s_lastPos
                         : motor_read_input_pulses(MOTOR_RX_TIMEOUT_MS);
    int32_t  mm100 = 0;

    if (pulse != MOTOR_ERR_TIMEOUT) {
        mm100 = motor_pulse_to_mm_x100(pulse - s_zeroRef);   /* 0.01mm, 相对 0 点 */
    }
    if (mm100 < 0) {
        mm100 = 0;
    }
    mm100 /= 10;                                /* 0.01mm -> 0.1mm */
    if (mm100 > 65535) {
        mm100 = 65535;
    }

    st.state      = s_state;
    st.fault      = s_fault;
    st.slot_total = CAN_SLOT_TOTAL;
    st.cur_no     = s_curNo;
    st.pos_01mm   = (uint16_t)mm100;            /* 0.1mm */
    st.q_cnt      = s_qCnt;
    st.done_cnt   = s_doneCnt;
    can_proto()->send_status(seq, &st);
}

static void can_handle_task(uint8_t seq, const uint8_t *d, uint8_t len)
{
    uint8_t ack[3];
    uint8_t n;
    uint8_t i;

    ack[0] = CAN_ACK_OK;
    ack[1] = 0U;
    ack[2] = 0U;

    if ((s_blockStarts != 0U) || (len < 1U)) {
        ack[0] = CAN_ACK_PARAM;
        can_proto()->send_ack(seq, ack[0], ack[1], ack[2]);
        return;
    }
    n = d[0];
    if ((n == 0U) || (n > CAN_TASK_N_MAX) || (len != (uint8_t)(n + 1U))) {
        ack[0] = CAN_ACK_PARAM;
        can_proto()->send_ack(seq, ack[0], ack[1], ack[2]);
        return;
    }
    for (i = 0U; i < n; i++) {
        if ((d[1U + i] < CAN_SLOT_MIN) || (d[1U + i] > CAN_SLOT_MAX)) {
            ack[0] = CAN_ACK_PARAM;
            can_proto()->send_ack(seq, ack[0], ack[1], ack[2]);
            return;
        }
    }
    if (s_faultLv >= CAN_LV_FATAL) {
        ack[0] = CAN_ACK_PARAM;                   /* 故障未清除, 拒收 */
        can_proto()->send_ack(seq, ack[0], ack[1], ack[2]);
        return;
    }
    if (s_zeroValid == 0U) {
        /* 零点不可信时拒收，0x05 清故障后自动回零或由 0x09 显式回零。 */
        ack[0] = CAN_ACK_PARAM;
        ack[1] = n;
        ack[2] = 0U;
        can_report_fault(CAN_F_HOME_TIMEOUT, CAN_LV_ERR, CAN_SRC_MOTOR, 0xFFFFU);
        can_proto()->send_ack(seq, ack[0], ack[1], ack[2]);
        return;
    }
    if (s_qCnt >= CAN_TASK_QUEUE_MAX) {
        ack[0] = CAN_ACK_QUEUE_FULL;
        ack[1] = n;
        can_proto()->send_ack(seq, ack[0], ack[1], ack[2]);
        return;
    }

    s_queue[s_qTail].seq = seq;
    s_queue[s_qTail].n   = n;
    memcpy(s_queue[s_qTail].slot, &d[1], n);
    s_qTail = (uint8_t)((s_qTail + 1U) % CAN_TASK_QUEUE_MAX);
    s_qCnt++;

    ack[1] = n;
    /* 前面还有几个任务: 执行中至少当前任务占 1 个; 空闲时队列里之前排的也算 */
    ack[2] = (s_exec != EXEC_IDLE) ? s_qCnt : (uint8_t)(s_qCnt - 1U);
    can_proto()->send_ack(seq, ack[0], ack[1], ack[2]);

    /* 任务已被接受, 清掉 L1/L2 旧故障记录 */
    if (s_faultLv <= CAN_LV_ERR) {
        s_fault      = 0U;
        s_faultLv    = 0U;
        s_lastFaultCode = 0U;
        s_lastFaultLv   = 0U;
        s_lastFaultParam = 0U;
        if (s_state == CAN_ST_FAULT) {
            s_state = CAN_ST_IDLE;
        }
    }
}

static void can_handle_stop(uint8_t seq)
{
    uint8_t d[3];
    uint8_t rseq;

    motor_stop();
    servo_stop();
    app_abort_calib();                     /* 若在校准: 中止校准动作 */
    s_blockStarts = 1U;
    s_userStop = 1U;
    s_clearHomePending = 0U;                /* 0x04 优先于同批/待执行的自动回零 */
    if ((s_state == CAN_ST_HOMING) || (s_state == CAN_ST_CALIB) ||
        (s_state == CAN_ST_MOVING)) {
        s_zeroValid = 0U;
    }

    d[0] = CAN_DONE_STOPPED;
    d[1] = s_doneCnt;
    d[2] = s_curNo;
    rseq = (s_exec != EXEC_IDLE) ? s_curSeq : seq;   /* 有任务跑就回显任务序号 */
    can_proto()->send_done(rseq, d[0], d[1], d[2]);

    /* 嵌套在阻塞动作调用栈里时不能把 s_exec/s_state 改成空闲:
     * 否则同一批里的 0x09/0x03 会误以为已空闲并启动，外层返回后又把旧任务续跑。
     * 外层检查到中止标志后会自行收尾并清状态。 */
    if (s_inIdle == 0U) {
        s_exec    = EXEC_IDLE;
        s_state   = (s_faultLv >= CAN_LV_FATAL) ? CAN_ST_FAULT : CAN_ST_IDLE;
    }
    can_drain_queue_done(CAN_DONE_STOPPED);
}

/* ADC 只接舵机支路。扭矩恢复后可能再次过流，不能沿用释放时的采样值。 */
static uint8_t can_recovery_current_ok(void)
{
    if (check_overcurrent_present() == 0U) {
        return 1U;
    }
    can_raise_fault(CAN_F_OVERCURRENT, CAN_LV_FATAL, CAN_SRC_POWER, check_current_ma());
    return 0U;
}

/* 清故障后的回零先确认停车，清保护和使能之间留出帧间隔并处理停止。 */
static uint8_t can_restore_driver(void)
{
    motor_stop();
    if ((motor_last_tx_ok() == 0U) || (can_motor_gap() == 0U) ||
        (motor_read_speed_rpm(MOTOR_RX_TIMEOUT_MS) != 0) || (can_motor_gap() == 0U) ||
        (can_recovery_current_ok() == 0U)) {
        return 0U;
    }
    motor_clear_alarm();
    if ((motor_last_tx_ok() == 0U) || (can_motor_gap() == 0U) || (can_wait_safe(20U) == 0U) ||
        (can_recovery_current_ok() == 0U)) {
        return 0U;
    }
    motor_enable(1U);
    return ((motor_last_tx_ok() != 0U) && (can_motor_gap() != 0U) &&
            (can_wait_safe(100U) != 0U)) ? 1U : 0U;
}

static void can_reset_fault_state(void)
{
    s_fault          = 0U;
    s_faultLv        = 0U;
    s_commLost       = 0U;
    s_lastFaultCode  = 0U;
    s_lastFaultLv    = 0U;
    s_lastFaultParam = 0U;
    s_state          = CAN_ST_IDLE;
}

/* 执行一次完整回零授权。slow=1 时只走 10RPM 慢速寻限位。
 * 该函数不自动重试，也不在失败后退让或重新发 F6。 */
static uint8_t can_run_home(uint8_t slow)
{
    uint8_t ok;

    s_state = CAN_ST_HOMING;
    s_zeroValid = 0U;
    s_userStop = 0U;
    app_abort_clear();

    /* 保护解除前先重新确认舵机支路没有过流。 */
    if (s_restorePending != 0U) {
        if ((can_recovery_current_ok() == 0U) || (can_wait_safe(0U) == 0U)) {
            goto fail;
        }
        servo_restore();
        can_servo_delay(SERVO_CMD_GAP_MS);
    }
    if ((can_stop_now() != 0U) || (can_servo_retract() == 0U)) {
        goto fail;
    }
    if (s_restorePending != 0U) {
        if (can_restore_driver() == 0U) {
            if (can_stop_now() == 0U) {
                can_raise_fault(CAN_F_MOTOR_PWR, CAN_LV_FATAL, CAN_SRC_MOTOR, 0x7FFDU);
            }
            goto fail;
        }
        s_restorePending = 0U;
    }

    ok = (slow != 0U) ? motor_limit_home_slow() : motor_limit_home();
    if ((ok == 0U) || (can_capture_base(&s_zeroRef) == 0U)) {
        if (can_stop_now() == 0U) {
            can_report_home_fail();
        }
        goto fail;
    }
    s_lastPulse = s_targetPulse = s_zeroRef;
    s_lastSlot = 0U;
    s_zeroValid = 1U;
    s_calibT0 = SysTick_GetTick();
    can_reset_fault_state();
    return 1U;

fail:
    /* 0x04 在阻塞服务中只置中止标志，由这里统一退出 HOMING。 */
    s_state = (s_faultLv >= CAN_LV_FATAL) ? CAN_ST_FAULT : CAN_ST_IDLE;
    return 0U;
}

/* 0x09 单次授权。进入后立即作废旧基准，直至全部校验完成。 */
static void can_handle_goto_zero(uint8_t seq)
{
    uint8_t slow, ok;
    if (s_faultLv >= CAN_LV_FATAL) {
        can_proto()->send_gozero(seq, CAN_GZ_FAIL);
        return;
    }
    if ((s_blockStarts != 0U) || (s_exec != EXEC_IDLE) || (s_qCnt != 0U) || (s_inIdle != 0U)) {
        can_proto()->send_gozero(seq, CAN_GZ_BUSY);
        return;
    }

    slow = ((lc_ref_valid() == 0U) || (s_zeroValid == 0U)) ? 1U : 0U;
    s_bootDone = 1U;
    can_proto()->send_gozero(seq, CAN_GZ_ACCEPT);
    ok = can_run_home(slow);
    can_proto()->send_gozero(seq, ok ? CAN_GZ_ARRIVED : CAN_GZ_FAIL);
}

/* 0x05 清故障并排队一次自动慢速回零。禁止在嵌套回调里清中止锁，
 * 也不在回包前直接运动，实际动作由 can_task() 在本批接收结束后消费。 */
static void can_handle_fault_clear(uint8_t seq, uint8_t len)
{
    if (len != 0U) {
        can_proto()->send_clear(seq, CAN_CLR_FAIL);
        return;
    }
    if ((s_inIdle != 0U) || (s_exec != EXEC_IDLE) || (s_calibRun != 0U)) {
        can_handle_stop(seq);
        can_proto()->send_clear(seq, CAN_CLR_FAIL);
        return;
    }
    if (s_blockStarts != 0U) {
        /* 同批重复清除只确认原请求。若已收到停止，不解除故障或中止锁。 */
        can_proto()->send_clear(seq, s_clearHomePending ? CAN_CLR_OK : CAN_CLR_FAIL);
        return;
    }
    if (can_recovery_current_ok() == 0U) {
        can_proto()->send_clear(seq, CAN_CLR_FAIL);
        return;
    }
    if ((s_fault == 0U) && ((s_zeroValid != 0U) || (s_bootDone == 0U))) {
        /* 无故障时不重复回零，也不让上电时的旧清除帧跳过开机自检。 */
        can_proto()->send_clear(seq, CAN_CLR_OK);
        return;
    }
    app_abort_calib();
    s_blockStarts = 1U;
    s_userStop = 0U;
    s_zeroValid = 0U;
    s_restorePending = 1U;
    s_clearHomePending = 1U;
    s_bootDone = 1U;
    can_drain_queue_done(CAN_DONE_FAULT);
    check_clear_overcurrent();
    can_reset_fault_state();
    can_link_mark_rx();
    can_proto()->send_clear(seq, CAN_CLR_OK);
}

static void can_handle_recal(uint8_t seq)
{
    uint8_t d[2];
    lc_result_t r;

    if ((s_faultLv >= CAN_LV_FATAL) || (s_zeroValid == 0U)) {
        d[0] = CAN_RECAL_FAIL;             /* 故障未解除或尚未成功回零 */
        d[1] = CAN_F_PARAM;
        can_proto()->send_recal(seq, d[0], d[1]);
        return;
    }
    if ((s_blockStarts != 0U) || (s_exec != EXEC_IDLE) || (s_qCnt != 0U) || (s_inIdle != 0U)) {
        d[0] = CAN_RECAL_FAIL;
        d[1] = CAN_F_PARAM;
        can_proto()->send_recal(seq, d[0], d[1]);
        return;
    }

    d[0] = CAN_RECAL_ACCEPT;
    d[1] = 0U;
    can_proto()->send_recal(seq, d[0], d[1]);

    /* 换皮带: 回零 -> 重新记录凸点 -> 存 Flash。
     * 注意: 不先擦 Flash 参考位, 扫描失败/中止时旧参考位仍保留可恢复。 */
    s_state = CAN_ST_CALIB;
    s_userStop = 0U;
    app_abort_clear();                     /* 清除上一次急停残留的中止标志 */
    if (can_servo_retract() == 0U) {       /* 标定跑整段行程, 先发一次回中 */
        uint8_t aborted = app_abort_active();
        s_state = (s_faultLv >= CAN_LV_FATAL) ? CAN_ST_FAULT : CAN_ST_IDLE;
        d[0] = CAN_RECAL_FAIL;
        d[1] = (aborted != 0U) ? 0U : CAN_F_SERVO_NOACK;
        can_proto()->send_recal(seq, d[0], d[1]);
        return;
    }
    r = lc_scan_run(1U);
    if (r != LC_RESULT_ALL) {
        uint8_t  aborted = app_abort_active();
        motor_stop();
        s_zeroValid = 0U;
        (void)lc_ref_reload();
        if ((aborted == 0U) && (r == LC_RESULT_HOME_FAIL)) {
            can_report_home_fail();
        }
        s_state = (s_faultLv >= CAN_LV_FATAL) ? CAN_ST_FAULT : CAN_ST_IDLE;
        d[0] = CAN_RECAL_FAIL;
        d[1] = (aborted != 0U) ? 0U : CAN_F_SELFTEST;
        can_proto()->send_recal(seq, d[0], d[1]);
        if ((aborted == 0U) && (r != LC_RESULT_HOME_FAIL)) {
            can_raise_fault(CAN_F_SELFTEST, CAN_LV_ERR, CAN_SRC_BELT, (uint16_t)r);
        }
        return;
    }
    {
        uint8_t saveOk = lc_ref_save();
        uint8_t finalOk = 1U;
        uint8_t failCode = 0U;

        if (saveOk == 0U) {
            finalOk = 0U;
            failCode = CAN_F_SELFTEST;
            can_report_fault(CAN_F_SELFTEST, CAN_LV_ERR, CAN_SRC_BELT, 1U);
        }
        s_zeroRef = lc_get_base();         /* 扫描前已重新回零, 刷新 0 点坐标 */
        /* 标定完回 0 位: 零点已知, 先用位置模式回 0, 不再全行程撞限位 */
        s_state = CAN_ST_HOMING;
        if ((can_return_zero(1U) != 0U) &&
            (can_capture_base(&s_zeroRef) != 0U)) {
            /* 重新回零过, 0 点坐标已刷新 */
        } else {
            /* 回零失败: 零点基准失效, 上报驱动状态并停机，等待 0x05 后自动回零 */
            uint8_t aborted = app_abort_active();
            if (aborted == 0U) {
                s_zeroValid = 0U;
            }
            can_report_event(CAN_EV_SELF_ABORT, CAN_F_HOME_TIMEOUT, CAN_PH_HOME);
            can_report_home_fail();
            s_state = (s_faultLv >= CAN_LV_FATAL) ? CAN_ST_FAULT : CAN_ST_IDLE;
            d[0] = CAN_RECAL_FAIL;
            d[1] = (aborted != 0U) ? 0U : can_home_fault_code();
            can_proto()->send_recal(seq, d[0], d[1]);
            return;
        }
        s_lastPulse = s_zeroRef;
        s_lastSlot  = 0U;
        s_zeroValid = 1U;
        if (can_serial_recover() == 0U) {  /* 标定后验证串口和驱动 */
            finalOk = 0U;
            failCode = CAN_F_POSITION;
            s_zeroValid = 0U;
            can_report_fault(CAN_F_POSITION, CAN_LV_ERR, CAN_SRC_MOTOR, 0x7FFFU);
        }

        s_state = (s_faultLv >= CAN_LV_FATAL) ? CAN_ST_FAULT : CAN_ST_IDLE;
        if ((finalOk == 0U) || (can_stop_now() != 0U)) {
            d[0] = CAN_RECAL_FAIL;
            d[1] = failCode;
            can_proto()->send_recal(seq, d[0], d[1]);
            return;
        }
        d[0] = CAN_RECAL_DONE;
        d[1] = 0U;
        can_proto()->send_recal(seq, d[0], d[1]);
        can_report_comp();
        can_report_points();               /* 重标定完: 上报新的凸点位置 */
    }
}

/* ================= 主动校准 =================
 * 与 0x07 重标定(换皮带, 覆盖参考位)不同: 校准只"慢速扫描对比参考位",
 * 算出来的补偿量写 Flash 持久化, 参考位本身不覆盖, 扫描到的凸点只用于对比上报。
 * 流程: 慢速回零 -> 慢速扫描对比 -> 补偿落盘 -> 慢速回零 -> 上报 0x8C/0x8A。
 * 校准期间操控类指令回"校准中"; 急停/停止置 app_abort, 阻塞循环立刻退出,
 * 退出后恢复 Flash 里的旧补偿继续运行。
 */
static void can_calib_run(uint8_t seq, uint8_t from_cmd)
{
    lc_result_t r;
    uint8_t d[2];
    uint8_t baseOk;

    /* 定时触发的自动校准: 若收到停止则放弃, 且不得清掉用户停止标志 */
    if ((from_cmd == 0U) && ((s_userStop != 0U) || (app_abort_active() != 0U))) {
        return;
    }
    /*声明校准中 + 应答 */
    s_calibRun = 1U;
    s_state    = CAN_ST_CALIB;
    if (from_cmd != 0U) {
        s_userStop = 0U;
        app_abort_clear();
    }
    can_report_event(CAN_EV_CAL_START, 0U, 0U);
    if (from_cmd != 0U) {
        d[0] = CAN_CAL_ACCEPT;
        d[1] = 0U;
        can_proto()->send_calib(seq, d[0], d[1]);
    }

    if (can_servo_retract() == 0U) {       /* 校准跑整段行程, 先发一次回中 */
        s_state    = (s_faultLv >= CAN_LV_FATAL) ? CAN_ST_FAULT : CAN_ST_IDLE;
        s_calibRun = 0U;
        if (from_cmd != 0U) {
            d[0] = CAN_CAL_FAIL;
            d[1] = (app_abort_active() != 0U) ? 0U : CAN_F_SERVO_NOACK;
            can_proto()->send_calib(seq, d[0], d[1]);
        }
        s_calibT0 = SysTick_GetTick();
        return;
    }

    /*先回零: 零点不可靠或参考位丢失时用 10RPM, 平时维持 60RPM */
    s_state = CAN_ST_HOMING;
    if ((((s_zeroValid == 0U) || (lc_ref_valid() == 0U))
         ? motor_limit_home_slow() : motor_limit_home()) == 0U) {
        uint8_t aborted = app_abort_active();
        (void)lc_ref_reload();             /* 恢复旧补偿 */
        s_state    = CAN_ST_IDLE;
        s_calibRun = 0U;
        if (aborted == 0U) {               /* 非急停: 真回零失败才上报 */
            s_zeroValid = 0U;              /* 真回零失败: 零点不再可信 */
            can_report_event(CAN_EV_SELF_ABORT, CAN_F_HOME_TIMEOUT, CAN_PH_HOME);
            can_report_home_fail();
        }
        if (from_cmd != 0U) {
            d[0] = CAN_CAL_FAIL;
            d[1] = (aborted != 0U) ? 0U : can_home_fault_code();
            can_proto()->send_calib(seq, d[0], d[1]);
        }
        s_calibT0 = SysTick_GetTick();
        return;
    }
    baseOk = can_capture_base(&s_zeroRef);
    if (baseOk == 0U) {
        /* 回零后读不到 0 点坐标: 不把未知坐标当有效, 按校准失败退出 */
        s_state    = CAN_ST_IDLE;
        s_calibRun = 0U;
        s_zeroValid = 0U;
        can_report_event(CAN_EV_SELF_ABORT, CAN_F_POSITION, (uint8_t)LC_RESULT_POS_ERR);
        can_report_home_fail();
        if (from_cmd != 0U) {
            d[0] = CAN_CAL_FAIL;
            d[1] = CAN_F_POSITION;
            can_proto()->send_calib(seq, d[0], d[1]);
        }
        s_calibT0 = SysTick_GetTick();
        return;
    }
    s_zeroValid = 1U;                      /* 回零+状态+坐标校验通过 */

    /*慢速扫描 + 与参考位对比(内部 lc_check_ref + lc_update_comp) */
    s_state = CAN_ST_CALIB;
    r = lc_scan_run(0U);
    if (r != LC_RESULT_ALL) {
        uint8_t  aborted = app_abort_active();
        motor_stop();
        s_zeroValid = 0U;
        (void)lc_ref_reload();
        s_calibRun = 0U;
        if (aborted == 0U) {
            can_report_event(CAN_EV_SELF_ABORT, CAN_F_SELFTEST, (uint8_t)r);
            if (r == LC_RESULT_HOME_FAIL) {
                can_report_home_fail();
            } else {
                can_raise_fault(CAN_F_SELFTEST, CAN_LV_ERR, CAN_SRC_BELT, (uint16_t)r);
            }
        }
        s_state = (s_faultLv >= CAN_LV_FATAL) ? CAN_ST_FAULT : CAN_ST_IDLE;
        if (from_cmd != 0U) {
            d[0] = CAN_CAL_FAIL;
            d[1] = (aborted != 0U) ? 0U : CAN_F_SELFTEST;
            can_proto()->send_calib(seq, d[0], d[1]);
        }
        s_calibT0 = SysTick_GetTick();
        return;
    }

    /*  回 0(校准结束): 零点已知, 用位置模式回 0, 避免全行程撞限位 */
    s_state = CAN_ST_HOMING;
    if ((can_return_zero(1U) != 0U) &&
        (can_capture_base(&s_zeroRef) != 0U)) {
        /* 回 0 成功 */
    } else {
        /* 回零失败后禁止自动运动。补偿尚未落盘，恢复旧内存数据。 */
        uint8_t aborted = app_abort_active();
        (void)lc_ref_reload();
        s_calibRun  = 0U;
        if (aborted == 0U) {
            s_zeroValid = 0U;
        }
        can_report_event(CAN_EV_SELF_ABORT, CAN_F_HOME_TIMEOUT, CAN_PH_HOME);
        can_report_home_fail();
        /* 关键: 必须退出 HOMING 状态, 否则 0x09/0x0A/0x03 全被当成"忙"拒绝 */
        s_state = (s_faultLv >= CAN_LV_FATAL) ? CAN_ST_FAULT : CAN_ST_IDLE;
        if (from_cmd != 0U) {
            d[0] = CAN_CAL_FAIL;
            d[1] = (aborted != 0U) ? 0U : can_home_fault_code();
            can_proto()->send_calib(seq, d[0], d[1]);
        }
        s_calibT0 = SysTick_GetTick();
        return;
    }
    s_lastPulse = s_zeroRef;
    s_lastSlot  = 0U;
    s_zeroValid = 1U;

    /*串口/驱动恢复验证: 失败说明驱动侧彻底失效, 明确上报并判校准失败 */
    if (can_serial_recover() == 0U) {
        (void)lc_ref_reload();
        s_state    = CAN_ST_IDLE;
        s_calibRun = 0U;
        can_report_event(CAN_EV_SELF_ABORT, CAN_F_POSITION, (uint8_t)LC_RESULT_POS_ERR);
        can_raise_fault(CAN_F_POSITION, CAN_LV_ERR, CAN_SRC_MOTOR, 0x7FFFU);
        if (from_cmd != 0U) {
            d[0] = CAN_CAL_FAIL;
            d[1] = CAN_F_POSITION;
            can_proto()->send_calib(seq, d[0], d[1]);
        }
        s_calibT0 = SysTick_GetTick();
        return;
    }

    /* 全部动作/回零/串口验证通过后再落盘补偿量(参考位不变),
     * 避免中途失败/中止时已经覆盖旧补偿数据。 */
    if (lc_comp_persist() == 0U) {
        (void)lc_ref_reload();
        s_state    = CAN_ST_IDLE;
        s_calibRun = 0U;
        can_report_event(CAN_EV_SELF_ABORT, CAN_F_SELFTEST, 1U);
        can_report_fault(CAN_F_SELFTEST, CAN_LV_ERR, CAN_SRC_BELT, 1U);
        if (from_cmd != 0U) {
            d[0] = CAN_CAL_FAIL;
            d[1] = CAN_F_SELFTEST;
            can_proto()->send_calib(seq, d[0], d[1]);
        }
        s_calibT0 = SysTick_GetTick();
        return;
    }

    /*上报: 扫描到的凸点只作对比, 补偿量用新值 */
    s_state    = CAN_ST_IDLE;
    s_calibRun = 0U;
    can_report_event(CAN_EV_CAL_DONE, 0U, lc_get_check()->valid_cnt);
    can_report_points();
    can_report_comp();
    if (from_cmd != 0U) {
        d[0] = CAN_CAL_DONE;
        d[1] = 0U;
        can_proto()->send_calib(seq, d[0], d[1]);
    }

    s_calibT0 = SysTick_GetTick();         /* 重置周期计时 */
}

/* 0x0A 主动校准指令处理 */
static void can_handle_calib(uint8_t seq)
{
    uint8_t d[2];

    if ((s_faultLv >= CAN_LV_FATAL) || (s_zeroValid == 0U)) {
        d[0] = CAN_CAL_FAIL;
        d[1] = CAN_F_PARAM;
        can_proto()->send_calib(seq, d[0], d[1]);
        return;
    }
    if (s_calibRun != 0U) {
        d[0] = CAN_CAL_FAIL;              /* 已在校准中 */
        d[1] = CAN_F_PARAM;
        can_proto()->send_calib(seq, d[0], d[1]);
        return;
    }
    if ((s_blockStarts != 0U) || (s_exec != EXEC_IDLE) || (s_qCnt != 0U) || (s_inIdle != 0U)) {
        d[0] = CAN_CAL_FAIL;              /* 有任务在执行/排队/阻塞服务中, 拒绝 */
        d[1] = CAN_F_PARAM;
        can_proto()->send_calib(seq, d[0], d[1]);
        return;
    }

    can_calib_run(seq, 1U);
}

static void can_dispatch(uint8_t cmd, uint8_t seq, const uint8_t *d, uint8_t len)
{
    /* 主动校准期间: 操控类指令回"校准中", 心跳/查询/调试正常回,
     * 04(停止)/05(清故障) 永远放行 —— 急停是保护的底线。
     */
    if (s_calibRun != 0U) {
        if (cmd == CAN_CMD_TASK) {
            uint8_t r[3];
            r[0] = CAN_ACK_CALIBRATING;       /* 校准中: 任务拒收 */
            r[1] = 0U;
            r[2] = 0U;
            can_proto()->send_ack(seq, r[0], r[1], r[2]);
            return;
        }
        if (cmd == CAN_CMD_GOZERO) {
            uint8_t r[3];
            r[0] = CAN_GZ_CALIBRATING;        /* 校准中: 拒绝去 0 */
            r[1] = 0U;
            r[2] = 0U;
            can_proto()->send_gozero(seq, r[0]);
            return;
        }
        if (cmd == CAN_CMD_RECAL) {
            uint8_t r[2];
            r[0] = CAN_RECAL_CALIBRATING;     /* 校准中: 拒绝重标定 */
            r[1] = CAN_F_PARAM;
            can_proto()->send_recal(seq, r[0], r[1]);
            return;
        }
        if (cmd == CAN_CMD_CALIB) {
            uint8_t r[2];
            r[0] = CAN_CAL_FAIL;              /* 已在校准中 */
            r[1] = CAN_F_PARAM;
            can_proto()->send_calib(seq, r[0], r[1]);
            return;
        }
        if ((cmd != CAN_CMD_PING) && (cmd != CAN_CMD_INFO) && (cmd != CAN_CMD_STATUS) &&
            (cmd != CAN_CMD_DEBUG) && (cmd != CAN_CMD_COMP_GET) &&
            (cmd != CAN_CMD_STOP) && (cmd != CAN_CMD_FAULT_CLR)) {
            return;
        }
    }

    /* 开机自检/回零/标定(非主动校准)这三种独占电机的长动作期间做指令隔离,
     * 避免 03/07/09 和正在跑的动作抢电机。
     * 关键: 被拒绝的指令一律回一个"拒绝"应答, 绝不静默丢弃。
     */
    if ((s_calibRun == 0U) &&
        ((s_state == CAN_ST_SELFCHECK) || (s_state == CAN_ST_HOMING) ||
         (s_state == CAN_ST_CALIB))) {
        if (cmd == CAN_CMD_TASK) {
            uint8_t r[3];
            r[0] = CAN_ACK_PARAM;             /* 自检中: 任务拒收 */
            r[1] = 0U;
            r[2] = 0U;
            can_proto()->send_ack(seq, r[0], r[1], r[2]);
            return;
        }
        if (cmd == CAN_CMD_GOZERO) {
            uint8_t r[3];
            r[0] = CAN_GZ_BUSY;               /* 忙: 拒绝去 0 */
            r[1] = 0U;
            r[2] = 0U;
            can_proto()->send_gozero(seq, r[0]);
            return;
        }
        if (cmd == CAN_CMD_RECAL) {
            uint8_t r[2];
            r[0] = CAN_RECAL_FAIL;
            r[1] = CAN_F_PARAM;
            can_proto()->send_recal(seq, r[0], r[1]);
            return;
        }
        if (cmd == CAN_CMD_CALIB) {
            uint8_t r[2];
            r[0] = CAN_CAL_FAIL;              /* 自检/标定中: 拒绝校准 */
            r[1] = CAN_F_PARAM;
            can_proto()->send_calib(seq, r[0], r[1]);
            return;
        }
        if ((cmd != CAN_CMD_PING) && (cmd != CAN_CMD_INFO) && (cmd != CAN_CMD_STATUS) &&
            (cmd != CAN_CMD_DEBUG) && (cmd != CAN_CMD_COMP_GET) &&
            (cmd != CAN_CMD_STOP) && (cmd != CAN_CMD_FAULT_CLR)) {
            return;
        }
    }

    switch (cmd) {
        case CAN_CMD_DEBUG:
            if ((len == 1U) && (d[0] == 1U)) {
                can_report_home_debug();
            } else if ((len == 1U) && (d[0] == 2U)) {
                can_proto()->send_debug(s_moveDebug, (uint8_t)sizeof(s_moveDebug));
            } else if ((len == 1U) && (d[0] == 3U)) {
                can_report_departure_debug();
            } else {
                can_report_debug();
            }
            break;
        case CAN_CMD_INFO:     can_reply_info(seq);              break;
        case CAN_CMD_PING: {
            uint8_t a[2];
            a[0] = s_state;
            a[1] = s_fault;
            can_proto()->send_ping(seq, a[0], a[1]);
            break;
        }
        case CAN_CMD_TASK:     can_handle_task(seq, d, len);      break;
        case CAN_CMD_STOP:     can_handle_stop(seq);              break;
        case CAN_CMD_FAULT_CLR:can_handle_fault_clear(seq, len);  break;
        case CAN_CMD_STATUS:   can_reply_status(seq);             break;
        case CAN_CMD_RECAL:    can_handle_recal(seq);             break;
        case CAN_CMD_GOZERO:   can_handle_goto_zero(seq);         break;
        case CAN_CMD_CALIB:    can_handle_calib(seq);             break;
        case CAN_CMD_COMP_GET: can_report_comp();                 break;
        default:                                                 break;
    }
}

/* ================= 开机自检 ================= */
static void can_boot_run(void)
{
    lc_result_t r;
    uint8_t     phase;

    if (s_faultLv >= CAN_LV_FATAL) {
        s_state = CAN_ST_FAULT;            /* L3 未清除: 不启动自动自检 */
        return;
    }
    if (s_userStop != 0U) {
        s_state = CAN_ST_IDLE;             /* 用户已发停止: 不启动自动自检 */
        return;
    }
    can_report_event(CAN_EV_SELF_START, 0U, 0U);

    /* 1) 开机回零: 坐标丢失, 用 10RPM 慢速 */
    s_state = CAN_ST_HOMING;
    if (can_servo_retract() == 0U) {       /* 回零跑整段行程, 先发一次回中 */
        if (can_stop_now() == 0U) {
            can_report_event(CAN_EV_SELF_ABORT, CAN_F_SERVO_NOACK, CAN_PH_HOME);
        }
        s_state = (s_faultLv >= CAN_LV_FATAL) ? CAN_ST_FAULT : CAN_ST_IDLE;
        return;
    }
    if (motor_limit_home_slow() == 0U) {
        can_report_event(CAN_EV_SELF_ABORT, CAN_F_HOME_TIMEOUT, CAN_PH_HOME);
        can_report_home_fail();
        s_state = (s_faultLv >= CAN_LV_FATAL) ? CAN_ST_FAULT : CAN_ST_IDLE;
        return;
    }
    if (can_capture_base(&s_zeroRef) == 0U) {
        s_zeroValid = 0U;
        can_report_event(CAN_EV_SELF_ABORT, CAN_F_POSITION, CAN_PH_HOME);
        can_report_home_fail();
        s_state = (s_faultLv >= CAN_LV_FATAL) ? CAN_ST_FAULT : CAN_ST_IDLE;
        return;
    }
    s_lastSlot = 0U;
    s_lastPulse = s_targetPulse = s_zeroRef;
    s_zeroValid = 1U;

    /* 2) 有没有已存的凸点/补偿 */
    if (lc_ref_valid() == 0U) {
        can_report_event(CAN_EV_CAL_START, 0U, 0U);
        s_state = CAN_ST_CALIB;
        phase   = CAN_PH_CALIB;

        r = lc_scan_run(0U);                   /* 上面已经回过零, 直接扫 */
        if (r != LC_RESULT_ALL) {
            motor_stop();
            s_zeroValid = 0U;
            can_report_event(CAN_EV_SELF_ABORT, CAN_F_SELFTEST, (uint8_t)r);
            if (can_stop_now() == 0U) {
                if (r == LC_RESULT_HOME_FAIL) {
                    can_report_home_fail();
                } else {
                    can_raise_fault(CAN_F_SELFTEST, CAN_LV_FATAL, CAN_SRC_BELT, (uint16_t)r);
                }
            }
            s_state = (s_faultLv >= CAN_LV_FATAL) ? CAN_ST_FAULT : CAN_ST_IDLE;
            return;
        }
        if (lc_ref_save() == 0U) {
            /* 参考位没写进 Flash: 下次上电还会重新标定, 这里先报出来(参数=1) */
            can_report_fault(CAN_F_SELFTEST, CAN_LV_WARN, CAN_SRC_BELT, 1U);
        }
        can_report_event(CAN_EV_CAL_DONE, 0U, lc_get_check()->valid_cnt);

        /* 标定完成只执行一次位置回程，触限后统一验证。 */
        s_state = CAN_ST_HOMING;
        if ((can_return_zero(1U) != 0U) &&
            (can_capture_base(&s_zeroRef) != 0U)) {
            s_lastPulse = s_zeroRef;
            s_zeroValid = 1U;
        } else {
            /* 标定后回零失败: 零点基准失效, 报驱动状态并锁 L3，等 0x05 后自动回零 */
            s_zeroValid = 0U;
            can_report_event(CAN_EV_SELF_ABORT, CAN_F_HOME_TIMEOUT, CAN_PH_HOME);
            can_report_home_fail();
            s_state = (s_faultLv >= CAN_LV_FATAL) ? CAN_ST_FAULT : CAN_ST_IDLE;
            return;
        }
        /* 标定结束后只读校验串口和驱动。 */
        if (can_serial_recover() == 0U) {
            s_zeroValid = 0U;
            can_report_fault(CAN_F_POSITION, CAN_LV_ERR, CAN_SRC_MOTOR, 0x7FFFU);
        }
    } 
    else {
        phase = CAN_PH_READ_DATA;
    }

    /* 3) 完成 */
    s_state    = (s_faultLv >= CAN_LV_FATAL) ? CAN_ST_FAULT : CAN_ST_IDLE;
    s_lastSlot = 0U;
    if (s_zeroValid == 0U) {
        /* 坐标读不到时零点无效, 不能报"自检完成"让上位机误以为可接任务 */
        can_report_event(CAN_EV_SELF_ABORT, CAN_F_POSITION, CAN_PH_HOME);
        return;
    }
    can_report_event(CAN_EV_SELF_DONE, 0U, phase);
    can_report_comp();
    can_report_points();                   /* 凸点位置记录完: 上报全部点位 */
}

/* ================= 任务执行 ================= */
static void can_exec_task(void)
{
    uint32_t now = SysTick_GetTick();

    /* L3/0x04 兜底: 不管状态机停在哪一步, 一律停车并回到 IDLE,
     * 防止阻塞动作返回后把状态"续"回 EXEC_NEXT 继续跑。 */
    if ((s_exec != EXEC_IDLE) && (can_stop_now() != 0U)) {
        motor_stop();
        s_exec     = EXEC_IDLE;
        s_state    = (s_faultLv >= CAN_LV_FATAL) ? CAN_ST_FAULT : CAN_ST_IDLE;
    }

    /* 执行器看门狗: 万一状态机长时间不推进(实测有卡在 EXEC_WAIT 里两小时、
     * 既不动作也不报错、队列被上位机灌满只能回"队列满"的情况),
     * 这里强制收尾: 停电机 -> 报位置异常 -> 回 0x84, 让上位机能继续往下走。
     */
    if ((s_exec != EXEC_IDLE) && (s_exec != EXEC_DONE) &&
        ((now - s_progMs) > CAN_EXEC_STALL_MS)) {
        motor_stop();
        s_state    = CAN_ST_IDLE;
        s_progMs   = now;
        s_zeroValid = 0U;                  /* 卡死 40s 未推进, 零点不再可信 */
        s_fault    = CAN_F_POSITION;
        s_faultLv  = CAN_LV_ERR;
        can_report_fault(CAN_F_POSITION, CAN_LV_ERR, CAN_SRC_MOTOR, 2U);

        s_result = CAN_DONE_MOVE_FAIL;
        s_exec = EXEC_DONE;
        return;
    }

    if (s_exec == EXEC_IDLE) {
        if ((s_qCnt == 0U) || (s_faultLv >= CAN_LV_FATAL)) {
            return;
        }
        if ((s_zeroValid == 0U) || (s_bootDone == 0U)) {
            /* 零点在入队后失效(例如回零失败/待自检): 逐条补充中止完成帧, 不盲动 */
            while (s_qCnt != 0U) {
                uint8_t q[3];
                q[0] = CAN_DONE_HOME_FAIL;
                q[1] = 0U;
                q[2] = 0U;
                can_proto()->send_done(s_queue[s_qHead].seq, q[0], q[1], q[2]);
                s_qHead = (uint8_t)((s_qHead + 1U) % CAN_TASK_QUEUE_MAX);
                s_qCnt--;
            }
            return;
        }
        s_curN   = s_queue[s_qHead].n;
        s_curSeq = s_queue[s_qHead].seq;
        memcpy(s_curSlot, s_queue[s_qHead].slot, s_curN);
        s_qHead  = (uint8_t)((s_qHead + 1U) % CAN_TASK_QUEUE_MAX);
        s_qCnt--;

        app_abort_clear();                 /* 新任务真正开始执行时才清停止标志 */
        s_userStop  = 0U;
        can_sort_slots(s_curSlot, s_curN, s_lastSlot);
        s_curIdx  = 0U;
        s_doneCnt = 0U;
        s_result  = CAN_DONE_OK;
        s_exec    = EXEC_NEXT;
        s_progMs  = now;
    }

    /* 到位后到推料前仍需监视限位和本次 FD 的拒令应答。 */
    if (((s_exec == EXEC_WAIT) || (s_exec == EXEC_SETTLE) || (s_exec == EXEC_SERVO) ||
         ((s_exec == EXEC_NEXT) && (s_curIdx != 0U))) &&
        can_station_interrupted()) {
        return;
    }

    switch (s_exec) {
        case EXEC_NEXT: {
            uint32_t mm;
            int32_t  pulse;
            uint8_t  reason;

            if (s_curIdx >= s_curN) {
                can_start_park();         /* 全部工位做完 -> 自动回 0 位 */
                break;
            }

            /* 运动前把舵机臂收回中位: 只发一次回中指令(不回读) */
            if (can_servo_retract() == 0U) {
                if (can_stop_now() != 0U) {
                    s_exec  = EXEC_IDLE;    /* 回中期间遇到停止: 不再进入运动 */
                    s_state = (s_faultLv >= CAN_LV_FATAL) ? CAN_ST_FAULT : CAN_ST_IDLE;
                } else {
                    s_result = CAN_DONE_SERVO_FAIL;  /* 回中指令未发出, 中止本任务 */
                    s_exec   = EXEC_DONE;
                }
                break;
            }

            s_curNo = s_curSlot[s_curIdx];
            mm      = can_slot_mm(s_curNo);
            pulse   = motor_mm_to_pulse(mm);
            pulse  += lc_comp_at(pulse);        /* 皮带脉冲补偿 */
            pulse  += s_zeroRef;                /* 叠上回零位的坐标偏移 */

            s_targetPulse = pulse;
            reason = can_move_to(pulse, POS_RPM, POS_ACC, 1U);
            if (can_stop_now() != 0U) {
                motor_stop();               /* 指令刚发出去就 L3/停止: 立刻停 */
                s_exec  = EXEC_IDLE;
                s_state = (s_faultLv >= CAN_LV_FATAL) ? CAN_ST_FAULT : CAN_ST_IDLE;
                break;
            }
            if (reason != 0U) {
                can_fail_station(reason);
                break;
            }
            s_moveMinMs = can_move_min_ms(s_moveWant);
            s_moveT0 = SysTick_GetTick();
            s_state  = CAN_ST_MOVING;
            s_exec   = EXEC_WAIT;
            break;
        }

        case EXEC_WAIT: {
            uint8_t arrived = 0U;
            uint8_t posOk   = 0U;
            int32_t want    = (s_moveWant < 0) ? -s_moveWant : s_moveWant;

            /* ACC=200 时约 150ms 走到 3mm，接近释放区后加密位移检查。
             * 9F 到位帧只额外触发一次立即核对,
             * 最终必须以可信坐标(方向/目标均匹配)为准, 不直接采信通知计数。 */
            {
                uint32_t interval = 200U;
                uint8_t forceChk = ((g_motor_done_cnt != s_doneAtMove) &&
                                    (s_doneSeen == 0U)) ? 1U : 0U;
                if (motor_limit_departing()) {
                    interval = ((now - s_moveT0) < 100U) ? 50U : 10U;
                }
                if (forceChk != 0U) {
                    s_doneSeen = 1U;
                }
                if (((now - s_posChkMs) >= interval) || (forceChk != 0U)) {
                    int32_t cur;
                    s_posChkMs = now;
                    cur = motor_read_input_pulses(MOTOR_HOME_RX_TIMEOUT_MS);
                    if (cur != MOTOR_ERR_TIMEOUT) {
                        s_lastPos = cur;
                    } else if (s_moveReadMiss < UINT8_MAX) {
                        s_moveReadMiss++;
                    }
                    motor_limit_note_position(s_moveStart, cur);
                    if (can_station_interrupted()) {
                        break;
                    }
                    if (motor_limit_departing()) {
                        break;              /* 连续释放尚未确认，不能判到位或推料 */
                    }
                    if (cur != MOTOR_ERR_TIMEOUT) {
                        int64_t moved = (int64_t)cur - s_moveStart;
                        if (can_pos_in_window(cur, s_targetPulse, s_moveWant) != 0U) {
                            posOk      = 1U;   /* 已到目标 */
                            s_noMoveT0 = 0U;
                        } else {
                            if (moved < 0) {
                                moved = -moved;
                            }
                            if ((want > (2 * CAN_POS_TOL_PULSE)) &&
                                (moved <= CAN_POS_TOL_PULSE)) {
                                if (s_noMoveT0 == 0U) {
                                    s_noMoveT0 = now;  /* 还停在出发位置, 开始计时 */
                                }
                            } else {
                                s_noMoveT0 = 0U;       /* 途中: 确实在动 */
                            }
                        }
                    } else {
                        s_noMoveT0 = 0U;       /* 读不到位置: 不能维持"连续未动"证据 */
                    }
                }
            }

            /* 到位: 必须过了理论最短时间且坐标核对成功才采信 */
            if (((now - s_moveT0) >= s_moveMinMs) && (posOk != 0U)) {
                arrived = 1U;
            }

            if (arrived != 0U) {
                s_lastPulse = s_targetPulse;
                s_progMs    = now;              /* 有进展, 喂看门狗 */

                s_settleT0 = now;
                s_exec = EXEC_SETTLE;
            } else if ((s_noMoveT0 != 0U) && ((now - s_noMoveT0) >= CAN_NO_MOVE_MS)) {
                can_fail_station(MOVE_NO_PROGRESS);
            } else if ((now - s_moveT0) >= s_moveTmo) {
                can_fail_station(MOVE_TIMEOUT);
            }
            break;
        }

        case EXEC_SETTLE:
            if ((now - s_settleT0) >= CAN_ARRIVE_SETTLE_MS) {
                s_state = CAN_ST_SERVO;
                s_exec  = EXEC_SERVO;
            }
            break;

        case EXEC_SERVO: {
            uint8_t sr = can_servo_cycle();

            if (sr == 2U) {
                /* 舵机指令发送失败: 报完成失败, 不能偷偷丢掉任务 */
                motor_stop();
                s_result = CAN_DONE_SERVO_FAIL;
                s_exec   = EXEC_DONE;
                break;
            }
            if (sr == 0U) {
                if ((s_exec == EXEC_DONE) || (s_exec == EXEC_IDLE)) {
                    break;                 /* 保留拒令的 0x84，或直接结束已完成的急停 */
                }
                /* 舵机动作被 L3/0x04 打断: 不去下一个工位, 不回 0 */
                motor_stop();
                s_exec  = EXEC_IDLE;
                s_state = (s_faultLv >= CAN_LV_FATAL) ? CAN_ST_FAULT : CAN_ST_IDLE;
                break;
            }
            s_doneCnt++;
            s_curIdx++;
            s_lastSlot = s_curNo;
            s_exec     = EXEC_NEXT;
            break;
        }

        case EXEC_DONE:
        default: {
            uint8_t d[3];

            d[0] = s_result;
            d[1] = s_doneCnt;
            d[2] = s_curNo;
            can_proto()->send_done(s_curSeq, d[0], d[1], d[2]);

            /* 本包失败 -> 后面排队的指令已无意义, 全部作废并逐条回"故障中断",
             * 免得上位机一直等这些任务的完成帧 */
            if (s_result != CAN_DONE_OK) {
                while (s_qCnt != 0U) {
                    uint8_t q[3];
                    q[0] = CAN_DONE_FAULT;
                    q[1] = 0U;
                    q[2] = 0U;
                    can_proto()->send_done(s_queue[s_qHead].seq, q[0], q[1], q[2]);
                    s_qHead = (uint8_t)((s_qHead + 1U) % CAN_TASK_QUEUE_MAX);
                    s_qCnt--;
                }
            }

            s_exec  = EXEC_IDLE;
            s_state = (s_faultLv >= CAN_LV_FATAL) ? CAN_ST_FAULT : CAN_ST_IDLE;
            break;
        }
    }
}

/* ================= 心跳 ================= */
static void can_check_heartbeat(void)
{
#if (CAN_HEARTBEAT_ENABLE == 0U)
    /* 调试模式: 心跳超时监控关闭, 只保留 0x02 -> 0x82 应答 */
    return;
#else
    if ((s_commLost != 0U) || (s_bootDone == 0U)) {
        return;
    }
    if ((SysTick_GetTick() - can_link_last_rx_ms()) > CAN_PING_TIMEOUT_MS) {
        s_commLost = 1U;
        can_raise_fault(CAN_F_COMM_LOST, CAN_LV_FATAL, CAN_SRC_COMM, 0U);
    }
#endif
}

void can_task(void)
{
    s_blockStarts = 0U;
    can_rx_process();
    can_link_task();

    if (s_bootDone == 0U) {
        s_bootDone = 1U;
        if (s_userStop == 0U) {
            app_abort_clear();                 /* 自检前清掉内部中止, 用户停止另行判断 */
        }
        can_boot_run();
        can_link_mark_rx();                    /* 自检期间不计心跳 */
        return;
    }

    can_check_heartbeat();

    /* 0x05 成功后只消费一次自动回零授权。放在本批 CAN 接收处理之后，
     * 因而同批积压的旧 0x09/任务不会插队；0x04 可在这里之前取消它。 */
    if (s_clearHomePending != 0U) {
        s_clearHomePending = 0U;
        if ((s_userStop == 0U) && (s_faultLv < CAN_LV_FATAL) &&
            (s_exec == EXEC_IDLE) && (s_qCnt == 0U) && (s_inIdle == 0U)) {
            can_report_event(CAN_EV_SELF_START, 0U, CAN_PH_HOME);
            if (can_run_home(1U) != 0U) {
                can_report_event(CAN_EV_SELF_DONE, 0U, CAN_PH_HOME);
            } else {
                /* 停止时没有故障码，其他失败沿用相应 0x89 的故障码。 */
                can_report_event(CAN_EV_SELF_ABORT, s_fault, CAN_PH_HOME);
            }
        }
    }

    /* 定时主动校准: 到点且完全空闲(无任务/无排队/无故障/非校准)才触发。
     * 若到点时正在忙, 则等忙完的下一轮自然触发(条件里要求 IDLE)。
     * 用户停止/内部中止期间不自动启动。
     */
    if ((s_calibRun == 0U) && (s_exec == EXEC_IDLE) && (s_qCnt == 0U) &&
        (s_faultLv < CAN_LV_ERR) && (s_state == CAN_ST_IDLE) &&
        (s_zeroValid != 0U) && (s_restorePending == 0U) && (lc_ref_valid() != 0U) &&
        (s_userStop == 0U) && (app_abort_active() == 0U) &&
        ((SysTick_GetTick() - s_calibT0) >= CAN_CALIB_PERIOD_MS)) {
        can_calib_run(0U, 0U);             /* 定时触发: 不回 0x8D, 只发 0x88/0x8A/0x8C */
    }


    if (can_link_busoff_take() != 0U) {
        /* 总线关闭: 丢空发送缓冲并重新初始化 CAN 控制器(总线上发不出东西, 不报故障) */
        can_link_clear_tx();
        can_link_recover();
        s_commLost = 0U;
    }

    can_exec_task();
    if ((s_moveDebugPending != 0U) && (s_exec == EXEC_IDLE)) {
        s_moveDebugPending = 0U;          /* 故障和完成帧之后，只追加一次现场记录 */
        can_proto()->send_debug(s_moveDebug, (uint8_t)sizeof(s_moveDebug));
        if (s_moveDebug[2] == MOVE_LIMIT_HELD) {
            can_report_departure_debug();
        }
    }

#if (CAN_DEBUG_REPORT != 0U)
    if ((SysTick_GetTick() - s_dbgT0) >= 2000U) {
        s_dbgT0 = SysTick_GetTick();
        can_report_debug();
    }
#endif
}

/* ================= 初始化 ================= */
void can_init(void)
{
    (void)can_proto();                     /* 未选择协议时默认 v3 */
    can_link_set_accept((s_proto != NULL) ? s_proto->id_is_mine : NULL);
    if ((s_proto != NULL) && (s_proto->reset != NULL)) {
        s_proto->reset();
    }
    can_link_init();

    s_state  = CAN_ST_IDLE;
    s_fault  = 0U;
    s_faultLv = 0U;
    s_commLost = 0U;
    s_bootDone = 0U;
    s_userStop = 0U;
    s_blockStarts = 0U;
    s_restorePending = 0U;
    s_clearHomePending = 0U;
    s_lastFaultCode = 0U;
    s_zeroValid = 0U;
    s_qHead = 0U;
    s_qTail = 0U;
    s_qCnt  = 0U;
    s_exec  = EXEC_IDLE;
    s_lastSlot = 0U;
    s_moveDebugPending = 0U;
    memset(s_moveDebug, 0, sizeof(s_moveDebug));
    s_moveDebug[0] = 2U;
    s_moveMinMs   = 0U;
    s_targetPulse = 0;
    s_lastPulse   = 0;
    s_zeroRef     = 0;
    s_calibRun    = 0U;
    s_calibT0     = 0U;                       /* 校准周期从 0 起算 */

    s_dbgT0  = SysTick_GetTick();
    s_dbgAcc = 0U;
    s_dbgDis = 0U;

    /* 注册阻塞期服务: motor.c 回零 / lc.c 扫描 的等待循环里会调 app_service() */
    app_set_service(can_idle);
}
