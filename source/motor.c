#include "main.h"
#include "uart.h"
#include "motor.h"
#include "servo.h"
#include "lc.h"
//#include "can.h"
//#include "check.h"


/* 电机所在串口(UART_IDX_0 = USART1), 换串口只改这里 */
#define MOTOR_UART_IDX          (UART_IDX_0)

static uint8_t s_motor_addr = MOTOR_ADDR_DEFAULT;
static uint8_t s_motor_chk  = MOTOR_CHECK_BYTE;
static uint8_t s_rxFailCnt  = 0U;        /* 连续收不到应答的次数(用于串口自愈) */
static uint8_t s_last_tx_ok;
static uint8_t s_stop_queued;
static uint8_t s_home_active;
static uint8_t s_home_servicing;
static uint8_t s_home_err;
static uint8_t s_fd_reply;
static uint8_t s_actLen;
static motor_departure_t s_departure = {
    .first_ms = UINT16_MAX, .stable_ms = UINT16_MAX, .delta = MOTOR_ERR_TIMEOUT
};
static uint8_t s_depart_misses;
static uint32_t s_depart_start;
static uint16_t s_release_start;          /* 相对起步的毫秒数，UINT16_MAX=仍闭合 */

/* 读驱动状态(可指定超时/重试): 回零循环里用短超时, 避免读状态期间电机盲走 */
static uint16_t motor_read_faults_to(uint32_t timeout_ms, uint8_t tries);

/* ================= 初始化: 限位输入 GPIO (PB4) ================= */
void motor_init(void)
{
    stc_gpio_init_t stcGpioInit;

    /* PB4 默认是 TRST(JTAG), 用作普通 IO 需先关闭调试口 */
    GPIO_SetDebugPort(GPIO_PIN_TRST, DISABLE);

    /* 限位输入: 数字输入 + 内部上拉(低电平=触发) */
    (void)GPIO_StructInit(&stcGpioInit);
    stcGpioInit.u16PinDir  = PIN_DIR_IN;
    stcGpioInit.u16PullUp = PIN_PU_ON;
    stcGpioInit.u16PinAttr = PIN_ATTR_DIGITAL;
    (void)GPIO_Init(MOTOR_LIMIT_PORT, MOTOR_LIMIT_PIN, &stcGpioInit);
}

/* ================= 底层组帧发送 ================= */
void motor_tx(uint8_t addr, uint8_t code, const uint8_t *data, uint8_t len)
{
    uint8_t frame[20];
    uint8_t i = 0U;

    if ((len > (sizeof(frame) - 3U)) || ((len != 0U) && (data == NULL))) {
        s_last_tx_ok = 0U;
        return;
    }
    frame[i++] = addr;
    frame[i++] = code;
    while (len--) {
        frame[i++] = *data++;
    }
    frame[i++] = s_motor_chk;

    s_last_tx_ok = uart_try_send_data(MOTOR_UART_IDX, frame, i);
    if ((s_last_tx_ok == 0U) && (s_home_active != 0U) && (s_home_err == MOTOR_HOME_ERR_NONE)) {
        s_home_err = MOTOR_HOME_ERR_TX;
    }
}

uint8_t motor_last_tx_ok(void) { return s_last_tx_ok; }

/* ================= 地址/校验配置 ================= */
void motor_set_addr(uint8_t addr) { s_motor_addr = addr; }
uint8_t motor_get_addr(void)      { return s_motor_addr; }
void motor_set_check(uint8_t chk) { s_motor_chk = chk; }

/* ================= 通用控制 ================= */
void motor_enable(uint8_t en)
{
    uint8_t d[3] = { 0xABU, (uint8_t)(en & 0x01U), 0x00U };
    motor_tx(s_motor_addr, 0xF3U, d, 3U);       /* F3 AB en sync */
}

void motor_stop(void)
{
    uint8_t d[2] = { 0x98U, 0x00U };
    if (motor_limit_departing()) {
        s_departure.status = MOTOR_DEPART_CANCELLED;
    }
    motor_tx(s_motor_addr, 0xFEU, d, 2U);       /* FE 98 sync */
    s_stop_queued = s_last_tx_ok;
}

void motor_home(uint8_t mode)
{
    uint8_t d[2] = { mode, 0x00U };
    motor_tx(s_motor_addr, 0x9AU, d, 2U);       /* 9A mode sync */
}

void motor_clear_alarm(void)
{
    uint8_t d[1] = { 0x52U };
    motor_tx(s_motor_addr, 0x0EU, d, 1U);
}

void motor_zero_pos(void)
{
    uint8_t d[1] = { 0x6DU };
    motor_tx(s_motor_addr, 0x0AU, d, 1U);
}

void motor_factory_reset(void)
{
    uint8_t d[1] = { 0x5FU };
    motor_tx(s_motor_addr, 0x0FU, d, 1U);
}

/* ================= Emm 位置模式 FD =================
 * 帧: FD dir spd2 acc pulse4 mode sync
 */
void motor_move(int8_t dir, uint32_t mag_pulse, uint16_t rpm,
                uint8_t acc, uint8_t mode, uint8_t sync)
{
    uint8_t d[10];

    d[0] = (uint8_t)(dir ? 0x01U : 0x00U);
    d[1] = (uint8_t)(rpm >> 8);
    d[2] = (uint8_t)(rpm);
    d[3] = acc;
    d[4] = (uint8_t)(mag_pulse >> 24);
    d[5] = (uint8_t)(mag_pulse >> 16);
    d[6] = (uint8_t)(mag_pulse >> 8);
    d[7] = (uint8_t)(mag_pulse);
    d[8] = mode;
    d[9] = sync;

    s_actLen = 0U;              /* 上一条残缺应答不能跨到新的 FD */
    s_fd_reply = 0U;
    if (motor_limit_departing()) {
        s_departure.status = MOTOR_DEPART_CANCELLED;
    }
    motor_tx(s_motor_addr, 0xFDU, d, 10U);
}

uint8_t motor_fd_reply(void) { return s_fd_reply; }

void motor_move_abs(int32_t pulse, uint16_t rpm, uint8_t acc)
{
    if (pulse < 0) {
        motor_move(1, (uint32_t)(-(int64_t)pulse), rpm, acc, MOTOR_MODE_ABS_ZERO, 0U);
    } else {
        motor_move(0, (uint32_t)pulse, rpm, acc, MOTOR_MODE_ABS_ZERO, 0U);
    }
}

void motor_move_rel(int32_t pulse, uint16_t rpm, uint8_t acc)
{
    if (pulse < 0) {
        motor_move(1, (uint32_t)(-(int64_t)pulse), rpm, acc, MOTOR_MODE_REL_LAST, 0U);
    } else {
        motor_move(0, (uint32_t)pulse, rpm, acc, MOTOR_MODE_REL_LAST, 0U);
    }
}

/* ================= Emm 快速位置 F1/FC ================= */
void motor_set_profile(uint16_t rpm, uint8_t acc, uint8_t mode, uint8_t sync)
{
    uint8_t d[5];
    d[0] = (uint8_t)(rpm >> 8);
    d[1] = (uint8_t)(rpm);
    d[2] = acc;
    d[3] = mode;
    d[4] = sync;
    motor_tx(s_motor_addr, 0xF1U, d, 5U);
}

void motor_go(int32_t pulse)
{
    uint32_t v = (uint32_t)pulse;
    uint8_t d[4];
    d[0] = (uint8_t)(v >> 24);
    d[1] = (uint8_t)(v >> 16);
    d[2] = (uint8_t)(v >> 8);
    d[3] = (uint8_t)(v);
    motor_tx(s_motor_addr, 0xFCU, d, 4U);
}

/* ================= Emm 速度模式 F6 ================= */
void motor_speed(int8_t dir, uint16_t rpm, uint8_t acc)
{
    uint8_t d[5];
    d[0] = (uint8_t)(dir ? 0x01U : 0x00U);
    d[1] = (uint8_t)(rpm >> 8);
    d[2] = (uint8_t)(rpm);
    d[3] = acc;
    d[4] = 0x00U;                       /* 同步: 立即执行 */
    motor_tx(s_motor_addr, 0xF6U, d, 5U);
}

/* ================= 读取位置(仅发查询) ================= */
// void motor_req_position(void)
// {
//     motor_tx(s_motor_addr, 0x36U, NULL, 0U);
// }
void motor_req_position(void)
{
    (void)motor_read_position_raw(MOTOR_RX_TIMEOUT_MS);
}

/* ================= 换算 =================
 * deg_x100 为角度*100(避免浮点), 返回脉冲数(四舍五入)
 * 3200 脉冲 / 360.00° = 8.8889 脉冲每度
 * pulse = deg_x100 * 3200 / 36000
 */
int32_t motor_deg_to_pulse(int32_t deg_x100)
{
    return (int32_t)(((int64_t)deg_x100 * (int64_t)MOTOR_PULSES_PER_REV + 18000) / 36000);
}

/* ================= 限位开关回零 (限位: PB4, 低电平=触发) =================
 * 流程: 向左(负方向)匀速逼近限位 -> 触发后停止 -> 当前点清零为0
 */
static uint8_t motor_limit_active(void)
{
    return (GPIO_ReadInputPins(MOTOR_LIMIT_PORT, MOTOR_LIMIT_PIN) == PIN_RESET);
}

uint8_t motor_limit_is_active(void)
{
    return motor_limit_active();
}

/* 一次回零只允许下发一次 F6。触限、保护、通信异常都不能返回寻零阶段。 */
static uint8_t  s_home_stage;
static uint8_t  s_home_limit;
static uint8_t  s_home_status = 0xFFU;
static uint8_t  s_home_org    = 0xFFU;
static uint16_t s_home_faults;
static uint32_t s_stop_start;
static uint8_t  s_return_confirm;      /* 轮间按坐标停车时仍须抢占处理迟到的 PB4 */
static uint8_t  s_limit_held;
static uint8_t  s_limit_hit;

uint8_t  motor_home_last_error(void)       { return s_home_err; }
uint16_t motor_home_last_faults(void)      { return s_home_faults; }
uint8_t  motor_home_last_stage(void)       { return s_home_stage; }
uint8_t  motor_home_last_status(void)      { return s_home_status; }
uint8_t  motor_home_last_home_status(void) { return s_home_org; }
uint8_t  motor_home_last_limit(void)       { return s_home_limit; }

static void motor_home_reset(uint8_t stage)
{
    s_home_stage  = stage;
    s_home_err    = MOTOR_HOME_ERR_NONE;
    s_home_faults = MOTOR_FLT_NONE;
    s_home_limit  = 0U;
    s_home_status = 0xFFU;
    s_home_org    = 0xFFU;
}

void motor_home_begin_return(void)
{
    if (s_home_active == 0U) {
        motor_home_reset(MOTOR_HOME_STAGE_SEEK);
        s_stop_queued = 0U;
    }
}

void motor_home_fail_return(uint8_t err)
{
    if (s_home_err == MOTOR_HOME_ERR_NONE) {
        s_home_err = err;
    }
}

/* 仅查输入，不调用 CAN。串口收帧期间也能在第一次采到低电平时立即停车。 */
static uint8_t motor_home_poll(void)
{
    if (app_abort_active() != 0U) {
        motor_home_fail_return(MOTOR_HOME_ERR_ABORT);
    }
    if (s_home_err != MOTOR_HOME_ERR_NONE) {
        return 0U;
    }
    if (s_home_stage <= MOTOR_HOME_STAGE_SEEK) {
        if ((s_home_limit == 0U) && motor_limit_active()) {
            s_home_limit = 1U;
            s_limit_held = 1U;
            motor_stop();
        }
        if (s_home_limit != 0U) {
            return 0U;
        }
    }
    if (((s_home_stage == MOTOR_HOME_STAGE_STOP) || (s_return_confirm != 0U)) &&
        ((SysTick_GetTick() - s_stop_start) >= MOTOR_STOP_CONFIRM_MS)) {
        motor_home_fail_return(MOTOR_HOME_ERR_NOSTOP);
        return 0U;
    }
    if ((s_home_stage >= MOTOR_HOME_STAGE_LIMIT) && !motor_limit_active()) {
        motor_home_fail_return(MOTOR_HOME_ERR_LIMIT);
        return 0U;
    }
    return 1U;
}

/* 回调不得嵌套查询或启动第二次回零。 */
static void motor_home_service(void)
{
    s_home_servicing = 1U;
    app_service();
    s_home_servicing = 0U;
}

static uint8_t motor_home_wait(uint32_t ms)
{
    uint32_t t0 = SysTick_GetTick();

    do {
        if (!motor_home_poll()) {
            return 0U;
        }
        motor_home_service();
        if (!motor_home_poll()) {
            return 0U;
        }
        if ((SysTick_GetTick() - t0) >= ms) {
            return 1U;
        }
        DDL_DelayMS(1U);
    } while (1);
}

/* 先确认最后一个停止位已经发出，再留出命令间隔。FE 不受此等待限制。 */
static uint8_t motor_home_gap(void)
{
    uint32_t t0 = SysTick_GetTick();

    while (uart_tx_empty(MOTOR_UART_IDX) == 0U) {
        if ((SysTick_GetTick() - t0) >= MOTOR_HOME_TX_TIMEOUT_MS) {
            motor_home_fail_return(MOTOR_HOME_ERR_TX);
            return 0U;
        }
        if (!motor_home_wait(1U)) {
            return 0U;
        }
    }
    return motor_home_wait(MOTOR_HOME_FRAME_GAP_MS);
}

static uint8_t motor_home_check_driver(void)
{
    uint16_t f = motor_read_faults_to(MOTOR_HOME_RX_TIMEOUT_MS, 1U);
    if ((s_home_limit != 0U) && (s_home_stage <= MOTOR_HOME_STAGE_SEEK) &&
        ((s_home_faults & MOTOR_FLT_FAIL_MASK) == 0U) && ((f & MOTOR_FLT_ZERO_BAD) == 0U)) {
        return 0U;  /* 查询被触限抢占，停稳后再完整检查 */
    }
    s_home_faults = f;
    if ((f & MOTOR_FLT_FAIL_MASK) != 0U) {
        motor_home_fail_return(MOTOR_HOME_ERR_DRIVER);
        return 0U;
    }
    return 1U;
}

/* 与输入脉冲采用同一静止容差。Emm 的单圈编码器读数可能跨 0/65535。 */
#define MOTOR_STILL_PULSES 2U
static uint8_t motor_feedback_still(int32_t now, int32_t previous)
{
#if (MOTOR_POS_MODE == MOTOR_POS_MODE_ENCODER)
    uint32_t diff = (uint16_t)((uint16_t)now - (uint16_t)previous);
    if (diff > 32768U) {
        diff = 65536U - diff;
    }
    return (diff <= ((MOTOR_STILL_PULSES * 65536U + MOTOR_PULSES_PER_REV - 1U)
                     / MOTOR_PULSES_PER_REV)) ? 1U : 0U;
#else
    return (((int64_t)now - previous <= MOTOR_STILL_PULSES) &&
            ((int64_t)previous - now <= MOTOR_STILL_PULSES)) ? 1U : 0U;
#endif
}

/* 两种停车都要求连续三组 35/32/36 静止。仅坐标停车传入 detail 并校验零点窗口。 */
static uint8_t motor_confirm_still(int32_t base, uint8_t *detail)
{
    uint8_t still = 0U;
    uint8_t extra_stops = 0U;
    int32_t last = 0, last_feedback = 0;
    int32_t pos, feedback;

    for (;;) {
        int16_t rpm = motor_read_speed_rpm(MOTOR_HOME_RX_TIMEOUT_MS);
        pos = (rpm == 0) ? motor_read_input_pulses(MOTOR_HOME_RX_TIMEOUT_MS) : MOTOR_ERR_TIMEOUT;
        if ((detail != NULL) && (pos != MOTOR_ERR_TIMEOUT) &&
            (((int64_t)pos - base > LC_ZERO_TOL_PULSE) ||
             ((int64_t)base - pos > LC_ZERO_TOL_PULSE))) {
            if (motor_home_poll()) {
                *detail = LC_RETURN_POS_DRIFT;
                motor_home_fail_return(MOTOR_HOME_ERR_NOSTOP);
            }
            return 0U;
        }
        feedback = (pos != MOTOR_ERR_TIMEOUT) ? motor_read_position_raw(MOTOR_HOME_RX_TIMEOUT_MS)
                                               : MOTOR_ERR_TIMEOUT;
        if (!motor_home_poll()) {
            return 0U;
        }
        if ((feedback == MOTOR_ERR_TIMEOUT) ||
            ((still != 0U) && (((int64_t)pos - last > MOTOR_STILL_PULSES) ||
                              ((int64_t)last - pos > MOTOR_STILL_PULSES) ||
                              !motor_feedback_still(feedback, last_feedback)))) {
            still = 0U;
            if (detail != NULL) {
                /* 保留最后一组失败原因，截止时间打断的查询不能覆盖它。 */
                *detail = (rpm == INT16_MIN) ? LC_RETURN_SPEED_INVALID :
                          (rpm != 0) ? LC_RETURN_SPEED_NONZERO : LC_RETURN_FEEDBACK_INVALID;
            }
            if (extra_stops < 3U) {
                motor_stop();
                extra_stops++;
            }
        } else {
            last = pos;
            last_feedback = feedback;
            if (++still >= 3U) {
                return 1U;
            }
        }
        if (!motor_home_wait(15U)) {
            return 0U;
        }
    }
}

/* 轮间坐标停车不清零。保持 SEEK 以便在等待、收帧和检查保护时随时抢停。
 * 迟到触限必须重新走完整的触限收尾，不能沿用之前的静止样本。 */
uint8_t motor_verify_return_stop(int32_t base, uint8_t *detail)
{
    uint8_t cause = LC_RETURN_FEEDBACK_INVALID;
    uint8_t ok = 0U;
    *detail = 0U;
    if ((s_home_active != 0U) || (s_home_stage != MOTOR_HOME_STAGE_SEEK) ||
        (s_stop_queued == 0U)) {
        motor_home_fail_return(MOTOR_HOME_ERR_TX);
        return 0U;
    }
    s_home_active = 1U;
    s_return_confirm = 1U;
    s_stop_start = SysTick_GetTick();
    if (motor_home_wait(LC_RETURN_SETTLE_MS) && motor_confirm_still(base, &cause)) {
        cause = 0U;  /* 已连续停稳，后续驱动检查超时不可沿用之前的瞬时异常。 */
        if (motor_home_check_driver()) {
            ok = motor_home_gap();
        }
    }
    s_return_confirm = 0U;
    s_home_active = 0U;
    if (s_home_err != MOTOR_HOME_ERR_NONE) {
        if (s_home_err == MOTOR_HOME_ERR_NOSTOP) {
            *detail = cause;
        }
        return 0U;
    }
    if (s_home_limit != 0U) {
        return motor_limit_finish();
    }
    return ok;
}

static void motor_home_finish(void)
{
    int32_t pos;
    s_home_stage = MOTOR_HOME_STAGE_STOP;
    s_stop_start = SysTick_GetTick();
    if (!motor_confirm_still(0, NULL)) {
        return;
    }
    s_home_stage = MOTOR_HOME_STAGE_LIMIT;
    if (!motor_home_wait(15U)) {
        return;
    }
    s_home_stage = MOTOR_HOME_STAGE_VERIFY;
    if (!motor_home_check_driver() || !motor_home_gap()) {
        return;
    }
    s_home_stage = MOTOR_HOME_STAGE_ZERO;
    motor_zero_pos();
    if (!motor_home_wait(50U)) {
        return;
    }
    pos = motor_read_input_pulses(MOTOR_RX_TIMEOUT_MS);
    if ((pos < -MOTOR_HOME_ZERO_TOL_PULSE) || (pos > MOTOR_HOME_ZERO_TOL_PULSE)) {
        motor_home_fail_return(MOTOR_HOME_ERR_POS);
    }
    (void)motor_home_wait(0U);
}

static void motor_home_seek(uint16_t rpm, uint32_t timeout_ms)
{
    uint32_t t0, t_fault, t_chk, t_move;
    int32_t start_pos;

    if (!motor_home_wait(0U) || !motor_home_check_driver()) {
        return;
    }
    start_pos = motor_read_input_pulses(MOTOR_HOME_RX_TIMEOUT_MS);
    if (!motor_home_poll()) {
        return;
    }
    if (start_pos == MOTOR_ERR_TIMEOUT) {
        motor_home_fail_return(MOTOR_HOME_ERR_POS);
        return;
    }
    if (!motor_home_gap()) {           /* 读位置之后、发 F6 之前复查限位和停止 */
        return;
    }
    s_home_stage = MOTOR_HOME_STAGE_SEEK;
    motor_speed(1, rpm, MOTOR_LIMIT_ACC);
    t0 = SysTick_GetTick();
    t_fault = t_chk = t_move = t0;

    while (motor_home_wait(1U)) {
        uint32_t now = SysTick_GetTick();
        if ((now - t0) >= timeout_ms) {
            motor_home_fail_return(MOTOR_HOME_ERR_TIMEOUT);
            return;
        }
        if ((now - t_fault) >= 1000U) {
            t_fault = now;
            if (!motor_home_check_driver()) {
                return;
            }
        }
        if ((now - t_chk) >= 100U) {
            int32_t pos = motor_read_input_pulses(MOTOR_HOME_RX_TIMEOUT_MS);
            t_chk = now;
            if (!motor_home_poll()) {
                return;
            }
            if (pos == MOTOR_ERR_TIMEOUT) {
                motor_home_fail_return(MOTOR_HOME_ERR_POS);
                return;
            }
            if (((int64_t)pos - start_pos > MOTOR_NO_MOVE_TOL_PULSE) ||
                ((int64_t)start_pos - pos > MOTOR_NO_MOVE_TOL_PULSE)) {
                start_pos = pos;
                t_move = now;
            } else if ((now - t_move) >= MOTOR_NO_MOVE_MS) {
                motor_home_fail_return(MOTOR_HOME_ERR_NOMOVE);
                return;
            }
        }
    }
}

/* rpm=0 表示位置回程已经触限且由调用方立即发过 FE。 */
static uint8_t motor_limit_home_run(uint16_t rpm, uint32_t timeout_ms)
{
    if (s_home_active != 0U) {
        return 0U;
    }
    s_home_active = 1U;
    motor_home_reset(MOTOR_HOME_STAGE_PRECHECK);
    if (rpm == 0U) {
        s_home_limit = 1U;
        s_limit_held = 1U;
        s_home_stage = MOTOR_HOME_STAGE_STOP;
        if (s_stop_queued == 0U) {
            motor_home_fail_return(MOTOR_HOME_ERR_TX);
        }
    } else {
        motor_home_seek(rpm, timeout_ms);
    }
    if ((s_home_err == MOTOR_HOME_ERR_NONE) && (s_home_limit != 0U)) {
        motor_home_finish();
    }
    if (s_home_err != MOTOR_HOME_ERR_NONE) {
        uint32_t t0 = SysTick_GetTick();
        motor_stop();
        /* 失败路径也要给 FE 发完的机会。队列满时只补停，不再发运动命令。 */
        while ((SysTick_GetTick() - t0) < MOTOR_HOME_TX_TIMEOUT_MS) {
            if ((s_stop_queued != 0U) && (uart_tx_empty(MOTOR_UART_IDX) != 0U)) {
                break;
            }
            motor_home_service();
            DDL_DelayMS(1U);
            if (s_stop_queued == 0U) {
                motor_stop();
            }
        }
        t0 = SysTick_GetTick();
        while ((SysTick_GetTick() - t0) < MOTOR_HOME_FRAME_GAP_MS) {
            motor_home_service();
            DDL_DelayMS(1U);
        }
    }
    s_home_active = 0U;
    return (s_home_err == MOTOR_HOME_ERR_NONE) ? 1U : 0U;
}

uint8_t motor_limit_finish(void)
{
    return motor_limit_home_run(0U, 0U);
}

uint8_t motor_limit_home(void)
{
    return motor_limit_home_run(MOTOR_LIMIT_SPEED, MOTOR_LIMIT_TIMEOUT_MS);
}

uint8_t motor_limit_home_slow(void)
{
    return motor_limit_home_run(MOTOR_SLOW_HOME_RPM, MOTOR_SLOW_HOME_TIMEOUT_MS);
}

/* 仅由工位业务在已核验的正向 FD 入队后调用。回零/回程不经过此分支。 */
void motor_limit_begin_departure(uint8_t slot)
{
    s_limit_held = 1U;
    s_depart_start = SysTick_GetTick();
    s_release_start = UINT16_MAX;
    s_depart_misses = 0U;
    s_departure = (motor_departure_t){
        .slot = slot, .status = MOTOR_DEPART_ACTIVE,
        .first_ms = UINT16_MAX, .stable_ms = UINT16_MAX, .delta = MOTOR_ERR_TIMEOUT
    };
}

const motor_departure_t *motor_limit_last_departure(void) { return &s_departure; }
uint8_t motor_limit_departing(void) { return s_departure.status == MOTOR_DEPART_ACTIVE; }
uint8_t motor_limit_bounced(void) { return s_departure.bounced; }

static void motor_departure_fail(uint8_t reason, uint8_t hit)
{
    s_departure.status = reason;
    motor_stop();
    s_limit_hit = MOTOR_LIMIT_NOT_RELEASED;
    s_limit_held = hit;
}

/* 在收完 32 后、复查 PB4 前记录。即使读取期间已到消抖时刻也要检查反向异常。 */
void motor_limit_note_position(int32_t start, int32_t position)
{
    int64_t delta;
    if (!motor_limit_departing()) {
        return;
    }
    if (position == MOTOR_ERR_TIMEOUT) {
        if (++s_depart_misses >= 2U) {
            motor_departure_fail(MOTOR_DEPART_NO_POSITION, motor_limit_active());
        }
        return;
    }
    s_depart_misses = 0U;
    delta = (int64_t)position - start;
    s_departure.delta = ((delta > INT32_MAX) || (delta <= INT32_MIN))
                        ? MOTOR_ERR_TIMEOUT : (int32_t)delta;
    if (delta < -MOTOR_LIMIT_REVERSE_PULSE) {
        motor_departure_fail(MOTOR_DEPART_REVERSE, motor_limit_active());
    } else if (delta > INT32_MAX) {
        motor_departure_fail(MOTOR_DEPART_DISTANCE, motor_limit_active());
    }
    /* 正向阈值与反跳使用紧接着的 motor_limit_task 中同一次 PB4 采样。 */
}

/* 300ms 限制的是连续高电平的起点。到期时只允许完成已经开始的 10ms 消抖，
 * 不能靠反跳反复延长窗口。离开后任何新的低沿仍立即停车。 */
void motor_limit_task(void)
{
    uint8_t hit = motor_limit_active();
    if (motor_limit_departing()) {
        uint32_t elapsed = SysTick_GetTick() - s_depart_start;
        if (hit != 0U) {
            uint8_t rehit = (s_release_start != UINT16_MAX) &&
                            ((elapsed - s_release_start) >= MOTOR_LIMIT_RELEASE_MS);
            if (s_release_start != UINT16_MAX) {
                s_departure.bounced = 1U;
                s_release_start = UINT16_MAX;
            }
            /* 即使 32 采样当时 PB4 为高，消抖中重新闭合也要立即复核距离。 */
            if (s_departure.delta > MOTOR_LIMIT_DEPART_PULSE) {
                motor_departure_fail(MOTOR_DEPART_DISTANCE, hit);
            } else if (elapsed >= MOTOR_LIMIT_DEPART_MAX_MS) {
                motor_departure_fail(MOTOR_DEPART_TIMEOUT, hit);
            } else if (rehit) {
                /* 收帧可能跨过消抖截止点。再次采到低时保守停车，不重开窗口。 */
                motor_stop();
                s_limit_hit = MOTOR_LIMIT_HIT;
                s_limit_held = hit;
            }
            return;
        }
        if ((elapsed > MOTOR_LIMIT_DEPART_MAX_MS + MOTOR_LIMIT_RELEASE_MS) ||
            ((s_release_start == UINT16_MAX) && (elapsed > MOTOR_LIMIT_DEPART_MAX_MS))) {
            motor_departure_fail(MOTOR_DEPART_TIMEOUT, hit);
            return;
        }
        if (s_release_start == UINT16_MAX) {
            s_release_start = (uint16_t)elapsed;
            if (s_departure.first_ms == UINT16_MAX) {
                s_departure.first_ms = s_release_start;
            }
        } else if ((elapsed - s_release_start) >= MOTOR_LIMIT_RELEASE_MS) {
            s_departure.stable_ms = (uint16_t)elapsed;
            s_departure.status = MOTOR_DEPART_RELEASED;
            s_limit_held = 0U;
        }
        return;
    }
    if ((hit != 0U) && (s_limit_held == 0U)) {
        motor_stop();
        if (s_limit_hit == 0U) {
            s_limit_hit = MOTOR_LIMIT_HIT;
        }
    }
    s_limit_held = hit;
}

uint8_t motor_limit_take_hit(void)
{
    uint8_t hit = s_limit_hit;
    s_limit_hit = 0U;
    return hit;
}

int32_t motor_mm_to_pulse(uint32_t mm)
{
    return (int32_t)(((uint64_t)mm * MOTOR_PULSES_PER_REV) / PULLEY_MM_PER_REV);
}


/* 去第 n 个工位(n 从 1 开始): 位置 = POS_FIRST_MM + (n-1)*POS_STEP_MM (mm) */
void motor_goto_point(uint8_t n)
{
    uint32_t mm;
    int32_t  pulse;

    if (n == 0U) {
        return;                          /* 0 无效 */
    }
    mm    = (uint32_t)POS_FIRST_MM + ((uint32_t)(n - 1U) * (uint32_t)POS_STEP_MM);
    pulse = motor_mm_to_pulse(mm);
    motor_move_abs(pulse, POS_RPM, POS_ACC);   /* 绝对位置(相对回零的0点) */
}



/* ================= 接收/读取 ================= */

/* 按功能码给出返回帧总长度(手册 5.5 节), 不靠找 0x6B 断帧 */
static uint8_t motor_reply_len(uint8_t code)
{
    switch (code) {
        case 0x24U: case 0x26U: case 0x27U:
        case 0x31U: case 0x39U: case 0x3CU:  return 5U;   /* 单参数 + 校验 */
        case 0x3AU: case 0x3BU: case 0x3DU:  return 4U;   /* 状态标志 */
        case 0x35U:                          return 6U;   /* 符号 + 2 字节转速 */
        case 0x1FU: case 0x20U:              return 7U;   /* 版本 / 相电阻电感 */
        case 0x32U: case 0x33U: case 0x34U:
        case 0x36U: case 0x37U:              return 8U;   /* 符号 + 4 字节值 */
        default:                             return 4U;   /* 02/12/E2/EE/9F */
    }
}

static uint8_t s_motor_reading = 0U;    /* 1=正在等应答, 阻止 rx_task 抢字节 */
static uint8_t s_actBuf[MOTOR_RX_FRAME_MAX];
static uint8_t motor_active_func_ok(uint8_t fn);
static void motor_record_reply(uint8_t fn, uint8_t st);

void motor_flush_rx(void)
{
    s_actLen = 0U;
    while (uart_recv_byte(MOTOR_UART_IDX) >= 0) {
    }
}

uint16_t motor_rx_available(void)
{
    return uart_rx_count(MOTOR_UART_IDX);
}


static uint8_t motor_read_frame(uint8_t code, uint8_t *buf, uint8_t len, uint32_t timeout_ms)
{
    uint32_t t0     = SysTick_GetTick();
    uint32_t idle   = 0U;
    uint8_t bounded = ((s_home_active != 0U) || (timeout_ms <= MOTOR_HOME_RX_TIMEOUT_MS));
    uint32_t budget = ((uint32_t)len * 4U) + 32U;   /* 硬预算: len=8 时最多处理 64 字节 */
    uint8_t  n = 0U;
    uint8_t  i;
    int16_t  c;

    /* FD 应答可能跨过 32 查询开始的时刻。只接续它的前缀，不能沿用旧坐标。 */
    if ((s_actLen > 0U) && (s_actLen < 4U) &&
        ((s_actLen == 1U) || (s_actBuf[1] == 0xFDU))) {
        for (n = 0U; n < s_actLen; n++) {
            buf[n] = s_actBuf[n];
        }
    }
    s_actLen = 0U;
    while (budget != 0U) {
        if ((s_home_active != 0U) && !motor_home_poll()) {
            return 0U;
        }
        if ((bounded != 0U) && ((SysTick_GetTick() - t0) >= timeout_ms)) {
            return 0U;                      /* 快慢回程查询都使用整帧时限 */
        }
        c = uart_recv_byte(MOTOR_UART_IDX);
        if (c < 0) {
            if (bounded != 0U) {
                /* 5ms 窗口用短轮询，避免一个忙等毫秒跨过整帧截止时间。 */
                DDL_DelayUS(100U);
                continue;
            }
            if (++idle > timeout_ms) {      /* 字节间断太久: 认为没有应答 */
                return 0U;
            }
            DDL_DelayMS(1);
            continue;
        }
        idle = 0U;
        budget--;

        if ((n == 0U) && ((uint8_t)c != s_motor_addr)) {
            continue;                        /* 不在帧头: 丢掉这个字节 */
        }
        if (n >= len) {                      /* 缓冲满还没对上: 左移 1 字节 */
            for (i = 1U; i < len; i++) {
                buf[i - 1U] = buf[i];
            }
            n = (uint8_t)(len - 1U);
        }
        buf[n++] = (uint8_t)c;
        if ((n == 4U) && (buf[0] == s_motor_addr) && (buf[3] == s_motor_chk) &&
            motor_active_func_ok(buf[1])) {
            /* 仅处理查询帧之前的完整主动帧，不能在位置数据中搜索 FD。 */
            motor_record_reply(buf[1], buf[2]);
            n = 0U;
            continue;
        }
        if (n < len) {
            continue;
        }
        if ((buf[0] == s_motor_addr) && (buf[1] == code) && (buf[len - 1U] == s_motor_chk)) {
            return 1U;                       /* 完整且校验通过 */
        }
        /* 校验不过: 只退 1 字节, 继续在同一窗口里找真正的帧头 */
        for (i = 1U; i < len; i++) {
            buf[i - 1U] = buf[i];
        }
        n = (uint8_t)(len - 1U);
    }
    return 0U;                               /* 预算用完还没对上: 放弃本次, 绝不在这里死等 */
}

/* 发查询 + 收应答; 成功返回帧长(数据在 buf[2..len-2]), 失败返回 0
 *
 * 自愈: 连续 MOTOR_RX_FAIL_REINIT 次收不到应答时, 判定 MCU 的 USART1 接收端锁死
 * 主动重新初始化一次串口, 然后立刻重试本次查询。
 */
static uint8_t motor_query(uint8_t code, uint8_t *buf, uint32_t timeout_ms)
{
    uint8_t len = motor_reply_len(code);
    uint8_t retry = 0U;

    if ((s_home_servicing != 0U) || (s_motor_reading != 0U)) {
        return 0U;
    }
    if ((s_home_active != 0U) && !motor_home_gap()) {
        return 0U;
    }
    if (len > MOTOR_RX_FRAME_MAX) {
        len = MOTOR_RX_FRAME_MAX;
    }

    for (retry = 0U; retry < 2U; retry++) {
        if ((s_home_active == 0U) && (code == 0x32U) && (timeout_ms <= MOTOR_HOME_RX_TIMEOUT_MS)) {
            motor_rx_task();                /* 先接收已到的 FD 应答，旧查询回复一律丢弃 */
        } else {
            motor_flush_rx();
        }
        s_motor_reading = 1U;
        motor_tx(s_motor_addr, code, NULL, 0U);
        if ((s_last_tx_ok != 0U) && (motor_read_frame(code, buf, len, timeout_ms) != 0U)) {
            s_motor_reading = 0U;
            s_rxFailCnt    = 0U;
            return len;                     /* 收到, 正常返回 */
        }
        s_motor_reading = 0U;

        if ((s_home_active != 0U) || (timeout_ms <= MOTOR_HOME_RX_TIMEOUT_MS)) {
            return 0U;                      /* 回零时不重置串口，避免截断刚发的 FE */
        }
        if (++s_rxFailCnt < MOTOR_RX_FAIL_REINIT) {
            return 0U;                      /* 偶发失败: 交给上层重试 */
        }

        /* 连续多次收不到: 重新初始化 USART1, 然后重试一次 */
        s_rxFailCnt = 0U;
        uart_driver_init();
        DDL_DelayMS(10U);
    }
    return 0U;
}

/* 符号 + 4 字节大端值 -> int32 (0x32/0x33/0x34/0x36/0x37 通用) */
static int32_t motor_parse_sign_u32(const uint8_t *b)
{
    uint32_t v = ((uint32_t)b[3] << 24) | ((uint32_t)b[4] << 16) |
                 ((uint32_t)b[5] << 8)  |  (uint32_t)b[6];

    if ((b[2] > 1U) || (v > INT32_MAX)) {
        return MOTOR_ERR_TIMEOUT;           /* 非法符号或超出有符号坐标范围 */
    }
    return (b[2] != 0U) ? -(int32_t)v : (int32_t)v;
}

/* 0x32 输入脉冲数: 3200 脉冲/圈, 与 motor_mm_to_pulse() 同一坐标系 */
int32_t motor_read_input_pulses(uint32_t timeout_ms)
{
    uint8_t b[MOTOR_RX_FRAME_MAX];

    if (motor_query(0x32U, b, timeout_ms) == 0U) { return MOTOR_ERR_TIMEOUT; }
    return motor_parse_sign_u32(b);
}

/* 0x36 实时位置 */
int32_t motor_read_position_raw(uint32_t timeout_ms)
{
    uint8_t b[MOTOR_RX_FRAME_MAX];

    if (motor_query(0x36U, b, timeout_ms) == 0U) { return MOTOR_ERR_TIMEOUT; }
    return motor_parse_sign_u32(b);
}

/* 0x33 电机目标位置 */
int32_t motor_read_target_raw(uint32_t timeout_ms)
{
    uint8_t b[MOTOR_RX_FRAME_MAX];

    if (motor_query(0x33U, b, timeout_ms) == 0U) { return MOTOR_ERR_TIMEOUT; }
    return motor_parse_sign_u32(b);
}

/* 0x37 位置误差 */
int32_t motor_read_pos_error_raw(uint32_t timeout_ms)
{
    uint8_t b[MOTOR_RX_FRAME_MAX];

    if (motor_query(0x37U, b, timeout_ms) == 0U) { return MOTOR_ERR_TIMEOUT; }
    return motor_parse_sign_u32(b);
}

/* 0x35 实时转速: Addr 35 符号 转速(2B) 6B (Emm 固件单位 RPM) */
int16_t motor_read_speed_rpm(uint32_t timeout_ms)
{
    uint8_t  b[MOTOR_RX_FRAME_MAX];
    uint16_t v;

    if (motor_query(0x35U, b, timeout_ms) == 0U) { return INT16_MIN; }
    v = (uint16_t)(((uint16_t)b[3] << 8) | (uint16_t)b[4]);
    if ((b[2] > 1U) || (v > INT16_MAX)) { return INT16_MIN; }
    return (int16_t)((b[2] != 0U) ? -(int16_t)v : (int16_t)v);
}

/* 0x31 线性化编码器值: Addr 31 值(2B) 6B, 0-65535 = 0-360° */
uint16_t motor_read_enc_raw(uint32_t timeout_ms)
{
    uint8_t b[MOTOR_RX_FRAME_MAX];

    if (motor_query(0x31U, b, timeout_ms) == 0U) { return 0xFFFFU; }
    return (uint16_t)(((uint16_t)b[2] << 8) | (uint16_t)b[3]);
}

/* 0x3A 电机状态标志 */
uint8_t motor_read_status(uint32_t timeout_ms)
{
    uint8_t b[MOTOR_RX_FRAME_MAX];

    if (motor_query(0x3AU, b, timeout_ms) == 0U) { return 0xFFU; }
    return b[2];
}

/* 0x3B 回零状态标志 */
uint8_t motor_read_home_status(uint32_t timeout_ms)
{
    uint8_t b[MOTOR_RX_FRAME_MAX];

    if (motor_query(0x3BU, b, timeout_ms) == 0U) { return 0xFFU; }
    return b[2];
}

/* 读驱动自身保护状态: 0x3A(电机状态) + 0x3B(回零状态) -> MOTOR_FLT_xxx
 * 驱动触发堵转/过流/过热会切输出(松轴)并锁存, 这期间运动指令被丢弃、0x0A 可能无效。
 * 任一状态读取失败置 MOTOR_FLT_READ，同时保留另一帧中已经确认的保护位。
 */
static uint16_t motor_read_faults_to(uint32_t timeout_ms, uint8_t tries)
{
    uint8_t  st   = 0xFFU;
    uint8_t  home = 0xFFU;
    uint8_t  i;
    uint16_t f = MOTOR_FLT_NONE;

    for (i = 0U; i < tries; i++) {
        st = motor_read_status(timeout_ms);
        if (st != 0xFFU) {
            break;
        }
    }
    if (st == 0xFFU) {
        f |= MOTOR_FLT_READ;
    } else {
        if ((st & (MOTOR_ST_CGP_TF | MOTOR_ST_CGI_TF)) != 0U) {
            f |= MOTOR_FLT_STALL;
        }
        if ((st & MOTOR_ST_OAC_TF) != 0U) {
            f |= MOTOR_FLT_PWR_LOST;       /* 该位可能是历史掉电 */
        }
        if ((st & MOTOR_ST_ENS_TF) == 0U) {
            f |= MOTOR_FLT_DISABLED;
        }
    }
    if ((s_home_active != 0U) && (s_home_servicing == 0U) &&
        (s_home_stage == MOTOR_HOME_STAGE_SEEK) && (s_home_limit == 0U) &&
        (s_home_err == MOTOR_HOME_ERR_NONE) && ((f & MOTOR_FLT_FAIL_MASK) != 0U)) {
        s_home_faults = f;
        motor_stop();                     /* 3A 已报故障，不能等 3B 超时才停 */
    }
    for (i = 0U; i < tries; i++) {
        home = motor_read_home_status(timeout_ms);
        if (home != 0xFFU) {
            break;
        }
    }
    if ((s_home_active != 0U) && (s_home_servicing == 0U)) {
        s_home_status = st;
        s_home_org = home;
    }
    if (home == 0xFFU) {
        f |= MOTOR_FLT_READ;
    } else {
        if ((home & MOTOR_ORG_OCP_TF) != 0U) {
            f |= MOTOR_FLT_OVERCURR;
        }
        if ((home & MOTOR_ORG_OTP_TF) != 0U) {
            f |= MOTOR_FLT_OVERTEMP;
        }
    }
    return f;
}

/* 非回零场景使用完整超时和重试。 */
uint16_t motor_read_faults(void)
{
    return motor_read_faults_to(MOTOR_RX_TIMEOUT_MS, 3U);
}

/* 0x39 驱动温度: Addr 39 符号 温度 6B */
uint8_t motor_read_temp_c(uint32_t timeout_ms)
{
    uint8_t b[MOTOR_RX_FRAME_MAX];

    if (motor_query(0x39U, b, timeout_ms) == 0U) { return 0xFFU; }
    return b[3];
}

/* 0x24 总线电压(mV) */
uint16_t motor_read_bus_volt_mv(uint32_t timeout_ms)
{
    uint8_t b[MOTOR_RX_FRAME_MAX];

    if (motor_query(0x24U, b, timeout_ms) == 0U) { return 0xFFFFU; }
    return (uint16_t)(((uint16_t)b[2] << 8) | (uint16_t)b[3]);
}

/* 0x26 总线电流(mA) */
uint16_t motor_read_bus_current_ma(uint32_t timeout_ms)
{
    uint8_t b[MOTOR_RX_FRAME_MAX];

    if (motor_query(0x26U, b, timeout_ms) == 0U) { return 0xFFFFU; }
    return (uint16_t)(((uint16_t)b[2] << 8) | (uint16_t)b[3]);
}

/* 0x27 相电流(mA) */
uint16_t motor_read_phase_current_ma(uint32_t timeout_ms)
{
    uint8_t b[MOTOR_RX_FRAME_MAX];

    if (motor_query(0x27U, b, timeout_ms) == 0U) { return 0xFFFFU; }
    return (uint16_t)(((uint16_t)b[2] << 8) | (uint16_t)b[3]);
}

/* 0x1F 固件/硬件版本: Addr 1F FW_Ver(2B) HW(2B) 6B */
uint8_t motor_read_version(motor_version_t *ver, uint32_t timeout_ms)
{
    uint8_t b[MOTOR_RX_FRAME_MAX];

    if ((ver == NULL) || (motor_query(0x1FU, b, timeout_ms) == 0U)) { return 0U; }
    ver->fw_ver    = (uint16_t)(((uint16_t)b[2] << 8) | (uint16_t)b[3]);
    ver->hw_series = (uint8_t)(b[4] >> 4);
    ver->hw_type   = (uint8_t)(b[4] & 0x0FU);
    ver->hw_ver    = b[5];
    return 1U;
}

/* 0x36 换算成 0.001°(按 MOTOR_POS_MODE 选择语义) */
int32_t motor_read_position_mdeg(uint32_t timeout_ms)
{
    int32_t raw = motor_read_position_raw(timeout_ms);

    if (raw == MOTOR_ERR_TIMEOUT) { return raw; }
#if (MOTOR_POS_MODE == MOTOR_POS_MODE_ENCODER)
    return (int32_t)(((int64_t)raw * 360000LL) / 65536LL);
#else
    return (int32_t)(((int64_t)raw * 360000LL) / (int64_t)MOTOR_PULSES_PER_REV);
#endif
}

/* 脉冲 -> 皮带行程(0.01mm): mm = pulse * 48 / 3200 */
int32_t motor_pulse_to_mm_x100(int32_t pulse)
{
    return (int32_t)(((int64_t)pulse * (int64_t)PULLEY_MM_PER_REV * 100LL) /
                     (int64_t)MOTOR_PULSES_PER_REV);
}

/* 轮询 Prf_TF 等待到位(可替代 motor_goto_point 里的固定延时) */
uint8_t motor_wait_arrived(uint32_t timeout_ms)
{
    uint32_t t = 0U;
    uint8_t  st;

    for (;;) {
        st = motor_read_status(MOTOR_RX_TIMEOUT_MS);
        if ((st != 0xFFU) && ((st & MOTOR_ST_PRF_TF) != 0U)) {
            return 1U;
        }
        if (t >= timeout_ms) {
            return 0U;
        }
        t += 5U;
        DDL_DelayMS(5);
    }
}


volatile uint16_t g_motor_done_cnt   = 0U;
volatile uint32_t g_motor_err_cnt    = 0U;
volatile uint8_t  g_motor_last_reply = 0U;

/* 主动/应答 4 字节帧的功能码白名单(只含本固件会下发的命令, 防止查询应答残留误判) */
static uint8_t motor_active_func_ok(uint8_t fn)
{
    switch (fn) {
        case 0x06U: case 0x08U: case 0x0AU: case 0x0EU: case 0x0FU:
        case 0x93U: case 0x9AU: case 0x9CU:
        case 0xF1U: case 0xF3U: case 0xF6U: case 0xFBU: case 0xFCU:
        case 0xFDU: case 0xFEU:
            return 1U;
        default:
            return 0U;
    }
}

static void motor_record_reply(uint8_t fn, uint8_t st)
{
    /* 其他命令的 ACK 和后续 9F 都不能冲掉本次 FD 的首次拒令。 */
    if ((fn == 0xFDU) && (s_fd_reply != 0xE2U) && (s_fd_reply != 0xEEU) &&
        ((st == 0x02U) || (st == 0x9FU) || (st == 0xE2U) || (st == 0xEEU))) {
        s_fd_reply = st;
    }
    if (st == 0x9FU) {
        if ((fn == 0xFBU) || (fn == 0xFDU) || (fn == 0x9AU)) {
            g_motor_last_reply = st;
            g_motor_done_cnt++;
        }
    } else if ((st == 0x02U) || ((st == 0x12U) && (fn == 0x9AU)) ||
               (st == 0xE2U) || (st == 0xEEU)) {
        g_motor_last_reply = st;
        if ((st == 0xE2U) || (st == 0xEEU)) {
            g_motor_err_cnt++;
        }
    }
}

void motor_rx_task(void)
{
    while ((s_motor_reading == 0U) && (motor_rx_available() > 0U)) {
        int16_t c = uart_recv_byte(MOTOR_UART_IDX);
        if (c < 0) {
            break;
        }
        s_actBuf[s_actLen++] = (uint8_t)c;
        while (s_actLen != 0U) {
            uint8_t drop = 1U;
            uint8_t i;
            if (s_actBuf[0] == s_motor_addr) {
                if (s_actLen < 2U) {
                    break;
                }
                /* 整帧丢弃迟到的查询应答，避免坐标字节恰好拼出 01 FD E2 6B。 */
                uint8_t len = motor_reply_len(s_actBuf[1]);
                if (s_actLen < len) {
                    break;
                }
                if (s_actBuf[len - 1U] == s_motor_chk) {
                    if (motor_active_func_ok(s_actBuf[1])) {
                        motor_record_reply(s_actBuf[1], s_actBuf[2]);
                    }
                    drop = len;
                }
            }
            s_actLen -= drop;
            for (i = 0U; i < s_actLen; i++) {
                s_actBuf[i] = s_actBuf[i + drop];
            }
        }
    }
}
