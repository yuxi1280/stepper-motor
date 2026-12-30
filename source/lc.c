#include "lc.h"
#include "can.h"
#include <string.h>
#include <stddef.h>

/* ================= 类型 ================= */
typedef struct {
    int32_t s[LC_SAMPLE_MAX];
    uint8_t pass[LC_SAMPLE_MAX];    /* 每个样本所属轮次, 同轮重复不重复计数 */
    uint8_t n;
} lc_slot_t;

typedef struct {
    int32_t pulse;
    int32_t pos_mm_x100;
    int32_t gap_mm_x100;
    uint8_t ok;                 /* 1=已确认(>=2个一致样本) */
} lc_point_t;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t count;
    int32_t  ref[LC_POINT_MAX];
    int32_t  comp[LC_POINT_MAX];   /* 每个凸点的补偿量(脉冲), 主动校准持久化 */
    int32_t  a;                    /* 整体偏移(脉冲) */
    int32_t  b_ppm;                /* 斜率(ppm) */
    uint8_t  decision;             /* LC_CHK_xxx 上次检查结论 */
    uint8_t  reserved[3];
    uint32_t crc32;
} lc_ref_t;

/* ================= 状态 ================= */
static lc_slot_t   s_slots[LC_SLOT_MAX];
static uint8_t     s_slot_cnt = 0U;
static lc_point_t  s_points[LC_POINT_MAX];
static uint8_t     s_count    = 0U;
static lc_result_t s_result   = LC_RESULT_NONE;
static int32_t     s_base_pulse = 0;
static int32_t     s_zero_pulse = 0;   /* 回零后读到的原点读数(扫描起点的判据) */
static uint8_t     s_pass_edges = 0U;  /* 本轮检出凸点的上升沿个数(诊断用) */

static lc_ref_t    s_ref;
static uint8_t     s_ref_valid = 0U;
static uint8_t     s_ref_tried = 0U;
static int32_t     s_comp[LC_POINT_MAX];
static lc_check_t  s_check;

/* 前置声明: lc_confirmed_count() 在槽位函数之前使用 */
static uint8_t lc_slot_eval(uint8_t i, int32_t *avg);
static int32_t lc_slot_value(uint8_t i);
static uint8_t lc_check_ref(const lc_ref_t *ref, lc_check_t *out);


/* ================= 小工具 ================= */
/* 已确认(>=2 个一致样本)的凸点数 */
static uint8_t lc_confirmed_count(void)
{
    uint8_t i, n = 0U;
    int32_t v;

    for (i = 0U; i < s_slot_cnt; i++) {
        if (lc_slot_eval(i, &v) != 0U) {
            n++;
        }
    }
    return n;
}

static int32_t lc_abs32(int32_t v)
{
    return (v < 0) ? -v : v;
}

static int32_t lc_pulse_to_mm_x100(int32_t pulse)
{
    return (int32_t)(((int64_t)pulse * (int64_t)LC_MM_PER_REV * 100LL) /
                     (int64_t)MOTOR_PULSES_PER_REV);
}

static uint32_t lc_crc32(const uint8_t *p, uint32_t len)
{
    uint32_t crc = 0xFFFFFFFFUL;
    uint32_t i, j;

    for (i = 0U; i < len; i++) {
        crc ^= p[i];
        for (j = 0U; j < 8U; j++) {
            crc = (crc >> 1) ^ (0xEDB88320UL & (0UL - (crc & 1UL)));
        }
    }
    return ~crc;
}

static uint8_t lc_read_pulse(int32_t *pulse, uint32_t timeout_ms, uint8_t retry)
{
    uint8_t i;
    int32_t v;

    for (i = 0U; i < retry; i++) {
        v = motor_read_input_pulses(timeout_ms);
        if (v != MOTOR_ERR_TIMEOUT) {
            *pulse = v;
            return 1U;
        }
        DDL_DelayMS(5U);
    }
    return 0U;
}

/* ================= 传感器 ================= */
void lc_init(void)
{
    stc_gpio_init_t stcGpioInit;

    (void)GPIO_StructInit(&stcGpioInit);
    stcGpioInit.u16PinDir  = PIN_DIR_IN;
    stcGpioInit.u16PullUp  = PIN_PU_ON;
    stcGpioInit.u16PinAttr = PIN_ATTR_DIGITAL;
    (void)GPIO_Init(LC_SENSOR_PORT, LC_SENSOR_PIN, &stcGpioInit);
}

static uint8_t lc_sensor_active(void)
{
#if (LC_SENSOR_ACTIVE_LOW != 0U)
    return (GPIO_ReadInputPins(LC_SENSOR_PORT, LC_SENSOR_PIN) == PIN_RESET) ? 1U : 0U;
#else
    return (GPIO_ReadInputPins(LC_SENSOR_PORT, LC_SENSOR_PIN) == PIN_SET) ? 1U : 0U;
#endif
}

/* ================= 上报 =================
 * 补偿量统一由 can_report_comp() 按协议 0x8A 上报(见 can.c / CANv3.txt)。
 * 旧的 A3~AF 私有帧与逐点/采样数据流已废弃, 凸点数据由设备本地保存。
 */
void lc_report_check_can(void)
{
    can_report_comp();
}

void lc_report_can(void)
{
    can_report_comp();
}

/* ================= 槽位 ================= */
static uint8_t lc_slot_eval(uint8_t i, int32_t *avg)
{
    const lc_slot_t *p = &s_slots[i];
    uint8_t a, b, cnt, best_cnt = 0U;
    int32_t sum, best_sum = 0;

    for (a = 0U; a < p->n; a++) {
        cnt = 0U;
        sum = 0;
        for (b = 0U; b < p->n; b++) {
            int32_t d = p->s[b] - p->s[a];
            if (d < 0) {
                d = -d;
            }
            if (d <= LC_AGREE_TOL_PULSE) {
                cnt++;
                sum += p->s[b];
            }
        }
        if (cnt > best_cnt) {
            best_cnt = cnt;
            best_sum = sum;
        }
    }
    if (best_cnt >= 2U) {
        *avg = best_sum / (int32_t)best_cnt;
        return 1U;
    }
    return 0U;
}

static int32_t lc_slot_value(uint8_t i)
{
    const lc_slot_t *p = &s_slots[i];
    int32_t v = 0;
    uint8_t k;

    if (lc_slot_eval(i, &v) != 0U) {
        return v;
    }
    if (p->n == 0U) {
        return 0;
    }
    for (k = 0U; k < p->n; k++) {
        v += p->s[k];
    }
    return v / (int32_t)p->n;
}

static void lc_slot_add(int32_t pulse, uint8_t pass)
{
    uint8_t i, best = 0xFFU;
    int32_t d, best_d = LC_MATCH_TOL_PULSE;

    for (i = 0U; i < s_slot_cnt; i++) {
        d = lc_abs32(pulse - lc_slot_value(i));
        if (d < best_d) {
            best_d = d;
            best   = i;
        }
    }
    if (best == 0xFFU) {
        if (s_slot_cnt >= LC_SLOT_MAX) {
            return;
        }
        best = s_slot_cnt++;
        s_slots[best].n = 0U;
    }

    /* 同一轮次同一个凸点最多贡献一个样本 */
    for (i = 0U; i < s_slots[best].n; i++) {
        if (s_slots[best].pass[i] == pass) {
            return;
        }
    }

    if (s_slots[best].n < LC_SAMPLE_MAX) {
        s_slots[best].s[s_slots[best].n]    = pulse;
        s_slots[best].pass[s_slots[best].n] = pass;
        s_slots[best].n++;
    } else {
        for (i = 1U; i < LC_SAMPLE_MAX; i++) {
            s_slots[best].s[i - 1U]    = s_slots[best].s[i];
            s_slots[best].pass[i - 1U] = s_slots[best].pass[i];
        }
        s_slots[best].s[LC_SAMPLE_MAX - 1U]    = pulse;
        s_slots[best].pass[LC_SAMPLE_MAX - 1U] = pass;
    }
}

/* ================= 运动 ================= */
/* 等上一条位置查询与 FD 之间的帧间隔，发车前再处理一次待收的停止请求。 */
static uint8_t lc_move_ready(void)
{
    uint32_t start = SysTick_GetTick();
    for (;;) {
        app_service();
        if (app_abort_active() != 0U) {
            return 0U;
        }
        if ((SysTick_GetTick() - start) >= MOTOR_HOME_FRAME_GAP_MS) {
            return 1U;
        }
        DDL_DelayMS(1U);
    }
}

/* 运动中每次读位置都要有硬时限。回程只下发一次 FD，失败后只停车。 */
static uint8_t lc_return_fail_detail(uint8_t err, uint8_t result, uint8_t detail)
{
    motor_stop();
    motor_home_fail_return(err);
    can_report_event(CAN_EV_RETURN0, result, detail);
    return 0U;
}

static uint8_t lc_return_fail(uint8_t err, uint8_t result)
{
    return lc_return_fail_detail(err, result, 0U);
}

static uint8_t lc_return_limit_result(uint8_t ok)
{
    if (ok == 0U) {
        /* 0x89 保留底层首因，0x88 区分触限收尾与坐标复核失败。 */
        return lc_return_fail_detail(MOTOR_HOME_ERR_LIMIT, 3U, LC_RETURN_LIMIT_FAIL);
    }
    s_base_pulse = 0;
    s_zero_pulse = 0;
    can_report_event(CAN_EV_RETURN0, 2U, 0U);
    return 1U;
}

static uint8_t lc_return_limit(void)
{
    motor_stop();
    return lc_return_limit_result(motor_limit_finish());
}

/* 轮间按相对位置退回起点。PB4 不跟随位置查询降频，触发立即发 FE。 */
static uint8_t lc_return_zero(void)
{
    uint32_t start = 0U, last_read = 0U, last_move = 0U;
    int32_t last_pos = 0;
    uint8_t moving = 0U;

    motor_home_begin_return();
    can_report_event(CAN_EV_RETURN0, 0U, 0U);
    for (;;) {
        uint32_t now;
        int32_t pos;
        int64_t delta;

        if (motor_limit_is_active() != 0U) {
            return lc_return_limit();
        }
        app_service();
        if (app_abort_active() != 0U) {
            return lc_return_fail(MOTOR_HOME_ERR_ABORT, 3U);
        }
        if (motor_limit_is_active() != 0U) {
            return lc_return_limit();
        }
        now = SysTick_GetTick();
        if ((moving != 0U) && ((now - start) >= LC_RETURN_TIMEOUT_MS)) {
            return lc_return_fail(MOTOR_HOME_ERR_TIMEOUT, 3U);
        }
        if ((moving != 0U) && ((now - last_read) < LC_RETURN_POS_MS)) {
            DDL_DelayMS(1U);
            continue;
        }

        pos = motor_read_input_pulses(MOTOR_HOME_RX_TIMEOUT_MS);
        if (motor_limit_is_active() != 0U) {
            return lc_return_limit();
        }
        app_service();
        if (app_abort_active() != 0U) {
            return lc_return_fail(MOTOR_HOME_ERR_ABORT, 3U);
        }
        if (motor_limit_is_active() != 0U) {
            return lc_return_limit();
        }
        if (pos == MOTOR_ERR_TIMEOUT) {
            return lc_return_fail(MOTOR_HOME_ERR_POS, 4U);
        }
        last_read = SysTick_GetTick();
        delta = (int64_t)pos - s_base_pulse;
        if ((delta < -LC_ZERO_TOL_PULSE) || (delta > LC_SCAN_MAX_PULSE)) {
            return lc_return_fail(MOTOR_HOME_ERR_POS, 5U);
        }
        if (delta <= LC_ZERO_TOL_PULSE) {
            uint8_t detail, ok;
            motor_stop();
            if (motor_last_tx_ok() == 0U) {
                return lc_return_fail(MOTOR_HOME_ERR_TX, 3U);
            }
            ok = motor_verify_return_stop(s_base_pulse, &detail);
            if (motor_home_last_limit() != 0U) {
                return lc_return_limit_result(ok);
            }
            if (ok == 0U) {
                return lc_return_fail_detail(motor_home_last_error(), 3U, detail);
            }
            can_report_event(CAN_EV_RETURN0, 1U, 0U);
            return 1U;
        }
        if (moving == 0U) {
            if (lc_move_ready() == 0U) {
                return lc_return_fail(MOTOR_HOME_ERR_ABORT, 3U);
            }
            if (motor_limit_is_active() != 0U) {
                return lc_return_limit();
            }
            motor_move(1, (uint32_t)delta, LC_RETURN_RPM, LC_SCAN_ACC, MOTOR_MODE_REL_CUR, 0U);
            if (motor_last_tx_ok() == 0U) {
                return lc_return_fail(MOTOR_HOME_ERR_TX, 3U);
            }
            moving = 1U;
            start = last_move = last_read = SysTick_GetTick();
            last_pos = pos;
        } else if (((int64_t)last_pos - pos) > LC_NO_MOVE_TOL_PULSE) {
            last_pos = pos;
            last_move = last_read;
        } else if (((int64_t)pos - last_pos) > LC_NO_MOVE_TOL_PULSE) {
            return lc_return_fail(MOTOR_HOME_ERR_POS, 5U);
        } else if ((last_read - last_move) >= LC_RETURN_NO_MOVE_MS) {
            return lc_return_fail(MOTOR_HOME_ERR_NOMOVE, 6U);
        }
    }
}

static lc_result_t lc_pass_fail(lc_result_t reason, uint8_t result)
{
    motor_stop();
    can_report_event(CAN_EV_PASS_DONE, result, s_pass_edges);
    return reason;
}

static lc_result_t lc_scan_pass(uint8_t pass)
{
    uint32_t start, last_check, last_move;
    int32_t last_pos;
    uint16_t done_ref;
    uint8_t last_act;

    s_pass_edges = 0U;
    last_act = lc_sensor_active();
    can_report_event(CAN_EV_PASS_START, last_act, pass);

    /* 只检查使能和保护，绝不在标定中清保护、恢复扭矩或补发运动。 */
    app_service();
    if (app_abort_active() != 0U) {
        return lc_pass_fail(LC_RESULT_TIMEOUT, 0xFFU);
    }
    if ((motor_read_faults() & MOTOR_FLT_FAIL_MASK) != 0U) {
        return lc_pass_fail(LC_RESULT_POS_ERR, 0xFFU);
    }
    last_pos = motor_read_input_pulses(LC_POS_TIMEOUT_MS);
    if ((last_pos == MOTOR_ERR_TIMEOUT) ||
        (((int64_t)last_pos - s_base_pulse) > LC_ZERO_TOL_PULSE) ||
        (((int64_t)s_base_pulse - last_pos) > LC_ZERO_TOL_PULSE)) {
        return lc_pass_fail(LC_RESULT_POS_ERR, 0xFFU);
    }
    if (lc_move_ready() == 0U) {
        return lc_pass_fail(LC_RESULT_TIMEOUT, 0xFFU);
    }
    done_ref = g_motor_done_cnt;
    motor_move(0, (uint32_t)LC_TARGET_PULSE, LC_SCAN_RPM, LC_SCAN_ACC, MOTOR_MODE_REL_CUR, 0U);
    if (motor_last_tx_ok() == 0U) {
        return lc_pass_fail(LC_RESULT_POS_ERR, 0xFFU);
    }
    start = last_check = last_move = SysTick_GetTick();

    for (;;) {
        uint32_t now;
        int32_t raw;
        int64_t delta;
        uint8_t act;
        uint8_t edge = 0U;

        app_service();
        if (app_abort_active() != 0U) {
            return lc_pass_fail(LC_RESULT_TIMEOUT, 0xFFU);
        }
        DDL_DelayMS(LC_POLL_MS);
        act = lc_sensor_active();
        if ((last_act == 0U) && (act != 0U)) {
            DDL_DelayMS(LC_EDGE_DEBOUNCE_MS);
            act = lc_sensor_active();
            if (act != 0U) {
                s_pass_edges++;
                edge = 1U;
            }
        }
        last_act = act;
        now = SysTick_GetTick();
        if ((now - start) >= LC_PASS_TIMEOUT_MS) {
            return lc_pass_fail(LC_RESULT_TIMEOUT, 0xFFU);
        }
        /* 9F 只触发位置复核。与凸点采样、定时查询合并，先检查超程。 */
        if ((edge == 0U) && (done_ref == g_motor_done_cnt) &&
            ((now - last_check) < LC_POS_CHECK_MS)) {
            continue;
        }
        done_ref = g_motor_done_cnt;
        last_check = now;
        raw = motor_read_input_pulses(MOTOR_HOME_RX_TIMEOUT_MS);
        if (raw == MOTOR_ERR_TIMEOUT) {
            return lc_pass_fail(LC_RESULT_POS_ERR, 0xFFU);
        }
        delta = (int64_t)raw - s_base_pulse;
        if ((delta > LC_SCAN_MAX_PULSE) || (delta < -LC_ZERO_TOL_PULSE)) {
            return lc_pass_fail(LC_RESULT_POS_ERR, 0xFEU);
        }
        if (edge != 0U) {
            lc_slot_add((int32_t)delta, pass);
        }
        if (delta >= (LC_TARGET_PULSE - LC_ARRIVE_TOL_PULSE)) {
            break;
        }
        if (((int64_t)raw - last_pos) > LC_NO_MOVE_TOL_PULSE) {
            last_pos = raw;
            last_move = now;
        } else if ((now - last_move) >= LC_SCAN_NO_MOVE_MS) {
            return lc_pass_fail(LC_RESULT_TIMEOUT, 0xFFU);
        }
    }

    motor_stop();
    if ((motor_last_tx_ok() == 0U) || (can_serial_recover() == 0U)) {
        return lc_pass_fail(LC_RESULT_POS_ERR, 0xFFU);
    }
    if (app_abort_active() != 0U) {
        return lc_pass_fail(LC_RESULT_TIMEOUT, 0xFFU);
    }
    can_report_event(CAN_EV_PASS_DONE, lc_confirmed_count(), s_pass_edges);
    return LC_RESULT_NONE;  /* 本轮结束，确认点数由 lc_scan_all 判断 */
}

/* ================= 汇总点位 ================= */
/* 按位置升序排列下标数组(插入排序, 最多 12 个) */
static void lc_sort_idx(uint8_t *idx, uint8_t n)
{
    uint8_t i, j, cur;
    int32_t kv;

    for (i = 1U; i < n; i++) {
        cur = idx[i];
        kv  = lc_slot_value(cur);
        j   = i;
        while ((j > 0U) && (lc_slot_value(idx[j - 1U]) > kv)) {
            idx[j] = idx[j - 1U];
            j--;
        }
        idx[j] = cur;
    }
}

/* 追加一个点(带与上一点的间距) */
static void lc_point_store(int32_t pulse, uint8_t ok)
{
    if (s_count >= LC_POINT_MAX) {
        return;
    }
    s_points[s_count].pulse       = pulse;
    s_points[s_count].pos_mm_x100 = lc_pulse_to_mm_x100(pulse);
    s_points[s_count].ok          = ok;
    if (s_count == 0U) {
        s_points[0].gap_mm_x100 = s_points[0].pos_mm_x100;
    } else {
        s_points[s_count].gap_mm_x100 =
            s_points[s_count].pos_mm_x100 - s_points[s_count - 1U].pos_mm_x100;
    }
    s_count++;
}

/* 已确认(>=2 个一致样本)的凸点优先占满 10 个参考位, 不足才用未确认的补。 */
static void lc_build_points(void)
{
    uint8_t conf[LC_SLOT_MAX];
    uint8_t rest[LC_SLOT_MAX];
    uint8_t nc = 0U, nr = 0U, i;
    int32_t v;

    for (i = 0U; i < s_slot_cnt; i++) {
        if (lc_slot_eval(i, &v) != 0U) {
            conf[nc++] = i;
        } else {
            rest[nr++] = i;
        }
    }
    lc_sort_idx(conf, nc);
    lc_sort_idx(rest, nr);

    s_count = 0U;
    for (i = 0U; (i < nc) && (s_count < LC_POINT_MAX); i++) {
        (void)lc_slot_eval(conf[i], &v);
        lc_point_store(v, 1U);
    }
    for (i = 0U; (i < nr) && (s_count < LC_POINT_MAX); i++) {
        lc_point_store(lc_slot_value(rest[i]), 0U);
    }
}

/* ================= 参考位(Flash) ================= */
static uint8_t lc_ref_load(void)
{
    uint8_t i;

    memcpy(&s_ref, (const void *)LC_REF_ADDR, sizeof(s_ref));
    s_ref_tried = 1U;
    s_ref_valid = 0U;

    if (s_ref.magic != LC_REF_MAGIC) {
        return 0U;
    }
    if (s_ref.version != LC_REF_VERSION) {
        return 0U;
    }
    if ((s_ref.count < LC_MIN_VALID) || (s_ref.count > LC_POINT_MAX)) {
        return 0U;
    }
    if (lc_crc32((const uint8_t *)&s_ref, (uint32_t)offsetof(lc_ref_t, crc32)) != s_ref.crc32) {
        return 0U;
    }
    s_ref_valid = 1U;

    /* 恢复补偿量与检查结论(主动校准持久化的, 上电即生效) */
    for (i = 0U; i < LC_POINT_MAX; i++) {
        s_comp[i] = s_ref.comp[i];
    }
    s_check.a         = s_ref.a;
    s_check.b_ppm     = s_ref.b_ppm;
    s_check.decision  = s_ref.decision;
    s_check.max_r     = 0;
    s_check.valid_cnt = s_ref.count;
    return 1U;
}

/* 强制重新加载(忽略缓存标志): 急停/校准失败后恢复 Flash 里的旧数据 */
uint8_t lc_ref_reload(void)
{
    s_ref_tried = 0U;
    return lc_ref_load();
}

static uint8_t lc_ref_ensure(void)
{
    if (s_ref_tried == 0U) {
        (void)lc_ref_load();
    }
    return s_ref_valid;
}

uint8_t lc_ref_save(void)
{
    lc_ref_t r;
    uint8_t buf[sizeof(lc_ref_t)];
    uint32_t primask;
    int32_t ret;
    uint8_t i;
    uint8_t n = 0U;

    if ((s_count < LC_MIN_VALID) || (s_result != LC_RESULT_ALL)) {
        return 0U;
    }
    memset(&r, 0, sizeof(r));              /* 结构已扩展, 先整体清零 */
    /* lc_build_points() 已把"已确认"的点排在前面, 只存这些 */
    for (i = 0U; (i < s_count) && (i < LC_POINT_MAX); i++) {
        if (s_points[i].ok == 0U) {
            break;
        }
        r.ref[n] = s_points[i].pulse;
        n++;
    }
    if (n < LC_MIN_VALID) {
        return 0U;
    }

    r.magic    = LC_REF_MAGIC;
    r.version  = LC_REF_VERSION;
    r.count    = n;
    r.a        = 0;                        /* 新标定: 补偿清零 */
    r.b_ppm    = 0;
    r.decision = LC_CHK_OK;
    r.crc32    = lc_crc32((const uint8_t *)&r, (uint32_t)offsetof(lc_ref_t, crc32));
    memcpy(buf, &r, sizeof(r));

    primask = __get_PRIMASK();
    __disable_irq();
    EFM_REG_Unlock();
    EFM_FWMC_Cmd(ENABLE);                 /* 打开 FWMC 写模式 */
    ret = EFM_SectorErase(LC_REF_ADDR);
    if (ret == LL_OK) {
        ret = EFM_Program(LC_REF_ADDR, buf, (uint32_t)sizeof(buf));
    }
    EFM_FWMC_Cmd(DISABLE);                /* 关闭 */
    EFM_REG_Lock();
    __set_PRIMASK(primask);


    if (ret != LL_OK) {
        return 0U;
    }

    s_ref_valid = 0U;
    return lc_ref_load();                  /* 重载: 恢复(清零后的)补偿与结论 */
}

/* 主动校准后: 只更新补偿量与检查结论, 不覆盖参考位。
 * Flash 是整扇区擦写, 所以把参考位原样写回 + 新的补偿量一起落盘。
 */
uint8_t lc_comp_persist(void)
{
    lc_ref_t r;
    uint8_t buf[sizeof(lc_ref_t)];
    uint32_t primask;
    int32_t ret;
    uint8_t i;

    if (lc_ref_ensure() == 0U) {
        return 0U;                         /* 没有参考位, 无补偿可存 */
    }

    r = s_ref;                             /* 参考位原样保留 */
    for (i = 0U; i < LC_POINT_MAX; i++) {
        r.comp[i] = s_comp[i];
    }
    r.a        = s_check.a;
    r.b_ppm    = s_check.b_ppm;
    r.decision = s_check.decision;
    r.crc32    = lc_crc32((const uint8_t *)&r, (uint32_t)offsetof(lc_ref_t, crc32));
    memcpy(buf, &r, sizeof(r));

    primask = __get_PRIMASK();
    __disable_irq();
    EFM_REG_Unlock();
    EFM_FWMC_Cmd(ENABLE);
    ret = EFM_SectorErase(LC_REF_ADDR);
    if (ret == LL_OK) {
        ret = EFM_Program(LC_REF_ADDR, buf, (uint32_t)sizeof(buf));
    }
    EFM_FWMC_Cmd(DISABLE);
    EFM_REG_Lock();
    __set_PRIMASK(primask);

    if (ret != LL_OK) {
        return 0U;
    }

    {
        /* 重载会按参考点数把 max_r 清 0/valid_cnt 改成 count;
         * 主动校准上报应保留本轮真实测量统计 */
        lc_check_t meas = s_check;
        s_ref_valid = 0U;
        ret = lc_ref_load();
        s_check = meas;
        return ret;
    }
}

uint8_t lc_ref_clear(void)
{
    uint32_t primask;
    int32_t ret;
    uint8_t i;

    primask = __get_PRIMASK();
    __disable_irq();
    EFM_REG_Unlock();
    EFM_FWMC_Cmd(ENABLE);
    ret = EFM_SectorErase(LC_REF_ADDR);
    EFM_FWMC_Cmd(DISABLE);
    EFM_REG_Lock();
    __set_PRIMASK(primask);


    s_ref_valid = 0U;
    s_ref_tried = 1U;
    for (i = 0U; i < LC_POINT_MAX; i++) {
        s_comp[i] = 0;
    }
    return (ret == LL_OK) ? 1U : 0U;
}

uint8_t lc_ref_valid(void)
{
    return lc_ref_ensure();
}

const lc_check_t *lc_get_check(void)
{
    return &s_check;
}

/* ================= 三层判断 ================= */
static uint8_t lc_fit(const lc_ref_t *ref, const int32_t *e, const uint8_t *ok,
                      uint8_t n, int32_t *a, int32_t *b_ppm, int32_t *max_r)
{
    int64_t sx = 0, se = 0, sxx = 0, sxe = 0;
    int32_t mx, me;
    uint8_t i;

    if (n < 3U) {
        return 0U;
    }
    for (i = 0U; i < ref->count; i++) {
        if (ok[i] == 0U) {
            continue;
        }
        sx += ref->ref[i];
        se += e[i];
    }
    mx = (int32_t)(sx / n);
    me = (int32_t)(se / n);

    for (i = 0U; i < ref->count; i++) {
        int64_t dx, de;
        if (ok[i] == 0U) {
            continue;
        }
        dx = (int64_t)ref->ref[i] - mx;
        de = (int64_t)e[i] - me;
        sxx += dx * dx;
        sxe += dx * de;
    }
    if (sxx == 0) {
        return 0U;
    }

    *b_ppm = (int32_t)(sxe * 1000000LL / sxx);
    *a     = (int32_t)((int64_t)me - (int64_t)(*b_ppm) * mx / 1000000LL);

    *max_r = 0;
    for (i = 0U; i < ref->count; i++) {
        int32_t pred, r;
        if (ok[i] == 0U) {
            continue;
        }
        pred = *a + (int32_t)((int64_t)(*b_ppm) * ref->ref[i] / 1000000LL);
        r = lc_abs32(e[i] - pred);
        if (r > *max_r) {
            *max_r = r;
        }
    }
    return 1U;
}

static uint8_t lc_check_ref(const lc_ref_t *ref, lc_check_t *out)
{
    int32_t e[LC_POINT_MAX];
    uint8_t ok[LC_POINT_MAX];
    uint8_t i, j, n = 0U, outliers = 0U;
    int32_t a = 0, b_ppm = 0, max_r = 0;

    out->a = 0;
    out->b_ppm = 0;
    out->max_r = 0;
    out->valid_cnt = 0U;
    out->decision = LC_CHK_MEAS_BAD;

    for (i = 0U; i < LC_POINT_MAX; i++) {
        ok[i] = 0U;
        e[i] = 0;
    }

    /* 第一层: 每个参考点找最近的实测点 */
    for (i = 0U; i < ref->count; i++) {
        int32_t best = LC_REF_MATCH_PULSE;
        uint8_t best_j = 0xFFU;

        for (j = 0U; j < s_count; j++) {
            int32_t d = lc_abs32(s_points[j].pulse - ref->ref[i]);
            if (d < best) {
                best = d;
                best_j = j;
            }
        }
        if ((best_j == 0xFFU) || (s_points[best_j].ok == 0U)) {
            continue;
        }
        e[i] = s_points[best_j].pulse - ref->ref[i];
        ok[i] = 1U;
        n++;
    }
    out->valid_cnt = n;
    if (n < LC_REF_MIN_VALID) {            /* 至少 9 个参考点匹配才继续 */
        return out->decision;
    }

    /* 第二层: 初拟合 */
    if (lc_fit(ref, e, ok, n, &a, &b_ppm, &max_r) == 0U) {
        return out->decision;
    }

    /* 剔除残差大的点, 重拟合 */
    for (i = 0U; i < ref->count; i++) {
        int32_t pred, r;
        if (ok[i] == 0U) {
            continue;
        }
        pred = a + (int32_t)((int64_t)b_ppm * ref->ref[i] / 1000000LL);
        r = lc_abs32(e[i] - pred);
        if (r > LC_R_TOL_PULSE) {
            ok[i] = 0U;
            outliers++;
        }
    }
    if (outliers > 0U) {
        n -= outliers;
        out->valid_cnt = n;
        if (n < LC_REF_MIN_VALID) {        /* 剔除 1 个离群点后仍可拟合/更新 */
            return out->decision;
        }
        if (lc_fit(ref, e, ok, n, &a, &b_ppm, &max_r) == 0U) {
            return out->decision;
        }
    }

    out->a     = a;
    out->b_ppm = b_ppm;
    out->max_r = max_r;

    /* 第三层: 判定 */
    if (lc_abs32(b_ppm) >= LC_B_ALARM_PPM) {
        out->decision = LC_CHK_ALARM_BELT;
    } else if (lc_abs32(a) >= LC_A_ALARM_PULSE) {
        out->decision = LC_CHK_ALARM_ZERO;
    } else if (lc_abs32(b_ppm) >= LC_B_WARN_PPM) {
        out->decision = LC_CHK_WARN_BELT;
    } else if (lc_abs32(a) >= LC_A_WARN_PULSE) {
        out->decision = LC_CHK_WARN_ZERO;
    } else {
        out->decision = LC_CHK_OK;
    }
    return out->decision;
}

static void lc_update_comp(const lc_ref_t *ref, const lc_check_t *chk)
{
    uint8_t i;

    if (chk->decision >= LC_CHK_ALARM_ZERO) {
        return;                          /* 报警/测量差: 不更新 */
    }
    for (i = 0U; i < ref->count; i++) {
        int32_t c = chk->a + (int32_t)((int64_t)chk->b_ppm * ref->ref[i] / 1000000LL);

        if (c > LC_COMP_MAX_PULSE)  { c = LC_COMP_MAX_PULSE; }
        if (c < -LC_COMP_MAX_PULSE) { c = -LC_COMP_MAX_PULSE; }
        s_comp[i] = (3 * s_comp[i] + c) / 4;
    }
}

/* ================= 补偿查询 ================= */
int32_t lc_get_target(uint8_t idx)
{
    if ((idx == 0U) || (idx > LC_POINT_MAX) || (s_ref_valid == 0U)) {
        return 0;
    }
    return s_ref.ref[idx - 1U] + s_comp[idx - 1U];
}

int32_t lc_comp_at(int32_t ref_pulse)
{
    uint8_t i;

    if (s_ref_valid == 0U) {
        return 0;
    }
    if (ref_pulse <= s_ref.ref[0]) {
        return s_comp[0];
    }
    for (i = 1U; i < s_ref.count; i++) {
        if (ref_pulse <= s_ref.ref[i]) {
            int32_t d = s_ref.ref[i] - s_ref.ref[i - 1U];
            int64_t n = (int64_t)(ref_pulse - s_ref.ref[i - 1U]) *
                        (s_comp[i] - s_comp[i - 1U]);
            return s_comp[i - 1U] + (int32_t)(n / d);
        }
    }
    return s_comp[s_ref.count - 1U];
}

int32_t lc_get_base(void)
{
    return s_base_pulse;
}

/* ================= 凸点位置 / 运行命中统计 ================= */
/* 当前凸点数: 优先用本次扫描结果, 没扫描过(开机直接读 Flash)就用参考位 */
uint8_t lc_point_count(void)
{
    if (s_count != 0U) {
        return s_count;
    }
    if (lc_ref_ensure() != 0U) {
        return s_ref.count;
    }
    return 0U;
}

/* idx = 1..N, 位置单位 0.1mm(相对本次回零位) */
uint8_t lc_point_get(uint8_t idx, int32_t *mm10)
{
    int32_t pulse;

    if ((idx == 0U) || (mm10 == NULL)) {
        return 0U;
    }
    if (s_count != 0U) {
        if (idx > s_count) {
            return 0U;
        }
        *mm10 = s_points[idx - 1U].pos_mm_x100 / 10;   /* 0.01mm -> 0.1mm */
        return 1U;
    }
    if ((lc_ref_ensure() == 0U) || (idx > s_ref.count)) {
        return 0U;
    }
    pulse = s_ref.ref[idx - 1U];
    *mm10 = lc_pulse_to_mm_x100(pulse) / 10;
    return 1U;
}

uint8_t lc_set_base(void)
{
    if (lc_read_pulse(&s_base_pulse, LC_POS_TIMEOUT_MS, LC_READ_RETRY) == 0U) {
        return 0U;
    }
    s_zero_pulse = s_base_pulse;           /* 记下回零位的读数 */
    return 1U;
}

/* 去第 idx 个标注点: 目标 = 参考位 R + 补偿 C, 自动换算成相对运动 */
uint8_t lc_goto_mark(uint8_t idx)
{
    int32_t target, cur, delta;
    uint32_t t = 0U;

    if ((idx == 0U) || (idx > LC_POINT_MAX) || (s_ref_valid == 0U)) {
        return 0U;                          /* 没有参考位, 拒绝 */
    }

    target = s_ref.ref[idx - 1U] + s_comp[idx - 1U];

    if (lc_read_pulse(&cur, LC_POS_TIMEOUT_MS, LC_READ_RETRY) == 0U) {
        return 0U;
    }
    delta = target - (cur - s_base_pulse);  /* 相对本次 0 点的剩余距离 */
    if ((delta > (LC_TARGET_PULSE * 2)) || (delta < -(LC_TARGET_PULSE * 2))) {
        return 0U;                          /* 位置异常, 拒绝移动 */
    }

    if (delta > 0) {
        motor_move(0, (uint32_t)delta, LC_SCAN_RPM, LC_SCAN_ACC, MOTOR_MODE_REL_CUR, 0U);
    } else if (delta < 0) {
        motor_move(1, (uint32_t)(-delta), LC_SCAN_RPM, LC_SCAN_ACC, MOTOR_MODE_REL_CUR, 0U);
    } else {
        return 1U;                          /* 已经在了 */
    }

    while (t < LC_GOTO_TIMEOUT_MS) {
        DDL_DelayMS(20U);
        t += 20U;
        if (lc_read_pulse(&cur, LC_POS_TIMEOUT_FAST_MS, 1U) != 0U) {
            if (lc_abs32((cur - s_base_pulse) - target) <= LC_ARRIVE_TOL_PULSE) {
                return 1U;                  /* 到位 */
            }
        }
    }

    motor_stop();
    motor_stop();
    motor_stop();
    return 0U;
}

/* ================= 多轮主流程 ================= */
static lc_result_t lc_scan_all(uint8_t do_home)
{
    int32_t base;
    uint8_t pass;

    app_service();
    if (app_abort_active() != 0U) {
        motor_stop();
        return LC_RESULT_TIMEOUT;
    }
    if ((do_home != 0U) && (motor_limit_home_slow() == 0U)) {
        return LC_RESULT_HOME_FAIL;  /* 仅在本次明确要求重新标定时执行 */
    }
    base = motor_read_input_pulses(LC_POS_TIMEOUT_MS);
    if (do_home != 0U) {
        if ((base < -MOTOR_HOME_ZERO_TOL_PULSE) || (base > MOTOR_HOME_ZERO_TOL_PULSE)) {
            motor_stop();
            motor_home_fail_return(MOTOR_HOME_ERR_POS);
            return LC_RESULT_HOME_FAIL;
        }
        s_zero_pulse = base;
    } else if ((base == MOTOR_ERR_TIMEOUT) ||
               (((int64_t)base - s_zero_pulse) > LC_SCAN_START_TOL_PULSE) ||
               (((int64_t)s_zero_pulse - base) > LC_SCAN_START_TOL_PULSE)) {
        motor_stop();
        return LC_RESULT_POS_ERR;
    }
    s_base_pulse = base;

    for (pass = 0U; pass < LC_PASS_MAX; pass++) {
        lc_result_t res;
        if ((pass > 0U) && (lc_return_zero() == 0U)) {
            return LC_RESULT_HOME_FAIL;
        }
        res = lc_scan_pass(pass);
        if (res != LC_RESULT_NONE) {
            return res;
        }
        if (lc_confirmed_count() >= LC_MIN_VALID) {
            return LC_RESULT_ALL;
        }
    }
    return LC_RESULT_INCOMPLETE;
}

lc_result_t lc_scan_run(uint8_t do_home)
{
    uint8_t i;

    s_slot_cnt   = 0U;
    s_count      = 0U;
    s_base_pulse = 0;
    s_result     = LC_RESULT_NONE;
    s_check.decision  = LC_CHK_NO_REF;
    s_check.valid_cnt = 0U;
    s_check.a         = 0;
    s_check.b_ppm     = 0;
    s_check.max_r     = 0;
    for (i = 0U; i < LC_SLOT_MAX; i++) {
        s_slots[i].n = 0U;
    }

    s_result = lc_scan_all(do_home);
    if (s_result != LC_RESULT_ALL) {
        return s_result;   /* 失败时不发布部分点位，也不更新补偿 */
    }
    lc_build_points();

    if (lc_ref_ensure() != 0U) {
        (void)lc_check_ref(&s_ref, &s_check);
        lc_update_comp(&s_ref, &s_check);
    } else {
        /* 首次标定(还没有参考位): 把本轮确认到的凸点数报上去, 方便判断漏检情况 */
        s_check.valid_cnt = lc_confirmed_count();
        s_check.decision  = LC_CHK_NO_REF;
    }

    lc_report_check_can();
    return s_result;
}
