/* Host-only regression checks. No physical CAN, GPIO, Flash or UART access. */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include "can_app.c"

enum scenario {
    NORMAL, LOST_STATUS, FROZEN, LIMIT_RELEASE, LIMIT_HELD, LOST_SPEED, MOVING,
    STOP_RECOVERY, STOP_SEEK, STOP_SETTLE, STOP_CAPTURE, RETRIP, STALL, COMBINED,
    BAD_ZERO, FAILED_TX, LOST_POSITION, BAD_INIT, STUCK_TX, EARLY_LIMIT,
    FAST_LIMIT, FAST_FAILURE, CLEAR_SEEK, BLOCKED_CLEAR, TIMEOUT, DIAGNOSTIC, TASK_OK,
    QUEUED_CLEAR_HOME, QUEUED_STOP_HOME, SENSOR_DRIFT, LOST_SENSOR, ENCODER_WRAP,
    VERIFY_LOSS, NO_PULSES_AFTER_STOP, DELAYED_REPLY,
    STOP_CLEAR, CLEAR_STOP, DOUBLE_CLEAR, CLEAR_AGAIN, BAD_CLEAR_LEN,
    RETRIP_BEFORE_RESTORE, SERVO_TX_FAIL, QUEUED_CLEAR_TASK, TASK_SEEK,
    MANUAL_HOME, MANUAL_STOP, RETRIP_AFTER_CENTER, RETRIP_BEFORE_ENABLE, CLEAR_POSITION,
    ST_BOUNCE, ST_HELD, ST_DISTANCE, ST_REHIT, ST_NONZERO, ST_NEGATIVE, ST_SETTLE,
    ST_PRE_PUSH, ST_TX_FAILED, ST_REJECT_E2, ST_REJECT_EE, ST_NO_ACK, ST_STUCK,
    ST_LOST_POS, ST_STOP, ST_STALE_ACK, ST_PRECHECK,
    ST_LATE_E2, ST_SPLIT_EE, ST_FE_TX_FAILED, ST_FE_TX_STUCK, ST_FE_MANUAL, ST_PAYLOAD,
    ST_DURING_PUSH, ST_RETRACT_LIMIT, ST_PARK_ONCE, ST_PARK_MOVING, ST_LOG_TASK, ST_LOG3,
    ST_RELEASE_300, ST_RELEASE_301, ST_REBOUND_305, ST_POS_EDGE, ST_NEG_EDGE,
    ST_REVERSE, ST_DROP_TWICE, ST_DROP_SPACED, ST_CANCEL_RELEASE, ST_LIVE_RELEASE,
    ST_LATE_DISTANCE, ST_DROP_AFTER_VALID, ST_REBOUND_AT_TEN, ST_REBOUND_DISTANCE, ST_WRONG_SLOT,
    PASS_COORD, PASS_DRIFT, PASS_LOST_SPEED, PASS_MOVING, PASS_LIMIT_FAIL,
    PASS_LATE_LIMIT, PASS_DRIVER, PASS_ABORT, PASS_SPEED_TX,
    PASS_MOVING_ONCE, PASS_DROP_SPEED_ONCE, PASS_DROP_PULSES_ONCE, PASS_DROP_SENSOR_ONCE,
    PASS_LOST_PULSES, PASS_LOST_SENSOR, PASS_PULSE_JITTER, PASS_SENSOR_DRIFT,
    PASS_ABORT_SETTLE, PASS_LATE_DRIFT, PASS_ENCODER_WRAP, PASS_TIMEOUT_WRAP,
    PASS_LATE_LIMIT_SENSOR, MAX_CASE
};
uint8_t test_lc_return_zero(void);
static enum scenario mode;
static int station_mode(void) { return mode >= ST_BOUNCE && mode < PASS_COORD; }
static int release_test(void) { return mode >= ST_RELEASE_300 && mode <= ST_REBOUND_DISTANCE; }
static int fd_attempts, pushes, station_reads, saw_bounce;
static uint32_t station_start, station_target;
static uint32_t log_release_ms;
static uint8_t station_query = 2;
static uint32_t departure_samples[24];
static size_t departure_count;
static int uart_sends;
static uint32_t last_query;
static uint8_t pass_query[256];
static size_t pass_query_count;
static unsigned pass_samples;
static uint32_t pass_stop_request, pass_first_sample;
uint32_t ms;
static uint32_t run, hit, first_fe, next_fe, stop_at, zero_time;
static int f6_attempts, f6, fd, unlocks, enabled, servo, restored, zeroed, running;
static int ack = -1, done = -1, debug_len;
static can_frame_t tx[32];
static size_t tx_count, tx_checked;
static uint8_t request_seq, current_clears;
static uint32_t goal, late_reply;
static int feedback_reads;
static uint8_t aborted, pending, queued, n, cursor, rx[12];
static app_service_fn_t service;
void app_set_service(app_service_fn_t f) { service = f; }
void app_service(void) { if (service) service(); }
void app_abort_calib(void) { aborted = 1; }
void app_abort_clear(void) { aborted = 0; }
uint8_t app_abort_active(void) { return aborted; }

volatile servo_status_t g_servo_st;
volatile uint32_t g_servo_ok_cnt;
void servo_move(uint16_t p, uint16_t t) {
    assert(!aborted);
    servo++;
    if (p == CAN_SERVO_PUSH_PWM) pushes++;
    if ((mode == ST_DURING_PUSH && p == CAN_SERVO_PUSH_PWM) ||
        (mode == ST_RETRACT_LIMIT && s_exec == EXEC_NEXT && s_curIdx)) hit = ms + 3;
}
void servo_stop(void) {}
void servo_rx_task(void) {}
void servo_restore(void) {
    /* Queue both the acknowledgement and START before restoring servo torque. */
    assert(!aborted && !pending && tx_count >= 2);
    const uint8_t *start = tx[tx_count - 1].au8Data;
    assert(tx[0].au8Data[0] == 0x85 && tx[0].au8Data[3] == CAN_CLR_OK);
    assert(start[0] == 0x88 && start[3] == CAN_EV_SELF_START);
    restored++;
}
void servo_release(void) {}
uint32_t servo_tx_error_take(void) { return mode == SERVO_TX_FAIL && servo ? 1U : 0U; }
void check_task(void) {
    if (mode == RETRIP && restored && !aborted)
        can_raise_fault(CAN_F_OVERCURRENT, CAN_LV_FATAL, CAN_SRC_POWER, 3254);
}
void check_clear_overcurrent(void) { current_clears++; }
uint16_t check_current_ma(void) { return 3282; }
uint8_t check_overcurrent_present(void) {
    return mode == BLOCKED_CLEAR || (mode == RETRIP_BEFORE_RESTORE && current_clears) ||
           (mode == RETRIP_AFTER_CENTER && servo) || (mode == RETRIP_BEFORE_ENABLE && unlocks);
}

void can_link_init(void) {}
void can_link_task(void) {}
void can_link_clear_tx(void) {}
void can_link_set_accept(can_link_accept_fn_t fn) {}
void can_link_mark_rx(void) {}
void can_link_recover(void) {}
void can_link_get_debug(can_link_debug_t *d) { memset(d, 0, sizeof(*d)); }
uint8_t can_link_busoff_take(void) { return 0; }
uint32_t can_link_last_rx_ms(void) { return ms; }

uint8_t can_link_rx_pop(can_frame_t *f) {
    if (stop_at && ms >= stop_at) {
        pending = (mode == CLEAR_SEEK) ? 5 : (mode == TASK_SEEK) ? 3 : 4;
        stop_at = 0;
    }
    if (!pending) return 0;
    *f = (can_frame_t){0x90000001U, 3, {pending, ++request_seq, 0}};
    if (pending == 3 && (mode == ST_LOG_TASK || mode == ST_LOG3)) {
        *f = (can_frame_t){0x90000001U, 8, {3, 0, 5, 4, 3, 4, 0x5e, 0x61}};
    } else if (pending == 3) {
        f->u8Dlc = 5;
        f->au8Data[2] = 2;
        f->au8Data[3] = 1;
        f->au8Data[4] = 9;
    } else if (pending == 15 || (pending == 5 && mode == BAD_CLEAR_LEN)) {
        f->u8Dlc = 4;
        f->au8Data[2] = f->au8Data[3] = 1;
        if (pending == 15 && station_mode()) {
            f->au8Data[1] = 0;
            f->au8Data[3] = station_query;
        }
    }
    pending = queued;
    queued = 0;
    return 1;
}
void can_link_tx_frame(uint32_t id, const uint8_t *b, uint8_t len) {
    assert(tx_count < sizeof(tx) / sizeof(tx[0]) && len >= 3 && len <= 8);
    tx[tx_count] = (can_frame_t){id, len, {0}};
    memcpy(tx[tx_count++].au8Data, b, len);
    switch (b[0]) {
        case 0x83: ack = b[3]; break;
        case 0x84: done = b[3]; break;
        case 0x8f: debug_len = b[2]; break;
    }
}

int pb4(void) {
    if (station_mode()) {
        uint32_t dt = ms - run;
        if (mode == ST_LOG3) {
            if (fd % 5 == 0) return !(pending == 3 || (s_exec == EXEC_NEXT && !s_curIdx));
            return fd % 5 != 1 || dt >= log_release_ms;
        }
        if (mode == ST_HELD || mode == ST_DISTANCE || mode == ST_NONZERO ||
            mode == ST_WRONG_SLOT) return 0;
        if (release_test() && fd < 2) {
            if (!fd) return 0;
            switch (mode) {
            case ST_RELEASE_300: return dt >= 300;
            case ST_RELEASE_301: return dt >= 301;
            case ST_REBOUND_305: return dt >= 300 && dt != 305;
            case ST_POS_EDGE: case ST_NEG_EDGE: case ST_DROP_SPACED: return dt >= 135;
            case ST_LIVE_RELEASE: return dt >= 55;
            case ST_REBOUND_AT_TEN: return dt >= 5 && dt < 15;
            case ST_REBOUND_DISTANCE: return dt >= 48 && dt < 54;
            default: return 0;
            }
        }
        if (mode == ST_BOUNCE && fd < 2)
            return fd && ((dt >= 5 && dt < 9) || dt >= 14);
        if (mode == ST_REHIT) return fd && dt >= 4 && dt < 26;
        if (mode == ST_NEGATIVE) return !fd || dt < 30;
        return !hit || ms < hit;
    }
    if (mode == LIMIT_HELD) return 0;
    if (mode == LIMIT_RELEASE && hit && ms >= hit + 10U) return 1;
    if (mode == TASK_OK && fd == 1) return 1;
    return !hit || ms < hit;
}
uint16_t uart_rx_count(uart_idx_t i) { return n - cursor; }
int16_t uart_recv_byte(uart_idx_t i) {
    if (late_reply && ms < late_reply) return -1;
    return (cursor < n) ? rx[cursor++] : -1;
}
uint8_t uart_tx_empty(uart_idx_t i) {
    return mode != STUCK_TX && !(mode == ST_FE_TX_STUCK && first_fe);
}
void uart_get_stats(uart_idx_t i, uart_stats_t *s) { memset(s, 0, sizeof(*s)); }
void uart_driver_init(void) { n = cursor = 0; }

/* Feed the real active-frame parser, including stale and interleaved replies. */
static void append_reply(uint8_t code, uint8_t status) {
    assert(n + 4U <= sizeof(rx));
    rx[n++] = 1;
    rx[n++] = code;
    rx[n++] = status;
    rx[n++] = 0x6b;
}
static int32_t read_i32(const uint8_t *p) {
    return (int32_t)(((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
                     ((uint32_t)p[2] << 8) | p[3]);
}
static uint8_t station_fd(const uint8_t *b) {
    if (mode == ST_LOG_TASK || mode == ST_LOG3) {
        const uint8_t slots[] = {3, 4, 94, 97, 0};
        assert(!aborted && s_curIdx < 5);
        uint8_t slot = slots[s_curIdx];
        int32_t target = slot ? motor_mm_to_pulse(can_slot_mm(slot)) : 0;
        int32_t delta = target - (int32_t)goal;
        assert(b[2] == (delta < 0) && read_i32(b + 6) == abs(delta));
        assert(b[10] == MOTOR_MODE_REL_CUR);
        fd++;
        hit = 0;
        if (mode == ST_LOG3) {
            run = ms;
            assert(b[5] == 200 && (s_curIdx || delta == 2333));
            append_reply(0xfd, 0x02);
        }
        if (mode != ST_LOG_TASK || fd != 31) goal = (uint32_t)target; /* log 2, batch 7 */
        return 1;
    }
    int32_t delta = fd ? -(int32_t)station_target : (int32_t)station_target - (int32_t)station_start;
    assert(!aborted && b[2] == (delta < 0) && read_i32(b + 6) == abs(delta));
    assert(b[10] == MOTOR_MODE_REL_CUR && motor_fd_reply() == 0);
    fd_attempts++;
    assert(fd_attempts <= 2);
    if (mode == ST_TX_FAILED) return 0;
    fd++;
    run = ms;
    running = 1;
    if (mode == ST_STOP) stop_at = ms + 30;
    if (mode == ST_CANCEL_RELEASE) stop_at = ms + 75;
    if (mode == ST_REJECT_E2 || mode == ST_REJECT_EE || mode == ST_FE_TX_FAILED ||
        mode == ST_FE_TX_STUCK || mode == ST_FE_MANUAL) {
        append_reply(0xfd, mode == ST_REJECT_EE ? 0xee : 0xe2);
        append_reply(0xfe, 0x02);
        append_reply(0xfd, 0x02);
    } else if (mode == ST_PAYLOAD) {
        /* A complete, late position reply containing a fake FD rejection. */
        const uint8_t data[] = {1, 0x32, 0, 1, 0xfd, 0xe2, 0x6b, 0x6b};
        memcpy(rx, data, sizeof(data));
        n = sizeof(data);
        append_reply(0xfd, 0x12); /* 12 is valid for 9A only. */
    } else if (mode == ST_SPLIT_EE) {
        rx[n++] = 1;
        rx[n++] = 0xfd;
    } else if (mode == ST_STUCK) {
        append_reply(0xfd, 0x9f); /* Arrival notification without movement. */
    } else if (mode != ST_NO_ACK && mode != ST_STALE_ACK) {
        append_reply(0xfd, 0x02);
    }
    return 1;
}
static uint32_t station_position(void) {
    if (!fd) return station_start;
    if (fd == 2) {
        running = 0;
        return 0;
    }
    if (mode == ST_HELD || mode == ST_STUCK) return station_start;
    if (mode == ST_DISTANCE) return 267;
    if (release_test() && ms - run < 320) {
        switch (mode) {
        case ST_POS_EDGE: return 266;
        case ST_NEG_EDGE: return (uint32_t)-200;
        case ST_REVERSE: return (uint32_t)-201;
        case ST_LATE_DISTANCE: return station_start + (ms - run >= 110 ? 267 : 120);
        case ST_REBOUND_DISTANCE: return 267;
        default: return 120;
        }
    }
    if (ms - run < 100) return station_start;
    running = 0;
    return station_target;
}
uint8_t uart_try_send_data(uart_idx_t i, const uint8_t *b, uint16_t len) {
    uint8_t code = b[1];
    assert(b[0] == 1 && b[len - 1] == 0x6b);
    n = cursor = 0;
    uart_sends++;
    if (station_mode()) {
        if (code == 0xfd) return station_fd(b);
        if (code == 0xfe && mode == ST_FE_TX_FAILED && !first_fe) {
            first_fe = ms;
            return 0; /* next FE from the emergency stop path can be queued */
        }
        if (code == 0xfe && mode == ST_FE_MANUAL && !first_fe) stop_at = ms + 1;
        if (code == 0x32) {
            if (fd == 1 && s_exec == EXEC_WAIT) {
                station_reads++;
                if (motor_limit_departing()) {
                    assert(departure_count < sizeof(departure_samples) / sizeof(departure_samples[0]));
                    departure_samples[departure_count++] = ms - run;
                    if (mode == ST_DROP_TWICE || (mode == ST_DROP_AFTER_VALID && departure_count > 1) ||
                        (mode == ST_DROP_SPACED && (departure_count == 1 || departure_count == 3)))
                        return 1;
                }
            }
            if (mode == ST_PRECHECK || (mode == ST_LOST_POS && fd)) return 1;
            if (fd && mode == ST_LATE_E2) append_reply(0xfd, 0xe2);
            if (fd && mode == ST_SPLIT_EE) {
                rx[n++] = 0xee;
                rx[n++] = 0x6b;
            }
        }
    }
    if (mode >= PASS_COORD && (code >= 0x32 && code <= 0x3b)) {
        if (last_query) assert(ms - last_query >= MOTOR_HOME_FRAME_GAP_MS);
        last_query = ms;
        if (first_fe) {
            assert(pass_query_count < sizeof(pass_query));
            pass_query[pass_query_count++] = code;
            if (code == 0x35) {
                pass_samples++;
                if (pass_samples == 1) pass_first_sample = ms;
                if (mode == PASS_SPEED_TX) return 0;
                if (mode == PASS_LOST_SPEED ||
                    (mode == PASS_DROP_SPEED_ONCE && pass_samples == 3)) return 1;
                if (mode == PASS_LATE_LIMIT && !hit) {
                    hit = ms + 1;
                    return 1;
                }
            }
            if (code == 0x32 && mode == PASS_ABORT) stop_at = ms + 1;
            if (code == 0x36 && mode == PASS_LATE_LIMIT_SENSOR && pass_samples == 3) {
                hit = ms + 1;
                return 1;
            }
            if (code == 0x36 && mode == PASS_ABORT_SETTLE && pass_samples == 2)
                pass_stop_request = stop_at = ms + 1;
            /* Drop a third reading after two clean rounds to catch stale counters. */
            if (code == 0x32 && pass_samples &&
                (mode == PASS_LOST_PULSES ||
                 (mode == PASS_DROP_PULSES_ONCE && pass_samples == 3))) return 1;
            if (code == 0x36 && (mode == PASS_LOST_SENSOR ||
                (mode == PASS_DROP_SENSOR_ONCE && pass_samples == 3))) return 1;
        }
    }
    late_reply = (mode == DELAYED_REPLY && running && code == 0x3b) ? ms + 8 : 0;
    if (code == 0xf6) {
        assert(!aborted && pb4() && b[2] == 1 && b[3] == 0 && b[4] == 10);
        f6_attempts++;
        assert(f6_attempts == 1);
        if (current_clears) assert(restored && servo && enabled);
        if (mode == FAILED_TX) return 0;
        f6++;
        running = 1;
        run = ms;
        hit = run + ((mode == FROZEN || mode == TIMEOUT) ? 300000U : 1250U);
        if (mode == STOP_SEEK || mode == CLEAR_SEEK || mode == TASK_SEEK ||
            mode == MANUAL_STOP) stop_at = run + 100;
        if (mode == STOP_SETTLE) stop_at = hit + 20;
    } else if (code == 0xfd) {
        assert(!aborted);
        fd++;
        running = 1;
        run = ms;
        hit = (mode == FAST_FAILURE) ? 0 : run + 50;
        if (mode >= PASS_COORD) {
            assert(fd == 1 && b[2] == 1 && (b[3] * 256 + b[4]) == LC_RETURN_RPM);
            hit = mode == PASS_LIMIT_FAIL ? run + 15 : 0;
        }
        if (mode == TASK_OK && fd == 1) {
            goal = motor_mm_to_pulse(125);
            hit = 0;
            running = 0;
        }
    } else if (code == 0xfe) {
        if (running) first_fe = ms;
        else if (first_fe && !next_fe) next_fe = ms;
        running = 0;
    } else if (code == 0xf3 && b[3]) {
        assert(!aborted);
        enabled++;
    } else if (code == 0x0e) {
        assert(!aborted);
        unlocks++;
    } else if (code == 0x0a) {
        assert(!aborted && !running && !pb4());
        zeroed++;
        goal = 0;
        zero_time = ms;
        if (mode == STOP_CAPTURE) stop_at = ms + 100;
    }
    if ((code == 0x3b && ((running && mode == LOST_STATUS) || (f6 && mode == COMBINED))) ||
        (code == 0x3b && first_fe && mode == VERIFY_LOSS) ||
        (code == 0x36 && mode == LOST_SENSOR) ||
        (code == 0x32 && first_fe && mode == NO_PULSES_AFTER_STOP) ||
        (code == 0x35 && first_fe && mode == LOST_SPEED) ||
        (code == 0x32 && running && (mode == LOST_POSITION || mode == FAST_FAILURE)) ||
        (code == 0x3a && mode == BAD_INIT)) return 1;

    rx[n++] = 1;
    rx[n++] = code;
    if (code == 0x32) {
        uint32_t pos = (mode == FAST_LIMIT || mode == FAST_FAILURE) ? 8333U : goal;
        if (running && mode != FROZEN) pos += (ms - run) * 8U / 15U;
        if (mode == ST_LOG3) {
            uint32_t dt = ms - run;
            /* Accelerating input: 91 pulses at 100 ms, 205 at 150 ms. */
            if (fd % 5 == 1 && dt < 300) pos = (91U * dt * dt + 5000U) / 10000U;
        } else if (station_mode() && mode != ST_LOG_TASK) pos = station_position();
        if (mode >= PASS_COORD) {
            pos = fd ? 0 : LC_TARGET_PULSE;
            if (mode == PASS_DRIFT && first_fe) pos = LC_ZERO_TOL_PULSE + 1;
            if (mode == PASS_LATE_DRIFT && pass_samples >= 3) pos = LC_ZERO_TOL_PULSE + 1;
            if (mode == PASS_PULSE_JITTER && (pass_samples & 1)) pos = 8;
        }
        if (zeroed) pos = mode == BAD_ZERO ? 100U : goal;
        if (mode == EARLY_LIMIT && !hit) hit = ms + 1U;
        rx[n++] = (uint8_t)(pos >> 31);
        if ((int32_t)pos < 0) pos = 0U - pos;
        for (int k = 3; k >= 0; k--) rx[n++] = (uint8_t)(pos >> (8 * k));
    } else if (code == 0x36) {
        feedback_reads++;
        uint32_t value = 0;
        if (station_mode()) value = fd ? 0x5678 : 0x1234;
        if (mode == SENSOR_DRIFT || mode == PASS_SENSOR_DRIFT) value = 300U * feedback_reads;
        if (mode == ENCODER_WRAP || mode == PASS_ENCODER_WRAP)
            value = (feedback_reads & 1) ? 65534U : 2U;
        rx[n++] = 0;
        for (int k = 3; k >= 0; k--) rx[n++] = (uint8_t)(value >> (8 * k));
    } else if (code == 0x3a) {
        rx[n++] = ((running && (mode == STALL || mode == COMBINED)) || mode == PASS_DRIVER) ? 9 : 1;
    } else if (code == 0x3b) {
        rx[n++] = 3;
    } else if (code == 0x35) {
        if (first_fe && ms >= first_fe) assert(ms - first_fe >= MOTOR_HOME_FRAME_GAP_MS);
        if (station_mode() && fd == 2) pass_samples++;
        rx[n++] = 0;
        rx[n++] = 0;
        rx[n++] = (running || (first_fe && mode == MOVING) ||
                   (mode == PASS_MOVING_ONCE && pass_samples == 1) ||
                   (mode == ST_PARK_ONCE && pass_samples == 1) || mode == ST_PARK_MOVING ||
                   mode == PASS_MOVING || mode == PASS_TIMEOUT_WRAP || mode == PASS_LIMIT_FAIL) ? 10 : 0;
    } else rx[n++] = 2;
    rx[n++] = 0x6b;
    return 1;
}

static void send_cmd(uint8_t cmd) {
    pending = cmd;
    can_task();
    assert(!pending);
}

/* Consume every frame in order, so a stray 0x8B or a duplicate event also fails. */
static const uint8_t *expect_frame(uint8_t cmd, uint8_t len) {
    assert(tx_checked < tx_count);
    const can_frame_t *f = &tx[tx_checked++];
    assert(f->u32Id == 0x101 && f->u8Dlc == len + 3);
    assert(f->au8Data[0] == cmd && !(f->au8Data[1] & 0x80) && f->au8Data[2] == len);
    return f->au8Data;
}
static void expect_reply(uint8_t cmd, uint8_t seq, uint8_t result) {
    const uint8_t *b = expect_frame(cmd, cmd == 0x85 ? 1 : 3);
    assert(b[1] == seq && b[3] == result);
    if (cmd != 0x85) assert(!b[4] && !b[5]);
}
static void expect_event(uint8_t ev, uint8_t result) {
    const uint8_t *b = expect_frame(0x88, 3);
    assert(b[3] == ev && b[4] == result && b[5] == CAN_PH_HOME);
}
static void expect_fault(uint8_t code, uint8_t lv, uint8_t src, uint16_t param) {
    const uint8_t *b = expect_frame(0x89, 5);
    assert(b[3] == code && b[4] == lv && b[5] == src);
    assert(256 * b[6] + b[7] == param);
    assert(s_fault == code && s_faultLv == lv);
}
static void expect_no_retry(void) {
    int starts = f6_attempts, power = enabled, moves = servo, restores = restored;
    int alarms = unlocks, resets = zeroed;
    assert(!s_zeroValid && !running && !s_clearHomePending && !s_qCnt);
    assert(s_state == (s_faultLv == CAN_LV_FATAL ? CAN_ST_FAULT : CAN_ST_IDLE));
    ms += CAN_CALIB_PERIOD_MS + 50000;
    can_task();
    assert(starts == f6_attempts && power == enabled && moves == servo && restores == restored);
    assert(alarms == unlocks && resets == zeroed && !fd && !running);
    assert(tx_count == tx_checked && !s_zeroValid && !s_clearHomePending);
}
static void expect_not_started(void) {
    assert(!restored && !servo && !unlocks && !enabled && !f6_attempts && !fd && !zeroed);
    expect_no_retry();
}
static void expect_home_fault(uint8_t code, uint16_t param) {
    expect_fault(code, CAN_LV_FATAL, CAN_SRC_MOTOR, param);
    expect_event(CAN_EV_SELF_ABORT, code);
}
static void check_failed_home(void) {
    switch (mode) {
    case STOP_RECOVERY: case STOP_SEEK: case STOP_SETTLE: case STOP_CAPTURE: case CLEAR_SEEK:
        expect_reply(0x84, 2, CAN_DONE_STOPPED);
        if (mode == CLEAR_SEEK) expect_reply(0x85, 2, CAN_CLR_FAIL);
        expect_event(CAN_EV_SELF_ABORT, 0);
        assert(aborted && s_userStop && !s_fault && !s_faultLv);
        if (mode == STOP_RECOVERY) assert(!enabled && !unlocks && !f6);
        else assert(f6 == 1);
        break;
    case RETRIP_AFTER_CENTER: case RETRIP_BEFORE_ENABLE:
        expect_fault(CAN_F_OVERCURRENT, CAN_LV_FATAL, CAN_SRC_POWER, 3282);
        expect_event(CAN_EV_SELF_ABORT, CAN_F_OVERCURRENT);
        assert(aborted && restored == 1 && servo == 1 && !enabled && !f6_attempts);
        assert(unlocks == (mode == RETRIP_BEFORE_ENABLE));
        break;
    case RETRIP: case RETRIP_BEFORE_RESTORE:
        expect_fault(CAN_F_OVERCURRENT, CAN_LV_FATAL, CAN_SRC_POWER, mode == RETRIP ? 3254 : 3282);
        expect_event(CAN_EV_SELF_ABORT, CAN_F_OVERCURRENT);
        assert(aborted && restored == (mode == RETRIP) && !servo && !enabled && !unlocks && !f6);
        break;
    case SERVO_TX_FAIL:
        expect_fault(CAN_F_SERVO_NOACK, CAN_LV_ERR, CAN_SRC_SERVO, 1);
        expect_event(CAN_EV_SELF_ABORT, CAN_F_SERVO_NOACK);
        assert(restored == 1 && servo == 1 && !enabled && !unlocks && !f6);
        break;
    case FROZEN:
        expect_home_fault(CAN_F_HOME_TIMEOUT, 0x0700);
        assert(f6 == 1);
        break;
    case LOST_STATUS: case DELAYED_REPLY:
        expect_home_fault(CAN_F_MOTOR_PWR, 0x8300);
        assert(f6 == 1 && motor_home_last_status() == 1);
        break;
    case VERIFY_LOSS:
        expect_home_fault(CAN_F_MOTOR_PWR, 0x8300);
        assert(motor_home_last_limit() && !zeroed);
        break;
    case LOST_SENSOR: case SENSOR_DRIFT: case NO_PULSES_AFTER_STOP:
        expect_home_fault(CAN_F_POSITION, 0x0400);
        assert(!zeroed && f6 == 1);
        break;
    case COMBINED: case STALL:
        expect_home_fault(CAN_F_MOTOR_STALL, mode == COMBINED ? 0x8301 : 0x0301);
        assert(f6 == 1);
        break;
    case LIMIT_RELEASE:
        expect_home_fault(CAN_F_HOME_TIMEOUT, 0x0600);
        assert(f6 == 1);
        break;
    case LOST_SPEED: case MOVING:
        expect_home_fault(CAN_F_POSITION, 0x0400);
        assert(next_fe && next_fe - first_fe < 100);
        break;
    case FAILED_TX: case BAD_INIT: case STUCK_TX:
        expect_home_fault(CAN_F_MOTOR_PWR, mode == FAILED_TX ? 0x0800 :
                          mode == BAD_INIT ? 0x8300 : 0x7FFD);
        assert(!f6 && f6_attempts == (mode == FAILED_TX) && (mode != STUCK_TX || !enabled));
        break;
    case LOST_POSITION: case BAD_ZERO:
        expect_home_fault(CAN_F_POSITION, 0x0500);
        break;
    case TIMEOUT:
        expect_home_fault(CAN_F_HOME_TIMEOUT, 0x0100);
        break;
    default:
        assert(0 && "missing failure scenario");
    }
    expect_no_retry();
}
/* Use the main loop's actual ordering. PB4 can stop the drive before CAN sees the edge. */
static void station_step(void) {
    ms++;
    if (!hit && ((mode == ST_SETTLE && s_exec == EXEC_SETTLE) ||
                 (mode == ST_PRE_PUSH && s_exec == EXEC_SERVO))) hit = ms;
    motor_limit_task();
    motor_rx_task();
    can_task();
    if (fd == 1 && motor_limit_bounced()) saw_bounce = 1;
}

static void read_debug_payload(uint8_t *out, size_t length) {
    uint8_t seq = 0;
    for (size_t k = 0; k < length; k += 5) {
        assert(tx_checked < tx_count);
        const can_frame_t *f = &tx[tx_checked++];
        const uint8_t *b = f->au8Data;
        size_t take = (length - k > 5) ? 5 : (length - k);
        assert(f->u32Id == 0x101 && f->u8Dlc == 3 + take && b[0] == 0x8f && b[2] == length);
        if (!k) seq = b[1] & 0x7f;
        assert(b[1] == (seq | ((k + take < length) ? 0x80 : 0)));
        memcpy(out + k, b + 3, take);
    }
}

static void read_station_debug(uint8_t out[28]) { read_debug_payload(out, 28); }

static void query_departure(void) {
    int before = uart_sends;
    station_query = 3;
    pending = 15; /* 0F 00 01 03 */
    station_step();
    station_query = 2;
    assert(!pending && before == uart_sends);
}

static void expect_departure(int status, int bounced, int first, int stable, int32_t delta) {
    uint8_t d[12];
    read_debug_payload(d, sizeof(d));
    assert(d[0] == 3 && d[1] == (status ? 9 : 0) && d[2] == status && d[3] == bounced);
    assert(256 * d[4] + d[5] == first && 256 * d[6] + d[7] == stable);
    assert(read_i32(d + 8) == delta && tx_checked == tx_count);
}

/* Exact last observed displacement, even if the switch never opens or the task is cancelled. */
static void check_departure(void) {
    const int missing = UINT16_MAX;
    switch (mode) {
    case ST_BOUNCE: expect_departure(2, 1, 5, 24, INT32_MIN); break;
    case ST_REHIT: expect_departure(2, 0, 4, 14, INT32_MIN); break;
    case ST_HELD: expect_departure(3, 0, missing, missing, 0); break;
    case ST_RELEASE_300: expect_departure(2, 0, 300, 310, 120); break;
    case ST_RELEASE_301: expect_departure(3, 0, missing, missing, 120); break;
    case ST_REBOUND_305: expect_departure(3, 1, 300, missing, 120); break;
    case ST_REBOUND_AT_TEN: expect_departure(7, 1, 5, missing, INT32_MIN); break;
    case ST_DISTANCE: case ST_LATE_DISTANCE:
        expect_departure(4, 0, missing, missing, 267);
        break;
    case ST_REBOUND_DISTANCE: expect_departure(4, 1, 48, missing, 267); break;
    case ST_REVERSE: expect_departure(5, 0, missing, missing, -201); break;
    case ST_POS_EDGE: expect_departure(2, 0, 135, 145, 266); break;
    case ST_NEG_EDGE: expect_departure(2, 0, 135, 145, -200); break;
    case ST_DROP_TWICE: expect_departure(6, 0, missing, missing, INT32_MIN); break;
    case ST_DROP_AFTER_VALID: expect_departure(6, 0, missing, missing, 120); break;
    case ST_DROP_SPACED: expect_departure(2, 0, 135, 145, 120); break;
    case ST_CANCEL_RELEASE: expect_departure(7, 0, missing, missing, 120); break;
    case ST_LIVE_RELEASE: expect_departure(2, 0, 55, 65, 120); break;
    default: expect_departure(0, 0, missing, missing, INT32_MIN);
    }
}

static void check_station_debug(uint8_t reason, int limit, int fatal) {
    uint8_t snap[28], queried[28];
    uint8_t at_start = mode == ST_HELD || mode == ST_DISTANCE || mode == ST_REHIT ||
                       mode == ST_NONZERO || mode == ST_WRONG_SLOT || release_test();
    uint8_t bounced = mode == ST_REBOUND_305 || mode == ST_REBOUND_DISTANCE || mode == ST_REBOUND_AT_TEN;
    uint8_t flags = at_start | (limit << 1) | (bounced << 2) | (fd << 3);
    uint8_t reply = !fd ? 0 : mode == ST_STUCK ? 0x9f :
                    (reason == 0xe2 || reason == 0xee) ? reason : 2;
    read_station_debug(snap);
    if (reason == 6) check_departure();
    assert(tx_checked == tx_count && snap[0] == 2 && snap[1] == 9 && snap[2] == reason);
    assert(snap[3] == reply && snap[4] == flags);
    int misses = mode == ST_LOST_POS ? station_reads :
                 (mode == ST_DROP_TWICE || mode == ST_DROP_AFTER_VALID) ? 2 : 0;
    assert(snap[5] == misses);
    uint16_t elapsed = 256 * snap[6] + snap[7];
    if (reason == 6) assert(first_fe && elapsed == first_fe - run);
    if (mode == ST_HELD || mode == ST_RELEASE_301) assert(elapsed == 300 && station_reads == 21);
    if (mode == ST_REBOUND_305) assert(elapsed == 305);
    if (mode == ST_DISTANCE || mode == ST_REVERSE) assert(elapsed == 50 && station_reads == 1);
    if (mode == ST_REBOUND_DISTANCE) assert(elapsed == 54 && station_reads == 1);
    if (mode == ST_LATE_DISTANCE) assert(elapsed == 110 && station_reads == 3);
    if (mode == ST_DROP_TWICE) assert(elapsed == 100 + MOTOR_HOME_RX_TIMEOUT_MS && station_reads == 2);
    if (mode == ST_DROP_AFTER_VALID)
        assert(elapsed == 110 + MOTOR_HOME_RX_TIMEOUT_MS && station_reads == 3);
    if (mode == ST_REHIT) assert(elapsed == 26);
    if (mode == ST_REBOUND_AT_TEN) assert(elapsed == 15 && !station_reads);
    if (mode == ST_NEGATIVE) assert(elapsed == 30);
    if (mode == ST_STUCK) assert(elapsed >= CAN_NO_MOVE_MS && elapsed < CAN_MOVE_TIMEOUT_MS);
    if (mode == ST_LOST_POS) assert(elapsed >= CAN_MOVE_TIMEOUT_MS && station_reads > 1);
    int32_t start = mode == ST_PRECHECK ? MOTOR_ERR_TIMEOUT : (int32_t)station_start;
    int32_t end = (mode == ST_SETTLE || mode == ST_PRE_PUSH || mode == ST_LATE_E2 ||
                   mode == ST_SPLIT_EE || mode == ST_DURING_PUSH || mode == ST_RETRACT_LIMIT) ?
                  (int32_t)station_target :
                  (mode == ST_DISTANCE || mode == ST_LATE_DISTANCE || mode == ST_REBOUND_DISTANCE) ?
                  start + 267 : mode == ST_REVERSE ? -201 :
                  (mode == ST_RELEASE_301 || mode == ST_REBOUND_305 || mode == ST_DROP_AFTER_VALID)
                  ? 120 : start;
    assert(read_i32(snap + 8) == (mode == ST_PRECHECK ? 0 : (int32_t)station_target - start));
    assert(read_i32(snap + 12) == start && read_i32(snap + 16) == end);
    assert(read_i32(snap + 20) == (mode == ST_PRECHECK ? MOTOR_ERR_TIMEOUT : 0x1234));
    assert(read_i32(snap + 24) == (fd && !fatal && mode != ST_FE_MANUAL ? 0x5678 : MOTOR_ERR_TIMEOUT));

    /* Rejected host retries must not move the machine or replace its original snapshot. */
    int moves = servo, attempts = fd_attempts, reads = feedback_reads;
    for (int k = 0; k < 3; k++) {
        uint8_t seq = request_seq;
        ms += 30000;
        pending = 3;
        station_step();
        if (!fatal) {
            const uint8_t *fault = expect_frame(0x89, 5);
            assert(fault[3] == CAN_F_HOME_TIMEOUT && fault[4] == CAN_LV_ERR &&
                   fault[5] == CAN_SRC_MOTOR && fault[6] == 0xff && fault[7] == 0xff);
        }
        const uint8_t *r = expect_frame(0x83, 3);
        assert(r[1] == seq + 1 && r[3] == CAN_ACK_PARAM && !r[5]);
        assert(tx_count == tx_checked && !s_qCnt && !s_zeroValid && s_exec == EXEC_IDLE);
    }
    pending = 15; /* 0F 00 01 02 */
    station_step();
    read_station_debug(queried);
    assert(!memcmp(snap, queried, sizeof(snap)) && tx_checked == tx_count);
    assert(servo == moves && fd_attempts == attempts && feedback_reads == reads && !running);
}

/* app/2.txt, frames 121-1188. The lack of movement is injected, not inferred from a cause. */
static void check_log_task(void) {
    uint8_t snapshot[28], queried[28];
    s_bootDone = s_zeroValid = 1;
    for (int batch = 1; batch <= 8; batch++) {
        done = -1;
        pending = 3;
        for (unsigned k = 0; k < 30000 && done < 0; k++) station_step();
        const uint8_t *a = expect_frame(0x83, 3);
        assert(!a[1] && a[3] == CAN_ACK_OK && a[4] == 4 && !a[5]);
        if (batch != 7) {
            const uint8_t *d = expect_frame(0x84, 3);
            assert(!d[1] && d[3] == CAN_DONE_OK && d[4] == 4 && d[5] == 97);
            assert(s_zeroValid && !goal && !s_qCnt && !s_fault && tx_count == tx_checked);
            if (batch == 8) {
                assert(fd == 36 && f6 == 1 && pushes == 28);
                send_cmd(15);
                read_station_debug(queried);
                assert(!memcmp(snapshot, queried, sizeof(snapshot)) && tx_checked == tx_count);
            }
            continue;
        }
        expect_fault(CAN_F_POSITION, CAN_LV_ERR, CAN_SRC_MOTOR, 3);
        const uint8_t *d = expect_frame(0x84, 3);
        assert(!d[1] && d[3] == CAN_DONE_MOVE_FAIL && !d[4] && d[5] == 3);
        read_station_debug(snapshot);
        assert(snapshot[1] == 3 && snapshot[2] == 3 && snapshot[3] == 0 && snapshot[4] == 8);
        assert(tx_count == tx_checked);
        for (int k = 0; k < 345; k++) {
            tx_count = tx_checked = 0;
            ms += 30000;
            send_cmd(3);
            const uint8_t *fault = expect_frame(0x89, 5);
            assert(fault[3] == 4 && fault[4] == 2 && fault[6] == 0xff && fault[7] == 0xff);
            const uint8_t *r = expect_frame(0x83, 3);
            assert(!r[1] && r[3] == CAN_ACK_PARAM && r[4] == 4 && !r[5]);
            assert(!s_zeroValid && !s_qCnt && tx_count == tx_checked);
            assert(fd == 31 && !f6 && pushes == 24);
        }
        request_seq = tx_count = tx_checked = 0;
        send_cmd(5);
        expect_reply(0x85, 1, CAN_CLR_OK);
        expect_event(CAN_EV_SELF_START, 0);
        expect_event(CAN_EV_SELF_DONE, 0);
        assert(tx_count == tx_checked && s_zeroValid && fd == 31 && f6 == 1 && zeroed == 1);
    }
}

/* app/3.txt request and two recorded pulse values. The release times are test inputs. */
static void check_log3(void) {
    const uint16_t releases[] = {141, 145, 160};
    uint32_t preflight_ms = 0;
    s_bootDone = s_zeroValid = 1;
    for (unsigned i = 0; i < sizeof(releases) / sizeof(releases[0]); i++) {
        log_release_ms = releases[i];
        done = -1;
        departure_count = 0;
        pending = 3;
        uint32_t batch_start = ms;
        station_step();
        if (i == 0) preflight_ms = run - batch_start;
        const uint8_t *a = expect_frame(0x83, 3);
        assert(a[1] == 0 && a[3] == CAN_ACK_OK && a[4] == 4 && a[5] == 0);
        assert(motor_limit_departing() && fd == 5 * (int)i + 1);
        if (i == 2) assert(run > UINT32_MAX - 160U);
        for (unsigned k = 0; k < 150; k++) {
            station_step();
            if (k == 99) assert(s_lastPos == 91);
        }
        assert(s_lastPos == 205 && motor_fd_reply() == 2 && s_exec == EXEC_WAIT);
        assert(motor_limit_departing() && !s_fault && pushes == 4 * (int)i);
        for (unsigned k = 0; k < 30000 && done < 0; k++) station_step();
        const uint8_t *d = expect_frame(0x84, 3);
        assert(!d[1] && d[3] == CAN_DONE_OK && d[4] == 4 && d[5] == 97);
        assert(fd == 5 * (int)(i + 1) && pushes == 4 * (int)(i + 1) && !f6_attempts);
        assert(s_zeroValid && !goal && !s_qCnt && !s_fault && tx_count == tx_checked);
        query_departure();
        uint8_t diag[12];
        read_debug_payload(diag, sizeof(diag));
        assert(diag[0] == 3 && diag[1] == 3 && diag[2] == 2 && !diag[3]);
        assert(256U * diag[4] + diag[5] == log_release_ms);
        assert(256U * diag[6] + diag[7] == log_release_ms + 10U);
        assert(read_i32(diag + 8) == (i == 2 ? 233 : 205));
        if (i == 1) ms = UINT32_MAX - preflight_ms - 145U; /* cross SysTick wrap mid-departure */
    }
}

static void check_station(void) {
    uint8_t reason = 0;
    int ok = mode == ST_BOUNCE || mode == ST_NO_ACK || mode == ST_STALE_ACK || mode == ST_PAYLOAD ||
             mode == ST_RELEASE_300 || mode == ST_POS_EDGE || mode == ST_NEG_EDGE ||
             mode == ST_DROP_SPACED || mode == ST_LIVE_RELEASE;
    station_target = motor_mm_to_pulse(125); /* task mock requests station 9 */
    s_bootDone = s_zeroValid = 1;
    if (mode == ST_NONZERO) station_start = motor_mm_to_pulse(10);
    if (mode == ST_LATE_DISTANCE) {
        /* 28-byte snapshot carries absolute 32, 12-byte departure record carries its delta. */
        station_start = s_zeroRef = 21;
        station_target += station_start;
    }
    if (mode == ST_WRONG_SLOT) s_lastSlot = 2;
    if (mode == ST_NEGATIVE) {
        station_start = motor_mm_to_pulse(245);
        s_lastSlot = 17;
    }
    if (mode == ST_STALE_ACK) {
        append_reply(0xfd, 0xe2);
        motor_rx_task();
        assert(motor_fd_reply() == 0xe2);
    }
    pending = 3;
    station_step();
    const uint8_t *a = expect_frame(0x83, 3);
    assert(a[1] == 1 && a[3] == CAN_ACK_OK && a[4] == 1 && !a[5]);
    if (mode == ST_LIVE_RELEASE) {
        while (ms - run < 59) station_step();
        query_departure();
        expect_departure(1, 0, 55, UINT16_MAX, 120);
        assert(motor_limit_departing() && fd == 1 && !first_fe);
    }
    for (unsigned k = 0; k < CAN_MOVE_TIMEOUT_MS + 2000 && done < 0; k++) station_step();
    for (size_t k = 0; k < departure_count; k++)
        assert(departure_samples[k] == (k ? 100 + (k - 1) * 10 : 50));
    if (mode == ST_RELEASE_300) assert(departure_count >= 21);
    if (mode == ST_DROP_SPACED) assert(departure_count == 6);
    assert(done >= 0 && !pending && !s_qCnt && s_exec == EXEC_IDLE && !running);
    assert(!f6_attempts && !unlocks && !enabled && !zeroed && !motor_limit_departing());
    if (mode == ST_PARK_ONCE || mode == ST_PARK_MOVING) {
        assert(fd_attempts == 2 && fd == 2 && pushes == 1);
        if (mode == ST_PARK_MOVING) {
            assert(!s_zeroValid && aborted && pass_samples > 3);
            expect_fault(CAN_F_POSITION, CAN_LV_FATAL, CAN_SRC_MOTOR, 0x0400);
        } else {
            assert(s_zeroValid && !s_fault && pass_samples == 4);
        }
        const uint8_t *d = expect_frame(0x84, 3);
        assert(d[1] == 1 && d[4] == 1 && d[5] == 9 && tx_count == tx_checked);
        assert(d[3] == (mode == ST_PARK_ONCE ? CAN_DONE_OK : CAN_DONE_PARK_FAIL));
        return;
    }
    if (ok) {
        assert(fd_attempts == 2 && fd == 2 && pushes == 1 && s_zeroValid && !s_fault);
        if (mode == ST_BOUNCE) assert(saw_bounce);
        else if (!release_test()) assert(!motor_fd_reply());
    } else {
        assert(pushes == (mode == ST_DURING_PUSH || mode == ST_RETRACT_LIMIT) && !s_zeroValid);
        assert(fd_attempts == (mode != ST_NONZERO && mode != ST_PRECHECK && mode != ST_WRONG_SLOT));
        assert(fd == fd_attempts - (mode == ST_TX_FAILED));
    }
    switch (mode) {
    case ST_HELD: case ST_DISTANCE: case ST_RELEASE_301: case ST_REBOUND_305:
    case ST_REVERSE: case ST_DROP_TWICE: case ST_DROP_AFTER_VALID:
    case ST_LATE_DISTANCE: case ST_REBOUND_DISTANCE:
        reason = 6;
        break;
    case ST_REHIT: case ST_REBOUND_AT_TEN: case ST_NONZERO: case ST_NEGATIVE: case ST_SETTLE: case ST_PRE_PUSH:
    case ST_DURING_PUSH: case ST_RETRACT_LIMIT: case ST_WRONG_SLOT:
        reason = 5;
        break;
    case ST_TX_FAILED: reason = 4; break;
    case ST_REJECT_E2: case ST_LATE_E2: case ST_FE_TX_FAILED: case ST_FE_TX_STUCK:
    case ST_FE_MANUAL: reason = 0xe2; break;
    case ST_REJECT_EE: case ST_SPLIT_EE: reason = 0xee; break;
    case ST_STUCK: reason = 3; break;
    case ST_LOST_POS: reason = 2; break;
    case ST_PRECHECK: reason = 1; break;
    case ST_STOP: case ST_CANCEL_RELEASE:
        assert(aborted && s_userStop && !s_fault && first_fe == run + (mode == ST_STOP ? 30 : 75));
        break;
    default: assert(ok);
    }
    int limit = reason == 5 || reason == 6;
    int fatal = limit || mode == ST_FE_TX_FAILED || mode == ST_FE_TX_STUCK;
    if (mode == ST_FE_MANUAL) {
        assert(s_userStop && aborted);
    } else if (limit) {
        expect_fault(CAN_F_HOME_TIMEOUT, CAN_LV_FATAL, CAN_SRC_MOTOR, 0x0600);
        assert(s_state == CAN_ST_FAULT && aborted);
    } else if (fatal) {
        expect_fault(CAN_F_MOTOR_PWR, CAN_LV_FATAL, CAN_SRC_MOTOR, 0x0800);
        assert(s_state == CAN_ST_FAULT && aborted);
    } else if (reason) {
        expect_fault(CAN_F_POSITION, CAN_LV_ERR, CAN_SRC_MOTOR, reason);
        assert(s_state == CAN_ST_IDLE);
    }
    const uint8_t *d = expect_frame(0x84, 3);
    assert(d[1] == 1 && d[4] == (ok || mode == ST_RETRACT_LIMIT) && d[5] == 9);
    assert(d[3] == (ok ? CAN_DONE_OK : (mode == ST_STOP || mode == ST_FE_MANUAL ||
                    mode == ST_CANCEL_RELEASE) ?
                    CAN_DONE_STOPPED : fatal ? CAN_DONE_FAULT : CAN_DONE_MOVE_FAIL));
    if (reason) check_station_debug(reason, limit, fatal);
    if (mode == ST_STOP || mode == ST_CANCEL_RELEASE) {
        ms += CAN_CALIB_PERIOD_MS + 50000;
        station_step();
        assert(!pushes && fd_attempts == 1 && !running && !s_zeroValid);
    }
    assert(tx_count == tx_checked && !f6_attempts && !unlocks && !enabled && !zeroed);
    query_departure();
    check_departure();
}

static void check_pass_samples(int limit) {
    static const uint8_t confirmed[] = {
        0x35, 0x32, 0x36, 0x35, 0x32, 0x36, 0x35, 0x32, 0x36, 0x3a, 0x3b
    };
    /* A limit hit also needs the final 32 readback after zeroing. */
    size_t required = sizeof(confirmed) + limit;
    assert(pass_query_count >= required);
    assert(!memcmp(&pass_query[pass_query_count - required], confirmed, sizeof(confirmed)));
    if (limit) {
        assert(pass_query[pass_query_count - 1] == 0x32);
        assert(hit && next_fe && next_fe - hit <= 1 && zero_time > next_fe);
    }
    switch (mode) {
    case PASS_MOVING_ONCE: case PASS_LATE_LIMIT:
        assert(pass_samples == 4);
        break;
    case PASS_DROP_SPEED_ONCE: case PASS_DROP_PULSES_ONCE:
    case PASS_DROP_SENSOR_ONCE: case PASS_LATE_LIMIT_SENSOR:
        assert(pass_samples == 6);
        break;
    default:
        assert(pass_samples == 3);
    }
}
static void check_pass_return(void) {
    int limit = mode == PASS_LATE_LIMIT || mode == PASS_LATE_LIMIT_SENSOR;
    int stopped = mode == PASS_ABORT || mode == PASS_ABORT_SETTLE;
    int ok = mode == PASS_COORD || limit || mode == PASS_MOVING_ONCE ||
             mode == PASS_DROP_SPEED_ONCE || mode == PASS_DROP_PULSES_ONCE ||
             mode == PASS_DROP_SENSOR_ONCE || mode == PASS_ENCODER_WRAP;
    uint8_t detail = 0, reason = MOTOR_HOME_ERR_NONE;
    s_bootDone = 1;
    s_state = CAN_ST_CALIB;
    if (mode == PASS_TIMEOUT_WRAP) ms = UINT32_MAX - 400U;
    assert(test_lc_return_zero() == ok);
    uint32_t elapsed = ms - first_fe;
    assert(fd == 1 && !f6_attempts && first_fe && !running && !enabled && !unlocks);
    assert(zeroed == limit);
    if (mode != PASS_LIMIT_FAIL) {
        assert(pass_samples && pass_first_sample - first_fe >= LC_RETURN_SETTLE_MS);
        assert(elapsed <= 600U);
    }
    if (ok) check_pass_samples(limit);
    const uint8_t *start = expect_frame(0x88, 3);
    assert(start[3] == CAN_EV_RETURN0 && !start[4] && !start[5]);
    if (stopped) {
        expect_reply(0x84, 1, CAN_DONE_STOPPED);
        assert(aborted && s_userStop && !s_fault && !s_faultLv);
        if (mode == PASS_ABORT_SETTLE) {
            assert(pass_samples == 2 && pass_stop_request);
            assert(next_fe && next_fe - pass_stop_request <= MOTOR_HOME_RX_TIMEOUT_MS);
        }
    }
    const uint8_t *end = expect_frame(0x88, 3);
    assert(end[3] == CAN_EV_RETURN0 && end[4] == (ok ? (zeroed ? 2 : 1) : 3));
    switch (mode) {
    case PASS_DRIFT: case PASS_LATE_DRIFT:
        assert(pass_samples == (mode == PASS_DRIFT ? 1U : 3U));
        detail = 1;
        break;
    case PASS_LOST_SPEED: detail = 2; break;
    case PASS_MOVING: case PASS_TIMEOUT_WRAP: detail = 3; break;
    case PASS_LIMIT_FAIL: detail = 4; break;
    case PASS_LOST_PULSES: case PASS_LOST_SENSOR: case PASS_PULSE_JITTER: case PASS_SENSOR_DRIFT:
        detail = 5;
        break;
    case PASS_DRIVER: reason = MOTOR_HOME_ERR_DRIVER; break;
    case PASS_ABORT: case PASS_ABORT_SETTLE: reason = MOTOR_HOME_ERR_ABORT; break;
    case PASS_SPEED_TX: reason = MOTOR_HOME_ERR_TX; break;
    default: assert(ok);
    }
    if (detail == 2 || detail == 3 || detail == 5) {
        assert(elapsed == 600U && pass_samples > 3);
        assert(last_query - first_fe < 600U);
    }
    if (detail) reason = MOTOR_HOME_ERR_NOSTOP;
    assert(end[5] == detail && motor_home_last_error() == reason);
    assert(motor_home_last_limit() == (mode == PASS_LIMIT_FAIL || limit));
    if (!ok && !stopped) {
        can_report_home_fail();
        expect_fault(mode == PASS_DRIVER ? CAN_F_MOTOR_STALL :
                     mode == PASS_SPEED_TX ? CAN_F_MOTOR_PWR : CAN_F_POSITION,
                     CAN_LV_FATAL, CAN_SRC_MOTOR, (reason << 8) | (mode == PASS_DRIVER));
    }
    if (!ok) {
        ms += CAN_CALIB_PERIOD_MS + 50000;
        can_task();
        assert(fd == 1 && !f6_attempts && !zeroed && !enabled && !unlocks && !running);
    }
    assert(tx_checked == tx_count);
}
int main(int argc, char **argv) {
    if (argc == 1) { printf("%d\n", MAX_CASE); return 0; }
    assert(argc == 2);
    mode = (enum scenario)atoi(argv[1]);
    assert(mode >= 0 && mode < MAX_CASE);
    ms = 1;
    can_init();
    if (mode == ST_LOG_TASK) {
        check_log_task();
        return 0;
    }
    if (mode == ST_LOG3) {
        check_log3();
        return 0;
    }
    if (station_mode()) {
        check_station();
        return 0;
    }
    if (mode >= PASS_COORD) {
        check_pass_return();
        return 0;
    }
    if (mode == FAST_LIMIT || mode == FAST_FAILURE) {
        s_bootDone = s_zeroValid = 1;
        s_state = CAN_ST_HOMING;
        assert(can_return_zero(1U) == (mode == FAST_LIMIT));
        assert(fd == 1 && !f6 && !unlocks && !enabled && !running);
        return 0;
    }
    if (mode == MANUAL_HOME || mode == MANUAL_STOP) {
        /* No stored reference in mock flash. A manual 09 must use slow homing. */
        s_bootDone = 1;
        send_cmd(9);
        expect_reply(0x8b, 1, CAN_GZ_ACCEPT);
        if (mode == MANUAL_STOP) expect_reply(0x84, 2, CAN_DONE_STOPPED);
        expect_reply(0x8b, 1, mode == MANUAL_HOME ? CAN_GZ_ARRIVED : CAN_GZ_FAIL);
        assert(tx_checked == tx_count && s_state == CAN_ST_IDLE && !s_fault);
        assert(s_zeroValid == (mode == MANUAL_HOME) && !restored && f6 == 1 && !running);
        if (mode == MANUAL_STOP) expect_no_retry();
        return 0;
    }
    if (mode == CLEAR_POSITION) {
        /* Latest startup log: position L3, then a single 05 and no 09. */
        s_bootDone = 1;
        motor_home_begin_return();
        motor_home_fail_return(MOTOR_HOME_ERR_NOSTOP);
        can_report_home_fail();
        expect_fault(CAN_F_POSITION, CAN_LV_FATAL, CAN_SRC_MOTOR, 0x0400);
        assert(tx_checked == tx_count);
        tx_checked = tx_count = 0;
        send_cmd(5);
        expect_reply(0x85, 1, CAN_CLR_OK);
        expect_event(CAN_EV_SELF_START, 0);
        expect_event(CAN_EV_SELF_DONE, 0);
        assert(tx_checked == tx_count && !s_fault && s_state == CAN_ST_IDLE);
        assert(s_zeroValid && zeroed == 1 && f6 == 1 && !fd && !running);
        return 0;
    }
    can_raise_fault(CAN_F_OVERCURRENT, CAN_LV_FATAL, CAN_SRC_POWER, 3282);
    send_cmd(9);
    expect_fault(CAN_F_OVERCURRENT, CAN_LV_FATAL, CAN_SRC_POWER, 3282);
    expect_reply(0x8b, 1, CAN_GZ_FAIL);
    assert(tx_count == tx_checked && !f6 && !enabled && !servo && !restored);
    tx_count = tx_checked = request_seq = 0;

    if (mode == STOP_CLEAR) {
        queued = 5;
        send_cmd(4);
        expect_reply(0x84, 1, CAN_DONE_STOPPED);
        expect_reply(0x85, 2, CAN_CLR_FAIL);
        assert(aborted && s_userStop && !current_clears && s_faultLv == CAN_LV_FATAL);
        expect_not_started();
        return 0;
    }
    if (mode == STOP_RECOVERY) stop_at = ms + 60;
    if (mode == QUEUED_CLEAR_HOME) queued = 9;
    if (mode == QUEUED_CLEAR_TASK) queued = 3;
    if (mode == CLEAR_STOP) queued = 4;
    if (mode == DOUBLE_CLEAR) queued = 5;
    send_cmd(5);
    if (mode == BLOCKED_CLEAR || mode == BAD_CLEAR_LEN) {
        expect_reply(0x85, 1, CAN_CLR_FAIL);
        assert(!current_clears && s_faultLv == CAN_LV_FATAL && s_fault == CAN_F_OVERCURRENT);
        expect_not_started();
        return 0;
    }
    expect_reply(0x85, 1, CAN_CLR_OK);
    assert(current_clears == 1 && !s_clearHomePending);
    if (mode == CLEAR_STOP) {
        expect_reply(0x84, 2, CAN_DONE_STOPPED);
        assert(aborted && s_userStop && !s_fault && !s_faultLv);
        expect_not_started();
        return 0;
    }
    if (mode == QUEUED_CLEAR_HOME) expect_reply(0x8b, 2, CAN_GZ_BUSY);
    if (mode == QUEUED_CLEAR_TASK) expect_reply(0x83, 2, CAN_ACK_PARAM);
    if (mode == DOUBLE_CLEAR) expect_reply(0x85, 2, CAN_CLR_OK);
    expect_event(CAN_EV_SELF_START, 0);
    printf("case=%d fault=%d stage=%d F6=%d enable=%d zero=%d\n", mode,
           s_fault, motor_home_last_stage(), f6, enabled, zeroed);
    assert(!running && f6 <= 1 && !fd && enabled <= 1 && unlocks <= 1 && restored <= 1);
    if (mode == NORMAL || mode == LIMIT_HELD || mode == EARLY_LIMIT ||
        mode == DIAGNOSTIC || mode == TASK_OK || mode == ENCODER_WRAP ||
        mode == QUEUED_CLEAR_HOME || mode == QUEUED_STOP_HOME || mode == DOUBLE_CLEAR ||
        mode == CLEAR_AGAIN || mode == QUEUED_CLEAR_TASK || mode == TASK_SEEK) {
        if (mode == TASK_SEEK) expect_reply(0x83, 2, CAN_ACK_PARAM);
        expect_event(CAN_EV_SELF_DONE, 0);
        assert(tx_count == tx_checked && s_zeroValid && zeroed == 1 && zero_time);
        assert(!s_fault && !s_faultLv && s_state == CAN_ST_IDLE && !s_qCnt && s_exec == EXEC_IDLE);
        assert(f6 == (mode != LIMIT_HELD && mode != EARLY_LIMIT));
        assert(enabled == 1 && unlocks == 1 && restored == 1 && servo == 1);
        if (mode == QUEUED_STOP_HOME) {
            queued = 9;
            send_cmd(4);
            expect_reply(0x84, 2, CAN_DONE_STOPPED);
            expect_reply(0x8b, 3, CAN_GZ_BUSY);
            assert(tx_count == tx_checked && f6 == 1 && enabled == 1 && restored == 1);
        }
        if (mode == CLEAR_AGAIN) {
            send_cmd(5);
            expect_reply(0x85, 2, CAN_CLR_OK);
            can_task();
            assert(tx_count == tx_checked && current_clears == 1 && s_zeroValid);
            assert(!s_clearHomePending && s_state == CAN_ST_IDLE && !s_fault);
            assert(f6 == 1 && zeroed == 1 && !fd && enabled == 1 && unlocks == 1);
            assert(restored == 1 && servo == 1);
        }
        if (mode == DIAGNOSTIC) {
            send_cmd(15);
            assert(debug_len == 16);
        }
        if (mode == TASK_OK) {
            send_cmd(3);
            for (int k=0; k<2000 && done < 0; k++) { ms++; can_task(); }
            assert(ack == CAN_ACK_OK && done == CAN_DONE_OK && fd == 2 && f6 == 1);
        }
    } else {
        check_failed_home();
    }
    return 0;
}
