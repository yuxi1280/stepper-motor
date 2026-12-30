#ifndef __MOTOR_H__
#define __MOTOR_H__

#include "main.h"

/* ============================================================================
 * 张大头42步进Emm固件 闭环步进/伺服电机 总线驱动 
 * ----------------------------------------------------------------------------
 * 总线:  USART1 (PA04=TX, PA03=RX), 由 uart_driver_init() 初始化
 * 帧:    addr + code + data... + check
 * 默认:  地址 1, 校验 0x6B, 3200 脉冲/圈
 * 限位:  PB4 (低电平=触发)
 * ========================================================================== */

 /* ===== 工位定义(归零后) =====
 * 第1个点距零点 POS_FIRST_MM mm, 之后每点比前一个远 POS_STEP_MM mm:
 共100个工位
 */
#define POS_COUNT            (100U)   /* 钢网工位数 */
#define POS_FIRST_MM         (5U)   /* 第一个工位距零点 mm */
#define POS_STEP_MM          (15U)   /* 工位间距 mm */


#define MOTOR_ADDR_DEFAULT      (1U)    /* 地址 */
#define MOTOR_ADDR_BROADCAST    (0U)    /* 广播地址 */
#define MOTOR_CHECK_BYTE        (0x6B)  /* 校验 */

#define MOTOR_PULSES_PER_REV    (3200U) /* Emm: 3200 脉冲/圈 */
#define MOTOR_MAX_RPM           (3000U)

/* FD 位置模式 运动模式 */
#define MOTOR_MODE_REL_LAST     (0U)    /* 相对上一输入目标位置 */
#define MOTOR_MODE_ABS_ZERO     (1U)    /* 相对坐标零点(绝对) */
#define MOTOR_MODE_REL_CUR      (2U)    /* 相对当前实时位置 */

/* 9A 回零模式(常用) */
#define MOTOR_HOME_NEAREST      (0U)    /* 单圈就近回零 */
#define MOTOR_HOME_DIR          (1U)    /* 单圈方向回零 */
#define MOTOR_HOME_COLLIDE      (2U)    /* 无限位碰撞回零 */

/* ---- 初始化 ---- */
void motor_init(void);

/* ---- 底层 ---- */
void motor_tx(uint8_t addr, uint8_t code, const uint8_t *data, uint8_t len);
uint8_t motor_last_tx_ok(void);           /* 紧跟发送调用检查，1=整帧已入队 */

/* ---- 地址/校验配置 ---- */
void motor_set_addr(uint8_t addr);
uint8_t motor_get_addr(void);
void motor_set_check(uint8_t chk);

/* ---- 通用控制(发往当前地址) ---- */
void motor_enable(uint8_t en);            /* F3: 1=使能锁轴 0=失能松轴 */
void motor_stop(void);                    /* FE: 立即停止 */
void motor_home(uint8_t mode);            /* 9A: 触发回零 */
void motor_clear_alarm(void);             /* 0E: 解除堵转/过流/过热 */
void motor_zero_pos(void);                /* 0A: 当前位置清零 */
void motor_factory_reset(void);           /* 0F: 恢复出厂 */

/* ---- Emm 位置模式 FD(带符号脉冲, 自动拆方向) ---- */
void motor_move_abs(int32_t pulse, uint16_t rpm, uint8_t acc);  /* 绝对位置 */
void motor_move_rel(int32_t pulse, uint16_t rpm, uint8_t acc);  /* 相对位置 */
void motor_move(int8_t dir, uint32_t mag_pulse, uint16_t rpm,
                uint8_t acc, uint8_t mode, uint8_t sync);       /* 原始6参数 */

/* ---- Emm 快速位置 F1/FC (需固件>=V2.0.0) ---- */
void motor_set_profile(uint16_t rpm, uint8_t acc, uint8_t mode, uint8_t sync); /* F1 */
void motor_go(int32_t pulse);             /* FC: 有符号脉冲运动 */

/* ---- Emm 速度模式 F6 ---- */
void motor_speed(int8_t dir, uint16_t rpm, uint8_t acc);  /* dir: 0=正 1=反 */

/* ---- 读取(仅发送查询) ---- */
void motor_req_position(void);            /* 36 */

/* ---- 角度/脉冲换算(1.8°电机/16细分) ---- */
int32_t motor_deg_to_pulse(int32_t deg_x100);  /* deg_x100: 角度*100, 返回脉冲 */

/* ---- 限位开关回零 ----
 * 限位输入: PB4 (低电平=触发)
 */
#define MOTOR_LIMIT_PORT        (GPIO_PORT_B)   /* 限位输入端口 */
#define MOTOR_LIMIT_PIN         (GPIO_PIN_04)   /* 限位输入引脚, 低电平=触发 */
#define MOTOR_LIMIT_SPEED       (60U)          /* 常规回零速度 RPM(零点有效时) */
#define MOTOR_LIMIT_ACC         (100U)          /* 加速度档 */
#define MOTOR_LIMIT_TIMEOUT_MS  (45000U)        /* 常规回零超时(60RPM 走完 1400mm 约 29s) */
/* 开机 / 零点不可靠 / 零点完全丢失时的慢速回零: 10RPM.
 * 1400mm @10RPM(8mm/s) 约 175s, 超时给 210s.
 */
#define MOTOR_SLOW_HOME_RPM       (10U)
#define MOTOR_SLOW_HOME_TIMEOUT_MS (210000U)
/* 回零期间按 SysTick 限制单次查询时间。检测不到位移只停车报错，不自动重发。 */
#define MOTOR_HOME_RX_TIMEOUT_MS (5U)
#define MOTOR_NO_MOVE_TOL_PULSE (100)          /* 1.5mm 容差 */
#define MOTOR_NO_MOVE_MS        (2000U)
#define MOTOR_HOME_FRAME_GAP_MS (4U)           /* 发送完成后留出帧间隔 */
#define MOTOR_HOME_TX_TIMEOUT_MS (10U)

void motor_home_begin_return(void);     /* 快速回程开始，清空上次诊断 */
void motor_home_fail_return(uint8_t err); /* 仅记录快速回程首次错误 */
uint8_t motor_verify_return_stop(int32_t base, uint8_t *detail); /* 坐标回程 FE 后确认静止，迟到触限转入触限收尾 */
uint8_t motor_limit_finish(void);        /* 已触限并发 FE: 停稳/保护/清零/回读校验 */
uint8_t motor_limit_home(void);          /* 常规回零(60RPM) 返回1=成功 0=失败 */
uint8_t motor_limit_home_slow(void);     /* 慢速回零(10RPM): 开机/零点不可靠/丢失时用 */
uint8_t motor_limit_is_active(void);     /* 1=限位开关当前触发(低电平) */
#define MOTOR_LIMIT_RELEASE_MS       (10U)   /* 连续释放后立即恢复低沿停车 */
#define MOTOR_LIMIT_DEPART_MAX_MS   (300U)   /* 最迟开始连续释放的时刻，不含消抖 */
#define MOTOR_LIMIT_DEPART_PULSE     (266)   /* 约 4mm，正向离开时 PB4 仍低的采样上限 */
#define MOTOR_LIMIT_REVERSE_PULSE    (200)   /* 起步反向异常的判据不随正向阈值放宽 */
#define MOTOR_LIMIT_HIT               (1U)
#define MOTOR_LIMIT_NOT_RELEASED      (2U)
/* 仅记录最近一次从已核实零点正向离开的工位 FD。状态值对应 0F 子命令 03。 */
enum {
    MOTOR_DEPART_NONE = 0, MOTOR_DEPART_ACTIVE = 1, MOTOR_DEPART_RELEASED = 2,
    MOTOR_DEPART_TIMEOUT = 3, MOTOR_DEPART_DISTANCE = 4, MOTOR_DEPART_REVERSE = 5,
    MOTOR_DEPART_NO_POSITION = 6, MOTOR_DEPART_CANCELLED = 7
};
typedef struct {
    uint8_t slot, status, bounced;
    uint16_t first_ms, stable_ms;     /* 自 FD 入队起，UINT16_MAX=未观察到 */
    int32_t delta;                    /* 最后有效的 32 相对起点位移，INT32_MIN=无 */
} motor_departure_t;
void motor_limit_begin_departure(uint8_t slot);
void motor_limit_note_position(int32_t start, int32_t position);
const motor_departure_t *motor_limit_last_departure(void);
uint8_t motor_limit_departing(void);
uint8_t motor_limit_bounced(void);
void motor_limit_task(void);             /* 主循环每轮调用: 限位沿检测 */
uint8_t motor_limit_take_hit(void);       /* 读清停车事件，0 或 MOTOR_LIMIT_HIT/NOT_RELEASED */
uint8_t motor_fd_reply(void);             /* 最近一次 FD 独立应答，首个 E2/EE 锁存到下次 FD */

/* ===== 机械参数(示例: 16齿 S3M 同步轮) =====
 * S3M 节距 3.000mm -> 每圈皮带行程 = 16 * 3 = 48mm
 * 电机 3200 脉冲/圈 -> 10 圈 = 32000 脉冲 = 480mm = 48cm
 */
#define PULLEY_MM_PER_REV       (48U)     /* 皮带每圈行程 mm */
#define POS_48CM_MM             (480U)
#define POS_48CM_PULSE          ((int32_t)(((uint32_t)POS_48CM_MM * MOTOR_PULSES_PER_REV) \
                                           / PULLEY_MM_PER_REV))
#define POS_RPM                 (600U)
#define POS_ACC                 (200U)
#define POS_WAIT_MS             (1500U)

int32_t motor_mm_to_pulse(uint32_t mm);   /* 皮带行程 mm -> 电机脉冲 */

#define POS_863MM_MM            (863U)
#define POS_863MM_PULSE         ((int32_t)(((uint32_t)POS_863MM_MM * MOTOR_PULSES_PER_REV) \
                                           / PULLEY_MM_PER_REV))
#define HOME_SETTLE_MS          (500U)    /* 回零后机械稳定 */

void motor_goto_point(uint8_t n);   /* 去第 n 个工位(n 从 1 开始), 内部换算脉冲 */
/* ================= 回读(协议: 地址 + 功能码 + 数据 + 校验) ================= */
#define MOTOR_RX_TIMEOUT_MS   (50U)   /* 单次读取默认超时(ms) */
#define MOTOR_RX_FRAME_MAX    (8U)    /* 手册里最长返回帧 8 字节 */
#define MOTOR_ERR_TIMEOUT     (INT32_MIN)  /* 读取失败的返回值 */

/* 串口接收自愈: 连续这么多次收不到应答, 就重新初始化一次 USART1。
 * 针对"电机能收能动作、但上位机一个字节都收不到, 只有断电重启才恢复"的锁死现象。
 */
#define MOTOR_RX_FAIL_REINIT  (6U)

/* 电机状态标志(0x3A) */
#define MOTOR_ST_OAC_TF       (0x80U) /* 掉电标志 */
#define MOTOR_ST_ESI_RF       (0x20U) /* 右限位 */
#define MOTOR_ST_ESI_LF       (0x10U) /* 左限位 */
#define MOTOR_ST_CGP_TF       (0x08U) /* 堵转保护 */
#define MOTOR_ST_CGI_TF       (0x04U) /* 堵转标志 */
#define MOTOR_ST_PRF_TF       (0x02U) /* 位置到达 */
#define MOTOR_ST_ENS_TF       (0x01U) /* 使能状态 */

/* 回零状态标志(0x3B/0x3C) */
#define MOTOR_ORG_ENC_RDY     (0x01U) /* 编码器正常 */
#define MOTOR_ORG_CAL_RDY     (0x02U) /* 已校准 */
#define MOTOR_ORG_SF          (0x04U) /* 正在回零 */
#define MOTOR_ORG_CF          (0x08U) /* 回零失败 */
#define MOTOR_ORG_OTP_TF      (0x10U) /* 过热保护 */
#define MOTOR_ORG_OCP_TF      (0x20U) /* 过流保护 */

/* ================= 驱动自身保护状态(0x3A + 0x3B) =================
 * 张大头驱动触发堵转/过流/过热保护后会切输出(松轴)并锁存标志, 这期间
 * FD/F6 指令被静默丢弃、0x0A 清零也可能无效。回零/移动后必须读取校验,
 * 否则会把失效坐标当成有效零点。
 */
#define MOTOR_FLT_NONE       (0x0000U)
#define MOTOR_FLT_STALL      (0x0001U)  /* 0x3A Cgp_TF/Cgi_TF 堵转保护 */
#define MOTOR_FLT_OVERCURR   (0x0002U)  /* 0x3B Ocp_TF 过流保护 */
#define MOTOR_FLT_OVERTEMP   (0x0004U)  /* 0x3B Otp_TF 过热保护 */
#define MOTOR_FLT_PWR_LOST   (0x0008U)  /* 0x3A Oac_TF 掉电标志(默认可能为1, 仅上报不判失败) */
#define MOTOR_FLT_DISABLED   (0x0010U)  /* 0x3A Ens_TF=0 驱动未使能(松轴) */
#define MOTOR_FLT_READ       (0x8000U)  /* 状态读取失败 */

/* 会导致回零失败的驱动故障 */
#define MOTOR_FLT_FAIL_MASK  (MOTOR_FLT_STALL | MOTOR_FLT_OVERCURR | \
                              MOTOR_FLT_OVERTEMP | MOTOR_FLT_DISABLED | MOTOR_FLT_READ)

/* 会让零点失效的驱动故障(读取失败只影响本次判定, 未必丢位置) */
#define MOTOR_FLT_ZERO_BAD   (MOTOR_FLT_STALL | MOTOR_FLT_OVERCURR | \
                              MOTOR_FLT_OVERTEMP | MOTOR_FLT_DISABLED)

uint16_t motor_read_faults(void);       /* 读 0x3A/0x3B, 返回 MOTOR_FLT_xxx 位 */

/* 回零失败原因(motor_home_last_error) */
#define MOTOR_HOME_ERR_NONE    (0U)
#define MOTOR_HOME_ERR_TIMEOUT (1U)     /* 限位未触发/超时 */
#define MOTOR_HOME_ERR_ABORT   (2U)     /* 急停/停止中止 */
#define MOTOR_HOME_ERR_DRIVER  (3U)     /* 驱动保护/松轴/状态读不到 */
#define MOTOR_HOME_ERR_NOSTOP  (4U)     /* 坐标停车或触限后没确认停稳 */
#define MOTOR_HOME_ERR_POS     (5U)     /* 归零后坐标回读校验失败 */
#define MOTOR_HOME_ERR_LIMIT   (6U)     /* 触限后限位未保持/消抖确认失败 */
#define MOTOR_HOME_ERR_NOMOVE  (7U)     /* 连续无位移 */
#define MOTOR_HOME_ERR_TX      (8U)     /* 发送未入队或发送超时 */
#define MOTOR_STOP_CONFIRM_MS  (600U)   /* FE 后确认停稳上限，轮间坐标停车含初始等待 */

#define MOTOR_HOME_STAGE_NONE     (0U)
#define MOTOR_HOME_STAGE_PRECHECK (1U)
#define MOTOR_HOME_STAGE_SEEK     (2U)
#define MOTOR_HOME_STAGE_STOP     (3U)
#define MOTOR_HOME_STAGE_LIMIT    (4U)
#define MOTOR_HOME_STAGE_VERIFY   (5U)
#define MOTOR_HOME_STAGE_ZERO     (6U)

uint8_t  motor_home_last_error(void);
uint16_t motor_home_last_faults(void);
uint8_t  motor_home_last_stage(void);
uint8_t  motor_home_last_status(void);       /* 最近一次检查的 3A，0xFF 表示无读数 */
uint8_t  motor_home_last_home_status(void);  /* 最近一次检查的 3B，0xFF 表示无读数 */
uint8_t  motor_home_last_limit(void);        /* 本次是否采到过有效限位 */

#define MOTOR_HOME_ZERO_TOL_PULSE (50)  /* 归零后 0x32 允许残留(0.75mm) */

/* 0x36 实时位置返回值语义(按实测二选一) */
#define MOTOR_POS_MODE_PULSE    (0U)  /* 返回脉冲数, 3200/圈, 可多圈 */
#define MOTOR_POS_MODE_ENCODER  (1U)  /* 返回单圈编码器值, 65536=360°(Emm固件手册写法) */
#define MOTOR_POS_MODE          (MOTOR_POS_MODE_ENCODER)

typedef struct {
    uint16_t fw_ver;      /* 例 200 -> V2.0.0 */
    uint8_t  hw_series;   /* 0=X 系列 1=Y 系列 */
    uint8_t  hw_type;     /* 3=35 / 4=42 / 5=57 */
    uint8_t  hw_ver;      /* 例 14 -> V2.0 */
} motor_version_t;

/* ---- 接收底层 ---- */
void     motor_flush_rx(void);                      /* 丢弃接收缓冲里的残留 */
uint16_t motor_rx_available(void);                  /* 缓冲里还有多少字节 */
void     motor_rx_task(void);                       /* 主循环调用: 消费主动返回帧 */

/* ---- 读取接口(失败返回负数/0xFF) ---- */
int32_t  motor_read_input_pulses(uint32_t timeout_ms);    /* 0x32 输入脉冲数(有符号) */
int32_t  motor_read_position_raw(uint32_t timeout_ms);    /* 0x36 实时位置原始值 */
int32_t  motor_read_position_mdeg(uint32_t timeout_ms);   /* 0x36 换算成 0.001° */
int32_t  motor_read_target_raw(uint32_t timeout_ms);      /* 0x33 目标位置 */
int32_t  motor_read_pos_error_raw(uint32_t timeout_ms);   /* 0x37 位置误差 */
int16_t  motor_read_speed_rpm(uint32_t timeout_ms);       /* 0x35 实时转速(失败 INT16_MIN) */
uint16_t motor_read_enc_raw(uint32_t timeout_ms);         /* 0x31 编码器值(失败 0xFFFF) */
uint8_t  motor_read_status(uint32_t timeout_ms);          /* 0x3A 状态标志(失败 0xFF) */
uint8_t  motor_read_home_status(uint32_t timeout_ms);     /* 0x3B 回零状态 */
uint8_t  motor_read_temp_c(uint32_t timeout_ms);          /* 0x39 驱动温度 */
uint16_t motor_read_bus_volt_mv(uint32_t timeout_ms);     /* 0x24 总线电压 mV */
uint16_t motor_read_bus_current_ma(uint32_t timeout_ms);  /* 0x26 总线电流 mA */
uint16_t motor_read_phase_current_ma(uint32_t timeout_ms);/* 0x27 相电流 mA */
uint8_t  motor_read_version(motor_version_t *ver, uint32_t timeout_ms); /* 0x1F */

/* ---- 到位等待 & 换算 ---- */
uint8_t  motor_wait_arrived(uint32_t timeout_ms);   /* 1=已到位(轮询 Prf_TF) */
int32_t  motor_pulse_to_mm_x100(int32_t pulse);     /* 脉冲 -> 皮带行程 x100 mm */

/* ---- 诊断计数 ---- */
extern volatile uint16_t g_motor_done_cnt;      /* 收到 9F 到位/回零完成次数 */
extern volatile uint32_t g_motor_err_cnt;       /* 收到 E2/EE 次数 */
extern volatile uint8_t  g_motor_last_reply;    /* 最近一次返回码 */


#endif /* __MOTOR_H__ */
