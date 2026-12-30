#ifndef __CAN_H__
#define __CAN_H__

#include "main.h"
#include "can_types.h"
#include "can_proto_if.h"

/* ============================================================================
 * EPS 执行设备 CAN 业务接口 (协议无关)
 * ----------------------------------------------------------------------------
 * 链路层 : can_link.c     (硬件/中断/收发队列)
 * 协议层 : can_proto_v3.c (当前 v3, 见 Eclipse/app/CANv3.txt; 换协议只换适配器)
 * 业务层 : can_app.c      (队列/状态机/自检/标定/故障分级)
 *
 * 本机节点地址在 can_types.h 里的 CAN_NODE_ADDR 配置(1~3)。
 * ========================================================================== */

/* ================= 调试开关 =================
 * 心跳超时监控: 1=打开(整机出厂必须为 1), 0=关闭(CAN 盒台架调试用)
 * 关闭后设备不再判断"上位机掉线", 但收到 0x02 PING 仍然正常回 0x82。
 */
#define CAN_HEARTBEAT_ENABLE    (0U)

/* 调试上报: 1=每 2s 主动发一帧 0x8F, 0=关闭(需要时手动发 0x0F 查询一次) */
#define CAN_DEBUG_REPORT        (0U)

/* 主动校准周期(上电起算的运行时长, 掉电清零)。
 * 正式 24h = 24*60*60*1000。
 * 到点且队列空闲时自动触发一次校准(慢速扫描对比参考位 -> 更新并持久化补偿)。
 */
#define CAN_CALIB_PERIOD_MS     (20UL * 60UL * 60UL * 1000UL)

/* 单工位运动超时(全行程 1.5m @600rpm 约 3s, 留足余量) */
#define CAN_MOVE_TIMEOUT_MS     (15000U)

/* 执行看门狗: 状态机超过这么久一点进展都没有, 就强制收尾(报 0x84 + 0x89)。
 * 覆盖单次运动超时和舵机动作时间。 */
#define CAN_EXEC_STALL_MS       (40000U)

/* ---- 步进到位判定 ----
 * PRF(到位)标志在上一动作结束后是锁存的, 新指令下发瞬间它仍为 1,
 * 所以不能只靠 PRF: 先按距离算出"理论最短运行时间", 时间到了再看 PRF,
 * 并用 0x32 实际位置二次确认。
 */
#define CAN_MOVE_START_MS       (250U)    /* 启动/加速余量 */
#define CAN_MOVE_EXTRA_PCT      (140U)    /* 理论时间 * 1.4 (留加速与余量) */
#define CAN_MOVE_MIN_MS         (300U)    /* 每段最短等待 */
#define CAN_POS_TOL_PULSE       (200)     /* 到位位置容差(约 3mm) */
#define CAN_ARRIVE_SETTLE_MS    (150U)    /* 到位后稳定时间再动舵机 */

/* 工位运动持续未动时停车报错，禁止自动重发。 */
#define CAN_NO_MOVE_MS          (1000U)

/* ---- 舵机动作时序(每个工位一轮) ----
 * 推出 -> 保持 -> 回中 -> 稳定，全部用时间硬等，确保真的推完并回中。
 */
#define CAN_SERVO_PUSH_PWM      (2200U)   /* 推出位置 */
#define CAN_SERVO_MID_PWM       (1500U)   /* 中位 */
#define CAN_SERVO_PUSH_MS       (100U)    /* 推出行程时间(T 参数) */
#define CAN_SERVO_HOLD_MS       (100U)    /* 推到位后保持 */
#define CAN_SERVO_BACK_MS       (100U)    /* 回中行程时间(T 参数) */
#define CAN_SERVO_GAP_MS        (50U)    /* 行程结束后额外等待 */
#define CAN_SERVO_SETTLE_MS     (100U)    /* 回中后稳定 */

/* ---- 初始化 / 主循环 ---- */
void can_init(void);                       /* 时钟、位时序、过滤器、中断 */
void can_task(void);                       /* 主循环每轮调用: 收包/调度/心跳/执行 */
/* 阻塞期间的服务: 收 CAN 并派发(查询类应答) + 跑串口任务, 长了动作也不失联。
 * 已自动注册到 app_service(), motor.c/lc.c 的阻塞循环里调 app_service() 即可。
 */
void can_idle(void);

/* 只读校验驱动，必要时重置已发送完毕的 MCU 串口。 */
uint8_t can_serial_recover(void);

/* ---- 主动上报 (语义接口, 线上编码由当前协议适配器决定) ---- */
void can_report_comp(void);                                    /* 补偿量 */
void can_report_points(void);                                  /* 全部凸点位置(标定完/开机) */
void can_report_event(uint8_t ev, uint8_t res, uint8_t detail);/* 自检/标定事件 */
void can_report_fault(uint8_t code, uint8_t lv, uint8_t src, uint16_t param); /* 故障 */

/* ---- 故障 ---- */
void    can_raise_fault(uint8_t code, uint8_t lv, uint8_t src, uint16_t param);
void    can_estop(void);                   /* 急停: 步进失能 + 舵机释放 + 清队列 */
uint8_t can_fault_code(void);              /* 当前故障码, 0=无 */
uint8_t can_is_fault(void);                /* 1=当前处于故障态 */
void    can_report_debug(void);            /* 调试信息快照(诊断用) */

#endif /* __CAN_H__ */
