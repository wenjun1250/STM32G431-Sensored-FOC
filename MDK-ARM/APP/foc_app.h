/**
  ******************************************************************************
  * @file    foc_app.h
  * @brief   FOC 综合控制调度模块（三大闭环模式齐备：电流环 / 速度环 / 位置环）
  * @note    板载三大闭环模式架构：
  *            1) FOC_MODE_CURRENT_LOOP  : 力矩/电流环（20 kHz Id/Iq PI，保留 cur_loop_v_max 2.0V 防空载飞车）
  *            2) FOC_MODE_SPEED_LOOP    : 速度-电流双闭环（1 kHz 速度 PI -> 20 kHz 电流 PI，放开母线满电压圆）
  *            3) FOC_MODE_POSITION_LOOP : 位置-速度-电流三闭环（1 kHz 位置 P -> 1 kHz 速度 PI -> 20 kHz 电流 PI）
  ******************************************************************************
  */

#ifndef __FOC_APP_H
#define __FOC_APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "foc_cordic.h"
#include "foc_clark.h"
#include "foc_park.h"
#include "vofa_uart.h"
#include "foc_encoder.h"
#include "foc_vbus.h"
#include "foc_current.h"
#include "foc_svpwm.h"
#include "foc_pwm.h"
#include "foc_align.h"
#include "foc_pid.h"

/* 角度换算常量 */
#define FOC_APP_RAD_TO_DEG              (57.2957795130823208768f)   /* 180 / pi */

/* ======================== 运行模式默认配置 ======================== */
/* 校准完成后默认切入的闭环模式：
 *   FOC_MODE_CURRENT_LOOP   -> 模式 1：力矩/电流环
 *   FOC_MODE_SPEED_LOOP     -> 模式 2：速度-电流双闭环
 *   FOC_MODE_POSITION_LOOP  -> 模式 3：位置-速度-电流三闭环
 */
#define FOC_APP_POST_ALIGN_MODE         FOC_MODE_POSITION_LOOP

/* ======================== 1. 电流环（20 kHz，模式 1：力矩模式）参数 ======================== */
#define FOC_APP_CUR_KP                  (0.10f)     /* 电流环比例系数 (V/A) */
#define FOC_APP_CUR_KI                  (100.0f)    /* 电流环连续域积分系数 (V/(A*s)) */

#define FOC_APP_DEFAULT_ID_REF_A        (0.0f)      /* d 轴目标电流 Id_ref = 0 (表贴式 MTPA) */
#define FOC_APP_DEFAULT_IQ_REF_A        (0.40f)     /* 力矩模式默认目标电流 Iq_ref (A) */
#define FOC_APP_MAX_I_REF_A             (5.0f)      /* 目标电流指令安全限幅 (A) */
#define FOC_APP_CUR_LOOP_VMAX_V         (2.00f)     /* 纯力矩模式防空载飞车电压上限 (V)（仅 CURRENT_LOOP 生效） */

/* ======================== 2. 速度环（1 kHz，模式 2：速度双闭环）参数 ======================== */
#define FOC_APP_OUTER_LOOP_DT_SEC       (0.001f)    /* 速度环 / 位置环外环周期 1 ms (1 kHz) */
#define FOC_APP_SPD_KP                  (0.010f)    /* 速度环比例系数 (A / RPM)，匹配 3 ms 低延迟测速窗 */
#define FOC_APP_SPD_KI                  (0.06f)     /* 速度环连续域积分系数 (A / (RPM * s))，减少低速静摩擦积分拉锯 */
#define FOC_APP_DEFAULT_SPEED_RPM       (300.0f)    /* 速度模式默认目标转速 (RPM) */
#define FOC_APP_MAX_SPEED_RPM           (2500.0f)   /* 速度模式目标转速上限 (RPM) */
#define FOC_APP_SPEED_RAMP_RPM_S        (1500.0f)   /* 速度斜坡加速度限制 (RPM/s) */
#define FOC_APP_SPEED_MAX_IQ_A          (3.0f)      /* 速度环输出给电流环的最大力矩电流 (A) */

/* ======================== 3. 位置环（1 kHz，模式 3：位置三闭环）参数 ======================== */
/* 串级三环位置模式优化：
 *   1) 速度内环纯 P (Kp=0.012, Ki=0) 保证无 36 Hz 自激，位置外环提刚度 (Kp=15.0 -> 0.18 A/deg) 直接按住齿槽山顶
 *   2) 配合 ±10° 积分分离 + 过零反向积分快速泄放，彻底消除“憋积分 -> 冲破静摩擦 -> 甩飞对侧坑”的方波跳坑震荡
 */
#define FOC_APP_POS_KP                  (15.0f)     /* 位置环比例系数 (RPM / deg) */
#define FOC_APP_POS_KI                  (20.0f)     /* 位置环积分系数 (RPM / (deg * s))，仅积分分离区内生效 */
#define FOC_APP_POS_KD                  (0.0f)      /* 位置环微分系数（阻尼由速度内环提供） */
#define FOC_APP_POS_INT_ZONE_DEG        (10.0f)     /* 位置环积分分离门限 (±10° 内启用积分消静差) */
#define FOC_APP_POS_INT_LIMIT_RPM       (35.0f)     /* 位置环积分项独立限幅 (±35 RPM，对应保持电流 <= 0.42A) */
#define FOC_APP_POS_DEADBAND_DEG        (0.15f)     /* 位置死区 (±0.15°，约 ±1.7 脉冲)，到位后保留微弱积分维持锁定 */
#define FOC_APP_POS_SPD_KP              (0.012f)    /* 位置模式专用速度内环比例阻尼 (A / RPM)，等效刚度 0.18 A/deg */
#define FOC_APP_POS_SPD_KI              (0.0f)      /* 位置模式专用速度内环积分 (0 = 关闭双积分拉锯震荡) */
#define FOC_APP_SPD_MODE_LPF            (0.15f)     /* 速度模式测速滤波系数（更平滑，抑制磁铁偏心波动） */
#define FOC_APP_POS_MODE_LPF            (0.35f)     /* 位置模式测速滤波系数（低延迟，保证位置阻尼相位裕度） */
#define FOC_APP_DEFAULT_POS_DEG         (360.0f)    /* 位置模式开机默认目标角度 (deg，360° = 正好转 1 整圈停稳) */
#define FOC_APP_POS_MAX_SPEED_RPM       (600.0f)    /* 位置环允许的最大定位移行转速 (RPM) */

/* ======================== 4. 硬件保护与可选前馈参数 ======================== */
#define FOC_APP_OCP_LIMIT_A             (8.0f)      /* 相电流软件过流保护阈值 (A) */
#define FOC_APP_OCP_DEBOUNCE_CNT        (4U)        /* 过流消抖连续采样次数 (200 us) */
#define FOC_APP_OVERSPEED_RPM           (3500.0f)   /* 硬超速故障保护红线 (RPM) */

/* 可选前馈解耦电机模型参数（默认关闭 enable_ff = 0） */
#define FOC_APP_MOTOR_LS_H              (0.000040f) /* 4006 相电感估计值 (40 uH) */
#define FOC_APP_MOTOR_FLUX_WB           (0.0022f)   /* 4006 永磁磁链估计值 (Wb) */

/* 备用电压模式参数 */
#define FOC_APP_SENSORED_UQ_V           (0.65f)
#define FOC_APP_SENSORED_MAX_V          (2.00f)
#define FOC_APP_OPENLOOP_UQ_V           (0.60f)
#define FOC_APP_OPENLOOP_MAX_V          (1.50f)
#define FOC_APP_OPENLOOP_OMEGA_E        (15.0f)

/* 主循环 VOFA+ 上报周期 (1 ms = 1000 Hz) */
#define FOC_APP_TELEMETRY_PERIOD_MS     (1U)

/**
  * @brief  FOC 系统运行模式枚举
  */
typedef enum
{
    FOC_MODE_IDLE = 0,          /* 待机关断态（功率桥关闭） */
    FOC_MODE_ALIGN,             /* 上电自动极性辨识 + 双向零偏校准态 */
    FOC_MODE_OPENLOOP_VOLTAGE,  /* 纯开环电压强拖模式（调试备用） */
    FOC_MODE_SENSORED_VOLTAGE,  /* 有感电压定向模式（调试备用） */
    FOC_MODE_CURRENT_LOOP,      /* 模式 1：力矩/电流环模式（带 2.0V 空载限幅） */
    FOC_MODE_SPEED_LOOP,        /* 模式 2：速度-电流双闭环模式（放开母线满电压圆） */
    FOC_MODE_POSITION_LOOP      /* 模式 3：位置-速度-电流三闭环模式（放开母线满电压圆） */
} FOC_Mode_t;

/**
  * @brief  FOC 系统故障码枚举
  */
typedef enum
{
    FOC_FAULT_NONE = 0,
    FOC_FAULT_UNDERVOLTAGE,     /* 母线欠压 */
    FOC_FAULT_OVERVOLTAGE,      /* 母线过压 */
    FOC_FAULT_OVERCURRENT,      /* 相电流软件过流 */
    FOC_FAULT_OVERSPEED,        /* 机械转速超限 */
    FOC_FAULT_ALIGN_FAILED      /* 编码器校准失败（断线/堵转） */
} FOC_Fault_t;

/**
  * @brief  FOC 顶层运行控制状态结构体
  */
typedef struct
{
    volatile FOC_Mode_t  mode;               /* 当前运行模式 */
    volatile FOC_Fault_t fault_code;         /* 最近一次触发的故障码 */

    /* --- 内环：20 kHz Id / Iq 电流环 PI --- */
    FOC_PID_t            pid_id;             /* d 轴电流环 PI 控制器 */
    FOC_PID_t            pid_iq;             /* q 轴电流环 PI 控制器 */
    volatile float       target_id_a;        /* d 轴目标电流 Id_ref (A)，默认 0.0f */
    volatile float       target_iq_a;        /* 模式 1 目标力矩电流 Iq_ref (A) */
    volatile float       cur_loop_v_max;     /* 模式 1 防空载飞车电压上限 (V) */
    volatile uint8_t     enable_ff;          /* 0: 纯 PI（默认）；1: 开启解耦与反电动势前馈 */
    float                motor_ls_h;         /* 相电感 Ls (H) */
    float                motor_flux_wb;      /* 永磁磁链 psi_f (Wb) */
    float                u_vec_limit_v;      /* 当前实时生效的圆形电压矢量上限 (V) */

    /* --- 中环：1 kHz 速度环 PI --- */
    FOC_PID_t            pid_speed;          /* 速度环 PI 控制器（输入 RPM -> 输出 Iq_ref A） */
    volatile float       target_speed_rpm;   /* 模式 2 目标转速 (RPM) */
    volatile float       speed_ramp_rpm_s;   /* 模式 2 速度斜坡加速度上限 (RPM/s) */
    float                speed_ramp_rpm;     /* 模式 2 斜坡平滑后的瞬时目标转速 (RPM) */
    float                speed_iq_cmd_a;     /* 速度环输出给电流环的目标 Iq_ref (A) */

    /* --- 外环：1 kHz 位置环 P/PD --- */
    FOC_PID_t            pid_pos;            /* 位置环控制器（输入 deg -> 输出期望转速 RPM） */
    volatile float       target_pos_deg;     /* 模式 3 目标机械角度 (deg，支持任意正负多圈，如 360 / 720 / -180) */
    float                actual_pos_deg;     /* 实时多圈累计机械角度 (deg) */
    float                pos_speed_cmd_rpm;  /* 位置环输出给速度环的期望转速 (RPM) */

    /* --- 备用电压模式参数 --- */
    volatile float       target_uq_v;
    volatile float       openloop_uq_v;
    volatile float       openloop_omega_e;
    volatile float       openloop_theta_rad;

    /* --- 内部节拍与保护计数 --- */
    uint16_t             outer_div_cnt;      /* 20 kHz -> 1 kHz 测速 / 速度环 / 位置环分频计数 */
    uint8_t              ocp_cnt;            /* 连续过流采样计数 */
    uint32_t             last_loop_tick_ms;  /* 主循环上次执行时间戳 (ms) */
} FOC_App_t;

/* 导出全局模块对象（便于 Keil Watch 实时调参、切模式与观察） */
extern FOC_Encoder_t g_encoder;
extern FOC_Vbus_t    g_vbus;
extern FOC_Current_t g_current;
extern FOC_SVPWM_t   g_svpwm;
extern FOC_PWM_t     g_pwm;
extern FOC_Align_t   g_align;
extern FOC_App_t     g_foc_app;

/**
  * @brief  初始化整个 FOC 系统，完成相电流零偏校准、母线预采样并启动自动校准与 20 kHz 控制链
  */
void FOC_App_Init(void);

/**
  * @brief  主循环周期任务：欠/过压保护检查与 VOFA+ JustFloat 波形上报
  */
void FOC_App_LoopTask(void);

/**
  * @brief  紧急停机（立即关断三相功率桥、复位全部 PID 积分并切回 IDLE）
  */
void FOC_App_EmergencyStop(void);

/**
  * @brief  安全无扰切换 FOC 运行模式（支持三大闭环模式随时互切）
  */
void FOC_App_SetMode(FOC_Mode_t mode);

/**
  * @brief  快捷设置位置环目标角度（单位：度，支持正负多圈）
  */
__STATIC_INLINE void FOC_App_SetTargetPosDeg(float pos_deg)
{
    g_foc_app.target_pos_deg = pos_deg;
}

/**
  * @brief  快捷设置位置环目标圈数（1.0f = 360°，-2.5f = -900°）
  */
__STATIC_INLINE void FOC_App_SetTargetTurns(float turns)
{
    g_foc_app.target_pos_deg = turns * 360.0f;
}

#ifdef __cplusplus
}
#endif

#endif /* __FOC_APP_H */
