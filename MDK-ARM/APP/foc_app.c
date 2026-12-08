/**
  ******************************************************************************
  * @file    foc_app.c
  * @brief   FOC 综合控制调度实现（力矩电流环 + 速度双闭环 + 位置三闭环完整架构）
  ******************************************************************************
  */

#include "foc_app.h"
#include <math.h>

/* 全局核心对象实例 */
FOC_Encoder_t g_encoder;
FOC_Vbus_t    g_vbus;
FOC_Current_t g_current;
FOC_SVPWM_t   g_svpwm;
FOC_PWM_t     g_pwm;
FOC_Align_t   g_align;
FOC_App_t     g_foc_app;

/**
  * @brief  内部辅助：对称浮点限幅 [-limit, +limit]
  */
__STATIC_INLINE float FOC_AppClampSym(float val, float limit)
{
    if (val > limit)
    {
        return limit;
    }
    if (val < -limit)
    {
        return -limit;
    }
    return val;
}

/**
  * @brief  内部辅助：计算母线完整内切圆最大不失真电压上限 Udc_safe / sqrt(3) * max_mod
  */
__STATIC_INLINE float FOC_AppCalcBusCircleLimit(void)
{
    return FOC_Vbus_GetSafeVoltage(&g_vbus) * FOC_ONE_BY_SQRT3 * g_svpwm.max_mod;
}

/**
  * @brief  内部辅助：计算模式 1（纯力矩/电流环）电压上限 = min(母线圆上限, cur_loop_v_max)
  */
__STATIC_INLINE float FOC_AppCalcTorqueModeVoltageLimit(void)
{
    float u_circle = FOC_AppCalcBusCircleLimit();
    float u_cfg    = g_foc_app.cur_loop_v_max;

    if (u_cfg < 0.5f)
    {
        u_cfg = 0.5f;
    }

    return (u_cfg < u_circle) ? u_cfg : u_circle;
}

/**
  * @brief  内部辅助：一阶斜坡跟踪（用于模式 2 速度环平缓加减速）
  */
__STATIC_INLINE float FOC_AppRampStep(float current, float target, float rate_per_sec, float dt)
{
    float max_step = rate_per_sec * dt;
    float diff     = target - current;

    if (diff > max_step)
    {
        return current + max_step;
    }
    if (diff < -max_step)
    {
        return current - max_step;
    }
    return target;
}

/**
  * @brief  内部辅助：20 kHz 统一电流内环（三大闭环模式共用）
  * @param  id_ref  d 轴目标电流 (A)
  * @param  iq_ref  q 轴目标电流 (A)
  * @param  u_lim   当前允许的圆形电压矢量半径上限 (V)
  * @param  u_dq    输出限幅后的目标电压矢量 (Ud, Uq)
  */
static void FOC_AppRunCurrentLoop(float id_ref, float iq_ref, float u_lim, FOC_DQ_t *u_dq)
{
    float ud_ff = 0.0f;
    float uq_ff = 0.0f;
    float u_sq;

    g_foc_app.u_vec_limit_v = u_lim;
    FOC_PID_SetOutputLimits(&g_foc_app.pid_id, -u_lim, u_lim);
    FOC_PID_SetOutputLimits(&g_foc_app.pid_iq, -u_lim, u_lim);

    /* 可选前馈解耦项（默认关闭，enable_ff = 1 时生效）：
     *   Ud_ff = -omega_e * Ls * Iq
     *   Uq_ff = +omega_e * (Ls * Id + psi_f)
     */
    if (g_foc_app.enable_ff != 0U)
    {
        float omega_e = g_encoder.speed_rad_s * (float)g_encoder.pole_pairs;
        ud_ff = -omega_e * g_foc_app.motor_ls_h * g_current.i_dq_filt.q;
        uq_ff =  omega_e * ((g_foc_app.motor_ls_h * g_current.i_dq_filt.d) + g_foc_app.motor_flux_wb);
    }

    /* 执行 d / q 轴抗积分饱和 PI 调节 */
    u_dq->d = FOC_PID_UpdateFF(&g_foc_app.pid_id, id_ref, g_current.i_dq_filt.d, ud_ff);
    u_dq->q = FOC_PID_UpdateFF(&g_foc_app.pid_iq, iq_ref, g_current.i_dq_filt.q, uq_ff);

    /* 标准圆形电压矢量限幅：确保 sqrt(Ud^2 + Uq^2) <= u_lim，避免进入六边形过调制失真区 */
    u_sq = (u_dq->d * u_dq->d) + (u_dq->q * u_dq->q);
    if (u_sq > (u_lim * u_lim))
    {
        float scale = u_lim / sqrtf(u_sq);
        u_dq->d *= scale;
        u_dq->q *= scale;
        g_foc_app.pid_id.out = u_dq->d;
        g_foc_app.pid_iq.out = u_dq->q;
    }
}

/**
  * @brief  内部辅助：按运行模式配置速度环 / 位置环解耦增益
  * @note   速度模式保留速度环积分以消除恒速静差；位置模式关闭速度环积分并提高比例阻尼，
  *         同时限制位置外环积分幅值，彻底消除双积分相位滞后与齿槽粘滑震荡。
  */
static void FOC_AppApplyLoopGainsForMode(FOC_Mode_t mode)
{
    if (mode == FOC_MODE_POSITION_LOOP)
    {
        g_foc_app.pid_speed.kp    = FOC_APP_POS_SPD_KP;
        g_foc_app.pid_speed.ki    = FOC_APP_POS_SPD_KI;
        g_foc_app.pid_pos.kp      = FOC_APP_POS_KP;
        g_foc_app.pid_pos.ki      = FOC_APP_POS_KI;
        g_foc_app.pid_pos.int_min = -FOC_APP_POS_INT_LIMIT_RPM;
        g_foc_app.pid_pos.int_max =  FOC_APP_POS_INT_LIMIT_RPM;
        g_encoder.speed_lpf_alpha = FOC_APP_POS_MODE_LPF;
    }
    else
    {
        g_foc_app.pid_speed.kp    = FOC_APP_SPD_KP;
        g_foc_app.pid_speed.ki    = FOC_APP_SPD_KI;
        g_encoder.speed_lpf_alpha = FOC_APP_SPD_MODE_LPF;
    }
}

/**
  * @brief  内部辅助：20 kHz 三相软件过流保护检测（连续 4 次超限触发急停）
  */
__STATIC_INLINE uint8_t FOC_AppCheckOvercurrent(void)
{
    float ia = fabsf(g_current.i_abc.a);
    float ib = fabsf(g_current.i_abc.b);
    float ic = fabsf(g_current.i_abc.c);

    if ((ia > FOC_APP_OCP_LIMIT_A) || (ib > FOC_APP_OCP_LIMIT_A) || (ic > FOC_APP_OCP_LIMIT_A))
    {
        g_foc_app.ocp_cnt++;
        if (g_foc_app.ocp_cnt >= FOC_APP_OCP_DEBOUNCE_CNT)
        {
            g_foc_app.fault_code = FOC_FAULT_OVERCURRENT;
            FOC_App_EmergencyStop();
            return 1U;
        }
    }
    else
    {
        g_foc_app.ocp_cnt = 0U;
    }

    return 0U;
}

/**
  * @brief  初始化 FOC 全部模块，执行静止零偏校准、母线预采样并启动 20 kHz 控制节拍
  */
void FOC_App_Init(void)
{
    /* 1. 初始化各底层与算法模块 */
    FOC_CORDIC_Init();                                                                      /* STM32G4 硬件 CORDIC */
    VOFA_Init(&huart1);                                                                     /* VOFA+ JustFloat 串口 */
    VOFA_Rx_EnableIT();                                                                     /* 开启 USART1 RXNE 中断接收 VOFA+ 控件指令 */
    FOC_Encoder_Init(&g_encoder, &htim3, FOC_ENC_DEFAULT_POLE_PAIRS, FOC_ENC_DIR_NORMAL);   /* TIM3 正交编码器 */
    FOC_Vbus_Init(&g_vbus, &hadc2, ADC_INJECTED_RANK_3);                                    /* ADC2 JDR3 母线电压 + 单端自校准 */
    FOC_Current_Init(&g_current, &hadc2, FOC_CUR_DEFAULT_POLARITY);                         /* ADC2 JDR1/JDR2 双下桥电流 + JEOS */
    FOC_SVPWM_Init(&g_svpwm, (uint16_t)htim1.Init.Period, FOC_SVPWM_DEFAULT_MAX_MOD);       /* 七段式 SVPWM (max_mod = 0.94) */
    FOC_PWM_Init(&g_pwm, &htim1);                                                           /* TIM1 + EG2104 功率桥（默认全关断） */
    FOC_Align_Init(&g_align, FOC_ALIGN_DEFAULT_UD_V);                                       /* 开机自动极性 + 双向零偏校准 */

    /* 2. 初始化三环控制器：20 kHz 电流环 PI + 1 kHz 速度环 PI + 1 kHz 位置环 P */
    FOC_PID_Init(&g_foc_app.pid_id,
                 FOC_APP_CUR_KP,
                 FOC_APP_CUR_KI,
                 0.0f,
                 FOC_PWM_DT_SEC,
                 -FOC_APP_CUR_LOOP_VMAX_V,
                 FOC_APP_CUR_LOOP_VMAX_V);

    FOC_PID_Init(&g_foc_app.pid_iq,
                 FOC_APP_CUR_KP,
                 FOC_APP_CUR_KI,
                 0.0f,
                 FOC_PWM_DT_SEC,
                 -FOC_APP_CUR_LOOP_VMAX_V,
                 FOC_APP_CUR_LOOP_VMAX_V);

    FOC_PID_Init(&g_foc_app.pid_speed,
                 FOC_APP_SPD_KP,
                 FOC_APP_SPD_KI,
                 0.0f,
                 FOC_APP_OUTER_LOOP_DT_SEC,
                 -FOC_APP_SPEED_MAX_IQ_A,
                 FOC_APP_SPEED_MAX_IQ_A);

    FOC_PID_Init(&g_foc_app.pid_pos,
                 FOC_APP_POS_KP,
                 FOC_APP_POS_KI,
                 FOC_APP_POS_KD,
                 FOC_APP_OUTER_LOOP_DT_SEC,
                 -FOC_APP_POS_MAX_SPEED_RPM,
                 FOC_APP_POS_MAX_SPEED_RPM);
    g_foc_app.pid_pos.int_min = -FOC_APP_POS_INT_LIMIT_RPM;
    g_foc_app.pid_pos.int_max =  FOC_APP_POS_INT_LIMIT_RPM;

    g_foc_app.mode               = FOC_MODE_IDLE;
    g_foc_app.fault_code         = FOC_FAULT_NONE;
    g_foc_app.target_id_a        = FOC_APP_DEFAULT_ID_REF_A;
    g_foc_app.target_iq_a        = FOC_APP_DEFAULT_IQ_REF_A;
    g_foc_app.cur_loop_v_max     = FOC_APP_CUR_LOOP_VMAX_V;
    g_foc_app.enable_ff          = 0U;
    g_foc_app.motor_ls_h         = FOC_APP_MOTOR_LS_H;
    g_foc_app.motor_flux_wb      = FOC_APP_MOTOR_FLUX_WB;
    g_foc_app.u_vec_limit_v      = FOC_APP_CUR_LOOP_VMAX_V;

    g_foc_app.target_speed_rpm   = FOC_APP_DEFAULT_SPEED_RPM;
    g_foc_app.speed_ramp_rpm_s   = FOC_APP_SPEED_RAMP_RPM_S;
    g_foc_app.speed_ramp_rpm     = 0.0f;
    g_foc_app.speed_iq_cmd_a     = 0.0f;

    g_foc_app.target_pos_deg     = FOC_APP_DEFAULT_POS_DEG;
    g_foc_app.actual_pos_deg     = 0.0f;
    g_foc_app.pos_speed_cmd_rpm  = 0.0f;

    g_foc_app.target_uq_v        = FOC_APP_SENSORED_UQ_V;
    g_foc_app.openloop_uq_v      = FOC_APP_OPENLOOP_UQ_V;
    g_foc_app.openloop_omega_e   = FOC_APP_OPENLOOP_OMEGA_E;
    g_foc_app.openloop_theta_rad = 0.0f;
    g_foc_app.outer_div_cnt      = 0U;
    g_foc_app.ocp_cnt            = 0U;
    g_foc_app.last_loop_tick_ms  = HAL_GetTick();

    /* 3. 功率桥关断零电流状态下：先做 1024 次静止相电流零偏校准（约 3 ms），再预采样母线电压 */
    FOC_Current_CalibrateOffsetBlocking(&g_current);
    for (uint8_t i = 0U; i < 16U; i++)
    {
        FOC_Vbus_SampleBlocking(&g_vbus);
        HAL_Delay(1);
    }

    /* 4. 仅在母线电压处于安全范围 (8V ~ 30V) 时启动自动校准并使能三相功率桥 */
    htim1.Instance->CNT = 0U; /* 确保 TIM1 从 0 向上起步，配合 RCR=1 锁定波谷 (CNT=0) 触发更新中断 */
    if ((g_vbus.is_undervoltage == 0U) && (g_vbus.is_overvoltage == 0U))
    {
        FOC_Align_Start(&g_align, &g_encoder);
        g_foc_app.mode = FOC_MODE_ALIGN;
        FOC_PWM_Enable(&g_pwm);
    }
    else
    {
        g_foc_app.fault_code = (g_vbus.is_overvoltage != 0U) ? FOC_FAULT_OVERVOLTAGE : FOC_FAULT_UNDERVOLTAGE;
    }

    /* 5. 启动 TIM1 20 kHz 更新中断（波谷触发 ADC2 注入采样 -> ADC2 回调执行完整 FOC） */
    FOC_PWM_StartLoopIT(&g_pwm);
}

/**
  * @brief  内部辅助：处理 VOFA+ 控件发来的文本指令 (C/S/P/M)
  */
static void FOC_AppHandleVofaCmd(const VOFA_Cmd_t *cmd)
{
    if (cmd == NULL)
    {
        return;
    }

    switch (cmd->key)
    {
        case 'C': /* 目标电流 Iq_ref (A) */
            g_foc_app.target_iq_a = FOC_AppClampSym(cmd->value, FOC_APP_MAX_I_REF_A);
            break;

        case 'S': /* 目标转速 (RPM) */
            g_foc_app.target_speed_rpm = FOC_AppClampSym(cmd->value, FOC_APP_MAX_SPEED_RPM);
            break;

        case 'P': /* 目标位置 (deg) */
            g_foc_app.target_pos_deg = cmd->value;
            break;

        case 'M': /* 模式选择：0=电流环, 1=速度环, 2=位置环, 其他=停机待机 */
        {
            int32_t m;

            /* 开机自动对齐期间忽略切模式指令，防止打断零偏校准 */
            if (g_foc_app.mode == FOC_MODE_ALIGN)
            {
                break;
            }

            m = (cmd->value >= 0.0f) ? (int32_t)(cmd->value + 0.5f) : (int32_t)(cmd->value - 0.5f);
            if (m == 0)
            {
                FOC_App_SetMode(FOC_MODE_CURRENT_LOOP);
            }
            else if (m == 1)
            {
                FOC_App_SetMode(FOC_MODE_SPEED_LOOP);
            }
            else if (m == 2)
            {
                FOC_App_SetMode(FOC_MODE_POSITION_LOOP);
            }
            else
            {
                FOC_App_EmergencyStop();
            }
            break;
        }

        default:
            break;
    }
}

/**
  * @brief  主循环非实时综合任务：实时解析 VOFA+ 控件指令 + 1000 Hz 保护监控与模式自适应波形上报
  */
void FOC_App_LoopTask(void)
{
    VOFA_Cmd_t cmd;
    uint32_t   now;

    /* 1. 高响应轮询解析 VOFA+ 串口接收环形缓冲区中的所有指令 (C/S/P/M) */
    while (VOFA_Cmd_Poll(&cmd) != 0U)
    {
        FOC_AppHandleVofaCmd(&cmd);
    }

    now = HAL_GetTick();
    if ((now - g_foc_app.last_loop_tick_ms) >= FOC_APP_TELEMETRY_PERIOD_MS)
    {
        float ch_ref = 0.0f;
        float ch_fbk = 0.0f;

        g_foc_app.last_loop_tick_ms = now;

        /* 2. 监控由 20 kHz ADC2 中断实时更新的母线电压，欠压或过压立即急停 */
        if (g_vbus.is_undervoltage != 0U)
        {
            g_foc_app.fault_code = FOC_FAULT_UNDERVOLTAGE;
            FOC_App_EmergencyStop();
        }
        else if (g_vbus.is_overvoltage != 0U)
        {
            g_foc_app.fault_code = FOC_FAULT_OVERVOLTAGE;
            FOC_App_EmergencyStop();
        }

        /* 3. 模式自适应主对比通道（I0 恒为当前模式目标值，I1 恒为当前模式实测值）：
         *    - 模式 0 (电流环): I0 = target_iq_a,    I1 = Iq_filt
         *    - 模式 1 (速度环): I0 = speed_ramp_rpm, I1 = speed_rpm
         *    - 模式 2 (位置环): I0 = target_pos_deg, I1 = actual_pos_deg
         */
        switch (g_foc_app.mode)
        {
            case FOC_MODE_CURRENT_LOOP:
                ch_ref = g_foc_app.target_iq_a;
                ch_fbk = g_current.i_dq_filt.q;
                break;

            case FOC_MODE_SPEED_LOOP:
                ch_ref = g_foc_app.speed_ramp_rpm;
                ch_fbk = g_encoder.speed_rpm;
                break;

            case FOC_MODE_POSITION_LOOP:
                ch_ref = g_foc_app.target_pos_deg;
                ch_fbk = g_foc_app.actual_pos_deg;
                break;

            default:
                ch_ref = (float)g_foc_app.mode;
                ch_fbk = g_encoder.speed_rpm;
                break;
        }

        /* 4. 计算三相桥臂实时相电压马鞍波 (V): Ux = duty_x * Udc */
        {
            float u_dc = g_vbus.vbus_filt_v;
            float u_a  = g_svpwm.duty_a * u_dc;
            float u_b  = g_svpwm.duty_b * u_dc;
            float u_c  = g_svpwm.duty_c * u_dc;

            /* VOFA+ JustFloat 上报 6 通道 (1000 Hz)：
             *   I0    : 当前模式目标值 (ref)
             *   I1    : 当前模式实测值 (fbk)
             *   I2~I4 : Ua / Ub / Uc 三相调制相电压马鞍波 (V)
             *   I5    : 当前模式电压矢量上限 u_vec_limit_v (电流环=2.0V；速度/位置环=Udc/sqrt(3)*max_mod ≈ 6.77V)
             */
            VOFA_JustFloat_Send6(ch_ref,
                                 ch_fbk,
                                 u_a,
                                 u_b,
                                 u_c,
                                 g_foc_app.u_vec_limit_v);
        }
    }
}

/**
  * @brief  紧急停机（立即切断功率桥、复位全部 PID 积分并回到待机态）
  */
void FOC_App_EmergencyStop(void)
{
    FOC_PWM_Disable(&g_pwm);
    FOC_PID_Reset(&g_foc_app.pid_id);
    FOC_PID_Reset(&g_foc_app.pid_iq);
    FOC_PID_Reset(&g_foc_app.pid_speed);
    FOC_PID_Reset(&g_foc_app.pid_pos);
    g_foc_app.speed_ramp_rpm    = 0.0f;
    g_foc_app.speed_iq_cmd_a    = 0.0f;
    g_foc_app.pos_speed_cmd_rpm = 0.0f;
    g_foc_app.u_vec_limit_v     = 0.0f;
    g_foc_app.mode              = FOC_MODE_IDLE;
}

/**
  * @brief  安全无扰切换 FOC 运行模式（三大闭环模式随时互切无冲击）
  */
void FOC_App_SetMode(FOC_Mode_t mode)
{
    if (mode == FOC_MODE_IDLE)
    {
        FOC_App_EmergencyStop();
        return;
    }

    if ((g_vbus.is_undervoltage != 0U) || (g_vbus.is_overvoltage != 0U))
    {
        FOC_App_EmergencyStop();
        return;
    }

    /* 已经在目标模式且功率桥已开启时直接返回，防止重复发送 M=2 意外清零当前目标位置 */
    if ((g_foc_app.mode == mode) && (FOC_PWM_IsEnabled(&g_pwm) != 0U))
    {
        return;
    }

    if (mode == FOC_MODE_ALIGN)
    {
        FOC_Align_Start(&g_align, &g_encoder);
    }
    else if (mode == FOC_MODE_CURRENT_LOOP)
    {
        FOC_PID_Reset(&g_foc_app.pid_id);
        FOC_PID_Reset(&g_foc_app.pid_iq);
    }
    else if (mode == FOC_MODE_SPEED_LOOP)
    {
        FOC_AppApplyLoopGainsForMode(FOC_MODE_SPEED_LOOP);
        FOC_PID_Reset(&g_foc_app.pid_id);
        FOC_PID_Reset(&g_foc_app.pid_iq);
        FOC_PID_Reset(&g_foc_app.pid_speed);
        g_foc_app.speed_ramp_rpm = g_encoder.speed_rpm; /* 从当前转速无扰起步 */
        g_foc_app.speed_iq_cmd_a = 0.0f;
    }
    else if (mode == FOC_MODE_POSITION_LOOP)
    {
        FOC_AppApplyLoopGainsForMode(FOC_MODE_POSITION_LOOP);
        FOC_PID_Reset(&g_foc_app.pid_id);
        FOC_PID_Reset(&g_foc_app.pid_iq);
        FOC_PID_Reset(&g_foc_app.pid_speed);
        FOC_PID_Reset(&g_foc_app.pid_pos);
        /* 从速度环/电流环切入位置环时将当前位置清零为 0°，防止累计几十圈后突然猛烈回转 */
        FOC_Encoder_ResetTotal(&g_encoder);
        g_foc_app.actual_pos_deg    = 0.0f;
        g_foc_app.target_pos_deg    = 0.0f;
        g_foc_app.pos_speed_cmd_rpm = 0.0f;
        g_foc_app.speed_iq_cmd_a    = 0.0f;
    }

    g_foc_app.fault_code = FOC_FAULT_NONE;
    g_foc_app.ocp_cnt    = 0U;
    g_foc_app.mode       = mode;

    if (FOC_PWM_IsEnabled(&g_pwm) == 0U)
    {
        FOC_PWM_Enable(&g_pwm);
    }
}

/**
  * @brief  TIM1 20 kHz 波谷更新中断回调：第一时间触发 ADC2 注入组采样 (IA / IC / VBUS / POT)
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM1)
    {
        /* 在波谷 000 零矢量时刻立刻触发 ADC2 4 通道注入转换（约 1.5 us 后触发 JEOS 回调） */
        HAL_ADCEx_InjectedStart_IT(&hadc2);
    }
}

/**
  * @brief  ADC2 20 kHz 注入序列完成回调（JEOS）：采样 -> 1kHz 位置/速度外环 -> 20kHz 电流内环 -> SVPWM
  */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    uint16_t     raw_ia;
    uint16_t     raw_ic;
    uint16_t     raw_vbus;
    FOC_SinCos_t elec_sc;

    if (hadc->Instance != ADC2)
    {
        return;
    }

    /* 1. 读取 ADC2 注入结果寄存器：JDR1=IA(PA6), JDR2=IC(PA4), JDR3=VBUS(PC5) */
    raw_ia   = (uint16_t)(ADC2->JDR1 & 0x0FFFUL);
    raw_ic   = (uint16_t)(ADC2->JDR2 & 0x0FFFUL);
    raw_vbus = (uint16_t)(ADC2->JDR3 & 0x0FFFUL);

    /* 2. 20 kHz 实时刷新母线电压与编码器角度（同步更新多圈角度 deg） */
    FOC_Vbus_UpdateFromRaw(&g_vbus, raw_vbus);
    FOC_Encoder_Update(&g_encoder);
    g_foc_app.actual_pos_deg = g_encoder.total_angle_rad * FOC_APP_RAD_TO_DEG;

    /* 3. 1 kHz 外环节拍（每 20 次 = 1 ms）：测速 + 超速保护 + 位置环 / 速度环 */
    g_foc_app.outer_div_cnt++;
    if (g_foc_app.outer_div_cnt >= 20U)
    {
        g_foc_app.outer_div_cnt = 0U;
        FOC_Encoder_CalcSpeed(&g_encoder, FOC_APP_OUTER_LOOP_DT_SEC);

        /* 硬超速故障保护（防止失控飞车） */
        if ((FOC_PWM_IsEnabled(&g_pwm) != 0U) && (fabsf(g_encoder.speed_rpm) > FOC_APP_OVERSPEED_RPM))
        {
            g_foc_app.fault_code = FOC_FAULT_OVERSPEED;
            FOC_App_EmergencyStop();
            return;
        }

        if (FOC_PWM_IsEnabled(&g_pwm) != 0U)
        {
            if (g_foc_app.mode == FOC_MODE_SPEED_LOOP)
            {
                /* 模式 2：斜坡限速 -> 速度环 PI -> 输出 Iq_ref */
                float spd_target = FOC_AppClampSym(g_foc_app.target_speed_rpm, FOC_APP_MAX_SPEED_RPM);

                g_foc_app.speed_ramp_rpm = FOC_AppRampStep(g_foc_app.speed_ramp_rpm,
                                                           spd_target,
                                                           g_foc_app.speed_ramp_rpm_s,
                                                           FOC_APP_OUTER_LOOP_DT_SEC);

                g_foc_app.speed_iq_cmd_a = FOC_PID_Update(&g_foc_app.pid_speed,
                                                          g_foc_app.speed_ramp_rpm,
                                                          g_encoder.speed_rpm);
            }
            else if (g_foc_app.mode == FOC_MODE_POSITION_LOOP)
            {
                /* 模式 3：位置外环 (P + ±5° 积分分离 + ±0.15° 死区保积分) -> 速度中环 (纯 P 强阻尼) -> 电流内环 */
                float pos_err = g_foc_app.target_pos_deg - g_foc_app.actual_pos_deg;
                float abs_err = fabsf(pos_err);

                if (abs_err <= FOC_APP_POS_DEADBAND_DEG)
                {
                    /* 进入死区：停止继续积分，保留当前微小积分输出以抵消齿槽吸力，稳定锁定目标角度 */
                    g_foc_app.pid_pos.err       = 0.0f;
                    g_foc_app.pid_pos.prev_err  = 0.0f;
                    g_foc_app.pid_pos.p_term    = 0.0f;
                    g_foc_app.pid_pos.out       = g_foc_app.pid_pos.i_term;
                    g_foc_app.pos_speed_cmd_rpm = g_foc_app.pid_pos.out;
                }
                else
                {
                    if (abs_err > FOC_APP_POS_INT_ZONE_DEG)
                    {
                        /* 大误差快速移行区：清零并屏蔽位置积分，杜绝大阶跃超调 */
                        g_foc_app.pid_pos.ki     = 0.0f;
                        g_foc_app.pid_pos.i_term = 0.0f;
                    }
                    else
                    {
                        /* 精定位区 (|err| <= 10°)：开启受限幅积分消除齿槽静差；
                         * 若误差已过零变号（与历史积分异号），快速泄放反向残余积分，杜绝冲破静摩擦后被甩飞到对侧磁坑
                         */
                        if ((pos_err * g_foc_app.pid_pos.i_term) < 0.0f)
                        {
                            g_foc_app.pid_pos.i_term *= 0.85f;
                        }
                        g_foc_app.pid_pos.ki = FOC_APP_POS_KI;
                    }

                    g_foc_app.pos_speed_cmd_rpm = FOC_PID_Update(&g_foc_app.pid_pos,
                                                                 g_foc_app.target_pos_deg,
                                                                 g_foc_app.actual_pos_deg);
                }

                g_foc_app.speed_iq_cmd_a = FOC_PID_Update(&g_foc_app.pid_speed,
                                                          g_foc_app.pos_speed_cmd_rpm,
                                                          g_encoder.speed_rpm);
            }
        }
    }

    /* 4. 硬件 CORDIC 计算真实电角度 sin/cos，完成双下桥相电流 Clark(AC) + Park 解算 */
    FOC_CORDIC_SinCos(g_encoder.elec_angle_rad, &elec_sc);
    FOC_Current_UpdateFromRaw(&g_current, raw_ia, raw_ic, &elec_sc);

    /* 5. 仅在功率桥使能时执行过流检测与 20 kHz FOC 内环输出 */
    if (FOC_PWM_IsEnabled(&g_pwm) == 0U)
    {
        return;
    }

    /* 6. 软件过流保护（20 kHz 实时检查，连续 4 次超 8 A 立即切断功率桥） */
    if (FOC_AppCheckOvercurrent() != 0U)
    {
        return;
    }

    {
        FOC_DQ_t        u_dq        = {0.0f, 0.0f};
        FOC_AlphaBeta_t u_ab;
        float           theta       = 0.0f;
        uint8_t         use_fast_sc = 0U;

        switch (g_foc_app.mode)
        {
            case FOC_MODE_ALIGN:
            {
                /* 上电自动极性辨识 + 双向零偏对齐校准 */
                FOC_AlignState_t st = FOC_Align_Step20kHz(&g_align, &g_encoder, &u_dq, &theta);
                if (st == FOC_ALIGN_DONE)
                {
                    /* 校准完成：编码器累计角已归零 (0.0°)，按默认模式加载解耦增益并复位全部环路 */
                    FOC_AppApplyLoopGainsForMode(FOC_APP_POST_ALIGN_MODE);
                    FOC_PID_Reset(&g_foc_app.pid_id);
                    FOC_PID_Reset(&g_foc_app.pid_iq);
                    FOC_PID_Reset(&g_foc_app.pid_speed);
                    FOC_PID_Reset(&g_foc_app.pid_pos);
                    g_foc_app.actual_pos_deg    = 0.0f;
                    g_foc_app.speed_ramp_rpm    = 0.0f;
                    g_foc_app.pos_speed_cmd_rpm = 0.0f;
                    g_foc_app.speed_iq_cmd_a    = 0.0f;
                    g_foc_app.mode              = FOC_APP_POST_ALIGN_MODE;
                }
                else if (st == FOC_ALIGN_ERROR)
                {
                    g_foc_app.fault_code = FOC_FAULT_ALIGN_FAILED;
                    FOC_App_EmergencyStop();
                    return;
                }
                break;
            }

            case FOC_MODE_CURRENT_LOOP:
            {
                /* 模式 1：力矩/电流环模式 —— 保留 cur_loop_v_max (2.0V) 防空载飞车 */
                float id_ref = FOC_AppClampSym(g_foc_app.target_id_a, FOC_APP_MAX_I_REF_A);
                float iq_ref = FOC_AppClampSym(g_foc_app.target_iq_a, FOC_APP_MAX_I_REF_A);
                float u_lim  = FOC_AppCalcTorqueModeVoltageLimit();

                FOC_AppRunCurrentLoop(id_ref, iq_ref, u_lim, &u_dq);
                use_fast_sc = 1U;
                break;
            }

            case FOC_MODE_SPEED_LOOP:
            case FOC_MODE_POSITION_LOOP:
            {
                /* 模式 2 & 模式 3：外环已控速/控位，放开至完整母线内切圆极限 (~6.77V @ 12.47V)！ */
                float id_ref = FOC_AppClampSym(g_foc_app.target_id_a, FOC_APP_MAX_I_REF_A);
                float iq_ref = FOC_AppClampSym(g_foc_app.speed_iq_cmd_a, FOC_APP_SPEED_MAX_IQ_A);
                float u_lim  = FOC_AppCalcBusCircleLimit();

                FOC_AppRunCurrentLoop(id_ref, iq_ref, u_lim, &u_dq);
                use_fast_sc = 1U;
                break;
            }

            case FOC_MODE_SENSORED_VOLTAGE:
            {
                /* 备用：有感电压定向开环 */
                u_dq.d      = 0.0f;
                u_dq.q      = FOC_AppClampSym(g_foc_app.target_uq_v, FOC_APP_SENSORED_MAX_V);
                use_fast_sc = 1U;
                break;
            }

            case FOC_MODE_OPENLOOP_VOLTAGE:
            {
                /* 备用：纯开环电压强拖 */
                g_foc_app.openloop_theta_rad += g_foc_app.openloop_omega_e * FOC_PWM_DT_SEC;
                if (g_foc_app.openloop_theta_rad >= FOC_TWO_PI)
                {
                    g_foc_app.openloop_theta_rad -= FOC_TWO_PI;
                }
                else if (g_foc_app.openloop_theta_rad < 0.0f)
                {
                    g_foc_app.openloop_theta_rad += FOC_TWO_PI;
                }

                u_dq.d = 0.0f;
                u_dq.q = FOC_AppClampSym(g_foc_app.openloop_uq_v, FOC_APP_OPENLOOP_MAX_V);
                theta  = g_foc_app.openloop_theta_rad;
                break;
            }

            case FOC_MODE_IDLE:
            default:
                FOC_PWM_Disable(&g_pwm);
                return;
        }

        /* 7. 逆 Park (复用 CORDIC) -> 七段式 SVPWM -> 写入 TIM1 CCR1~CCR3 */
        if (use_fast_sc != 0U)
        {
            FOC_InvPark_Fast(&u_dq, &elec_sc, &u_ab);
        }
        else
        {
            FOC_InvPark(&u_dq, theta, &u_ab);
        }

        FOC_SVPWM_CalcFromVbus(&g_svpwm, &u_ab, &g_vbus);
        FOC_PWM_SetCompare(&g_pwm, &g_svpwm);
    }
}
