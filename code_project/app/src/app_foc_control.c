/**
 * @file app_foc_control.c
 * @brief 应用层 FOC 控制实现（零点标定 + Q15 d 轴角度强拖）。
 * @details 本文件只保留控制业务：角度积分、零点标定、编码器零点偏置写回。FOC 运算与
 *          三相 PWM 下发全部经服务层函数表 svc_foc_ops：
 *            svc_foc_ops->pf_get_current()      采样电流并刷新 Clarke/Park 观测值
 *            svc_foc_ops->pf_output_dq_pwm()    dq(V) → 逆 Park → SVPWM → 三相占空比计数 → BSP
 *          零点对齐与电流零偏校准由本文件按业务对象阶段字段通过 switch 状态机推进；
 *          FOC 运算和三相 PWM 输出仍经 svc_foc_ops 完成。BSP 外设由 app_system 集中初始化，
 *          本文件在标定时读取编码器并更新其零点偏置。
 *          量纲：dq 电压按服务层基值归一化为标幺值，电角度为 Q15 标幺值。
 */
#include "app_foc_control.h"
#include "bsp_encoder.h"
#include "bsp_current_sense.h"
#include "hal_gpio.h"
#include "hal_tim.h"

#include <stddef.h>
#include <string.h>

/** @brief Q15 电角度一周的计数值。 */
#define APP_FOC_CONTROL_ANGLE_PERIOD_Q15   (32768U)

/** @brief 允许的最大采样次数（用于配置合法性检查）。 */
#define APP_FOC_CONTROL_SAMPLE_COUNT_MAX   (64U)

/** @brief 单次采样允许的连续失败次数上限（超过则判为标定失败）。 */
#define APP_FOC_CONTROL_SAMPLE_RETRY_MAX   (3U)

/** @brief TIM2 时基每微秒计数 2 次（每计数 0.5 us）。 */
#define APP_FOC_CONTROL_TIM2_TICKS_PER_US  (2U)
#define APP_FOC_CONTROL_ALIGN_WAIT_TICKS   (1000000U)

/**
 * @brief 应用 FOC 控制板级配置。
 * @note 对齐电压/保持时间、采样次数/间隔与 d 轴强拖电压/频率是电气参数的占位值，需按实际
 *       电机实测调整；强拖频率必须为 PWM 开关频率的整数约数。
 */
static const app_foc_control_config_t s_app_foc_control_config = {
    .encoder_resolution_bits = 14U,
    .zero_align_voltage_q15 = PLAT_IQ(0.2f),
    .zero_align_time_ticks = APP_FOC_CONTROL_ALIGN_WAIT_TICKS,
    .zero_align_sample_count = 16U,
    .zero_align_sample_interval_ticks = 2000U,  /* TIM2 0.5 us/tick，即 1 ms */
    .open_loop_ud_q15 = PLAT_IQ(0.2f),
    .open_loop_frequency_hz = 1U,       // 1Hz-20Hz
    .open_loop_adc_irq_count = 0U,
    .open_loop_angle_step_q15 = 0,
    .p_user_data = NULL
};

/** @brief 板级应用 FOC 控制对象（单实例）。 */
app_foc_control_t app_foc_control_motor = {0};

/**
 * @brief 判断对象指针是否可用。
 * @param p_object 应用 FOC 控制对象指针。
 * @return true 可用。
 */
static bool app_foc_control_is_object_valid(const app_foc_control_t *p_object)
{
    return (p_object != NULL);
}

/**
 * @brief 把服务层状态码映射为本层状态码。
 * @param status 服务层返回的状态码。
 * @return 对应的应用层状态码。
 */
static app_foc_control_status_enum app_foc_control_map_status(svc_foc_status_enum status)
{
    switch (status) {
    case svc_foc_ok:
        return app_foc_control_ok;
    case svc_foc_err_param:
        return app_foc_control_err_param;
    case svc_foc_err_unsupported:
        return app_foc_control_err_unsupported;
    case svc_foc_err_state:
    default:
        return app_foc_control_err_state;
    }
}

/**
 * @brief 计算两个机械角计数之间的最短弧差（跨 0/单圈计数 边界安全）。
 * @details 结果落在 ±(单圈计数/2] 之内：把差值按单圈计数取模后，超过半圈的一侧折算成
 *          负值。用于多次采样求均值时避免零点位于边界处导致均值跳变。
 * @param sample_counts 本次采样机械角（计数）。
 * @param reference_counts 参考点机械角（计数）。
 * @param resolution 单圈计数。
 * @return 最短弧差（计数，带符号）。
 */
/**
 * @brief 将角度样本转换为相对参考角的最短有符号弧差。
 * @details 编码器角度按单圈计数回绕；把差值折算到半圈范围内，避免样本跨零点时
 *          被误认为相差接近整整一圈。
 */
static int32_t app_foc_control_angle_delta(uint32_t sample_counts,
                                           uint32_t reference_counts,
                                           uint16_t resolution)
{
    int32_t period = (int32_t)resolution;
    int32_t half_period = period / 2;
    int32_t delta = (int32_t)sample_counts - (int32_t)reference_counts;

    delta %= period;
    if (delta > half_period) {
        delta -= period;
    } else if (delta < -half_period) {
        delta += period;
    }

    return delta;
}

/**
 * @brief 读取 TIM2 并计算距上次轮询的 tick 数（含 ARR 回绕）。
 * @note 调用间隔必须短于 TIM2 一次完整周期，否则单次计数差无法识别多次回绕。
 */
static bool app_foc_control_get_elapsed_tim2_ticks(app_foc_control_t *p_object,
                                                    uint16_t *p_elapsed_ticks)
{
    uint16_t counter;
    uint16_t period = (uint16_t)(hal_tim_timebase.config.time_base.period + 1U);

    if ((p_object == NULL) || (p_elapsed_ticks == NULL) || (period == 0U) ||
        (hal_tim_ops->pf_get_counter(&hal_tim_timebase, &counter) != hal_tim_ok)) {
        return false;
    }

    *p_elapsed_ticks = (counter >= p_object->zero_align_last_counter)
        ? (uint16_t)(counter - p_object->zero_align_last_counter)
        : (uint16_t)(period - p_object->zero_align_last_counter + counter);
    p_object->zero_align_last_counter = counter;
    return true;
}

static app_foc_control_status_enum app_foc_control_align_start(
    app_foc_control_t *p_object)
{
    svc_foc_value_t angle_pu = {0};
    svc_foc_value_t align_voltage_q15 = {0};
    svc_foc_value_t zero_voltage_q15 = {0};

    /* PWM 仍关闭时采集 U/V 相零电流 ADC 值并写入后续去偏置基准。 */
    if (bsp_current_sense_ops->pf_calibrate(&bsp_current_sense_three_phase)
        != bsp_current_sense_ok) {
        p_object->zero_align_state = app_foc_control_align_error;
        p_object->state = app_foc_control_state_error;
        return app_foc_control_err_state;
    }

    /* 先取得计时起点，避免时基读取失败时已经施加对齐电压。 */
    if (hal_tim_ops->pf_get_counter(&hal_tim_timebase,
                                    &p_object->zero_align_last_counter) != hal_tim_ok) {
        p_object->zero_align_state = app_foc_control_align_error;
        p_object->state = app_foc_control_state_error;
        return app_foc_control_err_state;
    }

    angle_pu.q_value = 0;
    align_voltage_q15.q_value = p_object->config.zero_align_voltage_q15;
    zero_voltage_q15.q_value = 0;
    if (app_foc_control_map_status(
            svc_foc_ops->pf_output_dq_pwm(&svc_foc_motor, align_voltage_q15,
                                          zero_voltage_q15, angle_pu))
        != app_foc_control_ok) {
        p_object->zero_align_state = app_foc_control_align_error;
        p_object->state = app_foc_control_state_error;
        return app_foc_control_err_state;
    }
    p_object->zero_align_elapsed_ticks = 0U;
    p_object->zero_align_sample_elapsed_ticks = 0U;
    p_object->zero_align_sample_index = 0U;
    p_object->zero_align_retry_count = 0U;
    p_object->zero_align_reference_counts = 0U;
    p_object->zero_align_delta_sum = 0;
    p_object->zero_align_state = app_foc_control_align_energizing;
    p_object->state = app_foc_control_state_running;
    return app_foc_control_ok;
}

/**
 * @brief 根据多次机械角采样求零点偏置，更新编码器并撤掉对齐电压。
 * @details 先以参考样本加平均最短弧差求机械角均值，再按编码器校正关系
 *          (raw + zero_offset) mod resolution = 0 反算单圈内的零点偏置。
 */
static app_foc_control_status_enum app_foc_control_align_finish(
    app_foc_control_t *p_object)
{
    svc_foc_value_t angle_pu = {0};
    svc_foc_value_t zero_voltage_q15 = {0};
    int32_t resolution = (int32_t)p_object->encoder_resolution;
    int32_t sample_count = (int32_t)p_object->config.zero_align_sample_count;
    int32_t average_counts;

    if ((resolution <= 0) || (sample_count <= 0)) {
        return app_foc_control_err_param;
    }

    /* 用参考角加平均最短弧差求均值，避免角度跨单圈边界时算术平均失真。 */
    average_counts = ((int32_t)p_object->zero_align_reference_counts
                      + (p_object->zero_align_delta_sum / sample_count)) % resolution;
    if (average_counts < 0) {
        average_counts += resolution;
    }

    /* 令对齐位置校正后为零： (average_counts + offset) mod resolution = 0。 */
    p_object->zero_offset_counts = (uint32_t)((resolution - average_counts) % resolution);
    bsp_encoder_mt6701.config.zero_offset = p_object->zero_offset_counts;
    bsp_encoder_mt6701.config.is_zero_aligned = true;
    if (bsp_encoder_mt6701_ops->pf_get_electrical_angle(&bsp_encoder_mt6701)
        != bsp_encoder_ok) {
        bsp_encoder_mt6701.config.is_zero_aligned = false;
        return app_foc_control_err_state;
    }

    angle_pu.q_value = 0;
    zero_voltage_q15.q_value = 0;
    if (app_foc_control_map_status(
            svc_foc_ops->pf_output_dq_pwm(&svc_foc_motor, zero_voltage_q15,
                                          zero_voltage_q15, angle_pu))
        != app_foc_control_ok) {
        bsp_encoder_mt6701.config.is_zero_aligned = false;
        return app_foc_control_err_state;
    }

    p_object->is_zero_aligned = true;
    p_object->open_loop_angle_pu_q = 0;
    p_object->zero_align_state = app_foc_control_align_done;
    p_object->state = app_foc_control_state_ready;
    return app_foc_control_ok;
}

/**
 * @brief 读取一个机械角样本并更新对齐均值累计值。
 * @details 编码器读取失败时丢弃该样本；连续失败超过重试上限才终止标定。
 */
static app_foc_control_status_enum app_foc_control_align_sample(
    app_foc_control_t *p_object)
{
    uint32_t raw_mechanical;

    if (bsp_encoder_mt6701_ops->pf_get_mechanical_angle(&bsp_encoder_mt6701)
        != bsp_encoder_ok) {
        p_object->zero_align_retry_count++;
        if (p_object->zero_align_retry_count > APP_FOC_CONTROL_SAMPLE_RETRY_MAX) {
            return app_foc_control_err_state;
        }
        return app_foc_control_ok;
    }
    p_object->zero_align_retry_count = 0U;
    raw_mechanical = (uint32_t)bsp_encoder_mt6701.config.raw_mechanical_angle;

    if (p_object->zero_align_sample_index == 0U) {
        p_object->zero_align_reference_counts = raw_mechanical;
        p_object->zero_align_delta_sum = 0;
    } else {
        p_object->zero_align_delta_sum +=
            app_foc_control_angle_delta(raw_mechanical,
                                        p_object->zero_align_reference_counts,
                                        p_object->encoder_resolution);
    }
    p_object->zero_align_sample_index++;
    return app_foc_control_ok;
}


/**
 * @brief 初始化应用 FOC 控制对象：注入配置并预计算强拖相位步进。
 * @param p_object 应用 FOC 控制对象指针。
 * @retval app_foc_control_ok 操作成功。
 * @retval app_foc_control_err_param 参数无效或配置非法。
 * @retval app_foc_control_err_unsupported 服务层运算类型或调制方式不受支持。
 */
app_foc_control_status_enum app_foc_control_init(app_foc_control_t *p_object)
{
    if (!app_foc_control_is_object_valid(p_object)) {
        return app_foc_control_err_param;
    }

    (void)memset(p_object, 0, sizeof(*p_object));
    p_object->config = s_app_foc_control_config;

    if ((p_object->config.encoder_resolution_bits == 0U) ||
        (p_object->config.encoder_resolution_bits > 16U) ||
        (p_object->config.zero_align_time_ticks == 0U) ||
        (p_object->config.zero_align_sample_count == 0U) ||
        (p_object->config.zero_align_sample_count > APP_FOC_CONTROL_SAMPLE_COUNT_MAX) ||
        (p_object->config.zero_align_sample_interval_ticks == 0U) ||
        (p_object->config.open_loop_frequency_hz == 0U) ||
        (HAL_TIM_PWM_FREQUENCY_HZ % p_object->config.open_loop_frequency_hz != 0U) ||
        (p_object->config.open_loop_frequency_hz > HAL_TIM_PWM_FREQUENCY_HZ)) {
        return app_foc_control_err_param;
    }

    p_object->encoder_resolution =
        (uint16_t)(1U << p_object->config.encoder_resolution_bits);

#if defined(FOC_USE_FLOAT)
    return app_foc_control_err_unsupported;
#endif

    p_object->config.open_loop_adc_irq_count = (uint16_t)(
        HAL_TIM_PWM_FREQUENCY_HZ / p_object->config.open_loop_frequency_hz);
    p_object->config.open_loop_angle_step_q15 = PLAT_IQ_DIV(
        PLAT_IQ(1.0f),
        PLAT_IQ(p_object->config.open_loop_adc_irq_count));
    if ((p_object->config.open_loop_adc_irq_count == 0U) ||
        (p_object->config.open_loop_angle_step_q15 == 0)) {
        return app_foc_control_err_param;
    }

    /* 首次零点标定时先采集电流零偏，再进入电机对齐阶段。 */
    p_object->zero_align_state = app_foc_control_align_idle;
    p_object->state = app_foc_control_state_ready;

    return app_foc_control_ok;
}

/**
 * @brief 零点标定（整合入口，非阻塞）：首次调用校准电流零偏并进入 energizing，之后每拍
 *        由业务对象中的 switch 状态机推进，直到进入 done（编码器零点偏置已写回）。
 * @param p_object 应用 FOC 控制对象指针。
 * @retval app_foc_control_ok 操作成功（含"已完成"的空操作）。
 * @retval app_foc_control_err_param 参数无效。
 * @retval app_foc_control_err_state 对象未就绪、编码器连续采样失败或服务层/PWM 下发失败。
 * @retval app_foc_control_err_unsupported 服务层运算类型或调制方式不受支持。
 */
app_foc_control_status_enum app_foc_control_zero_calibrate(app_foc_control_t *p_object)
{
    app_foc_control_status_enum status;

    if (!app_foc_control_is_object_valid(p_object)) {
        return app_foc_control_err_param;
    }
    if (p_object->state == app_foc_control_state_error) {
        return app_foc_control_err_state;
    }
    if (p_object->zero_align_state == app_foc_control_align_done) {
        return app_foc_control_ok;                 /* 已完成：空操作 */
    }

    /* 每次调用只推进当前阶段；阶段切换由业务对象持有，便于上层查询和调试。 */
    switch (p_object->zero_align_state) {
    case app_foc_control_align_idle:
        return app_foc_control_align_start(p_object);

    case app_foc_control_align_energizing:
    {
        uint16_t elapsed_ticks;

        if (!app_foc_control_get_elapsed_tim2_ticks(p_object, &elapsed_ticks)) {
            p_object->zero_align_state = app_foc_control_align_error;
            p_object->state = app_foc_control_state_error;
            return app_foc_control_err_state;
        }

        p_object->zero_align_elapsed_ticks += elapsed_ticks;

        if (p_object->zero_align_elapsed_ticks >=
            p_object->config.zero_align_time_ticks) {
            p_object->zero_align_sample_index = 0U;
            p_object->zero_align_retry_count = 0U;
            p_object->zero_align_reference_counts = 0U;
            p_object->zero_align_delta_sum = 0;
            p_object->zero_align_sample_elapsed_ticks =
                p_object->zero_align_elapsed_ticks - p_object->config.zero_align_time_ticks;
            p_object->zero_align_state = app_foc_control_align_sampling;
        }
        break;
    }

    case app_foc_control_align_sampling:
    {
        uint16_t elapsed_ticks;

        if (!app_foc_control_get_elapsed_tim2_ticks(p_object, &elapsed_ticks)) {
            p_object->zero_align_state = app_foc_control_align_error;
            p_object->state = app_foc_control_state_error;
            return app_foc_control_err_state;
        }
        p_object->zero_align_sample_elapsed_ticks += elapsed_ticks;
        if (p_object->zero_align_sample_elapsed_ticks >=
            p_object->config.zero_align_sample_interval_ticks) {
            p_object->zero_align_sample_elapsed_ticks = 0U;
            status = app_foc_control_align_sample(p_object);
            if (status != app_foc_control_ok) {
                p_object->zero_align_state = app_foc_control_align_error;
                p_object->state = app_foc_control_state_error;
                return status;
            }
            if (p_object->zero_align_sample_index >=
                p_object->config.zero_align_sample_count) {
                status = app_foc_control_align_finish(p_object);
                if (status != app_foc_control_ok) {
                    p_object->zero_align_state = app_foc_control_align_error;
                    p_object->state = app_foc_control_state_error;
                }
                return status;
            }
        }
        break;
    }

    case app_foc_control_align_done:
        return app_foc_control_ok;

    case app_foc_control_align_error:
        return app_foc_control_err_state;

    default:
        p_object->zero_align_state = app_foc_control_align_error;
        p_object->state = app_foc_control_state_error;
        return app_foc_control_err_state;
    }

    return app_foc_control_ok;
}

/**
 * @brief 按 ADC 中断频率推进 Q15 d 轴电角度强拖。
 * @details 每次 ADC 注入中断调用一次；按 init 预计算的 Q15 步进更新电角度并输出
 *          Ud、Uq=0 的 d 轴矢量，不依赖编码器零点对齐状态。
 * @param p_object 应用 FOC 控制对象指针。
 * @retval app_foc_control_ok 操作成功。
 * @retval app_foc_control_err_param 参数无效。
 * @retval app_foc_control_err_state 对象未就绪或服务层/PWM 拒绝。
 */
app_foc_control_status_enum app_foc_control_open_loop_d_q15(app_foc_control_t *p_object)
{
    app_foc_control_status_enum status;
    svc_foc_value_t angle_pu = {0};
    svc_foc_value_t ud_voltage_q15 = {0};
    svc_foc_value_t zero_voltage_q15 = {0};

    if (!app_foc_control_is_object_valid(p_object)) {
        return app_foc_control_err_param;
    }
    if ((p_object->state != app_foc_control_state_ready) &&
        (p_object->state != app_foc_control_state_running)) {
        return app_foc_control_err_state;
    }
    if ((p_object->config.open_loop_adc_irq_count == 0U) ||
        (p_object->config.open_loop_angle_step_q15 <= 0)) {
        return app_foc_control_err_param;
    }

    /* 累加 Q15 标幺角度步进，越过一周上限后回绕到零。 */
    p_object->open_loop_angle_pu_q += p_object->config.open_loop_angle_step_q15;
    if (p_object->open_loop_angle_pu_q >= APP_FOC_CONTROL_ANGLE_PERIOD_Q15) {
        p_object->open_loop_angle_pu_q = 0;
    }
    angle_pu.q_value = p_object->open_loop_angle_pu_q;

    /* 电流观测失败不阻止强拖输出。 */
    // (void)svc_foc_ops->pf_get_current(&svc_foc_motor, angle_pu);

    /* d 轴强拖参数已是 Q15 标幺值，直接送入服务层；Uq 固定为零。 */
    ud_voltage_q15.q_value = p_object->config.open_loop_ud_q15;
    zero_voltage_q15.q_value = 0;
    status = app_foc_control_map_status(
        svc_foc_ops->pf_output_dq_pwm(&svc_foc_motor,
                                      ud_voltage_q15,
                                      zero_voltage_q15,
                                      angle_pu));
    if (status != app_foc_control_ok) {
        return status;
    }

    p_object->state = app_foc_control_state_running;
    return app_foc_control_ok;
}

/**
 * @brief 使用零点对齐后的实际电角度输出 q 轴开环电压。
 * @details 每次调用重新采样编码器；Ud 固定为 0，Uq 使用调用方给定的标幺值。
 */
app_foc_control_status_enum app_foc_control_open_loop_aligned_q_q15(
    app_foc_control_t *p_object,
    PLAT_IQ_TYPE q_voltage_pu)
{
    app_foc_control_status_enum status;
    bsp_encoder_pu_angle_t encoder_angle = {0};
    svc_foc_value_t angle_pu = {0};
    svc_foc_value_t zero_voltage_q15 = {0};
    svc_foc_value_t q_voltage_q15 = {0};

    if (!app_foc_control_is_object_valid(p_object)) {
        return app_foc_control_err_param;
    }
    if (!p_object->is_zero_aligned ||
        !bsp_encoder_mt6701.config.is_zero_aligned) {
        return app_foc_control_err_not_aligned;
    }
    if ((p_object->state != app_foc_control_state_ready) &&
        (p_object->state != app_foc_control_state_running)) {
        return app_foc_control_err_state;
    }

    if (bsp_encoder_mt6701_ops->pf_get_electrical_angle(&bsp_encoder_mt6701)
        != bsp_encoder_ok) {
        return app_foc_control_err_state;
    }
    if (bsp_encoder_mt6701_ops->pf_get_angle_pu(
            &bsp_encoder_mt6701, bsp_encoder_angle_aligned_electrical,
            &encoder_angle) != bsp_encoder_ok) {
        return app_foc_control_err_state;
    }

#if defined(FOC_USE_Q15)
    angle_pu.q_value = encoder_angle.q_value;
#else
    angle_pu.float_value = encoder_angle.float_value;
#endif
    zero_voltage_q15.q_value = 0;
    q_voltage_q15.q_value = q_voltage_pu;

    status = app_foc_control_map_status(
        svc_foc_ops->pf_output_dq_pwm(&svc_foc_motor, zero_voltage_q15,
                                      q_voltage_q15, angle_pu));
    if (status != app_foc_control_ok) {
        return status;
    }

    p_object->state = app_foc_control_state_running;
    return app_foc_control_ok;
}

/**
 * @brief 查询应用 FOC 控制对象当前状态。
 * @param p_object 应用 FOC 控制对象指针。
 * @return 当前状态；参数为空时返回 app_foc_control_state_error。
 */
app_foc_control_state_enum app_foc_control_get_state(const app_foc_control_t *p_object)
{
    if (p_object == NULL) {
        return app_foc_control_state_error;
    }
    return p_object->state;
}

/** @brief 应用 FOC 控制函数表（本文件私有，只包含对外暴露的四组接口）。 */
static const app_foc_control_ops_t s_app_foc_control_ops = {
    .pf_init = app_foc_control_init,
    .pf_zero_calibrate = app_foc_control_zero_calibrate,
    .pf_open_loop_d_q15 = app_foc_control_open_loop_d_q15,
    .pf_open_loop_aligned_q_q15 = app_foc_control_open_loop_aligned_q_q15,
    .pf_get_state = app_foc_control_get_state
};

/** @brief 应用 FOC 控制函数表指针（绑定到本文件的私有函数表）。 */
const app_foc_control_ops_t *const app_foc_control_ops = &s_app_foc_control_ops;

/* ADC注入组中断线测试 */

bool irq_count = 0;

PLAT_ISR_DEFINE(PLAT_ISR_ADC1_2)
{
    bool is_set = false;
    if ((hal_adc_ops->pf_get_it_status(&hal_adc_injected,
                                       PLAT_ADC_IT_JEOC,
                                       &is_set) == hal_adc_ok) && is_set)
    {
        PLAT_PERIPH_ADC2->STATR &= ~(0x04);

        if(!app_foc_control_motor.zero_align_state ||
           !bsp_encoder_mt6701.config.is_zero_aligned)
            app_foc_control_zero_calibrate(&app_foc_control_motor);
        else
            app_foc_control_open_loop_aligned_q_q15(&app_foc_control_motor,PLAT_IQ(0.15));

        if(!irq_count)
        {
            irq_count = 1;
            hal_gpio_ops->pf_write(&hal_gpio_io_test,hal_gpio_test_pin_1,1);
        }
        else
        {
            irq_count = 0;
            hal_gpio_ops->pf_write(&hal_gpio_io_test,hal_gpio_test_pin_1,0);
        }

        // bsp_current_sense_calc(&bsp_current_sense_three_phase);
        // (void)app_foc_control_open_loop_d_q15(&app_foc_control_motor);
    }
}
