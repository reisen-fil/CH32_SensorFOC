/**
 * @file app_system.c
 * @brief BSP、Service、App 三层初始化编排。
 */
#include "app_system.h"

#include "bsp_current_sense.h"
#include "bsp_analog_sense.h"
#include "bsp_comm_mgr.h"
#include "bsp_encoder.h"
#include "bsp_led.h"
#include "bsp_motor_ctrl.h"
#include "bsp_param_store.h"
#include "hal_adc.h"
#include "svc_foc.h"

#include <stddef.h>

app_system_status_enum app_sys_init(void)
{
    PLAT_PFIC_PRIORITY_GROUP_CONFIG(PLAT_PFIC_PRIORITY_GROUP_1); /* PFIC中断分组 */ 

    /* 板级前置：ADCCLK = PCLK2/8（与规则实例构建取同一分频值，幂等；
     * 须在 ADC 使能/校准之前设置） */
    PLAT_RCC_ADC_CLOCK_CONFIG(PLAT_RCC_ADC_CLOCK_DIV8);
    if(plat_ch32v203_dma_ops->pf_clock_enable() != true) {
       return app_sys_error;
    }     /* DMA时钟配置 */

    if(hal_gpio_ops->pf_build(&hal_gpio_io_test,
                            hal_gpio_io_test_pin_table,
                            HAL_GPIO_TABLE_COUNT(hal_gpio_io_test_pin_table)) != hal_gpio_ok) {
        return app_sys_error;                          
    }       /* 调试引脚配置 */
         
    if(hal_tim_ops->pf_build(&hal_tim_timebase,
                            hal_tim_role_timebase) != hal_tim_ok) {
        return app_sys_error;                            
    }       /* 计数时基配置 (0.5us) */
    
    return app_system_ok;
}

app_system_status_enum app_system_init_bsp(void)
{
    if (bsp_led_ops->pf_init(&bsp_led_display) != bsp_led_ok) {
        return app_system_err_bsp;
    }
    if (bsp_encoder_mt6701_ops->pf_init(&bsp_encoder_mt6701) != bsp_encoder_ok) {
        return app_system_err_bsp;
    }
    /* Start TIM1 before ADC2, since TIM1_TRGO triggers the injected conversion. */
    if (bsp_motor_ctrl_ops->pf_init(&bsp_motor_ctrl_three_phase) != bsp_motor_ctrl_ok) {
        return app_system_err_bsp;
    }
    if (bsp_current_sense_ops->pf_init(&bsp_current_sense_three_phase) !=
        bsp_current_sense_ok) {
        return app_system_err_bsp;
    }
    if (bsp_analog_sense_ops->pf_init(&bsp_analog_sense_board) !=
        bsp_analog_sense_ok) {
        return app_system_err_bsp;
    }    
    if (bsp_param_store_ops->pf_init(&bsp_param_store_board) != bsp_param_store_ok) {
        return app_system_err_bsp;
    }
    if (bsp_comm_mgr_ops->pf_init(&bsp_comm_mgr_debug) != bsp_comm_mgr_ok) {
        return app_system_err_bsp;
    }

    return app_system_ok;
}

app_system_status_enum app_system_init_service(void)
{
    if (svc_foc_ops->pf_init(&svc_foc_motor) != svc_foc_ok) {
        return app_system_err_service;
    }

    return app_system_ok;
}

app_system_status_enum app_system_init_app(void)
{
    if (app_foc_control_ops->pf_init(&app_foc_control_motor) != app_foc_control_ok) {
        return app_system_err_app;
    }

    return app_system_ok;
}

app_system_status_enum app_system_enable_irqs(void)
{
    if (bsp_comm_mgr_ops->pf_get_state(&bsp_comm_mgr_debug) !=
        bsp_comm_mgr_state_enabled) {
        return app_system_err_irq;
    }
    if (bsp_comm_mgr_ops->pf_enable_rx_irq(&bsp_comm_mgr_debug, true) !=
        bsp_comm_mgr_ok) {
        return app_system_err_irq;
    }

    if (hal_adc_ops->pf_enable_injected_irq(&hal_adc_injected, true) != hal_adc_ok) {
        return app_system_err_irq;
    }

    return app_system_ok;
}

static const app_system_ops_t s_app_system_ops = {
    .pf_init_sys = app_sys_init,
    .pf_init_bsp = app_system_init_bsp,
    .pf_init_service = app_system_init_service,
    .pf_init_app = app_system_init_app,
    .pf_enable_irqs = app_system_enable_irqs
};

const app_system_ops_t *const app_system_ops = &s_app_system_ops;

/* USART3 IDLE/DMA 接收中断服务：转交 HAL 完成标志清除与回调通知。 */
PLAT_ISR_DEFINE(PLAT_ISR_USART3)
{
    hal_uart_ops->pf_rx_idle_handler(&hal_uart_comm);
}
