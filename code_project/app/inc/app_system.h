/**
 * @file app_system.h
 * @brief 应用系统分层初始化接口。
 */
#ifndef __APP_SYSTEM_H__
#define __APP_SYSTEM_H__

#include <stdint.h>
#include "app_foc_control.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 系统初始化状态码。 */
typedef enum {
    app_system_ok = 0,
    app_sys_error = -1,
    app_system_err_bsp = -2,
    app_system_err_service = -3,
    app_system_err_app = -4,
    app_system_err_irq = -5
} app_system_status_enum;

/** @brief 执行系统级初始化（时钟、中断分组等）。 */
app_system_status_enum app_sys_init(void);
/** @brief 按依赖顺序初始化板级 BSP 外设。 */
app_system_status_enum app_system_init_bsp(void);
/** @brief 初始化 Service 层对象。 */
app_system_status_enum app_system_init_service(void);
/** @brief 初始化 App 层对象。 */
app_system_status_enum app_system_init_app(void);
/** @brief 使能 ADC 注入组与 USART3 IDLE 中断源。 */
app_system_status_enum app_system_enable_irqs(void);

/** @brief app_system 分层初始化与中断控制函数表。 */
typedef struct {
    app_system_status_enum (*pf_init_sys)(void);
    app_system_status_enum (*pf_init_bsp)(void);
    app_system_status_enum (*pf_init_service)(void);
    app_system_status_enum (*pf_init_app)(void);
    app_system_status_enum (*pf_enable_irqs)(void);
} app_system_ops_t;

/** @brief app_system 初始化函数表。 */
extern const app_system_ops_t *const app_system_ops;

#ifdef __cplusplus
}
#endif

#endif /* __APP_SYSTEM_H__ */
