#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 启动 Zigbee 协议栈（Router 角色，HA profile，EP1 = 标准照度传感器）。
 * 立即返回；协议栈主循环运行在独立任务里。 */
esp_err_t tg_node_start(void);

/* 由应用周期调用：未入网时尝试 network steering。 */
void tg_node_service(void);

/* 更新 MeasuredValue 并定向报告到协调器（0x0000 / EP1）。 */
esp_err_t tg_node_report(uint16_t measured);

/* 是否已入网（短地址有效）。 */
bool tg_node_joined(void);

#ifdef __cplusplus
}
#endif
