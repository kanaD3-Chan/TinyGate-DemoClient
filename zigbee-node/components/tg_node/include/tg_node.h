#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* One entry of the sensor table supplied by the application.
 * `config` points at the server configuration struct of that cluster
 * (ezb_zcl_<cluster>_measurement_cluster_server_config_t); pass NULL for the
 * stack default. `role` is EZB_ZCL_CLUSTER_SERVER (1) or CLIENT (2). */
typedef struct {
    uint16_t cluster_id;
    uint8_t role;
    uint8_t reserved;
    const void *config;
} tg_node_cluster_t;

/* Start the Zigbee stack (Router, HA profile, EP1). Basic and Identify are
 * added by the component; `clusters` adds the application's clusters before
 * the device descriptor is registered. Returns immediately; the stack main
 * loop runs in its own task. */
esp_err_t tg_node_start(const tg_node_cluster_t *clusters, size_t count);

/* Called periodically by the application: network steering while unjoined. */
void tg_node_service(void);

/* Update one attribute (device-side write, no access check). The stack sends
 * reports according to the coordinator's Bind + Configure Reporting. */
esp_err_t tg_node_set_attribute(uint8_t endpoint, uint16_t cluster_id, uint8_t role,
                                uint16_t attribute_id, const void *value);

/* Whether the node is currently on a network. */
bool tg_node_joined(void);

#ifdef __cplusplus
}
#endif
