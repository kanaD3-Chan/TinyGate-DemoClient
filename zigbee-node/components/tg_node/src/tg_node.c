/* TinyGate 边缘节点：标准 ZCL 传感器节点（Router）。
 *
 * 组件负责协议栈生命周期和固定身份，端点 EP1 上的业务簇由应用通过
 * tg_node_start() 里的传感器表提供：
 *   Basic(0x0000) + Identify(0x0003)（本组件固定添加）
 *   + 应用表里的标准簇（照度 0x0400 / 温度 0x0402 / 湿度 0x0405 ...）
 * 身份：ManufacturerName=TinyGate，ModelIdentifier=TG-LIGHT-01
 * 信道：15（与协调器一致）
 */
#include "tg_node.h"

#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_zigbee.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

#define EP_ID               1
#define PROFILE_HA          0x0104
#define DEVICE_SENSOR       0x000C /* Simple Sensor */
#define ATTR_MEASURED       0x0000
#define CHANNEL             15
#define STACK_TASK_STACK    8192
#define LOCK_WAIT_TICKS     pdMS_TO_TICKS(20)

static const char *TAG = "TG-Node";

/* ZCL character string：首字节是长度。 */
static const char s_manufacturer[] = "\x08TinyGate";
static const char s_model[]        = "\x0bTG-LIGHT-01";
static const char s_date[]         = "\x0820261214";

static bool s_started;
static bool s_steering;
static volatile bool s_joined;
static int64_t s_next_steer_us;

static bool app_signal(const ezb_app_signal_t *signal)
{
    ezb_app_signal_type_t type = ezb_app_signal_get_type(signal);

    switch (type) {
    case EZB_ZDO_SIGNAL_SKIP_STARTUP:
        ESP_LOGI(TAG, "stack started, initializing BDB");
        ezb_bdb_start_top_level_commissioning(EZB_BDB_MODE_INITIALIZATION);
        break;
    case EZB_BDB_SIGNAL_DEVICE_REBOOT:
        s_joined = true;
        ESP_LOGI(TAG, "restored network, short=0x%04x", ezb_nwk_get_short_address());
        break;
    case EZB_BDB_SIGNAL_DEVICE_FIRST_START:
        s_joined = false;
        ESP_LOGI(TAG, "factory new, steering needed");
        break;
    case EZB_BDB_SIGNAL_STEERING: {
        const ezb_bdb_signal_simple_params_t *params = ezb_app_signal_get_params(signal);
        s_steering = false;
        if (params && params->status == EZB_BDB_STATUS_SUCCESS) {
            s_joined = true;
            ESP_LOGI(TAG, "joined network, short=0x%04x", ezb_nwk_get_short_address());
        } else {
            ESP_LOGW(TAG, "steering failed, status=%u", params ? params->status : 0xff);
        }
        break;
    }
    case EZB_ZDO_SIGNAL_DEVICE_ANNCE:
        s_joined = true;
        ESP_LOGI(TAG, "device announced, short=0x%04x", ezb_nwk_get_short_address());
        break;
    case EZB_ZDO_SIGNAL_LEAVE:
        s_joined = false;
        ESP_LOGW(TAG, "left the network");
        break;
    default:
        break;
    }
    return true;
}

static void zigbee_mainloop(void *arg)
{
    (void)arg;
    esp_err_t err = esp_zigbee_launch_mainloop();
    ESP_LOGE(TAG, "mainloop exited: %d; restart required", err);
    vTaskDelete(NULL);
}

/* Map a standard cluster ID to the SDK's descriptor factory. Adding a new
 * standard cluster kind only needs a case here; adding another sensor on an
 * existing cluster is a Rust-only change in the sensor table. */
static ezb_zcl_cluster_desc_t create_cluster(uint16_t cluster_id, const void *config, uint8_t role)
{
    switch (cluster_id) {
    case 0x0400:
        return ezb_zcl_illuminance_measurement_create_cluster_desc(config, role);
    case 0x0402:
        return ezb_zcl_temperature_measurement_create_cluster_desc(config, role);
    case 0x0405:
        return ezb_zcl_rel_humidity_measurement_create_cluster_desc(config, role);
    default:
        return NULL;
    }
}

static ezb_err_t add_basic(ezb_af_ep_desc_t ep)
{
    ezb_zcl_basic_cluster_server_config_t config = {
        .zcl_version = 3,
        .power_source = EZB_ZCL_BASIC_POWER_SOURCE_SINGLE_PHASE_MAINS,
    };
    ezb_zcl_cluster_desc_t cluster =
        ezb_zcl_basic_create_cluster_desc(&config, EZB_ZCL_CLUSTER_SERVER);
    if (!cluster) {
        return EZB_ERR_NO_MEM;
    }
    ezb_zcl_basic_cluster_desc_add_attr(cluster, EZB_ZCL_ATTR_BASIC_MANUFACTURER_NAME_ID, s_manufacturer);
    ezb_zcl_basic_cluster_desc_add_attr(cluster, EZB_ZCL_ATTR_BASIC_MODEL_IDENTIFIER_ID, s_model);
    ezb_zcl_basic_cluster_desc_add_attr(cluster, EZB_ZCL_ATTR_BASIC_DATE_CODE_ID, s_date);
    return ezb_af_endpoint_add_cluster_desc(ep, cluster);
}

static ezb_err_t add_identify(ezb_af_ep_desc_t ep)
{
    ezb_zcl_identify_cluster_server_config_t config = { .identify_time = 0 };
    ezb_zcl_cluster_desc_t cluster =
        ezb_zcl_identify_create_cluster_desc(&config, EZB_ZCL_CLUSTER_SERVER);
    if (!cluster) {
        return EZB_ERR_NO_MEM;
    }
    return ezb_af_endpoint_add_cluster_desc(ep, cluster);
}

esp_err_t tg_node_start(const tg_node_cluster_t *clusters, size_t count)
{
    if (s_started) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!clusters || count == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = nvs_flash_init_partition("zb_nvs");
    if (err != ESP_OK) {
        /* 分区内容不可用时清一次；节点没有需要保留的历史网络。 */
        if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
            ESP_LOGW(TAG, "zb_nvs unusable (%d), erasing", err);
            if ((err = nvs_flash_erase_partition("zb_nvs")) == ESP_OK) {
                err = nvs_flash_init_partition("zb_nvs");
            }
        }
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "zb_nvs init failed: %d", err);
            return err;
        }
    }

    esp_zigbee_config_t config = {
        .device_config = {
            .device_type = EZB_NWK_DEVICE_TYPE_ROUTER,
            .zczr_config = { .max_children = 0 },
        },
        .platform_config = {
            .storage_partition_name = "zb_nvs",
            .radio_config = { .radio_mode = ESP_ZIGBEE_RADIO_MODE_NATIVE },
        },
    };
    if ((err = esp_zigbee_init(&config)) != ESP_OK) {
        ESP_LOGE(TAG, "stack init failed: %d", err);
        return err;
    }

    ezb_af_device_desc_t device = ezb_af_create_device_desc();
    ezb_af_ep_config_t ep_config = {
        .ep_id = EP_ID,
        .app_profile_id = PROFILE_HA,
        .app_device_id = DEVICE_SENSOR,
        .app_device_version = 1,
    };
    ezb_af_ep_desc_t endpoint = ezb_af_create_endpoint_desc(&ep_config);
    if (!device || !endpoint) {
        return ESP_ERR_NO_MEM;
    }

    ezb_err_t zb_err = add_basic(endpoint);
    if (zb_err == EZB_ERR_NONE) {
        zb_err = add_identify(endpoint);
    }
    for (size_t i = 0; zb_err == EZB_ERR_NONE && i < count; ++i) {
        ezb_zcl_cluster_desc_t cluster =
            create_cluster(clusters[i].cluster_id, clusters[i].config, clusters[i].role);
        if (!cluster) {
            ESP_LOGE(TAG, "unsupported cluster 0x%04x", clusters[i].cluster_id);
            return ESP_ERR_NOT_SUPPORTED;
        }
        zb_err = ezb_af_endpoint_add_cluster_desc(endpoint, cluster);
    }
    if (zb_err == EZB_ERR_NONE) {
        zb_err = ezb_af_device_add_endpoint_desc(device, endpoint);
    }
    if (zb_err == EZB_ERR_NONE) {
        zb_err = ezb_af_device_desc_register(device);
    }
    if (zb_err != EZB_ERR_NONE) {
        ESP_LOGE(TAG, "endpoint setup failed: %d", (int)zb_err);
        return esp_zigbee_err_to_esp(zb_err);
    }

    ezb_bdb_set_primary_channel_set(1UL << CHANNEL);
    ezb_bdb_set_secondary_channel_set(0);
    if (ezb_app_signal_add_handler(app_signal) != EZB_ERR_NONE) {
        return ESP_FAIL;
    }

    err = esp_zigbee_start(false);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "stack start failed: %d", err);
        return err;
    }
    if (xTaskCreate(zigbee_mainloop, "zigbee", STACK_TASK_STACK, NULL, 5, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    s_started = true;
    ESP_LOGI(TAG, "TG-LIGHT-01 ready on channel %d (%u clusters, profile 0x%04x, EP%d)",
             CHANNEL, (unsigned)count, PROFILE_HA, EP_ID);
    return ESP_OK;
}

void tg_node_service(void)
{
    if (!s_started || s_steering) {
        return;
    }
    if (s_joined) {
        return;
    }
    /* 每次 steering 会扫信道，失败后隔 5 秒再试，别一直占空口。 */
    int64_t now_us = esp_timer_get_time();
    if (now_us < s_next_steer_us) {
        return;
    }
    s_next_steer_us = now_us + 5 * 1000 * 1000;
    s_steering = true;
    if (esp_zigbee_lock_acquire(LOCK_WAIT_TICKS)) {
        ezb_bdb_start_top_level_commissioning(EZB_BDB_MODE_NETWORK_STEERING);
        esp_zigbee_lock_release();
        ESP_LOGI(TAG, "network steering requested");
    } else {
        s_steering = false;
    }
}

esp_err_t tg_node_set_attribute(uint8_t endpoint, uint16_t cluster_id, uint8_t role,
                                uint16_t attribute_id, const void *value)
{
    if (!s_started) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!value) {
        return ESP_ERR_INVALID_ARG;
    }

    if (!esp_zigbee_lock_acquire(LOCK_WAIT_TICKS)) {
        return ESP_ERR_TIMEOUT;
    }
    /* Device-side update of an attribute that is read-only from the network:
     * check_access=false. The stack sends reports per the coordinator's
     * Bind + Configure Reporting and answers Read Attributes. */
    ezb_zcl_status_t status = ezb_zcl_set_attr_value(
        endpoint, cluster_id, role, attribute_id, EZB_ZCL_STD_MANUF_CODE, (void *)value, false);
    esp_zigbee_lock_release();

    if (status != 0) {
        static uint32_t warned_mask;
        uint32_t bit = 1u << (cluster_id & 0x1f);
        if (!(warned_mask & bit)) {
            warned_mask |= bit;
            ESP_LOGW(TAG, "set cluster 0x%04x attr 0x%04x failed: zcl_status=%d",
                     cluster_id, attribute_id, (int)status);
        }
        return ESP_FAIL;
    }
    return ESP_OK;
}

bool tg_node_joined(void)
{
    if (!s_started) {
        return false;
    }
    return s_joined;
}
