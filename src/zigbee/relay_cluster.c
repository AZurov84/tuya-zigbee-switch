#include "relay_cluster.h"
#include "cluster_common.h"
#include "consts.h"
#include "device_config/nvm_items.h"
#include "hal/nvm.h"
#include "hal/printf_selector.h"
#include "hal/tasks.h"

hal_zigbee_cmd_result_t relay_cluster_callback(zigbee_relay_cluster *cluster,
                                               uint8_t command_id,
                                               void *cmd_payload,
                                               uint16_t cmd_payload_len);
hal_zigbee_cmd_result_t relay_cluster_callback_trampoline(uint8_t endpoint,
                                                          uint16_t cluster_id,
                                                          uint8_t command_id,
                                                          void *cmd_payload,
                                                          uint16_t cmd_payload_len);

hal_zigbee_cmd_result_t relay_cluster_level_callback(zigbee_relay_cluster *cluster,
                                                     uint8_t command_id,
                                                     void *cmd_payload,
                                                     uint16_t cmd_payload_len);
hal_zigbee_cmd_result_t relay_cluster_level_callback_trampoline(uint8_t endpoint,
                                                                uint16_t cluster_id,
                                                                uint8_t command_id,
                                                                void *cmd_payload,
                                                                uint16_t cmd_payload_len);

void relay_cluster_on_relay_change(zigbee_relay_cluster *cluster,
                                   uint8_t state);
void relay_cluster_on_write_attr(zigbee_relay_cluster *cluster,
                                 uint16_t attribute_id);

void relay_cluster_store_attrs_to_nv(zigbee_relay_cluster *cluster);
void relay_cluster_load_attrs_from_nv(zigbee_relay_cluster *cluster);
void relay_cluster_handle_startup_mode(zigbee_relay_cluster *cluster);

void sync_indicator_led(zigbee_relay_cluster *cluster);

zigbee_relay_cluster *relay_cluster_by_endpoint[10];

extern zigbee_relay_cluster relay_clusters[];
extern uint8_t relay_clusters_cnt;

#define RELAY_INTERLOCK_DELAY_MS    500

static uint8_t relay_interlock_supported             = 0;
static uint8_t relay_interlock_enabled               = 0;
static uint8_t relay_interlock_deadtime_active       = 0;
static zigbee_relay_cluster *relay_interlock_pending = NULL;
static hal_task_t            relay_interlock_task    = { 0 };

static void relay_interlock_activate(void *arg) {
    zigbee_relay_cluster *target = (zigbee_relay_cluster *)arg;

    if (!relay_interlock_enabled) {
        return;
    }

    // A NULL target is a dead-time-only timer. It is used after a pending
    // activation is cancelled or an active relay is explicitly switched off.
    if (target == NULL) {
        relay_interlock_deadtime_active = 0;
        relay_interlock_task.arg        = NULL;
        return;
    }

    if (relay_interlock_pending != target) {
        return;
    }

    relay_interlock_deadtime_active = 0;
    relay_interlock_pending         = NULL;
    relay_interlock_task.arg        = NULL;

    // Enforce the invariant once more immediately before making the new
    // output active. All three channels are part of the same interlock group.
    for (int i = 0; i < 3; i++) {
        zigbee_relay_cluster *other = &relay_clusters[i];
        if (other != target && other->relay != NULL && other->relay->on) {
            relay_off(other->relay);
            sync_indicator_led(other);
        }
    }

    relay_on(target->relay);
    sync_indicator_led(target);
}

static void relay_interlock_cancel_pending(void) {
    if (relay_interlock_pending != NULL || relay_interlock_deadtime_active) {
        hal_tasks_unschedule(&relay_interlock_task);
    }
    relay_interlock_pending  = NULL;
    relay_interlock_task.arg = NULL;
}

static void relay_interlock_schedule_deadtime(zigbee_relay_cluster *target) {
    relay_interlock_cancel_pending();
    relay_interlock_deadtime_active = 1;
    relay_interlock_pending         = target;
    relay_interlock_task.arg        = target;
    hal_tasks_schedule(&relay_interlock_task, RELAY_INTERLOCK_DELAY_MS);
}

uint8_t relay_cluster_init_interlock(void) {
    if (relay_clusters_cnt != 3) {
        printf("Relay interlock requires exactly 3 relays; found %d\r\n",
               relay_clusters_cnt);
        relay_interlock_supported = 0;
        relay_interlock_enabled   = 0;
        return 0;
    }

    relay_interlock_supported    = 1;
    relay_interlock_task.handler = relay_interlock_activate;
    hal_tasks_init(&relay_interlock_task);

    uint8_t          stored_state = 1; // E3 devices default to interlock enabled.
    hal_nvm_status_t status       = hal_nvm_read(NV_ITEM_RELAY_INTERLOCK,
                                                 sizeof(stored_state), &stored_state);
    if (status != HAL_NVM_SUCCESS || stored_state > 1) {
        stored_state = 1;
        hal_nvm_write(NV_ITEM_RELAY_INTERLOCK, sizeof(stored_state),
                      &stored_state);
    }

    relay_interlock_enabled = stored_state;
    printf("Three-relay interlock %s (break-before-make: %d ms)\r\n",
           relay_interlock_enabled ? "enabled" : "disabled",
           RELAY_INTERLOCK_DELAY_MS);
    return 1;
}

void relay_cluster_enable_interlock(void) {
    // Backward-compatible entry point: initialize the opt-in feature and load
    // its persisted state (enabled by default for E3 devices).
    relay_cluster_init_interlock();
}

uint8_t relay_cluster_get_interlock(void) {
    return relay_interlock_supported ? relay_interlock_enabled : 0;
}

void relay_cluster_set_interlock(uint8_t enabled) {
    if (!relay_interlock_supported || relay_clusters_cnt != 3 || enabled > 1) {
        return;
    }

    if (enabled == relay_interlock_enabled) {
        return;
    }

    // A mode change cancels any queued transition. Disabling while a transition
    // is pending leaves all outputs off; enabling never leaves multiple outputs
    // energized from a previous independent-control mode.
    relay_interlock_cancel_pending();
    relay_interlock_deadtime_active = 0;

    if (enabled) {
        uint8_t active_count = 0;
        for (int i = 0; i < 3; i++) {
            if (relay_clusters[i].relay != NULL && relay_clusters[i].relay->on) {
                active_count++;
            }
        }
        if (active_count > 1) {
            for (int i = 0; i < 3; i++) {
                zigbee_relay_cluster *cluster = &relay_clusters[i];
                if (cluster->relay != NULL && cluster->relay->on) {
                    relay_off(cluster->relay);
                    sync_indicator_led(cluster);
                }
            }
        }
    }

    relay_interlock_enabled = enabled;
    hal_nvm_write(NV_ITEM_RELAY_INTERLOCK, sizeof(enabled), &enabled);
    printf("Three-relay interlock %s\r\n", enabled ? "enabled" : "disabled");
}

void relay_cluster_callback_attr_write_trampoline(uint8_t endpoint,
                                                  uint16_t attribute_id) {
    relay_cluster_on_write_attr(relay_cluster_by_endpoint[endpoint],
                                attribute_id);
}

void update_relay_clusters() {
    for (int i = 0; i < 10; i++) {
        if (relay_cluster_by_endpoint[i] != NULL) {
            sync_indicator_led(relay_cluster_by_endpoint[i]);
        }
    }
}

void relay_cluster_add_to_endpoint(zigbee_relay_cluster *cluster,
                                   hal_zigbee_endpoint *endpoint) {
    relay_cluster_by_endpoint[endpoint->endpoint] = cluster;
    cluster->endpoint = endpoint->endpoint;
    relay_cluster_load_attrs_from_nv(cluster);

    cluster->relay->callback_param = cluster;
    cluster->relay->on_change      = (relay_callback_t)relay_cluster_on_relay_change;

    relay_cluster_handle_startup_mode(cluster);
    sync_indicator_led(cluster);

    SETUP_ATTR(0, ZCL_ATTR_ONOFF, ZCL_DATA_TYPE_BOOLEAN, ATTR_READONLY,
               cluster->relay->on);
    SETUP_ATTR(1, ZCL_ATTR_START_UP_ONOFF, ZCL_DATA_TYPE_ENUM8, ATTR_WRITABLE,
               cluster->startup_mode);
    if (cluster->indicator_led != NULL) {
        SETUP_ATTR(2, ZCL_ATTR_ONOFF_INDICATOR_MODE, ZCL_DATA_TYPE_ENUM8,
                   ATTR_WRITABLE, cluster->indicator_led_mode);
        SETUP_ATTR(3, ZCL_ATTR_ONOFF_INDICATOR_STATE, ZCL_DATA_TYPE_BOOLEAN,
                   ATTR_WRITABLE, cluster->indicator_state);
    }

    endpoint->clusters[endpoint->cluster_count].cluster_id      = ZCL_CLUSTER_ON_OFF;
    endpoint->clusters[endpoint->cluster_count].attribute_count =
        cluster->indicator_led != NULL ? 4 : 2;
    endpoint->clusters[endpoint->cluster_count].attributes   = cluster->attr_infos;
    endpoint->clusters[endpoint->cluster_count].is_server    = 1;
    endpoint->clusters[endpoint->cluster_count].cmd_callback =
        relay_cluster_callback_trampoline;
    endpoint->cluster_count++;

    endpoint->clusters[endpoint->cluster_count].cluster_id      = ZCL_CLUSTER_LEVEL_CONTROL;
    endpoint->clusters[endpoint->cluster_count].attribute_count = 0;
    endpoint->clusters[endpoint->cluster_count].attributes      = NULL;
    endpoint->clusters[endpoint->cluster_count].is_server       = 1;
    endpoint->clusters[endpoint->cluster_count].cmd_callback    =
        relay_cluster_level_callback_trampoline;
    endpoint->cluster_count++;
}

hal_zigbee_cmd_result_t relay_cluster_callback_trampoline(uint8_t endpoint,
                                                          uint16_t cluster_id,
                                                          uint8_t command_id,
                                                          void *cmd_payload,
                                                          uint16_t cmd_payload_len) {
    return relay_cluster_callback(relay_cluster_by_endpoint[endpoint], command_id,
                                  cmd_payload, cmd_payload_len);
}

hal_zigbee_cmd_result_t relay_cluster_callback(zigbee_relay_cluster *cluster,
                                               uint8_t command_id,
                                               void *cmd_payload,
                                               uint16_t cmd_payload_len) {
    switch (command_id) {
    case ZCL_CMD_ONOFF_ON:
    case ZCL_CMD_ON_WITH_RECALL_GLOBAL_SCENE:
        relay_cluster_on(cluster);
        break;

    case ZCL_CMD_ONOFF_OFF:
    case ZCL_CMD_OFF_WITH_EFFECT:
        relay_cluster_off(cluster);
        break;

    case ZCL_CMD_ONOFF_TOGGLE:
        relay_cluster_toggle(cluster);
        break;

    default:
        printf("Unknown OnOff command: %d\r\n", command_id);
        return HAL_ZIGBEE_CMD_SKIPPED;
    }
    return HAL_ZIGBEE_CMD_PROCESSED;
}

hal_zigbee_cmd_result_t relay_cluster_level_callback_trampoline(uint8_t endpoint,
                                                                uint16_t cluster_id,
                                                                uint8_t command_id,
                                                                void *cmd_payload,
                                                                uint16_t cmd_payload_len) {
    return relay_cluster_level_callback(relay_cluster_by_endpoint[endpoint], command_id,
                                        cmd_payload, cmd_payload_len);
}

hal_zigbee_cmd_result_t relay_cluster_level_callback(zigbee_relay_cluster *cluster,
                                                     uint8_t command_id,
                                                     void *cmd_payload,
                                                     uint16_t cmd_payload_len) {
    switch (command_id) {
    case ZCL_CMD_LEVEL_MOVE_TO_LEVEL_WITH_ON_OFF:
        if (cmd_payload == NULL || cmd_payload_len < 1) {
            return HAL_ZIGBEE_MALFORMED_COMMAND;
        }
        uint8_t level = *(uint8_t *)cmd_payload;
        if (level == 0) {
            relay_cluster_off(cluster);
        } else {
            relay_cluster_on(cluster);
        }
        break;

    default:
        printf("Unknown LevelCtrl command: %d\r\n", command_id);
        return HAL_ZIGBEE_CMD_SKIPPED;
    }
    return HAL_ZIGBEE_CMD_PROCESSED;
}

void sync_indicator_led(zigbee_relay_cluster *cluster) {
    if (cluster->indicator_led == NULL) {
        return;
    }

    if (cluster->indicator_led_mode != ZCL_ONOFF_INDICATOR_MODE_MANUAL) {
        if (cluster->indicator_led_mode == ZCL_ONOFF_INDICATOR_MODE_SAME) {
            cluster->indicator_state = cluster->relay->on;
        } else {
            cluster->indicator_state = !cluster->relay->on;
        }
    }

    cluster->indicator_state ? led_on(cluster->indicator_led)
                           : led_off(cluster->indicator_led);

    hal_zigbee_notify_attribute_changed(cluster->endpoint, ZCL_CLUSTER_ON_OFF,
                                        ZCL_ATTR_ONOFF_INDICATOR_STATE);
}

void relay_cluster_on(zigbee_relay_cluster *cluster) {
    if (cluster == NULL || cluster->relay == NULL) {
        return;
    }

    if (!relay_interlock_enabled) {
        relay_on(cluster->relay);
        sync_indicator_led(cluster);
        return;
    }

    // Repeating ON for the active or pending channel is an OFF request.
    if (cluster->relay->on || relay_interlock_pending == cluster) {
        relay_interlock_cancel_pending();
        for (int i = 0; i < 3; i++) {
            zigbee_relay_cluster *other = &relay_clusters[i];
            if (other->relay != NULL && other->relay->on) {
                relay_off(other->relay);
                sync_indicator_led(other);
            }
        }
        // Keep a full break interval after the last output was de-energized.
        relay_interlock_schedule_deadtime(NULL);
        return;
    }

    // A cancelled transition still leaves a mandatory break interval. A new
    // request restarts the full interval, which is conservative and safe.
    uint8_t must_wait = relay_interlock_deadtime_active ||
                        relay_interlock_pending != NULL;
    relay_interlock_cancel_pending();

    for (int i = 0; i < 3; i++) {
        zigbee_relay_cluster *other = &relay_clusters[i];
        if (other != cluster && other->relay != NULL && other->relay->on) {
            must_wait = 1;
            relay_off(other->relay);
            sync_indicator_led(other);
        }
    }

    if (must_wait) {
        relay_interlock_schedule_deadtime(cluster);
    } else {
        // First activation from a cold all-off state needs no break interval.
        relay_on(cluster->relay);
        sync_indicator_led(cluster);
    }
}

void relay_cluster_off(zigbee_relay_cluster *cluster) {
    if (cluster == NULL || cluster->relay == NULL) {
        return;
    }

    if (!relay_interlock_enabled) {
        relay_off(cluster->relay);
        sync_indicator_led(cluster);
        return;
    }

    // OFF for a pending channel cancels that transition. OFF for an unrelated
    // inactive channel must not disturb another channel or pending request.
    if (relay_interlock_pending == cluster) {
        relay_interlock_schedule_deadtime(NULL);
        return;
    }

    if (cluster->relay->on) {
        relay_off(cluster->relay);
        relay_interlock_schedule_deadtime(NULL);
    }
    sync_indicator_led(cluster);
}

void relay_cluster_toggle(zigbee_relay_cluster *cluster) {
    if (cluster == NULL || cluster->relay == NULL) {
        return;
    }

    if (!relay_interlock_enabled) {
        relay_toggle(cluster->relay);
        sync_indicator_led(cluster);
        return;
    }

    if (cluster->relay->on || relay_interlock_pending == cluster) {
        relay_cluster_off(cluster);
    } else {
        relay_cluster_on(cluster);
    }
}

void relay_cluster_on_relay_change(zigbee_relay_cluster *cluster,
                                   uint8_t state) {
    hal_zigbee_notify_attribute_changed(cluster->endpoint, ZCL_CLUSTER_ON_OFF,
                                        ZCL_ATTR_ONOFF);
    if (cluster->startup_mode == ZCL_START_UP_ONOFF_SET_ONOFF_TOGGLE ||
        cluster->startup_mode == ZCL_START_UP_ONOFF_SET_ONOFF_TO_PREVIOUS) {
        relay_cluster_store_attrs_to_nv(cluster);
    }
}

void relay_cluster_on_write_attr(zigbee_relay_cluster *cluster,
                                 uint16_t attribute_id) {
    if (attribute_id == ZCL_ATTR_ONOFF_INDICATOR_STATE) {
        sync_indicator_led(cluster);
    }
    if (cluster->indicator_led_mode != ZCL_ONOFF_INDICATOR_MODE_MANUAL) {
        sync_indicator_led(cluster);
    }

    relay_cluster_store_attrs_to_nv(cluster);
}

typedef struct {
    uint8_t on_off;
    uint8_t startup_mode;
    uint8_t indicator_led_mode;
    uint8_t indicator_led_on;
} zigbee_relay_cluster_config;

static zigbee_relay_cluster_config nv_config_buffer;

void relay_cluster_store_attrs_to_nv(zigbee_relay_cluster *cluster) {
    nv_config_buffer.on_off             = cluster->relay->on;
    nv_config_buffer.startup_mode       = cluster->startup_mode;
    nv_config_buffer.indicator_led_mode = cluster->indicator_led_mode;
    if (cluster->indicator_led != NULL) {
        nv_config_buffer.indicator_led_on = cluster->indicator_state;
    }

    hal_nvm_write(NV_ITEM_RELAY_CLUSTER_DATA(cluster->relay_idx),
                  sizeof(zigbee_relay_cluster_config),
                  (uint8_t *)&nv_config_buffer);
}

void relay_cluster_load_attrs_from_nv(zigbee_relay_cluster *cluster) {
    hal_nvm_status_t st = hal_nvm_read(
        NV_ITEM_RELAY_CLUSTER_DATA(cluster->relay_idx),
        sizeof(zigbee_relay_cluster_config), (uint8_t *)&nv_config_buffer);

    if (st != HAL_NVM_SUCCESS)
        return;

    cluster->startup_mode       = nv_config_buffer.startup_mode;
    cluster->indicator_led_mode = nv_config_buffer.indicator_led_mode;
    cluster->indicator_state    = nv_config_buffer.indicator_led_on;
}

void relay_cluster_handle_startup_mode(zigbee_relay_cluster *cluster) {
    hal_nvm_status_t st = hal_nvm_read(
        NV_ITEM_RELAY_CLUSTER_DATA(cluster->relay_idx),
        sizeof(zigbee_relay_cluster_config), (uint8_t *)&nv_config_buffer);

    if (st != HAL_NVM_SUCCESS)
        return;

    uint8_t prev_on = nv_config_buffer.on_off;

    switch (cluster->startup_mode) {
    case ZCL_START_UP_ONOFF_SET_ONOFF_TO_OFF:
        relay_cluster_off(cluster);
        break;

    case ZCL_START_UP_ONOFF_SET_ONOFF_TO_ON:
        relay_cluster_on(cluster);
        break;

    case ZCL_START_UP_ONOFF_SET_ONOFF_TOGGLE:
        if (prev_on) {
            relay_cluster_off(cluster);
        } else {
            relay_cluster_on(cluster);
        }
        break;

    case ZCL_START_UP_ONOFF_SET_ONOFF_TO_PREVIOUS:
        if (prev_on) {
            relay_cluster_on(cluster);
        } else {
            relay_cluster_off(cluster);
        }
        break;
    }

    // Restore indicator LED state
    sync_indicator_led(cluster);
}
