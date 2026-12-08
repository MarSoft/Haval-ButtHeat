/*
 * SPDX-FileCopyrightText: 2010-2024 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: CC0-1.0
 */

/* ButtHeat application core, mirroring the KiCad "mcu" role: the per-control
 * handler tasks (controls ↔ CAN ↔ display multiplexing with TX throttling)
 * and startup wiring. Hardware sheets live in can.c / controls.c / display.c;
 * shared types and the handler registry are in buttheat.h. */

#include "esp_err.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/projdefs.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include "buttheat.h"
#include "can.h"
#include "controls.h"
#include "display.h"
#include "ota.h"

#define TAG "ButtHeat"

static SemaphoreHandle_t done_sem;

handler_config_t left_ac_handler = {
    .type = HANDLER_TYPE_AC,
    .leftside = true,
};
handler_config_t right_ac_handler = {
    .type = HANDLER_TYPE_AC,
    .leftside = false,
};
handler_config_t fan_speed_handler = {
    .type = HANDLER_TYPE_FAN,
};
handler_config_t airflow_handler = {
    .type = HANDLER_TYPE_AIRFLOW,
};
handler_config_t left_butt_handler = {
    .type = HANDLER_TYPE_BUTTHEAT,
    .leftside = true,
};
handler_config_t right_butt_handler = {
    .type = HANDLER_TYPE_BUTTHEAT,
    .leftside = false,
};
// Driver-side massage only; no right-seat counterpart on this vehicle.
handler_config_t massage_handler = {
    .type = HANDLER_TYPE_MASSAGE,
    .leftside = true,
};

/* ----------------------------- Handler task ------------------------------- */

// Uniform handler
static void generic_handler_task(void *ctx) {
    handler_config_t *self = (handler_config_t*)ctx;
    bool is_ac = self->type == HANDLER_TYPE_AC;
    bool is_fan = self->type == HANDLER_TYPE_FAN;
    bool is_airflow = self->type == HANDLER_TYPE_AIRFLOW;
    bool is_massage = self->type == HANDLER_TYPE_MASSAGE;
    char *kind = is_ac ? "AC" : is_fan ? "FAN" : is_airflow ? "AIRFLOW" : is_massage ? "MASSAGE" : "BUTT";

    union_temp_t value = {0};
    ctrl_msg_t ctrl;
    union_temp_t canval;
    data_update_t evt;
    // Massage restore & preview state (only used when is_massage)
    massage_t massage_last = { .intensity = 3, .mode = MASSAGE_MODE_WAVES };
    massage_mode_t massage_preview = MASSAGE_MODE_OFF;
    evt.kind = is_ac ? DU_AC : is_fan ? DU_FANSPEED : is_airflow ? DU_AIRFLOW
             : is_massage ? DU_MASSAGE : DU_BUTTHEAT;
    evt.leftside = self->leftside;

    QueueSetHandle_t qset = xQueueCreateSet(8 + 1);  // sum of control_queue (8) + can_queue (1)
    xQueueAddToSet(self->control_queue, qset);
    xQueueAddToSet(self->can_queue, qset);

    TickType_t settle_until = 0;  // 0 means not settling
    TickType_t can_tx_earliest = 0;  // earliest tick we may send next CAN tx
    bool can_tx_pending = false;  // true if we have a value waiting to be sent

    #define CAN_TX_INTERVAL pdMS_TO_TICKS(100)

    while(1) {
        TickType_t now = xTaskGetTickCount();
        TickType_t timeout = portMAX_DELAY;

        // Determine nearest deadline from settle and pending CAN tx
        if(settle_until != 0) {
            if(now >= settle_until) {
                settle_until = 0;
            } else {
                timeout = settle_until - now;
            }
        }
        if(can_tx_pending) {
            if(now >= can_tx_earliest) {
                // Time to send the pending CAN message now
                xQueueSend(tx_task_queue, &evt, portMAX_DELAY);
                can_tx_earliest = now + CAN_TX_INTERVAL;
                can_tx_pending = false;
                ESP_LOGI(TAG, "%s task %d: throttled CAN tx sent", kind, self->leftside);
            } else {
                TickType_t tx_wait = can_tx_earliest - now;
                if(tx_wait < timeout) timeout = tx_wait;
            }
        }

        QueueSetMemberHandle_t active_queue = xQueueSelectFromSet(qset, timeout);

        if(active_queue == NULL) {
            // A timeout expired — loop back to check settle/pending tx
            continue;
        }

        // Always receive from whichever queue was signaled
        if(active_queue == self->can_queue) {
            xQueueReceive(self->can_queue, &canval, 0);
            // Ignore CAN events during active input (settling)
            if(settle_until != 0) continue;

            //ESP_LOGI(TAG, "%s task %d: got CAN event %d", kind, self->leftside, canval);
            if(is_massage && !MASSAGE_IS_OFF(canval.massage)) {
                massage_last = canval.massage;
            }
            if(value._max == canval._max) continue; // nothing changed
            value._max = canval._max;
            // emit to display
            if(is_ac)            evt.ac_temp = value.ac;
            else if(is_fan)      evt.fan_speed = value.fan;
            else if(is_airflow)  evt.airflow_dir = value.airflow;
            else if(is_massage)  evt.massage = value.massage;
            else                 evt.butt_temp = value.butt;
            xQueueSend(display_queue, &evt, 0);
        } else if(active_queue == self->control_queue) {
            xQueueReceive(self->control_queue, &ctrl, 0);
            ESP_LOGI(TAG, "%s task %d: got ctrl kind=%d val=%d", kind, self->leftside, ctrl.kind, ctrl.value);
            int rotdiff = ctrl.value;
            if(is_ac) {
                if(value.ac + rotdiff < AC_TEMP_MIN) {
                    if(rotdiff > 0) {
                        value.ac = AC_TEMP_MIN;
                    } else {
                        value.ac = AC_TEMP_LO;
                    }
                } else {
                    value.ac = MAX(AC_TEMP_LO, MIN(AC_TEMP_HI, value.ac + rotdiff));
                }
            } else if(is_fan) {
                int next = (int)value.fan + rotdiff;
                value.fan = (fan_speed_t)MAX(FAN_SPEED_OFF, MIN(FAN_SPEED_MAX, next));
            } else if(is_airflow) {
// #define AIRFLOW_TEST_ALL_MODES  // uncomment to cycle full 0..7 range on-target
#ifdef AIRFLOW_TEST_ALL_MODES
                int next = ((int)value.airflow + rotdiff) & 7;
                value.airflow = (airflow_dir_t)next;
#else
                if(value.airflow >= AIRFLOW_WINDSHIELD) {
                    // From windshield-only (4) or off (7): right → face (0), left → feet+wind (3)
                    value.airflow = (rotdiff > 0) ? AIRFLOW_FACE : AIRFLOW_FEET_WINDSHIELD;
                } else {
                    int next = (int)value.airflow + rotdiff;
                    value.airflow = (airflow_dir_t)MAX(AIRFLOW_FACE, MIN(AIRFLOW_FEET_WINDSHIELD, next));
                }
#endif
            } else if(is_massage) {
                if(ctrl.kind == CTRL_PREVIEW_STEP) {
                    if(massage_preview == MASSAGE_MODE_OFF) {
                        massage_preview = (value.massage.mode >= MASSAGE_MODE_WAVES && value.massage.mode <= MASSAGE_MODE_WAIST)
                                          ? (massage_mode_t)value.massage.mode
                                          : (massage_mode_t)massage_last.mode;
                    }
                    int m = (int)massage_preview - 1 + (rotdiff > 0 ? 1 : -1);
                    m = ((m % 5) + 5) % 5;
                    static const char *const mode_names[6] = {
                        NULL, "(WAVES)", "(GEN)", "(DOTS)", "(SHLDR)", "(WAIST)"
                    };
                    massage_preview = (massage_mode_t)(m + 1);
                    ESP_LOGI(TAG, "MASSAGE preview mode=%d", massage_preview);
                    data_update_t pmsg = { .kind = DU_PREVIEW, .preview_text = mode_names[massage_preview] };
                    xQueueSend(display_queue, &pmsg, 0);
                    continue;  // preview only; do not send CAN yet
                } else if(ctrl.kind == CTRL_PREVIEW_APPLY) {
                    data_update_t pclr = { .kind = DU_PREVIEW, .preview_text = NULL };
                    xQueueSend(display_queue, &pclr, 0);
                    if(massage_preview == MASSAGE_MODE_OFF) continue;
                    value.massage.mode = massage_preview;
                    if(MASSAGE_IS_OFF(value.massage)) {
                        value.massage.intensity = massage_last.intensity ? massage_last.intensity : 3;
                    }
                    massage_last = value.massage;
                    massage_preview = MASSAGE_MODE_OFF;
                } else {
                    // Click: off → restore last (default WAVES, 3); on → 3→2→1→0
                    if(MASSAGE_IS_OFF(value.massage)) {
                        value.massage.mode = massage_last.mode ? massage_last.mode : MASSAGE_MODE_WAVES;
                        value.massage.intensity = massage_last.intensity ? massage_last.intensity : 3;
                    } else {
                        value.massage.intensity--;
                        if(MASSAGE_IS_OFF(value.massage)) {
                            // User-driven off resets stored intensity to max; mode kept
                            massage_last.intensity = 3;
                        } else {
                            massage_last = value.massage;
                        }
                    }
                }
            } else {
                if(ctrl.kind == CTRL_SET) {
                    value.butt = (butt_temp_t)ctrl.value;
                } else {
                    // Cycle heat: 3 → 2 → 1 → 0 → 3. If fan is on (negative), decrease till 0.
                    if(value.butt < 0) {
                        value.butt++;  // decrease fan speed
                    } else if(value.butt == 0) {
                        value.butt = 3;
                    } else {
                        value.butt--;
                    }
                }
            }

            // emit to display immediately
            if(is_ac)            evt.ac_temp = value.ac;
            else if(is_fan)      evt.fan_speed = value.fan;
            else if(is_airflow)  evt.airflow_dir = value.airflow;
            else if(is_massage)  evt.massage = value.massage;
            else                 evt.butt_temp = value.butt;
            xQueueSend(display_queue, &evt, 0);

            now = xTaskGetTickCount();
            if(now >= can_tx_earliest) {
                // Enough time has passed — send immediately
                xQueueSend(tx_task_queue, &evt, portMAX_DELAY);
                can_tx_earliest = now + CAN_TX_INTERVAL;
                can_tx_pending = false;
            } else {
                // Too soon — mark pending, will be sent when can_tx_earliest arrives
                can_tx_pending = true;
            }

            // Enter/extend settle mode
            settle_until = xTaskGetTickCount() + pdMS_TO_TICKS(CONFIG_TX_SETTLE_TIMEOUT_MS);
        }
    }
}

/* -------------------------------- Startup --------------------------------- */

void app_main(void)
{
    // OTA mode: hold the left encoder button (BTN_LEFT, active-low, internal
    // pull-up — same as the encoder driver uses) while powering on. Checked
    // before any task or TWAI init so the CAN bus stays silent.
    const gpio_config_t ota_btn = {
        .pin_bit_mask = 1ULL << CONFIG_BTN_LEFT,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&ota_btn));
    vTaskDelay(pdMS_TO_TICKS(50));  // settle + debounce
    if(gpio_get_level(CONFIG_BTN_LEFT) == 0) {
        ota_mode();  // never returns; exit by power cycle
    }

    // Fresh OTA image: mark valid after surviving 5 s of normal operation.
    ota_boot_watchdog();
    //Create handler queues and semaphores
    left_ac_handler.control_queue = xQueueCreate(8, sizeof(ctrl_msg_t));
    left_ac_handler.can_queue = xQueueCreate(1, sizeof(ac_temp_t));
    right_ac_handler.control_queue = xQueueCreate(8, sizeof(ctrl_msg_t));
    right_ac_handler.can_queue = xQueueCreate(1, sizeof(ac_temp_t));
    fan_speed_handler.control_queue = xQueueCreate(8, sizeof(ctrl_msg_t));
    fan_speed_handler.can_queue = xQueueCreate(1, sizeof(fan_speed_t));
    airflow_handler.control_queue = xQueueCreate(8, sizeof(ctrl_msg_t));
    airflow_handler.can_queue = xQueueCreate(1, sizeof(airflow_dir_t));
    left_butt_handler.control_queue = xQueueCreate(8, sizeof(ctrl_msg_t));
    left_butt_handler.can_queue = xQueueCreate(1, sizeof(butt_temp_t));
    right_butt_handler.control_queue = xQueueCreate(8, sizeof(ctrl_msg_t));
    right_butt_handler.can_queue = xQueueCreate(1, sizeof(butt_temp_t));
    massage_handler.control_queue = xQueueCreate(8, sizeof(ctrl_msg_t));
    massage_handler.can_queue = xQueueCreate(1, sizeof(massage_t));
    done_sem  = xSemaphoreCreateBinary();

    display_init();
    controls_init();
    can_init();

    xTaskCreatePinnedToCore(generic_handler_task, "AC_left", 4096, (void*)&left_ac_handler, 3, NULL, tskNO_AFFINITY);
    xTaskCreatePinnedToCore(generic_handler_task, "AC_right", 4096, (void*)&right_ac_handler, 3, NULL, tskNO_AFFINITY);
    xTaskCreatePinnedToCore(generic_handler_task, "FAN", 4096, (void*)&fan_speed_handler, 3, NULL, tskNO_AFFINITY);
    xTaskCreatePinnedToCore(generic_handler_task, "AIRFLOW", 4096, (void*)&airflow_handler, 3, NULL, tskNO_AFFINITY);
    xTaskCreatePinnedToCore(generic_handler_task, "BUTT_left", 4096, (void*)&left_butt_handler, 3, NULL, tskNO_AFFINITY);
    xTaskCreatePinnedToCore(generic_handler_task, "BUTT_right", 4096, (void*)&right_butt_handler, 3, NULL, tskNO_AFFINITY);
    xTaskCreatePinnedToCore(generic_handler_task, "MASSAGE", 4096, (void*)&massage_handler, 3, NULL, tskNO_AFFINITY);

    // Enable TWAI after all handler tasks are created and have set up their queue sets.
    // On single-core ESP32-C3, higher-priority tasks (handler tasks at prio 3)
    // preempt app_main (prio 1) during xTaskCreate, run until they block on
    // xQueueSelectFromSet, then return here. So by this point all queue sets
    // are ready. Enabling earlier would race: ISR→receive_task→xQueueOverwrite
    // could fill a can_queue before its handler adds it to a queue set, making
    // the item invisible to xQueueSelectFromSet forever.
    can_enable();

    while(!xSemaphoreTake(done_sem, portMAX_DELAY));    //Wait for tasks to complete

    //Uninstall TWAI driver
    can_shutdown();

    //Cleanup
    vSemaphoreDelete(done_sem);
    vQueueDelete(tx_task_queue);
    vQueueDelete(display_queue);
}
