/*
 * SPDX-FileCopyrightText: 2010-2024 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: CC0-1.0
 */

/* Rotary encoder + button input, mirroring the KiCad "controls" sheet:
 * three encoders share one queue; the router task disambiguates by sender
 * handle and implements staged long-press via esp_timer synthetic events. */

#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/projdefs.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "sdkconfig.h"
#include "encoder.h"

#include "buttheat.h"
#include "can.h"
#include "controls.h"
#include "display.h"

#define TAG "ButtHeat"

static void encoder_cb(const rotary_encoder_event_t *evt, void *ctx) {
    QueueHandle_t queue = (QueueHandle_t)ctx;
    xQueueSendToBack(queue, evt, 0);
}

// Knob indices matching physical layout: (K1=0) [display] (K2=1) (K3=2)
enum { KNOB_LEFT = 0, KNOB_RIGHT = 1, KNOB_FAN = 2, KNOB_COUNT = 3 };

// Long press custom handling
#define RE_ET_LONGPRESS_TICK 99  // synthetic event type for timer ticks
#define LONGPRESS_INTERVAL_US (1000 * 1000)  // 1 second between stages

typedef struct {
    rotary_encoder_handle_t re;
    const char *name;
    uint8_t max_stage;       // 0 = long-press disabled/reserved
    bool lp_active;
    uint8_t current_stage;   // 0=none, 1..max_stage
    bool secondary_rotation; // rotation occurred while button held
    bool click_suppressed;   // suppress next BTN_CLICKED event
    int8_t prepared_vent;    // K3 press+rotate: -1=left vent max, 0=none, +1=right vent max
    esp_timer_handle_t timer;
} knob_t;

typedef struct {
    QueueHandle_t queue;
    rotary_encoder_handle_t sender;
} longpress_timer_ctx_t;

static void longpress_timer_cb(void *arg) {
    longpress_timer_ctx_t *ctx = (longpress_timer_ctx_t *)arg;
    rotary_encoder_event_t evt = {
        .type = RE_ET_LONGPRESS_TICK,
        .sender = ctx->sender,
    };
    xQueueSendToBack(ctx->queue, &evt, 0);
}

static void send_ctrl(handler_config_t *h, ctrl_kind_t kind, int8_t value) {
    ctrl_msg_t msg = { .kind = kind, .value = value };
    if(!xQueueSend(h->control_queue, &msg, 0)) {
        ESP_LOGE(TAG, "Control queue full!");
    }
}

static void encoder_router_task(void *arg) {
    QueueHandle_t encoder_queue = xQueueCreate(16, sizeof(rotary_encoder_event_t));

    // Future buttons are wired to the same pins as ENC3 A/B; ENC3 rests with
    // A/B disconnected between detents, so real buttons will need dedup logic
    // to tell button presses from encoder transitions.
    const struct { int a, b, btn; const char *name; uint8_t max_stage; } pin_cfg[KNOB_COUNT] = {
        [KNOB_LEFT]  = { CONFIG_ENCODER_LEFT_A,  CONFIG_ENCODER_LEFT_B,  CONFIG_BTN_LEFT,  "left",  3 },
        [KNOB_RIGHT] = { CONFIG_ENCODER_RIGHT_A, CONFIG_ENCODER_RIGHT_B, CONFIG_BTN_RIGHT, "right", 1 },
        [KNOB_FAN]   = { CONFIG_ENCODER_FAN_A,   CONFIG_ENCODER_FAN_B,   CONFIG_BTN_FAN,   "fan",   0 },
    };

    knob_t knobs[KNOB_COUNT] = {0};
    longpress_timer_ctx_t lp_ctx[KNOB_COUNT] = {0};

    for(int i = 0; i < KNOB_COUNT; i++) {
        rotary_encoder_config_t cfg = ROTARY_ENCODER_DEFAULT_CONFIG();
        cfg.pin_a = pin_cfg[i].a;
        cfg.pin_b = pin_cfg[i].b;
        cfg.pin_btn = pin_cfg[i].btn;
        cfg.btn_long_press_time_us = UINT32_MAX; // disable library long press
        cfg.callback = encoder_cb;
        cfg.callback_ctx = encoder_queue;
        ESP_ERROR_CHECK(rotary_encoder_create(&cfg, &knobs[i].re));
        rotary_encoder_enable_acceleration(knobs[i].re, 10);
        knobs[i].name = pin_cfg[i].name;
        knobs[i].max_stage = pin_cfg[i].max_stage;

        lp_ctx[i] = (longpress_timer_ctx_t){ .queue = encoder_queue, .sender = knobs[i].re };
        esp_timer_create_args_t targs = {
            .callback = longpress_timer_cb,
            .arg = &lp_ctx[i],
            .name = pin_cfg[i].name,
        };
        ESP_ERROR_CHECK(esp_timer_create(&targs, &knobs[i].timer));
    }

    while(1) {
        rotary_encoder_event_t evt;
        if(!xQueueReceive(encoder_queue, &evt, portMAX_DELAY)) {
            continue;
        }

        int idx = -1;
        for(int i = 0; i < KNOB_COUNT; i++) {
            if(evt.sender == knobs[i].re) { idx = i; break; }
        }
        if(idx < 0) {
            ESP_LOGE(TAG, "Unknown sender %p", evt.sender);
            continue;
        }

        knob_t *k = &knobs[idx];
        bool leftside = (idx == KNOB_LEFT);
        bool fanside  = (idx == KNOB_FAN);

        // Cast to int: evt.type is rotary_encoder_event_type_t but we also handle
        // our synthetic RE_ET_LONGPRESS_TICK which is outside the enum.
        switch((int)evt.type) {
            case RE_ET_CHANGED:
                if(k->lp_active) {
                    // Cancel long press, enter secondary rotation mode
                    esp_timer_stop(k->timer);
                    k->lp_active = false;
                    k->current_stage = 0;
                    k->secondary_rotation = true;
                    k->click_suppressed = true;
                    data_update_t du_cancel = {
                        .kind = DU_LONGPRESS_STAGE,
                        .leftside = leftside,
                        .fanside = fanside,
                        .seat_mem_slot = 0,
                    };
                    xQueueSend(display_queue, &du_cancel, 0);
                }
                if(k->secondary_rotation) {
                    if(idx == KNOB_LEFT) {
                        send_ctrl(&massage_handler, CTRL_PREVIEW_STEP, (int8_t)evt.diff);
                    } else if(idx == KNOB_RIGHT) {
                        send_ctrl(&airflow_handler, CTRL_STEP, (int8_t)evt.diff);
                    } else {
                        // K3 press+rotate: -1=left vent max, 0=cancel, +1=right vent max
                        if(evt.diff < 0) {
                            k->prepared_vent = (k->prepared_vent > 0) ? 0 : -1;
                        } else if(evt.diff > 0) {
                            k->prepared_vent = (k->prepared_vent < 0) ? 0 : 1;
                        }
                        const char *hint = (k->prepared_vent < 0) ? "(VENT L)"
                                         : (k->prepared_vent > 0) ? "(VENT R)" : NULL;
                        data_update_t pmsg = { .kind = DU_PREVIEW, .preview_text = hint };
                        xQueueSend(display_queue, &pmsg, 0);
                        ESP_LOGI(TAG, "K3 prepared_vent = %d", k->prepared_vent);
                    }
                } else {
                    handler_config_t *h = (idx == KNOB_LEFT)  ? &left_ac_handler
                                        : (idx == KNOB_RIGHT) ? &right_ac_handler
                                                              : &fan_speed_handler;
                    send_ctrl(h, CTRL_STEP, (int8_t)evt.diff);
                }
                break;

            case RE_ET_BTN_PRESSED:
                k->lp_active = true;
                k->current_stage = 0;
                k->secondary_rotation = false;
                k->click_suppressed = false;
                k->prepared_vent = 0;
                if(k->max_stage > 0) {
                    esp_timer_start_once(k->timer, LONGPRESS_INTERVAL_US);
                }
                ESP_LOGI(TAG, "Button pressed (%s)", k->name);
                break;

            case RE_ET_LONGPRESS_TICK:
                if(!k->lp_active) break; // race with release, ignore
                k->current_stage++;
                if(k->current_stage <= k->max_stage) {
                    data_update_t du_stage = {
                        .kind = DU_LONGPRESS_STAGE,
                        .leftside = leftside,
                        .fanside = fanside,
                        .seat_mem_slot = k->current_stage,
                    };
                    xQueueSend(display_queue, &du_stage, 0);
                    esp_timer_start_once(k->timer, LONGPRESS_INTERVAL_US);
                    ESP_LOGI(TAG, "Long press stage %d (%s)", k->current_stage, k->name);
                } else {
                    // Cancel — held too long
                    k->lp_active = false;
                    k->current_stage = 0;
                    k->click_suppressed = true;
                    data_update_t du_cancel = {
                        .kind = DU_LONGPRESS_STAGE,
                        .leftside = leftside,
                        .fanside = fanside,
                        .seat_mem_slot = 0,
                    };
                    xQueueSend(display_queue, &du_cancel, 0);
                    ESP_LOGI(TAG, "Long press cancelled (%s)", k->name);
                }
                break;

            case RE_ET_BTN_RELEASED: {
                esp_timer_stop(k->timer);
                uint8_t stage = k->current_stage;
                bool was_secondary = k->secondary_rotation;
                int8_t vent = k->prepared_vent;
                k->lp_active = false;
                k->current_stage = 0;
                k->secondary_rotation = false;
                k->prepared_vent = 0;

                if(was_secondary) {
                    k->click_suppressed = true;
                    if(idx == KNOB_LEFT) {
                        send_ctrl(&massage_handler, CTRL_PREVIEW_APPLY, 0);
                    } else if(idx == KNOB_FAN) {
                        data_update_t pclr = { .kind = DU_PREVIEW, .preview_text = NULL };
                        xQueueSend(display_queue, &pclr, 0);
                        if(vent != 0) {
                            send_ctrl(vent < 0 ? &left_butt_handler : &right_butt_handler, CTRL_SET, -3);
                        }
                    }
                } else if(stage >= 1 && stage <= k->max_stage) {
                    if(idx == KNOB_LEFT) {
                        seat_memory_apply(stage);
                    } else if(idx == KNOB_RIGHT) {
                        disable_twozone_ac();
                    }
                    data_update_t du_confirm = {
                        .kind = DU_LONGPRESS_CONFIRM,
                        .leftside = leftside,
                        .fanside = fanside,
                        .seat_mem_slot = stage,
                    };
                    xQueueSend(display_queue, &du_confirm, 0);
                    k->click_suppressed = true;
                    ESP_LOGI(TAG, "Long press applied stage %d (%s)", stage, k->name);
                }
                break;
            }

            case RE_ET_BTN_CLICKED:
                if(k->click_suppressed) {
                    k->click_suppressed = false;
                    break;
                }
                ESP_LOGI(TAG, "BTN click (%s)", k->name);
                if(idx == KNOB_LEFT)       send_ctrl(&left_butt_handler,  CTRL_STEP, 0);
                else if(idx == KNOB_RIGHT) send_ctrl(&right_butt_handler, CTRL_STEP, 0);
                else                       send_ctrl(&massage_handler,    CTRL_STEP, 0);
                break;

            default:
                break;
        }
    }
}

void controls_init(void) {
    xTaskCreatePinnedToCore(encoder_router_task, "ENC_router", 4096, NULL, 16, NULL, tskNO_AFFINITY);
}
