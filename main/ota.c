/*
 * SPDX-FileCopyrightText: 2010-2024 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: CC0-1.0
 */

/* SoftAP firmware-update mode. Adapted from Jeija/esp32-softap-ota (MIT):
 * httpd + streaming esp_ota_write upload handler. The AP is WPA2-protected
 * with a password derived from the factory MAC (stable across boots) so the
 * car-parked attack surface is "someone who read the OLED". */
#include <stdarg.h>

#include <stdio.h>
#include <string.h>
#include <sys/param.h>
#include <stdlib.h>

#include "esp_app_desc.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/projdefs.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "display.h"
#include "sdkconfig.h"

#include "ota.h"

#define TAG "ButtHeat"

#define OTA_SSID "ButtHeat-OTA"
#define OTA_MAX_UPLOAD (2 * 1024 * 1024)  // > any 1.5 MB-slot image

extern const uint8_t ota_page_html_start[] asm("_binary_ota_page_html_start");
extern const uint8_t ota_page_html_end[] asm("_binary_ota_page_html_end");

static SSD1306_t ota_display;
static char ota_psk[16];  // "BH-" + 8 hex

// Format, truncate at 16, space-pad to 16, then render. Padded because the
// driver draws exactly text_len bytes — a bare string would leak the NUL and
// stack garbage as glyphs.
static void ota_line(int page, const char *fmt, ...) {
    char buf[17];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if(n < 0) n = 0;
    if(n > 16) n = 16;
    for(int i = n; i < 16; i++) buf[i] = ' ';
    ssd1306_display_text(&ota_display, page, buf, 16, false);
}

// Rewrite the bottom OLED line with upload progress (once per whole %).
static void show_progress(httpd_req_t *req, int remaining) {
    static int last_pct = -1;
    int pct = 100 - remaining * 100 / req->content_len;
    if(pct != last_pct && pct >= 0 && pct <= 100) {
        ota_line(3, "Upload %d%%", pct);
        last_pct = pct;
    }
}

static esp_err_t index_get_handler(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/html");
    httpd_resp_send(req, (const char *)ota_page_html_start,
                    ota_page_html_end - ota_page_html_start);
    return ESP_OK;
}

static esp_err_t update_post_handler(httpd_req_t *req) {
    if (req->content_len > OTA_MAX_UPLOAD) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Image too large");
        return ESP_FAIL;
    }

    char buf[1024];
    esp_ota_handle_t ota_handle;
    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    if (!part || esp_ota_begin(part, OTA_SIZE_UNKNOWN, &ota_handle) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "ota_begin failed");
        return ESP_FAIL;
    }

    int remaining = req->content_len;
    while (remaining > 0) {
        int recv = httpd_req_recv(req, buf, MIN(remaining, sizeof(buf)));
        if (recv == HTTPD_SOCK_ERR_TIMEOUT) continue;
        if (recv <= 0 || esp_ota_write(ota_handle, buf, recv) != ESP_OK) {
            esp_ota_abort(ota_handle);
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Write failed");
            return ESP_FAIL;
        }
        remaining -= recv;
        show_progress(req, remaining);
    }

    // esp_ota_end validates the image header + hash of what was written.
    if (esp_ota_end(ota_handle) != ESP_OK ||
        esp_ota_set_boot_partition(part) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Invalid image");
        return ESP_FAIL;
    }

    ota_line(3, "Rebooting...");
    httpd_resp_sendstr(req, "Update complete, rebooting.\n");
    vTaskDelay(pdMS_TO_TICKS(500));  // let the response reach the browser
    esp_restart();
    return ESP_OK;
}

static const httpd_uri_t index_get = {
    .uri = "/", .method = HTTP_GET, .handler = index_get_handler};
static const httpd_uri_t update_post = {
    .uri = "/update", .method = HTTP_POST, .handler = update_post_handler};

// One-off site survey before the AP comes up: what this antenna itself hears,
// on the console. Runs as a station, so it needs NVS and the default event
// loop, both already up; the AP driver is initialised afresh afterwards.
static void wifi_scan_diag(void) {
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());

    const wifi_scan_config_t scan = { .show_hidden = true };
    esp_err_t err = esp_wifi_scan_start(&scan, true);
    if(err == ESP_OK) {
        uint16_t n = 0;
        ESP_ERROR_CHECK(esp_wifi_scan_get_ap_num(&n));
        wifi_ap_record_t *recs = calloc(n, sizeof(*recs));
        if(recs == NULL && n) {
            ESP_LOGE(TAG, "Wi-Fi scan: no memory for %u records", n);
            n = 0;
        }
        uint16_t got = n;
        if(n) ESP_ERROR_CHECK(esp_wifi_scan_get_ap_records(&got, recs));
        int best = 0;
        for(int i = 0; i < got; i++)
            if(i == 0 || recs[i].rssi > best) best = recs[i].rssi;
        ESP_LOGI(TAG, "Wi-Fi scan: %u APs heard", got);
        if(got) ESP_LOGI(TAG, "  strongest %d dBm; first ones:", best);
        for(int i = 0; i < MIN(got, 8); i++)
            ESP_LOGI(TAG, "  %d dBm  ch%u  %.*s", recs[i].rssi, recs[i].primary,
                     (int)sizeof(recs[i].ssid), recs[i].ssid);
        free(recs);
    } else {
        ESP_LOGE(TAG, "Wi-Fi scan failed: %s", esp_err_to_name(err));
    }

    esp_wifi_stop();
    esp_wifi_deinit();
}

static void softap_init(void) {
    // Wi-Fi requires NVS; nothing else uses it, so a corrupt NVS is just erased.
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }

    uint8_t mac[6];
    ESP_ERROR_CHECK(esp_efuse_mac_get_default(mac));
    snprintf(ota_psk, sizeof(ota_psk), "BH-%02X%02X%02X%02X",
             mac[2], mac[3], mac[4], mac[5]);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    // wifi_scan_diag();  // debug only
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    wifi_config_t wifi = {
        .ap = {
            .ssid = OTA_SSID,
            .ssid_len = strlen(OTA_SSID),
            .authmode = WIFI_AUTH_WPA2_PSK,
            .max_connection = 1,
        },
    };
    strlcpy((char *)wifi.ap.password, ota_psk, sizeof(wifi.ap.password));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi));
    ESP_ERROR_CHECK(esp_wifi_start());
}

void ota_mode(void) {
    display_hw_init(&ota_display);
    softap_init();

    httpd_handle_t server = NULL;
    httpd_config_t httpd = HTTPD_DEFAULT_CONFIG();
    ESP_ERROR_CHECK(httpd_start(&server, &httpd));
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &index_get));
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &update_post));

    // NOTE: deliberately NOT committing the image here — OTA mode proves only
    // the OTA path runs. Validity is decided solely by ota_boot_watchdog()
    // after a normal boot.

    // Every OLED line goes through ota_line(): the ssd1306 driver draws
    // exactly text_len bytes with no NUL check, so lines are space-padded to
    // the full 16. Version comes from git describe and already carries the
    // "v" in tagged builds — no literal here.
    const char *ver = esp_app_get_description()->version;
    ota_line(0, "OTA %s", ver);
    ota_line(1, "AP: %s", OTA_SSID);
    ota_line(2, "PW: %s", ota_psk);
    ota_line(3, "Open 192.168.4.1");

    ESP_LOGI(TAG, "OTA mode: SSID %s pass %s http://192.168.4.1", OTA_SSID, ota_psk);
    while (1) vTaskDelay(portMAX_DELAY);
}

static void mark_valid_cb(void *arg) {
    esp_ota_mark_app_valid_cancel_rollback();
    ESP_LOGI(TAG, "Image marked valid");
}

void ota_boot_watchdog(void) {
    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_ota_img_states_t state;
    if (esp_ota_get_state_partition(running, &state) != ESP_OK ||
        state != ESP_OTA_IMG_PENDING_VERIFY) {
        return;
    }
    const esp_timer_create_args_t args = {
        .name = "ota_valid", .callback = mark_valid_cb,
    };
    esp_timer_handle_t timer;
    ESP_ERROR_CHECK(esp_timer_create(&args, &timer));
    ESP_ERROR_CHECK(esp_timer_start_once(timer, 5 * 1000 * 1000));
}
