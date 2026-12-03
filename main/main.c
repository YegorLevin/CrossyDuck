/*
 * FSR 402 (Interlink) on ESP32-S3, ESP-IDF (v5.x, adc_oneshot driver)
 *
 * Wiring (voltage divider, datasheet Fig. 3 without op-amp):
 *
 *   3V3 ---[ FSR 402 ]---+--- GPIO5 (ESP32-S3-WROOM-1 module pin 5 = ADC1_CH4)
 *                        |
 *                     [ RM 10k ]
 *                        |
 *                       GND
 *
 *   Vout = Vcc * RM / (RM + R_FSR)   ->   R_FSR = RM * (Vcc - Vout) / Vout
 *
 * Force is estimated from the datasheet force curve (Fig. 1, log-log)
 * by interpolating between digitised points. This is an approximation
 * (part-to-part repeatability is about +-6 %, curve depends on mechanics),
 * so calibrate with known weights for accurate results.
 */

#include <stdio.h>
#include <math.h>
#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_wifi.h"
#include "driver/gpio.h"
#include "nvs_flash.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"

#define MOTOR_PIN GPIO_NUM_4

static const char *TAG = "fsr";

/* ---------- UDP / OSC configuration ---------- */
#define WIFI_SSID       "Hotspot Johannes"
#define WIFI_PASSWORD   "hanneskannes"
#define SERVER_IP       "192.168.11.45"
#define SERVER_PORT     9999
#define WIFI_CONNECTED_BIT BIT0
#define OSC_PACKET_SIZE 24

static EventGroupHandle_t wifi_event_group;
static int udp_socket = -1;
static struct sockaddr_in server_address;

/* ---------- Hardware configuration ---------- */
#define FSR_ADC_UNIT      ADC_UNIT_1
#define FSR_ADC_CHANNEL   ADC_CHANNEL_4      /* GPIO5 on ESP32-S3 */
#define FSR_ADC_ATTEN     ADC_ATTEN_DB_12    /* ~0 - 3.1 V input range */
#define VCC_MV            3300.0f            /* supply of the divider */
#define RM_OHMS           1000.0f           /* fixed resistor to GND */
#define NUM_SAMPLES       64                 /* oversampling per reading */
#define SAMPLE_PERIOD_MS  250

/* ---------- Force curve from datasheet Figure 1 ---------- */
/* Points ordered by increasing force / decreasing resistance. */
static const float curve_force_g[]   = { 22,   50,   100,  250,  500,  1000, 2000, 4000, 7000, 10000 };
static const float curve_res_kohm[]  = { 33.0f, 11.0f, 6.6f, 3.6f, 2.2f, 1.2f, 0.76f, 0.46f, 0.32f, 0.25f };
#define CURVE_POINTS (sizeof(curve_force_g) / sizeof(curve_force_g[0]))

static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    (void)arg;
    (void)event_data;

    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_err_t err = esp_wifi_connect();
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to start Wi-Fi connection: %s", esp_err_to_name(err));
        }
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        xEventGroupClearBits(wifi_event_group, WIFI_CONNECTED_BIT);
        esp_err_t err = esp_wifi_connect();
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to reconnect to Wi-Fi: %s", esp_err_to_name(err));
        }
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        xEventGroupSetBits(wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

static void wifi_init(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    } else {
        ESP_ERROR_CHECK(err);
    }

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_event_group = xEventGroupCreate();
    if (wifi_event_group == NULL) {
        ESP_LOGE(TAG, "Failed to create Wi-Fi event group");
        abort();
    }

    wifi_init_config_t init_config = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init_config));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                               wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                               wifi_event_handler, NULL));

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = WIFI_SSID,
            .password = WIFI_PASSWORD,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "Connecting to Wi-Fi");
    xEventGroupWaitBits(wifi_event_group, WIFI_CONNECTED_BIT, pdFALSE, pdTRUE, portMAX_DELAY);
    ESP_LOGI(TAG, "Connected to Wi-Fi");
}

static esp_err_t udp_init(void)
{
    udp_socket = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (udp_socket < 0) {
        ESP_LOGE(TAG, "Failed to create UDP socket: errno %d", errno);
        return ESP_FAIL;
    }

    memset(&server_address, 0, sizeof(server_address));
    server_address.sin_family = AF_INET;
    server_address.sin_port = htons(SERVER_PORT);
    server_address.sin_addr.s_addr = inet_addr(SERVER_IP);
    return ESP_OK;
}

static void write_osc_float(uint8_t *packet, size_t offset, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    bits = htonl(bits);
    memcpy(packet + offset, &bits, sizeof(bits));
}

static void send_pressure(float pressure)
{
    uint8_t packet[OSC_PACKET_SIZE] = {0};
    memcpy(packet, "/flyValue", sizeof("/flyValue") - 1);
    memcpy(packet + 12, ",ff", sizeof(",ff") - 1);
    write_osc_float(packet, 16, pressure);
    write_osc_float(packet, 20, pressure);

    ssize_t sent = sendto(udp_socket, packet, sizeof(packet), 0,
                          (struct sockaddr *)&server_address, sizeof(server_address));
    if (sent < 0) {
        ESP_LOGE(TAG, "Failed to send pressure over UDP: %s", strerror(errno));
    } else if (sent != (ssize_t)sizeof(packet)) {
        ESP_LOGE(TAG, "UDP sent an unexpected packet length: %d", (int)sent);
    } else {
        printf("Sent pressure over Wi-Fi: (%.1f, %.1f) g\n", pressure, pressure);
    }
}

/* Returns estimated force in grams from FSR resistance in kOhm. */
static float resistance_to_grams(float r_kohm)
{
    if (r_kohm >= curve_res_kohm[0]) {
        return 0.0f;                                  /* below the curve's range */
    }
    if (r_kohm <= curve_res_kohm[CURVE_POINTS - 1]) {
        return curve_force_g[CURVE_POINTS - 1];       /* saturated */
    }
    for (size_t i = 0; i < CURVE_POINTS - 1; i++) {
        float r0 = curve_res_kohm[i];
        float r1 = curve_res_kohm[i + 1];
        if (r_kohm <= r0 && r_kohm >= r1) {
            /* log-log linear interpolation */
            float t = (log10f(r_kohm) - log10f(r0)) / (log10f(r1) - log10f(r0));
            float log_f = log10f(curve_force_g[i]) +
                          t * (log10f(curve_force_g[i + 1]) - log10f(curve_force_g[i]));
            return powf(10.0f, log_f);
        }
    }
    return 0.0f;
}

/* ---------- ADC calibration ---------- */
static bool adc_calibration_init(adc_unit_t unit, adc_channel_t chan,
                                 adc_atten_t atten, adc_cali_handle_t *out)
{
    adc_cali_handle_t handle = NULL;
    esp_err_t ret = ESP_FAIL;

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_curve_fitting_config_t cfg = {
        .unit_id  = unit,
        .chan     = chan,
        .atten    = atten,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ret = adc_cali_create_scheme_curve_fitting(&cfg, &handle);
#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    adc_cali_line_fitting_config_t cfg = {
        .unit_id  = unit,
        .atten    = atten,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ret = adc_cali_create_scheme_line_fitting(&cfg, &handle);
#endif

    if (ret == ESP_OK) {
        *out = handle;
        return true;
    }
    ESP_LOGW(TAG, "ADC calibration not available (%s), using uncalibrated values",
             esp_err_to_name(ret));
    *out = NULL;
    return false;
}

void app_main(void)
{
    wifi_init();
    ESP_ERROR_CHECK(udp_init());

    /* Setup Motor Pin */
    gpio_reset_pin(MOTOR_PIN);
    gpio_set_direction(MOTOR_PIN, GPIO_MODE_OUTPUT);
    gpio_set_level(MOTOR_PIN, 0); /* Start with motor OFF */
    /* ADC unit */
    adc_oneshot_unit_handle_t adc_handle;
    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id  = FSR_ADC_UNIT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &adc_handle));

    /* ADC channel */
    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten    = FSR_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,   /* 12 bit */
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, FSR_ADC_CHANNEL, &chan_cfg));

    adc_cali_handle_t cali_handle = NULL;
    bool calibrated = adc_calibration_init(FSR_ADC_UNIT, FSR_ADC_CHANNEL,
                                           FSR_ADC_ATTEN, &cali_handle);

    printf("FSR 402 reader started (GPIO5 / ADC1_CH4, RM = %.0f ohm, Vcc = %.0f mV)\n",
           RM_OHMS, VCC_MV);

    while (1) {
        /* Average several samples to reduce ADC noise */
        int64_t raw_sum = 0;
        int valid = 0;
        for (int i = 0; i < NUM_SAMPLES; i++) {
            int raw = 0;
            if (adc_oneshot_read(adc_handle, FSR_ADC_CHANNEL, &raw) == ESP_OK) {
                raw_sum += raw;
                valid++;
            }
        }
        if (valid == 0) {
            printf("ADC read failed\n");
            vTaskDelay(pdMS_TO_TICKS(SAMPLE_PERIOD_MS));
            continue;
        }
        int raw_avg = (int)(raw_sum / valid);

        /* Convert to millivolts */
        float v_mv;
        if (calibrated) {
            int mv = 0;
            ESP_ERROR_CHECK(adc_cali_raw_to_voltage(cali_handle, raw_avg, &mv));
            v_mv = (float)mv;
        } else {
            v_mv = (float)raw_avg * 3100.0f / 4095.0f;   /* rough estimate */
        }

        /* Voltage divider -> FSR resistance */
    //     if (v_mv < 15.0f) {
    //         /* Practically 0 V: FSR is unloaded (resistance >> RM) */
    //         printf("RAW_AVG: %d | Vout: %6.0f mV | R_FSR: open (> ~%.1f MOhm) | Weight: 0.0 g (no load)\n",
    //    raw_avg, v_mv, RM_OHMS * (VCC_MV - 15.0f) / 15.0f / 1e6f);
    //     } else {
            if (v_mv > VCC_MV - 1.0f) {
                v_mv = VCC_MV - 1.0f;                    /* avoid division by zero / negative */
            }
            float r_fsr_ohm  = RM_OHMS * (VCC_MV - v_mv) / v_mv;
            float r_fsr_kohm = r_fsr_ohm / 1000.0f;
            float grams      = resistance_to_grams(r_fsr_kohm);

            printf("RAW_AVG: %d |Vout: %6.0f mV | R_FSR: %8.2f kOhm | Weight: %7.1f g (%.2f N)\n",
                   raw_avg, v_mv, r_fsr_kohm, grams, grams * 9.80665f / 1000.0f);
            send_pressure(grams);
            if (grams >= 4000.0f)
            {
                gpio_set_level(MOTOR_PIN, 1);
            }
            else
            {
                gpio_set_level(MOTOR_PIN, 0);
            }
        // }

        vTaskDelay(pdMS_TO_TICKS(SAMPLE_PERIOD_MS));
    }
}