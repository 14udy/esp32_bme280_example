// -----------------------------------------------------------------------------
// BME280 ESP-NOW Sensor Node (ESP-IDF)
// - Bounded discovery, payload retries
// - BME280 read then sleep
// - Hard low-battery cutoff -> long deep sleep
// ---------------------------------------------------------------------------

#include <string.h>

// FreeRTOS
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"

// ESP-IDF core
#include "esp_err.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_sleep.h"
#include "esp_wifi.h"
#include "nvs_flash.h"

// ESP-NOW
#include "esp_now.h"

// ADC (battery)
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"

// I2C / Sensor
#include "i2c_bus.h"
#include "bme280.h"

// App config
#include "config.h"

// -----------------------------------------------------------------------------
// Pinout / Interfaces
// -----------------------------------------------------------------------------
#define I2C_MASTER_SCL_IO      GPIO_NUM_22
#define I2C_MASTER_SDA_IO      GPIO_NUM_21
#define I2C_MASTER_NUM         I2C_NUM_0
#define I2C_MASTER_FREQ_HZ     100000
#define BME280_ADDR            BME280_I2C_ADDRESS_DEFAULT

// Battery sense (GPIO5 on ESP32-C6)
#define ADC_UNIT               ADC_UNIT_1
#define ADC_CHANNEL            ADC_CHANNEL_5
#define ADC_ATTEN              ADC_ATTEN_DB_0
#define ADC_BITWIDTH           ADC_BITWIDTH_12
#define NO_OF_SAMPLES          64

// Voltage-divider (VIN -> R_HIGH -> ADC -> R_LOW -> GND)
#define VOLT_DIV_R_HIGH_OHMS   1000000  // 1M
#define VOLT_DIV_R_LOW_OHMS    330000   // 330k
#define VOLT_DIV_GAIN          ( ((float)VOLT_DIV_R_HIGH_OHMS + (float)VOLT_DIV_R_LOW_OHMS) / (float)VOLT_DIV_R_LOW_OHMS )
// ~4.030303

// ADC fallback full-scale (mV) by attenuation
#if   ADC_ATTEN == ADC_ATTEN_DB_0
  #define ADC_FS_MV 1100
#elif ADC_ATTEN == ADC_ATTEN_DB_2_5
  #define ADC_FS_MV 1500
#elif ADC_ATTEN == ADC_ATTEN_DB_6
  #define ADC_FS_MV 2200
#else /* ADC_ATTEN_DB_11 */
  #define ADC_FS_MV 3300
#endif

// -----------------------------------------------------------------------------
// Timings / Policies
// -----------------------------------------------------------------------------
#define SLEEP_DURATION_SEC             (15 * 60)   // normal cadence: 15 minutes
// #define SLEEP_DURATION_SEC             (1 * 60)   // Test cadence: 1 minute

// Discovery (tight)
#define DISCOVERY_MAX_ATTEMPTS         1
#define DISCOVERY_RESPONSE_WAIT_MS     500
#define DISCOVERY_RETRY_DELAY_MS       500

// Payload (tight)
#define MAX_RETRIES                    2
#define RETRY_DELAY_MS                 500
#define PAYLOAD_ACK_TIMEOUT_MS         1000

// Hard low-battery cutoff -> long sleep
#define VBATT_CUTOFF_V                 3.35f
#define LONG_SLEEP_SEC                 (24 * 60 * 60) // 24 hours
// ~3% low bias seen in your logs; tune if you like after one unit is measured.
#ifndef VBATT_GAIN_DEFAULT
#define VBATT_GAIN_DEFAULT 1.030f
#endif


// -----------------------------------------------------------------------------
// Globals / State
// -----------------------------------------------------------------------------
static const char *TAG = "BME280_APP";

static i2c_bus_handle_t  i2c_bus = NULL;
static bme280_handle_t   bme280   = NULL;

// ADC battery sense
static adc_oneshot_unit_handle_t adc1_handle     = NULL;
static adc_cali_handle_t         adc1_cali_handle = NULL;
static bool                      adc_calibrated   = false;

// Discovery / responses
typedef struct {
    char type[16];
    char sensor_name[32];
} __attribute__((packed)) discovery_packet_t;

typedef struct {
    char type[16];
} __attribute__((packed)) gateway_response_t;

static bool    gateway_mac_received               = false;
static uint8_t discovered_gateway_mac[6]          = {0};

// Send tracking
static bool send_success      = false;
static bool send_completed    = false;
static bool in_payload_mode   = false; // discovery vs payload

// -----------------------------------------------------------------------------
// NVS helpers
// -----------------------------------------------------------------------------
static void save_gateway_mac_to_nvs(const uint8_t *mac) {
    nvs_handle_t nvs;
    if (nvs_open("storage", NVS_READWRITE, &nvs) == ESP_OK) {
        nvs_set_blob(nvs, "gateway_mac", mac, 6);
        nvs_commit(nvs);
        nvs_close(nvs);
    }
}

static bool load_gateway_mac_from_nvs(uint8_t *mac) {
    size_t size = 6;
    nvs_handle_t nvs;
    if (nvs_open("storage", NVS_READONLY, &nvs) == ESP_OK) {
        esp_err_t err = nvs_get_blob(nvs, "gateway_mac", mac, &size);
        nvs_close(nvs);
        return err == ESP_OK && size == 6;
    }
    return false;
}

static void erase_gateway_mac_in_nvs(void) {
    nvs_handle_t nvs;
    if (nvs_open("storage", NVS_READWRITE, &nvs) == ESP_OK) {
        nvs_erase_key(nvs, "gateway_mac");
        nvs_commit(nvs);
        nvs_close(nvs);
    }
}

// -----------------------------------------------------------------------------
// ESP-NOW callbacks
// -----------------------------------------------------------------------------
static void espnow_send_cb(const uint8_t *mac_addr, esp_now_send_status_t status) {
    if (!in_payload_mode) return; // ignore discovery sends
    send_completed = true;
    if (status == ESP_NOW_SEND_SUCCESS) {
        send_success = true;
        ESP_LOGI(TAG, "✅ Packet delivered successfully to gateway");
    } else {
        send_success = false;
        ESP_LOGW(TAG, "❌ Packet delivery failed - gateway may be unreachable");
    }
}

static void espnow_recv_cb(const esp_now_recv_info_t *recv_info, const uint8_t *data, int len) {
    const uint8_t *mac_addr = recv_info->src_addr;
    if (len >= (int)sizeof(gateway_response_t)) {
        const gateway_response_t *resp = (const gateway_response_t *)data;
        if (strncmp(resp->type, "GATEWAY", 7) == 0) {
            ESP_LOGI(TAG, "📡 Discovered gateway: %02X:%02X:%02X:%02X:%02X:%02X",
                     mac_addr[0], mac_addr[1], mac_addr[2], mac_addr[3], mac_addr[4], mac_addr[5]);
            memcpy(discovered_gateway_mac, mac_addr, 6);
            gateway_mac_received = true;
        }
    }
}

// -----------------------------------------------------------------------------
// Battery voltage
// -----------------------------------------------------------------------------
static esp_err_t battery_voltage_init(void) {
    adc_oneshot_unit_init_cfg_t init_config1 = { .unit_id = ADC_UNIT_1 };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config1, &adc1_handle));

    adc_oneshot_chan_cfg_t config = { .bitwidth = ADC_BITWIDTH, .atten = ADC_ATTEN };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, ADC_CHANNEL, &config));

    adc_cali_curve_fitting_config_t cali_config = {
        .unit_id = ADC_UNIT_1, .atten = ADC_ATTEN, .bitwidth = ADC_BITWIDTH,
    };
    if (adc_cali_create_scheme_curve_fitting(&cali_config, &adc1_cali_handle) == ESP_OK) {
        adc_calibrated = true;
        ESP_LOGI(TAG, "ADC calibration: supported");
    }
    return ESP_OK;
}

static float read_battery_voltage(void) {
    // Short settle to avoid early boot transients (regulator + RC)
    vTaskDelay(pdMS_TO_TICKS(120));

    // Prime S/H cap from high-Z source
    int raw = 0;
    for (int i = 0; i < 32; ++i) {
        adc_oneshot_read(adc1_handle, ADC_CHANNEL, &raw);
        // small pause; 200–300 µs is enough
        esp_rom_delay_us(200);
    }

    // Median-of-means: 3 blocks x 12 samples (spaced)
    const int BLOCKS = 3, PER_BLOCK = 12;
    int blk[BLOCKS];
    for (int b = 0; b < BLOCKS; ++b) {
        uint32_t acc = 0;
        for (int k = 0; k < PER_BLOCK; ++k) {
            adc_oneshot_read(adc1_handle, ADC_CHANNEL, &raw);
            acc += (uint32_t)raw;
            esp_rom_delay_us(200);
        }
        blk[b] = (int)(acc / PER_BLOCK);
    }
    // sort 3 values
    if (blk[1] < blk[0]) { int t=blk[0]; blk[0]=blk[1]; blk[1]=t; }
    if (blk[2] < blk[1]) { int t=blk[1]; blk[1]=blk[2]; blk[2]=t; }
    if (blk[1] < blk[0]) { int t=blk[0]; blk[0]=blk[1]; blk[1]=t; }
    int avg = blk[1]; // median

    // Convert to millivolts at the pin
    uint32_t pin_mv = 0;
    if (adc_calibrated) {
        adc_cali_raw_to_voltage(adc1_cali_handle, avg, (int*)&pin_mv);
    } else {
        pin_mv = (uint32_t)((avg / 4095.0f) * ADC_FS_MV);
    }

    // Undo divider
    float v_meas = ( (float)pin_mv * VOLT_DIV_GAIN ) / 1000.0f; // volts

    // Apply persisted per-unit gain (or default)
    float gain = VBATT_GAIN_DEFAULT;
    return v_meas * gain;
}


// -----------------------------------------------------------------------------
// BME280 helpers
// -----------------------------------------------------------------------------
static esp_err_t bme280_init_sensor(void) {
    const i2c_config_t cfg = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
    };

    i2c_bus = i2c_bus_create(I2C_MASTER_NUM, &cfg);
    if (!i2c_bus) {
        ESP_LOGE(TAG, "Failed to create I²C bus");
        return ESP_FAIL;
    }

    const uint8_t addrs[2] = {0x77, 0x76};
    for (int i = 0; i < 2; ++i) {
        bme280_handle_t h = bme280_create(i2c_bus, addrs[i]);
        if (!h) continue;

        esp_err_t ret = bme280_default_init(h);
        if (ret == ESP_OK) {
            bme280 = h;
            ESP_LOGI(TAG, "BME280 initialised at 0x%02X", addrs[i]);
            return ESP_OK;
        }
        bme280_delete(&h);
    }

    ESP_LOGE(TAG, "BME280 not found at 0x76 or 0x77");
    return ESP_FAIL;
}

static esp_err_t read_bme280(float *temperature, float *humidity, float *pressure) {
    esp_err_t t = bme280_read_temperature(bme280, temperature);
    esp_err_t h = bme280_read_humidity(bme280, humidity);
    esp_err_t p = bme280_read_pressure(bme280, pressure);
    return (t == ESP_OK && h == ESP_OK && p == ESP_OK) ? ESP_OK : ESP_FAIL;
}

// -----------------------------------------------------------------------------
// ESP-NOW helpers
// -----------------------------------------------------------------------------
static void add_or_update_peer(const uint8_t mac[6]) {
    esp_now_peer_info_t peer = {
        .channel = ESPNOW_CHANNEL,
        .ifidx   = ESP_IF_WIFI_STA,
        .encrypt = false,
    };
    memcpy(peer.peer_addr, mac, 6);
    if (esp_now_is_peer_exist(peer.peer_addr)) {
        esp_now_mod_peer(&peer); // no-op if same
    } else {
        esp_now_add_peer(&peer);
    }
}

static bool discover_gateway_with_attempts(uint8_t *out_mac) {
    bool prev_mode = in_payload_mode;
    in_payload_mode = false;

    gateway_mac_received = false;
    memset(discovered_gateway_mac, 0, sizeof(discovered_gateway_mac));

    esp_now_register_recv_cb(espnow_recv_cb);

    const uint8_t broadcast_mac[6] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};
    esp_now_peer_info_t bpeer = {
        .channel = ESPNOW_CHANNEL,
        .ifidx   = ESP_IF_WIFI_STA,
        .encrypt = false,
    };
    memcpy(bpeer.peer_addr, broadcast_mac, 6);
    if (!esp_now_is_peer_exist(bpeer.peer_addr)) {
        esp_now_add_peer(&bpeer);
    }

    discovery_packet_t discover = {0};
    strncpy(discover.type, "DISCOVER", sizeof(discover.type) - 1);
    strncpy(discover.sensor_name, SENSOR_NAME, sizeof(discover.sensor_name) - 1);

    for (int attempt = 1; attempt <= DISCOVERY_MAX_ATTEMPTS; attempt++) {
        ESP_LOGI(TAG, "Broadcasting for gateway (attempt %d/%d)...", attempt, DISCOVERY_MAX_ATTEMPTS);

        esp_err_t s = esp_now_send(bpeer.peer_addr, (uint8_t *)&discover, sizeof(discover));
        if (s != ESP_OK) {
            ESP_LOGW(TAG, "Broadcast send failed: %s", esp_err_to_name(s));
        }

        int remaining = DISCOVERY_RESPONSE_WAIT_MS;
        while (!gateway_mac_received && remaining > 0) {
            vTaskDelay(pdMS_TO_TICKS(10));
            remaining -= 10;
        }

        if (gateway_mac_received) {
            memcpy(out_mac, discovered_gateway_mac, 6);
            ESP_LOGI(TAG, "Gateway discovered: %02X:%02X:%02X:%02X:%02X:%02X",
                     out_mac[0], out_mac[1], out_mac[2], out_mac[3], out_mac[4], out_mac[5]);
            esp_now_unregister_recv_cb();
            in_payload_mode = prev_mode;
            return true;
        }

        if (attempt < DISCOVERY_MAX_ATTEMPTS) {
            ESP_LOGW(TAG, "No response. Retrying in %d ms...", DISCOVERY_RETRY_DELAY_MS);
            vTaskDelay(pdMS_TO_TICKS(DISCOVERY_RETRY_DELAY_MS));
        }
    }

    ESP_LOGW(TAG, "Gateway not discovered after %d attempts.", DISCOVERY_MAX_ATTEMPTS);
    esp_now_unregister_recv_cb();
    in_payload_mode = prev_mode;
    return false;
}

// -----------------------------------------------------------------------------
// Main
// -----------------------------------------------------------------------------
void app_main(void) {
    ESP_LOGI(TAG, "🚀 Starting BME280 sensor application");

    // --- Battery measurement & hard cutoff (no radios started yet)

    battery_voltage_init();
    float battery_voltage = read_battery_voltage();

    if (battery_voltage <= VBATT_CUTOFF_V) {
        ESP_LOGW(TAG, "🪫 Battery low (%.2f V <= %.2f V). Entering long sleep.",
                 battery_voltage, VBATT_CUTOFF_V);

        // Power down ADC domain
        if (adc1_cali_handle) { adc_cali_delete_scheme_curve_fitting(adc1_cali_handle); adc1_cali_handle = NULL; }
        if (adc1_handle)      { adc_oneshot_del_unit(adc1_handle); adc1_handle = NULL; }

        esp_sleep_enable_timer_wakeup((uint64_t)LONG_SLEEP_SEC * 1000000ULL);
        esp_deep_sleep_start();
    }

    // --- Bring up Wi-Fi/ESP-NOW stack
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_LR));
    ESP_ERROR_CHECK(esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE));
    esp_wifi_set_max_tx_power(78); // ~19.5 dBm

    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_send_cb(espnow_send_cb));

    // --- Discovery
    uint8_t target_mac[6] = {0};
    if (!load_gateway_mac_from_nvs(target_mac)) {
        ESP_LOGI(TAG, "No gateway in NVS. Starting bounded discovery (%d attempts).", DISCOVERY_MAX_ATTEMPTS);
        if (!discover_gateway_with_attempts(target_mac)) {
            ESP_LOGW(TAG, "No gateway discovered. Sleeping and will try again next wake.");
            goto sleep;
        }
        save_gateway_mac_to_nvs(target_mac);
    } else {
        ESP_LOGI(TAG, "Loaded gateway MAC from NVS: %02X:%02X:%02X:%02X:%02X:%02X",
                 target_mac[0], target_mac[1], target_mac[2], target_mac[3], target_mac[4], target_mac[5]);
    }
    add_or_update_peer(target_mac);

    // --- Sensor read (only after we know we can transmit)
    if (bme280_init_sensor() != ESP_OK) {
        ESP_LOGE(TAG, "❌ BME280 initialization failed. Sleeping.");
        goto sleep;
    }

    vTaskDelay(pdMS_TO_TICKS(200)); // short stabilization
    float temperature = 0, humidity = 0, pressure = 0;
    if (read_bme280(&temperature, &humidity, &pressure) != ESP_OK) {
        ESP_LOGE(TAG, "❌ BME280 read failed. Sleeping.");
        goto sleep;
    }

    // Put BME280 to sleep
    bme280_set_sampling(
        bme280,
        BME280_MODE_SLEEP,
        BME280_SAMPLING_NONE,
        BME280_SAMPLING_NONE,
        BME280_SAMPLING_NONE,
        BME280_FILTER_OFF,
        BME280_STANDBY_MS_0_5
    );

    

    ESP_LOGI(TAG, "🔋 Battery: %.2f V", battery_voltage);
    ESP_LOGI(TAG, "🌡️ Climate: %.1f°C %.1f%% %.0fhPa", temperature, humidity, pressure);

    // --- Payload send (with bounded retries)
    typedef struct {
        char  sensor_name[32];
        char  sensor_type[16];
        float ambient_temp;
        float humidity;
        float pressure;
        float ice_temp;
        float battery_voltage;
    } __attribute__((packed)) sensor_payload_t;

    sensor_payload_t payload = {
        .ambient_temp    = temperature,
        .humidity        = humidity,
        .pressure        = pressure,
        .ice_temp        = 0.0f,
        .battery_voltage = battery_voltage,
    };
    strncpy(payload.sensor_name, SENSOR_NAME, sizeof(payload.sensor_name) - 1);
    strncpy(payload.sensor_type, SENSOR_TYPE, sizeof(payload.sensor_type) - 1);

    bool delivery_confirmed = false;
    in_payload_mode = true;

    for (int attempt = 1; attempt <= MAX_RETRIES && !delivery_confirmed; attempt++) {
        ESP_LOGI(TAG, "📤 Sending payload (attempt %d/%d)...", attempt, MAX_RETRIES);

        send_success   = false;
        send_completed = false;

        esp_err_t result = esp_now_send(target_mac, (uint8_t *)&payload, sizeof(payload));
        if (result != ESP_OK) {
            ESP_LOGW(TAG, "❌ Send failed at radio level: %s", esp_err_to_name(result));
            vTaskDelay(pdMS_TO_TICKS(RETRY_DELAY_MS));
            continue;
        }

        int timeout_ms = PAYLOAD_ACK_TIMEOUT_MS;
        while (!send_completed && timeout_ms > 0) {
            vTaskDelay(pdMS_TO_TICKS(10));
            timeout_ms -= 10;
        }

        if (send_completed && send_success) {
            delivery_confirmed = true;
            ESP_LOGI(TAG, "✅ Payload delivered successfully to gateway!");
        } else {
            ESP_LOGW(TAG, "❌ Delivery %s",
                     send_completed ? "failed (not acknowledged)" : "timed out (no callback)");
            if (attempt < MAX_RETRIES) {
                ESP_LOGI(TAG, "🔄 Retrying in %d ms...", RETRY_DELAY_MS);
                vTaskDelay(pdMS_TO_TICKS(RETRY_DELAY_MS));
            }
        }
    }

    // Rediscover once if needed, then single-shot resend
    if (!delivery_confirmed) {
        ESP_LOGE(TAG, "💥 All delivery attempts failed. Clearing stored gateway and rediscovering…");
        erase_gateway_mac_in_nvs();
        memset(target_mac, 0, sizeof(target_mac));

        in_payload_mode = false; // avoid payload logs during discovery

        if (!discover_gateway_with_attempts(target_mac)) {
            ESP_LOGW(TAG, "Rediscovery failed. Sleeping (normal cycle).");
            goto sleep;
        }
        save_gateway_mac_to_nvs(target_mac);
        add_or_update_peer(target_mac);

        ESP_LOGI(TAG, "📤 Sending payload after rediscovery…");
        send_success   = false;
        send_completed = false;

        esp_err_t result = esp_now_send(target_mac, (uint8_t *)&payload, sizeof(payload));
        if (result == ESP_OK) {
            int timeout_ms = PAYLOAD_ACK_TIMEOUT_MS;
            while (!send_completed && timeout_ms > 0) {
                vTaskDelay(pdMS_TO_TICKS(10));
                timeout_ms -= 10;
            }
            if (send_completed && send_success) {
                ESP_LOGI(TAG, "✅ Payload delivered after rediscovery!");
            } else {
                ESP_LOGE(TAG, "❌ Still failed after rediscovery. Sleeping.");
            }
        } else {
            ESP_LOGE(TAG, "❌ Send error after rediscovery: %s", esp_err_to_name(result));
        }
    }

sleep:
    // --- Tear down and deep sleep
    in_payload_mode = false;

    esp_wifi_stop();
    esp_wifi_deinit();
    esp_now_deinit();

    if (bme280) { bme280_delete(&bme280); bme280 = NULL; }
    if (i2c_bus) { i2c_bus_delete(&i2c_bus); i2c_bus = NULL; }

    if (adc1_cali_handle) { adc_cali_delete_scheme_curve_fitting(adc1_cali_handle); adc1_cali_handle = NULL; }
    if (adc1_handle)      { adc_oneshot_del_unit(adc1_handle); adc1_handle = NULL; }

    int sleep_duration = SLEEP_DURATION_SEC;
    ESP_LOGI(TAG, "🌙 Sleeping for %d seconds (normal cycle)", sleep_duration);
    esp_sleep_enable_timer_wakeup((uint64_t)sleep_duration * 1000000ULL);
    esp_deep_sleep_start();
}
