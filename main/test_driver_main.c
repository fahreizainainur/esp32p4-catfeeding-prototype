#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/isp.h"
#include "driver/jpeg_encode.h"
#include "esp_cache.h"
#include "esp_cam_ctlr.h"
#include "esp_cam_ctlr_csi.h"
#include "esp_cam_sensor.h"
#include "esp_cam_sensor_detect.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_http_server.h"
#include "esp_ldo_regulator.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_sccb_i2c.h"
#include "esp_sccb_intf.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

static const char *TAG = "TEST_DRIVER";

// ---- Konfigurasi Pin Kamera OV5647 (MIPI-CSI) ----
#define CAM_SCCB_SDA_IO 7
#define CAM_SCCB_SCL_IO 8
#define CAM_LDO_CHAN_ID 3
#define CAM_LDO_VOLTAGE_MV 2500

#define STREAM_WIDTH 1280
#define STREAM_HEIGHT 960
#define STREAM_PART_BOUNDARY "123456789000000000000987654321"

// ---- Konfigurasi Pin Driver Motor TB6612FNG (JGY370) ----
// Catatan: Pin STBY pada TB6612FNG dihubungkan langsung ke 3V3 (selalu aktif).
#define MOTOR_PWMA_IO 20
#define MOTOR_AIN1_IO 21
#define MOTOR_AIN2_IO 22
#define MOTOR_RUN_DURATION_MS 5000

static const char *_STREAM_CONTENT_TYPE =
    "multipart/x-mixed-replace;boundary=" STREAM_PART_BOUNDARY;
static const char *_STREAM_BOUNDARY = "\r\n--" STREAM_PART_BOUNDARY "\r\n";
static const char *_STREAM_PART =
    "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

static uint8_t *s_raw_frame_buf = NULL;
static size_t s_raw_frame_size = 0;
static uint8_t *s_jpeg_buf = NULL;
static size_t s_jpeg_buf_size = 0;

static SemaphoreHandle_t s_frame_ready_sem = NULL;
static SemaphoreHandle_t s_jpeg_mutex = NULL;
static jpeg_encoder_handle_t s_jpeg_handle = NULL;
static httpd_handle_t s_httpd = NULL;
static httpd_handle_t s_stream_httpd = NULL;

static SemaphoreHandle_t s_motor_mutex = NULL;
static esp_timer_handle_t s_motor_stop_timer = NULL;
static volatile bool s_motor_running = false;

// ============================================================================
// DRIVER MOTOR TB6612FNG (JGY370)
// ============================================================================

static void motor_hw_stop(void) {
  gpio_set_level(MOTOR_PWMA_IO, 0);
  gpio_set_level(MOTOR_AIN1_IO, 0);
  gpio_set_level(MOTOR_AIN2_IO, 0);
}

static void motor_hw_forward(void) {
  // Maju: AIN1 = HIGH, AIN2 = LOW, PWMA = HIGH (kecepatan penuh)
  // Jika arah putaran terbalik, tukar kabel motor atau balik level AIN1/AIN2.
  gpio_set_level(MOTOR_AIN1_IO, 1);
  gpio_set_level(MOTOR_AIN2_IO, 0);
  gpio_set_level(MOTOR_PWMA_IO, 1);
}

static void motor_stop_timer_cb(void *arg) {
  if (s_motor_mutex && xSemaphoreTake(s_motor_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
    motor_hw_stop();
    s_motor_running = false;
    xSemaphoreGive(s_motor_mutex);
  } else {
    motor_hw_stop();
    s_motor_running = false;
  }
  ESP_LOGI(TAG, "Motor TB6612FNG berhenti otomatis (selesai 5 detik).");
}

static void motor_init(void) {
  s_motor_mutex = xSemaphoreCreateMutex();

  gpio_reset_pin(MOTOR_PWMA_IO);
  gpio_reset_pin(MOTOR_AIN1_IO);
  gpio_reset_pin(MOTOR_AIN2_IO);

  gpio_set_direction(MOTOR_PWMA_IO, GPIO_MODE_OUTPUT);
  gpio_set_direction(MOTOR_AIN1_IO, GPIO_MODE_OUTPUT);
  gpio_set_direction(MOTOR_AIN2_IO, GPIO_MODE_OUTPUT);

  motor_hw_stop();

  const esp_timer_create_args_t timer_args = {
      .callback = &motor_stop_timer_cb,
      .name = "motor_stop_timer",
  };
  ESP_ERROR_CHECK(esp_timer_create(&timer_args, &s_motor_stop_timer));

  ESP_LOGI(TAG,
           "Driver TB6612FNG siap (PWMA=GPIO%d, AIN1=GPIO%d, AIN2=GPIO%d, "
           "STBY=3V3)",
           MOTOR_PWMA_IO, MOTOR_AIN1_IO, MOTOR_AIN2_IO);
}

static bool motor_start_5s(void) {
  if (!s_motor_mutex || xSemaphoreTake(s_motor_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
    return false;
  }

  if (s_motor_running) {
    xSemaphoreGive(s_motor_mutex);
    return false;
  }

  s_motor_running = true;
  motor_hw_forward();
  esp_err_t err = esp_timer_start_once(s_motor_stop_timer,
                                       (uint64_t)MOTOR_RUN_DURATION_MS * 1000ULL);
  if (err != ESP_OK) {
    motor_hw_stop();
    s_motor_running = false;
    xSemaphoreGive(s_motor_mutex);
    ESP_LOGE(TAG, "Gagal memulai timer motor: %s", esp_err_to_name(err));
    return false;
  }

  xSemaphoreGive(s_motor_mutex);
  ESP_LOGI(TAG, "Motor JGY370 menyala selama %d ms...", MOTOR_RUN_DURATION_MS);
  return true;
}

// ============================================================================
// CALLBACK KAMERA MIPI-CSI
// ============================================================================

static bool s_cam_get_new_trans(esp_cam_ctlr_handle_t handle,
                                esp_cam_ctlr_trans_t *trans, void *user_data) {
  trans->buffer = s_raw_frame_buf;
  trans->buflen = s_raw_frame_size;
  return false;
}

static bool s_cam_trans_finished_cb(esp_cam_ctlr_handle_t handle,
                                    esp_cam_ctlr_trans_t *trans,
                                    void *user_data) {
  BaseType_t high_task_woken = pdFALSE;
  if (s_frame_ready_sem) {
    xSemaphoreGiveFromISR(s_frame_ready_sem, &high_task_woken);
  }
  return high_task_woken == pdTRUE;
}

static esp_err_t capture_single_jpeg(uint32_t *out_size) {
  if (!s_jpeg_handle || !s_raw_frame_buf || !s_jpeg_buf) {
    return ESP_ERR_INVALID_STATE;
  }

  if (xSemaphoreTake(s_jpeg_mutex, pdMS_TO_TICKS(1500)) != pdTRUE) {
    return ESP_ERR_TIMEOUT;
  }

  if (xSemaphoreTake(s_frame_ready_sem, pdMS_TO_TICKS(1500)) != pdTRUE) {
    xSemaphoreGive(s_jpeg_mutex);
    return ESP_ERR_TIMEOUT;
  }

  esp_cache_msync((void *)s_raw_frame_buf, s_raw_frame_size,
                  ESP_CACHE_MSYNC_FLAG_DIR_M2C);

  jpeg_encode_cfg_t enc_config = {
      .src_type = JPEG_ENCODE_IN_FORMAT_RGB565,
      .sub_sample = JPEG_DOWN_SAMPLING_YUV422,
      .image_quality = 70,
      .width = STREAM_WIDTH,
      .height = STREAM_HEIGHT,
  };

  esp_err_t err = jpeg_encoder_process(s_jpeg_handle, &enc_config,
                                       s_raw_frame_buf, s_raw_frame_size,
                                       s_jpeg_buf, s_jpeg_buf_size, out_size);
  xSemaphoreGive(s_jpeg_mutex);
  return err;
}

// ============================================================================
// HTTP WEB SERVER HANDLERS
// ============================================================================

static esp_err_t index_handler(httpd_req_t *req) {
  const char index_html[] =
      "<!DOCTYPE html>"
      "<html lang='id'>"
      "<head>"
      "<meta charset='UTF-8'>"
      "<meta name='viewport' content='width=device-width, initial-scale=1.0'>"
      "<title>PurrStation - Test Camera & Motor TB6612FNG</title>"
      "<style>"
      "  body { font-family: -apple-system, BlinkMacSystemFont, 'Segoe UI', "
      "Roboto, sans-serif; background: #0f172a; color: #f8fafc; margin: 0; "
      "display: flex; flex-direction: column; align-items: center; min-height: "
      "100vh; padding: 20px; box-sizing: border-box; }"
      "  .card { background: #1e293b; border-radius: 16px; padding: 20px; "
      "box-shadow: 0 10px 25px rgba(0,0,0,0.5); max-width: 900px; width: 100%; "
      "text-align: center; border: 1px solid #334155; }"
      "  h1 { font-size: 1.5rem; margin-top: 0; color: #38bdf8; }"
      "  .badge { display: inline-flex; align-items: center; gap: 6px; "
      "background: rgba(34, 197, 94, 0.2); color: #4ade80; padding: 4px 12px; "
      "border-radius: 9999px; font-size: 0.85rem; font-weight: bold; "
      "margin-bottom: 16px; }"
      "  .dot { width: 8px; height: 8px; background: #22c55e; border-radius: "
      "50%; animation: pulse 1.5s infinite; }"
      "  @keyframes pulse { 0%, 100% { opacity: 1; transform: scale(1); } 50% "
      "{ opacity: 0.4; transform: scale(0.8); } }"
      "  .video-container { width: 100%; min-height: 360px; border-radius: "
      "12px; overflow: hidden; background: #020617; border: 2px solid #475569; "
      "position: relative; display: flex; justify-content: center; "
      "align-items: center; }"
      "  img { width: 100%; max-height: 68vh; object-fit: contain; display: "
      "block; }"
      "  .btn-group { margin-top: 16px; display: flex; flex-wrap: wrap; gap: 10px; "
      "justify-content: center; }"
      "  button, a.btn { background: #0284c7; color: white; border: none; "
      "padding: 10px 18px; border-radius: 8px; font-size: 0.95rem; font-weight: "
      "600; cursor: pointer; text-decoration: none; display: inline-block; "
      "transition: 0.2s; }"
      "  button:hover, a.btn:hover { background: #0369a1; }"
      "  button.motor-btn { background: #16a34a; }"
      "  button.motor-btn:hover { background: #15803d; }"
      "  button.motor-btn:disabled { background: #ca8a04; cursor: not-allowed; "
      "opacity: 0.9; }"
      "  .motor-status { margin-top: 10px; font-size: 0.9rem; color: #cbd5e1; "
      "min-height: 20px; }"
      "  .footer { margin-top: 16px; font-size: 0.85rem; color: #94a3b8; "
      "display: flex; flex-wrap: wrap; gap: 8px; justify-content: space-between; }"
      "</style>"
      "</head>"
      "<body>"
      "  <div class='card'>"
      "    <h1>PurrStation - Test Camera & Motor</h1>"
      "    <div class='badge'><span class='dot'></span> LIVE LOCAL STREAM</div>"
      "    <div class='video-container'>"
      "      <img id='stream-view' src='' alt='Memuat video streaming...' "
      "onerror='setTimeout(reloadStream, 1500)'>"
      "    </div>"
      "    <div class='btn-group'>"
      "      <button id='btn-motor' class='motor-btn' onclick='runMotor()'>"
      "Jalankan Motor (5 Detik)</button>"
      "      <button onclick='reloadStream()'>Reload Stream</button>"
      "      <a class='btn' href='/capture' target='_blank'>Snapshot Foto</a>"
      "    </div>"
      "    <div id='motor-status' class='motor-status'>Status Motor: Siap</div>"
      "    <div class='footer'>"
      "      <span>Board: ESP32-P4 (OV5647 + TB6612FNG)</span>"
      "      <span>Motor: JGY370 (PWMA=20, AIN1=21, AIN2=22)</span>"
      "    </div>"
      "  </div>"
      "  <script>"
      "    const streamUrl = 'http://' + window.location.hostname + ':81/stream';"
      "    function reloadStream() {"
      "      var img = document.getElementById('stream-view');"
      "      img.src = streamUrl + '?t=' + new Date().getTime();"
      "    }"
      "    window.addEventListener('load', reloadStream);"
      "    let countdownTimer = null;"
      "    async function runMotor() {"
      "      const btn = document.getElementById('btn-motor');"
      "      const statusEl = document.getElementById('motor-status');"
      "      btn.disabled = true;"
      "      statusEl.textContent = 'Mengirim perintah ke motor...';"
      "      try {"
      "        const res = await fetch('/motor/run', { method: 'POST' });"
      "        const data = await res.json();"
      "        if (!res.ok || !data.ok) {"
      "          statusEl.textContent = 'Motor sedang berjalan, tunggu sebentar...';"
      "          return;"
      "        }"
      "        let sisa = 5;"
      "        btn.textContent = 'Motor Berjalan (' + sisa + 's)...';"
      "        statusEl.textContent = 'Status Motor: AKTIF (5 detik)';"
      "        if (countdownTimer) clearInterval(countdownTimer);"
      "        countdownTimer = setInterval(() => {"
      "          sisa--;"
      "          if (sisa > 0) {"
      "            btn.textContent = 'Motor Berjalan (' + sisa + 's)...';"
      "          } else {"
      "            clearInterval(countdownTimer);"
      "            btn.disabled = false;"
      "            btn.textContent = 'Jalankan Motor (5 Detik)';"
      "            statusEl.textContent = 'Status Motor: Selesai (Siap)';"
      "          }"
      "        }, 1000);"
      "      } catch (e) {"
      "        btn.disabled = false;"
      "        btn.textContent = 'Jalankan Motor (5 Detik)';"
      "        statusEl.textContent = 'Gagal menghubungi ESP32: ' + e.message;"
      "      }"
      "    }"
      "  </script>"
      "</body>"
      "</html>";

  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, index_html, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t motor_run_handler(httpd_req_t *req) {
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

  if (!motor_start_5s()) {
    httpd_resp_set_status(req, "409 Conflict");
    return httpd_resp_send(
        req, "{\"ok\":false,\"status\":\"busy\"}", HTTPD_RESP_USE_STRLEN);
  }

  return httpd_resp_send(
      req, "{\"ok\":true,\"status\":\"running\",\"duration_ms\":5000}",
      HTTPD_RESP_USE_STRLEN);
}

static esp_err_t motor_status_handler(httpd_req_t *req) {
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

  const char *resp = s_motor_running ? "{\"running\":true}" : "{\"running\":false}";
  return httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t capture_handler(httpd_req_t *req) {
  uint32_t jpeg_size = 0;
  esp_err_t ret = capture_single_jpeg(&jpeg_size);
  if (ret != ESP_OK || jpeg_size == 0) {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }

  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Content-Disposition",
                     "inline; filename=capture.jpg");
  return httpd_resp_send(req, (const char *)s_jpeg_buf, jpeg_size);
}

static esp_err_t stream_handler(httpd_req_t *req) {
  esp_err_t res = ESP_OK;
  char part_buf[128];

  res = httpd_resp_set_type(req, _STREAM_CONTENT_TYPE);
  if (res != ESP_OK)
    return res;

  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  ESP_LOGI(TAG, "Client connected ke live /stream (port 81)!");

  while (1) {
    uint32_t out_jpeg_size = 0;
    esp_err_t enc_ret = capture_single_jpeg(&out_jpeg_size);

    if (enc_ret != ESP_OK || out_jpeg_size == 0) {
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }

    res = httpd_resp_send_chunk(req, _STREAM_BOUNDARY, strlen(_STREAM_BOUNDARY));
    if (res != ESP_OK)
      break;

    size_t hlen = snprintf(part_buf, sizeof(part_buf), _STREAM_PART,
                           (unsigned int)out_jpeg_size);
    res = httpd_resp_send_chunk(req, part_buf, hlen);
    if (res != ESP_OK)
      break;

    res = httpd_resp_send_chunk(req, (const char *)s_jpeg_buf, out_jpeg_size);
    if (res != ESP_OK)
      break;

    vTaskDelay(pdMS_TO_TICKS(20));
  }

  ESP_LOGI(TAG, "Client disconnected dari /stream");
  return res;
}

static void start_webserver(void) {
  // Server utama port 80: UI HTML, tombol motor, dan snapshot
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = 80;
  config.ctrl_port = 32768;
  config.max_uri_handlers = 8;
  config.stack_size = 8192;
  config.lru_purge_enable = true;

  httpd_uri_t index_uri = {.uri = "/",
                           .method = HTTP_GET,
                           .handler = index_handler,
                           .user_ctx = NULL};

  httpd_uri_t capture_uri = {.uri = "/capture",
                             .method = HTTP_GET,
                             .handler = capture_handler,
                             .user_ctx = NULL};

  httpd_uri_t motor_run_uri = {.uri = "/motor/run",
                               .method = HTTP_POST,
                               .handler = motor_run_handler,
                               .user_ctx = NULL};

  httpd_uri_t motor_status_uri = {.uri = "/motor/status",
                                  .method = HTTP_GET,
                                  .handler = motor_status_handler,
                                  .user_ctx = NULL};

  if (httpd_start(&s_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(s_httpd, &index_uri);
    httpd_register_uri_handler(s_httpd, &capture_uri);
    httpd_register_uri_handler(s_httpd, &motor_run_uri);
    httpd_register_uri_handler(s_httpd, &motor_status_uri);
    ESP_LOGI(TAG, "Web Server utama berjalan di port 80!");
  }

  // Server khusus stream port 81 agar stream tidak memblokir tombol motor
  httpd_config_t stream_config = HTTPD_DEFAULT_CONFIG();
  stream_config.server_port = 81;
  stream_config.ctrl_port = 32769;
  stream_config.max_uri_handlers = 4;
  stream_config.stack_size = 8192;
  stream_config.lru_purge_enable = true;

  httpd_uri_t stream_uri = {.uri = "/stream",
                            .method = HTTP_GET,
                            .handler = stream_handler,
                            .user_ctx = NULL};

  if (httpd_start(&s_stream_httpd, &stream_config) == ESP_OK) {
    httpd_register_uri_handler(s_stream_httpd, &stream_uri);
    ESP_LOGI(TAG, "Stream Server berjalan di port 81!");
  }
}

// ============================================================================
// WIFI SOFTAP
// ============================================================================

static void init_wifi_softap(void) {
  ESP_ERROR_CHECK(esp_netif_init());
  ESP_ERROR_CHECK(esp_event_loop_create_default());
  esp_netif_create_default_wifi_ap();

  wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(esp_wifi_init(&cfg));

  wifi_config_t wifi_config = {
      .ap = {.ssid = "PurrStation-Driver",
             .ssid_len = strlen("PurrStation-Driver"),
             .channel = 1,
             .password = "",
             .max_connection = 4,
             .authmode = WIFI_AUTH_OPEN},
  };

  ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
  ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
  ESP_ERROR_CHECK(esp_wifi_start());

  ESP_LOGI(TAG, "=================================================");
  ESP_LOGI(TAG, "  WiFi Hotspot Aktif: [ PurrStation-Driver ]");
  ESP_LOGI(TAG, "  Buka browser laptop ke: http://192.168.4.1");
  ESP_LOGI(TAG, "=================================================");
}

// ============================================================================
// MAIN APPLICATION
// ============================================================================

void app_main(void) {
  ESP_LOGI(TAG, "Memulai Test Camera + Driver Motor TB6612FNG...");

  esp_err_t ret = nvs_flash_init();
  if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
      ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    nvs_flash_erase();
    nvs_flash_init();
  }

  s_frame_ready_sem = xSemaphoreCreateBinary();
  s_jpeg_mutex = xSemaphoreCreateMutex();

  // 1. Inisialisasi Motor TB6612FNG (pastikan pin dalam kondisi aman/mati)
  motor_init();

  // 2. Mulai WiFi Hotspot & Web Server lebih dulu agar selalu bisa diakses
  init_wifi_softap();
  start_webserver();

  // 3. Alokasi Buffer Gambar di PSRAM
  s_raw_frame_size = STREAM_WIDTH * STREAM_HEIGHT * 2; // RGB565 (2 byte/pixel)
  s_raw_frame_buf = heap_caps_aligned_alloc(64, s_raw_frame_size,
                                            MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA);
  if (!s_raw_frame_buf) {
    ESP_LOGE(TAG, "Gagal mengalokasikan frame buffer di PSRAM!");
    return;
  }

  jpeg_encode_memory_alloc_cfg_t rx_mem_cfg = {
      .buffer_direction = JPEG_DEC_ALLOC_OUTPUT_BUFFER,
  };
  s_jpeg_buf = (uint8_t *)jpeg_alloc_encoder_mem(
      STREAM_WIDTH * STREAM_HEIGHT * 2, &rx_mem_cfg, &s_jpeg_buf_size);

  // 4. Inisialisasi Hardware JPEG Encoder
  jpeg_encode_engine_cfg_t encode_eng_cfg = {
      .intr_priority = 0,
      .timeout_ms = 40,
  };
  ESP_ERROR_CHECK(jpeg_new_encoder_engine(&encode_eng_cfg, &s_jpeg_handle));

  // 5. Power LDO 2.5V untuk MIPI D-PHY
  esp_ldo_channel_handle_t ldo_mipi_phy = NULL;
  esp_ldo_channel_config_t ldo_cfg = {
      .chan_id = CAM_LDO_CHAN_ID,
      .voltage_mv = CAM_LDO_VOLTAGE_MV,
  };
  ESP_ERROR_CHECK(esp_ldo_acquire_channel(&ldo_cfg, &ldo_mipi_phy));

  // 6. Inisialisasi I2C Master Bus (SDA: 7, SCL: 8)
  i2c_master_bus_config_t i2c_bus_cfg = {
      .clk_source = I2C_CLK_SRC_DEFAULT,
      .i2c_port = 0,
      .sda_io_num = CAM_SCCB_SDA_IO,
      .scl_io_num = CAM_SCCB_SCL_IO,
      .flags.enable_internal_pullup = true,
  };
  i2c_master_bus_handle_t i2c_bus = NULL;
  ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_bus_cfg, &i2c_bus));

  // 7. Deteksi Sensor OV5647
  esp_cam_sensor_config_t sensor_cfg = {
      .reset_pin = GPIO_NUM_NC,
      .pwdn_pin = GPIO_NUM_NC,
      .xclk_pin = GPIO_NUM_NC,
  };

  esp_cam_sensor_device_t *sensor_dev = NULL;
  for (esp_cam_sensor_detect_fn_t *p = &__esp_cam_sensor_detect_fn_array_start;
       p < &__esp_cam_sensor_detect_fn_array_end; ++p) {
    sccb_i2c_config_t sccb_cfg = {
        .scl_speed_hz = 100 * 1000,
        .device_address = p->sccb_addr,
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
    };
    if (sccb_new_i2c_io(i2c_bus, &sccb_cfg, &sensor_cfg.sccb_handle) !=
        ESP_OK) {
      continue;
    }

    sensor_cfg.sensor_port = p->port;
    sensor_dev = (*(p->detect))(&sensor_cfg);
    if (sensor_dev) {
      ESP_LOGI(TAG, "Sensor terdeteksi: %s",
               esp_cam_sensor_get_name(sensor_dev));
      break;
    }
    esp_sccb_del_i2c_io(sensor_cfg.sccb_handle);
  }

  if (!sensor_dev) {
    ESP_LOGE(TAG, "Kamera tidak terdeteksi! Motor tetap bisa dites lewat web.");
    return;
  }

  // Set Format Sensor OV5647
  esp_cam_sensor_format_array_t fmt_array = {};
  esp_cam_sensor_query_format(sensor_dev, &fmt_array);
  const esp_cam_sensor_format_t *cur_fmt = NULL;
  for (int i = 0; i < fmt_array.count; ++i) {
    if (strcmp(fmt_array.format_array[i].name,
               "MIPI_2lane_24Minput_RAW10_1280x960_binning_45fps") == 0) {
      cur_fmt = &fmt_array.format_array[i];
      break;
    }
  }
  if (!cur_fmt && fmt_array.count > 0) {
    cur_fmt = &fmt_array.format_array[0];
  }
  if (cur_fmt) {
    ESP_LOGI(TAG, "Menerapkan format sensor: %s", cur_fmt->name);
    esp_cam_sensor_set_format(sensor_dev, cur_fmt);
  }

  // 8. Inisialisasi MIPI-CSI Controller
  esp_cam_ctlr_csi_config_t csi_cfg = {
      .ctlr_id = 0,
      .h_res = STREAM_WIDTH,
      .v_res = STREAM_HEIGHT,
      .lane_bit_rate_mbps = 442,
      .input_data_color_type = CAM_CTLR_COLOR_RAW10,
      .output_data_color_type = CAM_CTLR_COLOR_RAW10,
      .data_lane_num = 2,
      .byte_swap_en = false,
      .queue_items = 1,
  };

  esp_cam_ctlr_handle_t cam_handle = NULL;
  ESP_ERROR_CHECK(esp_cam_new_csi_ctlr(&csi_cfg, &cam_handle));

  esp_cam_ctlr_evt_cbs_t cbs = {
      .on_get_new_trans = s_cam_get_new_trans,
      .on_trans_finished = s_cam_trans_finished_cb,
  };
  ESP_ERROR_CHECK(
      esp_cam_ctlr_register_event_callbacks(cam_handle, &cbs, NULL));
  ESP_ERROR_CHECK(esp_cam_ctlr_enable(cam_handle));

  // 9. Inisialisasi ISP Processor (RAW10 -> RGB565)
  isp_proc_handle_t isp_proc = NULL;
  esp_isp_processor_cfg_t isp_config = {
      .clk_src = ISP_CLK_SRC_DEFAULT,
      .clk_hz = 80 * 1000 * 1000,
      .input_data_source = ISP_INPUT_DATA_SOURCE_CSI,
      .input_data_color_type = ISP_COLOR_RAW10,
      .bayer_order = COLOR_RAW_ELEMENT_ORDER_GBRG,
      .output_data_color_type = ISP_COLOR_RGB565,
      .h_res = STREAM_WIDTH,
      .v_res = STREAM_HEIGHT,
      .intr_priority = 0,
  };
  ESP_ERROR_CHECK(esp_isp_new_processor(&isp_config, &isp_proc));
  ESP_ERROR_CHECK(esp_isp_enable(isp_proc));

  esp_isp_demosaic_config_t demosaic_cfg = {
      .grad_ratio = {.integer = 2, .decimal = 5}};
  ESP_ERROR_CHECK(esp_isp_demosaic_configure(isp_proc, &demosaic_cfg));
  ESP_ERROR_CHECK(esp_isp_demosaic_enable(isp_proc));

  // Start Controller & Sensor Stream
  ESP_ERROR_CHECK(esp_cam_ctlr_start(cam_handle));

  int stream_enable = 1;
  esp_cam_sensor_ioctl(sensor_dev, ESP_CAM_SENSOR_IOC_S_STREAM, &stream_enable);

  ESP_LOGI(TAG, "Kamera & Motor TB6612FNG siap digunakan!");
}
