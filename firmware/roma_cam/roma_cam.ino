// Roma wrist camera - Seeed Studio XIAO ESP32S3 Sense (OV2640).
//
// Sends the picture down the USB cable (default), and optionally over Wi-Fi.
//
// USB (always on): the board is a serial port (COM9 on Roma's laptop). The host
// sends text lines and the board answers with binary packets:
//   host -> board   "go"            stream for the next 3 s (send it every second)
//                   "stop"          stop streaming
//                   "status"        one status packet
//                   "set VAR VAL"   change a setting (same names as /control)
//                   "reboot"
//   board -> host   "RCAM" + type + uint32 length (little-endian) + payload
//                   type F = JPEG frame, S = status JSON, R = reply text
// Boot messages are plain text outside packets; the host skips them.
// arm_ui.py reads this with  --cam usb://auto  (or usb://COM9).
//
// Wi-Fi (only with #define CAM_WIFI 1 in config.h; 2.4 GHz networks only):
//   port 80  /            small status page you can open in a browser
//            /status      JSON: ip, rssi, frame size, fps, uptime, heap
//            /still       one JPEG
//            /control     ?var=framesize&val=6   change a setting
//            /reboot      restart the board
//   port 81  /stream      MJPEG stream (what arm_ui.py reads)
//
// The two ports are separate servers on purpose: a stuck stream on 81 still
// leaves /status and /control answering on 80.
//
// Build (Arduino IDE 2.x):
//   1. Boards Manager -> "esp32" by Espressif (3.x).
//   2. Board: "XIAO_ESP32S3".  Tools -> PSRAM: "OPI PSRAM"  <-- required.
//   3. Optional: copy config.example.h to config.h to change settings or turn on Wi-Fi.
//   4. Seat the camera expansion board firmly; the ribbon latch must be closed.
//   5. Upload. Close the Serial Monitor before arm_ui.py opens the port.
//
// Status LED (orange, next to the USB socket):
//   fast blink = joining Wi-Fi,  slow blink = idle,  solid = streaming (USB or Wi-Fi),
//   double blink = camera failed to start.
#include "esp_camera.h"
#include <WiFi.h>
#include <ESPmDNS.h>
#include "esp_http_server.h"
#include "esp_timer.h"

#include "camera_pins.h"
#if __has_include("config.h")
#include "config.h"
#endif
#ifndef CAM_WIFI
#define CAM_WIFI 0              // 0 = USB only, 1 = also serve over Wi-Fi
#endif
#if CAM_WIFI && !defined(WIFI_SSID)
#error "CAM_WIFI is 1 but WIFI_SSID / WIFI_PASS are not set in config.h"
#endif
#ifndef CAM_HOSTNAME
#define CAM_HOSTNAME "roma-cam"
#endif
#ifndef CAM_FRAMESIZE
#define CAM_FRAMESIZE FRAMESIZE_VGA
#endif
#ifndef CAM_QUALITY
#define CAM_QUALITY 12
#endif
#ifndef CAM_VFLIP
#define CAM_VFLIP 0
#endif
#ifndef CAM_HMIRROR
#define CAM_HMIRROR 0
#endif

#define PART_BOUNDARY "romaframe"
static const char *STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char *STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char *STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

static httpd_handle_t ctrl_httpd = NULL;
static httpd_handle_t stream_httpd = NULL;

static volatile bool streaming = false;       // a Wi-Fi viewer is connected
static volatile bool usb_streaming = false;   // the USB host asked for frames
static volatile bool cam_ok = false;
static volatile uint32_t frames_sent = 0;
static volatile float stream_fps = 0.0f;
static uint32_t boot_ms = 0;

// ---------------------------------------------------------------- camera ---
static bool start_camera() {
  camera_config_t c;
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = Y2_GPIO_NUM;
  c.pin_d1 = Y3_GPIO_NUM;
  c.pin_d2 = Y4_GPIO_NUM;
  c.pin_d3 = Y5_GPIO_NUM;
  c.pin_d4 = Y6_GPIO_NUM;
  c.pin_d5 = Y7_GPIO_NUM;
  c.pin_d6 = Y8_GPIO_NUM;
  c.pin_d7 = Y9_GPIO_NUM;
  c.pin_xclk = XCLK_GPIO_NUM;
  c.pin_pclk = PCLK_GPIO_NUM;
  c.pin_vsync = VSYNC_GPIO_NUM;
  c.pin_href = HREF_GPIO_NUM;
  c.pin_sccb_sda = SIOD_GPIO_NUM;
  c.pin_sccb_scl = SIOC_GPIO_NUM;
  c.pin_pwdn = PWDN_GPIO_NUM;
  c.pin_reset = RESET_GPIO_NUM;
  c.xclk_freq_hz = 20000000;
  c.frame_size = CAM_FRAMESIZE;
  c.pixel_format = PIXFORMAT_JPEG;
  c.grab_mode = CAMERA_GRAB_LATEST;   // newest frame wins: lower latency
  c.fb_location = CAMERA_FB_IN_PSRAM;
  c.jpeg_quality = CAM_QUALITY;
  c.fb_count = 2;

  if (!psramFound()) {
    // No PSRAM means no room for big frames. Still works, just smaller.
    Serial.println("WARNING: no PSRAM found. Set Tools -> PSRAM to OPI PSRAM.");
    c.frame_size = FRAMESIZE_QVGA;
    c.fb_location = CAMERA_FB_IN_DRAM;
    c.fb_count = 1;
    c.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  }

  esp_err_t err = esp_camera_init(&c);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed: 0x%x. Check the ribbon cable and the latch.\n", err);
    return false;
  }
  sensor_t *s = esp_camera_sensor_get();
  if (s) {
    s->set_vflip(s, CAM_VFLIP);
    s->set_hmirror(s, CAM_HMIRROR);
  }
  return true;
}

// ------------------------------------------------------------- handlers ---
static esp_err_t still_handler(httpd_req_t *req) {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) return httpd_resp_send_500(req);
  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  esp_err_t r = httpd_resp_send(req, (const char *)fb->buf, fb->len);
  esp_camera_fb_return(fb);
  return r;
}

static esp_err_t stream_handler(httpd_req_t *req) {
  char part[64];
  esp_err_t res = httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
  if (res != ESP_OK) return res;
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "X-Framerate", "60");

  streaming = true;
  uint32_t t_last = millis();
  while (true) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) { res = ESP_FAIL; break; }
    size_t n = snprintf(part, sizeof(part), STREAM_PART, fb->len);
    res = httpd_resp_send_chunk(req, part, n);
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
    esp_camera_fb_return(fb);
    if (res != ESP_OK) break;   // client went away

    frames_sent++;
    uint32_t now = millis();
    float dt = (now - t_last) / 1000.0f;
    t_last = now;
    if (dt > 0) stream_fps = stream_fps ? (0.9f * stream_fps + 0.1f / dt) : (1.0f / dt);
  }
  streaming = false;
  stream_fps = 0.0f;
  return res;
}

static int status_json(char *buf, size_t size) {
  sensor_t *s = esp_camera_sensor_get();
  bool wifi = CAM_WIFI && WiFi.status() == WL_CONNECTED;
  return snprintf(buf, size,
    "{\"name\":\"%s\",\"board\":\"XIAO ESP32S3 Sense\",\"link\":\"%s\",\"ip\":\"%s\",\"rssi\":%d,"
    "\"framesize\":%d,\"quality\":%d,\"vflip\":%d,\"hmirror\":%d,"
    "\"streaming\":%s,\"fps\":%.1f,\"frames\":%u,"
    "\"uptime_s\":%lu,\"heap\":%u,\"psram\":%u,\"camera_ok\":%s}",
    CAM_HOSTNAME, usb_streaming ? "usb" : (streaming ? "wifi" : "none"),
    wifi ? WiFi.localIP().toString().c_str() : "", wifi ? (int)WiFi.RSSI() : 0,
    s ? s->status.framesize : -1, s ? s->status.quality : -1,
    s ? s->status.vflip : 0, s ? s->status.hmirror : 0,
    (streaming || usb_streaming) ? "true" : "false", stream_fps, frames_sent,
    (unsigned long)((millis() - boot_ms) / 1000),
    (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getFreePsram(),
    cam_ok ? "true" : "false");
}

static esp_err_t status_handler(httpd_req_t *req) {
  char buf[480];
  int n = status_json(buf, sizeof(buf));
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, buf, n);
}

// Returns <0 for an unknown setting or a value the sensor refused.
static int apply_control(const char *var, int v) {
  sensor_t *s = esp_camera_sensor_get();
  if (!s) return -1;
  if (!strcmp(var, "framesize")) return s->set_framesize(s, (framesize_t)v);
  if (!strcmp(var, "quality")) return s->set_quality(s, v);
  if (!strcmp(var, "vflip")) return s->set_vflip(s, v);
  if (!strcmp(var, "hmirror")) return s->set_hmirror(s, v);
  if (!strcmp(var, "brightness")) return s->set_brightness(s, v);
  if (!strcmp(var, "contrast")) return s->set_contrast(s, v);
  if (!strcmp(var, "saturation")) return s->set_saturation(s, v);
  if (!strcmp(var, "gainceiling")) return s->set_gainceiling(s, (gainceiling_t)v);
  if (!strcmp(var, "awb")) return s->set_whitebal(s, v);
  if (!strcmp(var, "aec")) return s->set_exposure_ctrl(s, v);
  if (!strcmp(var, "agc")) return s->set_gain_ctrl(s, v);
  return -1;
}

static esp_err_t control_handler(httpd_req_t *req) {
  char query[96], var[32], val[16];
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
      httpd_query_key_value(query, "var", var, sizeof(var)) != ESP_OK ||
      httpd_query_key_value(query, "val", val, sizeof(val)) != ESP_OK) {
    httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "need ?var=NAME&val=NUMBER");
    return ESP_FAIL;
  }
  int r = apply_control(var, atoi(val));

  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  if (r < 0) {
    httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "unknown setting or bad value");
    return ESP_FAIL;
  }
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, "{\"ok\":true}", HTTPD_RESP_USE_STRLEN);
}

static esp_err_t reboot_handler(httpd_req_t *req) {
  httpd_resp_send(req, "rebooting", HTTPD_RESP_USE_STRLEN);
  delay(250);
  ESP.restart();
  return ESP_OK;
}

static esp_err_t index_handler(httpd_req_t *req) {
  static const char page[] =
    "<!doctype html><meta charset=utf-8><title>Roma wrist camera</title>"
    "<style>body{font:15px system-ui;margin:24px;max-width:700px}"
    "img{width:100%;border-radius:8px;background:#222}"
    "code{background:#eee;padding:1px 5px;border-radius:4px}</style>"
    "<h2>Roma wrist camera</h2>"
    "<p>XIAO ESP32S3 Sense. The arm panel reads the stream on port 81.</p>"
    "<img id=v src=\"/still\">"
    "<p><code>/status</code> &middot; <code>/still</code> &middot; "
    "<code>/control?var=framesize&amp;val=6</code> &middot; <code>:81/stream</code></p>"
    "<script>var v=document.getElementById('v');"
    "v.onload=v.onerror=function(){setTimeout(function(){v.src='/still?'+Date.now();},120);};</script>";
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, page, HTTPD_RESP_USE_STRLEN);
}

static void start_servers() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.max_uri_handlers = 8;

  httpd_uri_t index_uri = {"/", HTTP_GET, index_handler, NULL};
  httpd_uri_t status_uri = {"/status", HTTP_GET, status_handler, NULL};
  httpd_uri_t still_uri = {"/still", HTTP_GET, still_handler, NULL};
  httpd_uri_t control_uri = {"/control", HTTP_GET, control_handler, NULL};
  httpd_uri_t reboot_uri = {"/reboot", HTTP_GET, reboot_handler, NULL};
  if (httpd_start(&ctrl_httpd, &cfg) == ESP_OK) {
    httpd_register_uri_handler(ctrl_httpd, &index_uri);
    httpd_register_uri_handler(ctrl_httpd, &status_uri);
    httpd_register_uri_handler(ctrl_httpd, &still_uri);
    httpd_register_uri_handler(ctrl_httpd, &control_uri);
    httpd_register_uri_handler(ctrl_httpd, &reboot_uri);
  }

  cfg.server_port = 81;
  cfg.ctrl_port = 32769;    // must differ from the first server's
  httpd_uri_t stream_uri = {"/stream", HTTP_GET, stream_handler, NULL};
  if (httpd_start(&stream_httpd, &cfg) == ESP_OK)
    httpd_register_uri_handler(stream_httpd, &stream_uri);
}

// ------------------------------------------------------------------- USB ---
static uint32_t usb_until = 0;      // stream until this millis(); the host renews it
static char usb_line[96];
static size_t usb_len = 0;

static void usb_packet(char type, const uint8_t *p, uint32_t n) {
  uint8_t h[9] = {'R', 'C', 'A', 'M', (uint8_t)type,
                  (uint8_t)n, (uint8_t)(n >> 8), (uint8_t)(n >> 16), (uint8_t)(n >> 24)};
  Serial.write(h, sizeof(h));
  if (n) Serial.write(p, n);
}

static void usb_reply(const char *text) { usb_packet('R', (const uint8_t *)text, strlen(text)); }

static void usb_status() {
  char buf[480];
  int n = status_json(buf, sizeof(buf));
  usb_packet('S', (const uint8_t *)buf, n);
}

static void usb_command(char *line) {
  char var[32], reply[64];
  int val;
  if (!strcmp(line, "go")) {
    usb_until = millis() + 3000;
  } else if (!strcmp(line, "stop")) {
    usb_until = millis();
  } else if (!strcmp(line, "status")) {
    usb_status();
  } else if (sscanf(line, "set %31s %d", var, &val) == 2) {
    int r = apply_control(var, val);
    snprintf(reply, sizeof(reply), r < 0 ? "err %s" : "ok %s", var);
    usb_reply(reply);
    usb_status();
  } else if (!strcmp(line, "reboot")) {
    usb_reply("rebooting");
    Serial.flush();
    delay(100);
    ESP.restart();
  } else if (line[0]) {
    usb_reply("err unknown command");
  }
}

static void usb_poll() {
  while (Serial.available()) {
    int c = Serial.read();
    if (c == '\n' || c == '\r') {
      usb_line[usb_len] = 0;
      if (usb_len) usb_command(usb_line);
      usb_len = 0;
    } else if (usb_len < sizeof(usb_line) - 1) {
      usb_line[usb_len++] = (char)c;
    }
  }
}

static void usb_stream_step() {
  static uint32_t t_last = 0, last_status = 0;
  usb_streaming = cam_ok && (int32_t)(usb_until - millis()) > 0;
  if (!usb_streaming) return;
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) return;
  usb_packet('F', fb->buf, fb->len);
  esp_camera_fb_return(fb);

  frames_sent++;
  uint32_t now = millis();
  float dt = (now - t_last) / 1000.0f;
  t_last = now;
  if (dt > 0 && dt < 2) stream_fps = stream_fps ? (0.9f * stream_fps + 0.1f / dt) : (1.0f / dt);
  if (now - last_status > 2000) {
    last_status = now;
    usb_status();
  }
}

// ------------------------------------------------------------------ main ---
void setup() {
  Serial.setTxBufferSize(16384);         // room for a good part of a frame per write
  Serial.begin(115200);                  // USB: the number doesn't matter
  boot_ms = millis();
  pinMode(STATUS_LED_GPIO, OUTPUT);
  digitalWrite(STATUS_LED_GPIO, HIGH);   // active low: HIGH is off

  cam_ok = start_camera();
  Serial.println("Roma wrist camera: USB stream ready (arm_ui.py --cam usb://auto)");

#if CAM_WIFI
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);                  // Wi-Fi power save adds latency spikes
  WiFi.begin(WIFI_SSID, WIFI_PASS);      // don't wait: USB works meanwhile
  Serial.printf("Joining %s (2.4 GHz only)\n", WIFI_SSID);
  start_servers();
#endif
}

#if CAM_WIFI
static void wifi_step() {
  static bool announced = false;
  static uint32_t last_try = 0;
  uint32_t now = millis();
  if (WiFi.status() == WL_CONNECTED) {
    if (!announced) {
      announced = true;
      if (MDNS.begin(CAM_HOSTNAME)) MDNS.addService("http", "tcp", 80);
      Serial.printf("Wi-Fi stream: http://%s:81/stream\n", WiFi.localIP().toString().c_str());
    }
  } else if (now - last_try > 15000) {   // retry quietly; never restart (USB keeps going)
    last_try = now;
    announced = false;
    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_PASS);
  }
}
#endif

void loop() {
  static uint32_t last = 0;
  usb_poll();
  usb_stream_step();
#if CAM_WIFI
  wifi_step();
  bool joining = WiFi.status() != WL_CONNECTED;
#else
  bool joining = false;
#endif

  uint32_t now = millis();
  if (!cam_ok) {                                  // double blink: camera is dead
    uint32_t p = now % 1200;
    digitalWrite(STATUS_LED_GPIO, !(p < 100 || (p > 200 && p < 300)));
  } else if (streaming || usb_streaming) {
    digitalWrite(STATUS_LED_GPIO, LOW);           // solid on
  } else if (now - last > (joining ? 150u : 1500u)) {
    last = now;                                   // fast blink: joining, slow: idle
    digitalWrite(STATUS_LED_GPIO, !digitalRead(STATUS_LED_GPIO));
  }
  if (!usb_streaming) delay(10);
}
