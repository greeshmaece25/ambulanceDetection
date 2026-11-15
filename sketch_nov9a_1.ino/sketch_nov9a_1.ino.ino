/*
  ESP32-CAM (AI Thinker, OV2640) - Stable camera server
  Port 80 : web page, /capture, /flash?state=on|off, /status
  Port 81 : /stream  (MJPEG, readable by OpenCV cv2.VideoCapture)
  Serial Monitor: 115200 baud
*/

#include "esp_camera.h"
#include <WiFi.h>
#include "esp_http_server.h"
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

// ================= USER SETTINGS =================
const char *WIFI_SSID = "D-Link-301";       // 2.4 GHz network
const char *WIFI_PASS = "wifi@20032007301";

// Optional fixed IP (recommended once everything works, so the Python URL never changes)
#define USE_STATIC_IP 0
IPAddress STATIC_IP(192, 168, 0, 140);
IPAddress GATEWAY(192, 168, 0, 1);          // your router's address (check with: ipconfig)
IPAddress SUBNET(255, 255, 255, 0);
IPAddress DNS1(8, 8, 8, 8);

// Set to 1 only if the board keeps resetting with "Brownout detector" messages
// and you cannot get a better 5V supply. A good power supply is the real fix.
#define DISABLE_BROWNOUT 0
// =================================================

// AI Thinker ESP32-CAM pin mapping
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27
#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22
#define FLASH_LED_PIN      4

#define STREAM_BOUNDARY_TEXT "123456789000000000000987654321"
static const char *STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" STREAM_BOUNDARY_TEXT;
static const char *STREAM_BOUNDARY = "\r\n--" STREAM_BOUNDARY_TEXT "\r\n";
static const char *STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

httpd_handle_t main_httpd = NULL;    // port 80
httpd_handle_t stream_httpd = NULL;  // port 81
bool flashOn = false;

// ---------------- Web page ----------------
static const char INDEX_HTML[] = R"rawliteral(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>ESP32-CAM</title>
<style>
body{font-family:sans-serif;text-align:center;background:#111;color:#eee}
img{max-width:100%;border:2px solid #444;min-height:120px}
button{font-size:16px;margin:6px;padding:10px 16px}
pre{text-align:left;display:inline-block}
</style></head><body>
<h2>ESP32-CAM Ambulance Detection</h2>
<img id="v" alt="stream">
<div>
<button onclick="startStream()">Start Stream</button>
<button onclick="stopStream()">Stop Stream</button>
<button onclick="window.open('/capture?t='+Date.now())">Take Photo</button>
<button onclick="flash('on')">Flash ON</button>
<button onclick="flash('off')">Flash OFF</button>
<button onclick="status()">Status</button>
</div>
<pre id="s"></pre>
<script>
var streamUrl='http://'+location.hostname+':81/stream';
var blank='data:image/gif;base64,R0lGODlhAQABAAAAACH5BAEKAAEALAAAAAABAAEAAAICTAEAOw==';
function startStream(){document.getElementById('v').src=streamUrl;}
function stopStream(){document.getElementById('v').src=blank;}
function out(t){document.getElementById('s').textContent=t;}
function flash(s){fetch('/flash?state='+s).then(r=>r.text()).then(out);}
function status(){fetch('/status').then(r=>r.text()).then(out);}
window.onload=startStream;
</script></body></html>
)rawliteral";

// ---------------- Handlers (port 80) ----------------
static esp_err_t index_handler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t capture_handler(httpd_req_t *req) {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    Serial.println("Capture failed");
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }
  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Content-Disposition", "inline; filename=capture.jpg");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  esp_err_t res = httpd_resp_send(req, (const char *)fb->buf, fb->len);
  esp_camera_fb_return(fb);
  return res;
}

static esp_err_t flash_handler(httpd_req_t *req) {
  char query[32] = {0};
  char val[8] = {0};
  bool ok = false;
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK &&
      httpd_query_key_value(query, "state", val, sizeof(val)) == ESP_OK) {
    if (strcmp(val, "on") == 0)  { flashOn = true;  ok = true; }
    if (strcmp(val, "off") == 0) { flashOn = false; ok = true; }
  }
  if (!ok) {
    httpd_resp_set_status(req, "400 Bad Request");
    return httpd_resp_send(req, "Use /flash?state=on or /flash?state=off", HTTPD_RESP_USE_STRLEN);
  }
  digitalWrite(FLASH_LED_PIN, flashOn ? HIGH : LOW);
  Serial.println(flashOn ? "Flash ON" : "Flash OFF");
  return httpd_resp_send(req, flashOn ? "Flash ON" : "Flash OFF", HTTPD_RESP_USE_STRLEN);
}

static esp_err_t status_handler(httpd_req_t *req) {
  char buf[256];
  snprintf(buf, sizeof(buf),
           "{\"ip\":\"%s\",\"rssi\":%d,\"flash\":%s,\"uptime_s\":%lu,\"free_heap\":%lu,\"psram\":%s}",
           WiFi.localIP().toString().c_str(), WiFi.RSSI(), flashOn ? "true" : "false",
           (unsigned long)(millis() / 1000), (unsigned long)ESP.getFreeHeap(),
           psramFound() ? "true" : "false");
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
}

// ---------------- Stream handler (port 81) ----------------
static esp_err_t stream_handler(httpd_req_t *req) {
  esp_err_t res = httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
  if (res != ESP_OK) return res;
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

  Serial.println("Stream client connected");
  int failCount = 0;

  while (true) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
      failCount++;
      Serial.printf("Stream: frame capture failed (%d)\n", failCount);
      if (failCount >= 10) { res = ESP_FAIL; break; }
      vTaskDelay(100 / portTICK_PERIOD_MS);
      continue;
    }
    failCount = 0;

    char part[64];
    size_t hlen = snprintf(part, sizeof(part), STREAM_PART, (unsigned)fb->len);
    res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, part, hlen);
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
    esp_camera_fb_return(fb);

    if (res != ESP_OK) break;   // client closed the connection
  }

  Serial.println("Stream client disconnected");
  return res;
}

// ---------------- Server start ----------------
static void addUri(httpd_handle_t server, const char *path, esp_err_t (*handler)(httpd_req_t *)) {
  httpd_uri_t u = {};
  u.uri = path;
  u.method = HTTP_GET;
  u.handler = handler;
  u.user_ctx = NULL;
  httpd_register_uri_handler(server, &u);
}

void startServers() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.lru_purge_enable = true;      // drop stale connections instead of refusing new ones

  config.server_port = 80;
  if (httpd_start(&main_httpd, &config) == ESP_OK) {
    addUri(main_httpd, "/", index_handler);
    addUri(main_httpd, "/capture", capture_handler);
    addUri(main_httpd, "/flash", flash_handler);
    addUri(main_httpd, "/status", status_handler);
    Serial.println("Main server started on port 80");
  } else {
    Serial.println("ERROR: could not start main server");
  }

  config.server_port = 81;
  config.ctrl_port += 1;
  if (httpd_start(&stream_httpd, &config) == ESP_OK) {
    addUri(stream_httpd, "/stream", stream_handler);
    Serial.println("Stream server started on port 81");
  } else {
    Serial.println("ERROR: could not start stream server");
  }
}

// ---------------- Camera ----------------
bool initCamera() {
  camera_config_t config;
  memset(&config, 0, sizeof(config));
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;

  if (psramFound()) {
    Serial.println("PSRAM found: VGA, 2 frame buffers");
    config.frame_size = FRAMESIZE_VGA;      // 640x480
    config.jpeg_quality = 12;               // 10 = best quality, 63 = worst
    config.fb_count = 2;
    config.fb_location = CAMERA_FB_IN_PSRAM;
    config.grab_mode = CAMERA_GRAB_LATEST;  // always give the newest frame
  } else {
    Serial.println("WARNING: no PSRAM detected, using QVGA (check board selection!)");
    config.frame_size = FRAMESIZE_QVGA;     // 320x240
    config.jpeg_quality = 15;
    config.fb_count = 1;
    config.fb_location = CAMERA_FB_IN_DRAM;
    config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  }

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("ERROR: camera init failed (0x%x)\n", err);
    return false;
  }

  sensor_t *s = esp_camera_sensor_get();
  if (s) {
    Serial.printf("Camera sensor PID: 0x%02x (OV2640 = 0x26)\n", s->id.PID);
  }
  Serial.println("Camera init OK");
  return true;
}

// ---------------- WiFi ----------------
bool connectWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);              // important for stable streaming
  WiFi.setAutoReconnect(true);
#if USE_STATIC_IP
  if (!WiFi.config(STATIC_IP, GATEWAY, SUBNET, DNS1)) {
    Serial.println("WARNING: static IP config failed, using DHCP");
  }
#endif
  Serial.printf("Connecting to WiFi '%s'", WIFI_SSID);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  int tries = 0;
  while (WiFi.status() != WL_CONNECTED && tries < 40) {   // about 20 seconds
    delay(500);
    Serial.print(".");
    tries++;
  }
  Serial.println();

  if (WiFi.status() != WL_CONNECTED) {
    Serial.printf("ERROR: WiFi failed (status %d). Check name, password and that it is 2.4 GHz.\n", WiFi.status());
    return false;
  }
  Serial.println("WiFi connected");
  return true;
}

// ---------------- Setup / loop ----------------
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n=== ESP32-CAM starting ===");

#if DISABLE_BROWNOUT
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
#endif

  pinMode(FLASH_LED_PIN, OUTPUT);
  digitalWrite(FLASH_LED_PIN, LOW);

  if (!initCamera()) {
    Serial.println("Restarting in 5 seconds. Check ribbon cable, power and board selection.");
    delay(5000);
    ESP.restart();
  }

  if (!connectWiFi()) {
    Serial.println("Restarting in 5 seconds...");
    delay(5000);
    ESP.restart();
  }

  startServers();

  String ip = WiFi.localIP().toString();
  Serial.println("---------------------------------------");
  Serial.println("Camera IP address: " + ip);
  Serial.println("Web page : http://" + ip + "/");
  Serial.println("Photo    : http://" + ip + "/capture");
  Serial.println("Stream   : http://" + ip + ":81/stream   <-- use this in Python");
  Serial.println("Status   : http://" + ip + "/status");
  Serial.println("---------------------------------------");
}

void loop() {
  static uint32_t lastCheck = 0;
  if (millis() - lastCheck > 10000) {
    lastCheck = millis();
    if (WiFi.status() != WL_CONNECTED) {
      Serial.println("WiFi lost, reconnecting...");
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASS);
    } else {
      Serial.printf("OK | IP %s | RSSI %d dBm | free heap %lu\n",
                    WiFi.localIP().toString().c_str(), WiFi.RSSI(), (unsigned long)ESP.getFreeHeap());
    }
  }
  delay(100);
}