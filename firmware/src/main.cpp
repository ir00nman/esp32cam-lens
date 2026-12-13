#include <Arduino.h>
#include <algorithm>
#include <NimBLEDevice.h>
#include "esp_camera.h"
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

// ======================== Hardware Config (AI-Thinker ESP32-CAM) ========================
#define BUTTON_PIN      13   // External button: GPIO 13 -> GND (safe pin, no boot conflict)
#define FLASH_LED_PIN   4    // High-power white LED (only used if explicitly triggered from phone)
#define STATUS_LED_PIN  33   // Onboard small red LED (active LOW)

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

// ======================== BLE UUIDs ========================
#define BLE_DEVICE_NAME   "ESP32-CAM Lens"
#define SERVICE_UUID      "c0de0001-7374-4b2a-9a10-e532ca000001"
#define CHAR_CMD_UUID     "c0de0002-7374-4b2a-9a10-e532ca000001"  // Phone -> ESP32 commands
#define CHAR_META_UUID    "c0de0003-7374-4b2a-9a10-e532ca000001"  // ESP32 -> Phone JSON events
#define CHAR_DATA_UUID    "c0de0004-7374-4b2a-9a10-e532ca000001"  // ESP32 -> Phone binary JPEG chunks

// Commands from phone
static constexpr uint8_t CMD_CAPTURE       = 0x01;
static constexpr uint8_t CMD_CAPTURE_FLASH = 0x02;
static constexpr uint8_t CMD_PING          = 0x03;

// Transfer tuning
static constexpr size_t   MAX_CHUNK_PAYLOAD = 480;   // Fits cleanly inside negotiated 512/517 MTU
static constexpr uint32_t DEBOUNCE_MS       = 55;
static constexpr uint32_t COOLDOWN_MS       = 900;

// ======================== State ========================
static NimBLEServer*         pServer   = nullptr;
static NimBLECharacteristic* pCmdChar  = nullptr;
static NimBLECharacteristic* pMetaChar = nullptr;
static NimBLECharacteristic* pDataChar = nullptr;

static volatile bool     bleConnected    = false;
static volatile uint16_t negotiatedMtu   = 23;
static volatile bool     pendingCapture  = false;
static volatile bool     pendingFlash    = false;
static volatile bool     pendingFromBtn  = false;
static volatile bool     pendingPing     = false;

static bool     cameraReady = false;
static uint16_t frameSeq    = 0;

// Button debounce state
static int      lastBtnReading   = HIGH;
static int      stableBtnState   = HIGH;
static uint32_t lastDebounceTime = 0;
static uint32_t lastTriggerTime  = 0;

// ======================== Helpers ========================
static void blinkStatus(uint16_t ms = 45, uint8_t count = 1) {
  for (uint8_t i = 0; i < count; i++) {
    digitalWrite(STATUS_LED_PIN, LOW);   // Active LOW
    delay(ms);
    digitalWrite(STATUS_LED_PIN, HIGH);
    if (i + 1 < count) delay(ms);
  }
}

static uint32_t computeCrc32(const uint8_t* data, size_t len) {
  uint32_t crc = 0xFFFFFFFFUL;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int b = 0; b < 8; b++) {
      crc = (crc >> 1) ^ (0xEDB88320UL & (-(int32_t)(crc & 1)));
    }
  }
  return ~crc;
}

static void sendMetaJson(const String& json) {
  if (!bleConnected || !pMetaChar) return;
  pMetaChar->setValue((const uint8_t*)json.c_str(), json.length());
  pMetaChar->notify(true);
}

// ======================== BLE Callbacks ========================
class ServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* srv, ble_gap_conn_desc* desc) override {
    bleConnected = true;
    negotiatedMtu = srv->getPeerMTU(desc->conn_handle);
    // Request fast connection interval (7.5ms - 15ms) for rapid JPEG streaming
    srv->updateConnParams(desc->conn_handle, 6, 12, 0, 400);
    Serial.printf("[BLE] Connected, initial MTU=%u\n", negotiatedMtu);
    blinkStatus(35, 2);
  }

  void onDisconnect(NimBLEServer* srv) override {
    bleConnected = false;
    negotiatedMtu = 23;
    Serial.println("[BLE] Disconnected, restarting advertising");
    NimBLEDevice::startAdvertising();
  }

  void onMTUChange(uint16_t mtu, ble_gap_conn_desc* desc) override {
    negotiatedMtu = mtu;
    Serial.printf("[BLE] MTU updated: %u\n", mtu);
  }
};

class CmdCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* ch) override {
    std::string val = ch->getValue();
    if (val.empty()) return;
    uint8_t cmd = static_cast<uint8_t>(val[0]);
    if (cmd == CMD_CAPTURE) {
      pendingFlash = false;
      pendingFromBtn = false;
      pendingCapture = true;
    } else if (cmd == CMD_CAPTURE_FLASH) {
      pendingFlash = true;
      pendingFromBtn = false;
      pendingCapture = true;
    } else if (cmd == CMD_PING) {
      pendingPing = true;
    }
  }
};

// ======================== Camera Setup ========================
static bool initCamera() {
  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0       = Y2_GPIO_NUM;
  config.pin_d1       = Y3_GPIO_NUM;
  config.pin_d2       = Y4_GPIO_NUM;
  config.pin_d3       = Y5_GPIO_NUM;
  config.pin_d4       = Y6_GPIO_NUM;
  config.pin_d5       = Y7_GPIO_NUM;
  config.pin_d6       = Y8_GPIO_NUM;
  config.pin_d7       = Y9_GPIO_NUM;
  config.pin_xclk     = XCLK_GPIO_NUM;
  config.pin_pclk     = PCLK_GPIO_NUM;
  config.pin_vsync    = VSYNC_GPIO_NUM;
  config.pin_href     = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn     = PWDN_GPIO_NUM;
  config.pin_reset    = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;

  if (psramFound()) {
    config.frame_size   = FRAMESIZE_XGA;    // 1024x768: crisp text & formulas at ~35-65 KB
    config.jpeg_quality = 14;               // Good sharpness without bloating BLE time
    config.fb_count     = 2;
    config.fb_location  = CAMERA_FB_IN_PSRAM;
    config.grab_mode    = CAMERA_GRAB_LATEST;
  } else {
    config.frame_size   = FRAMESIZE_SVGA;
    config.jpeg_quality = 16;
    config.fb_count     = 1;
    config.fb_location  = CAMERA_FB_IN_DRAM;
    config.grab_mode    = CAMERA_GRAB_WHEN_EMPTY;
  }

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("[CAM] Init failed: 0x%x\n", err);
    return false;
  }

  sensor_t* s = esp_camera_sensor_get();
  if (s) {
    // Tune slightly for sharp document/screen text legibility
    s->set_brightness(s, 0);
    s->set_contrast(s, 1);
    s->set_saturation(s, 0);
    s->set_sharpness(s, 1);
    s->set_whitebal(s, 1);
    s->set_awb_gain(s, 1);
    s->set_exposure_ctrl(s, 1);
    s->set_aec2(s, 1);
    s->set_gain_ctrl(s, 1);
    s->set_lenc(s, 1);
  }

  Serial.printf("[CAM] Ready (PSRAM=%s)\n", psramFound() ? "yes" : "no");
  return true;
}

// ======================== Capture & BLE Stream ========================
static void captureAndSend(bool useFlash, bool fromButton) {
  if (!bleConnected) {
    Serial.println("[CAP] Ignored: phone not connected");
    blinkStatus(80, 2);
    return;
  }
  if (!cameraReady) {
    sendMetaJson("{\"e\":\"err\",\"msg\":\"camera_not_ready\"}");
    return;
  }

  blinkStatus(30, 1);

  if (fromButton) {
    sendMetaJson("{\"e\":\"btn\"}");
    delay(20);
  }

  if (useFlash) {
    digitalWrite(FLASH_LED_PIN, HIGH);
    delay(180);  // Allow auto-exposure to settle with flash
  }

  // Flush one stale frame so we capture the exact current view
  camera_fb_t* stale = esp_camera_fb_get();
  if (stale) {
    esp_camera_fb_return(stale);
  }

  camera_fb_t* fb = esp_camera_fb_get();

  if (useFlash) {
    digitalWrite(FLASH_LED_PIN, LOW);
  }

  if (!fb || fb->len == 0) {
    Serial.println("[CAP] Frame capture failed");
    if (fb) esp_camera_fb_return(fb);
    sendMetaJson("{\"e\":\"err\",\"msg\":\"capture_failed\"}");
    return;
  }

  frameSeq++;
  const size_t totalSize = fb->len;
  const uint32_t crc = computeCrc32(fb->buf, totalSize);

  // Compute safe payload bytes per BLE notification (MTU - 3 ATT hdr - 2 chunk index hdr)
  uint16_t mtu = negotiatedMtu;
  size_t payloadPerChunk = (mtu > 25) ? (mtu - 5) : 18;
  if (payloadPerChunk > MAX_CHUNK_PAYLOAD) payloadPerChunk = MAX_CHUNK_PAYLOAD;
  const uint16_t totalChunks = (totalSize + payloadPerChunk - 1) / payloadPerChunk;

  Serial.printf("[CAP] #%u %ux%u %u bytes, chunks=%u, chunkPayload=%u (MTU=%u)\n",
                frameSeq, fb->width, fb->height, (unsigned)totalSize,
                totalChunks, (unsigned)payloadPerChunk, mtu);

  // Send START metadata
  String startMsg = "{\"e\":\"start\",\"id\":" + String(frameSeq) +
                    ",\"size\":" + String(totalSize) +
                    ",\"chunks\":" + String(totalChunks) +
                    ",\"chunkSize\":" + String(payloadPerChunk) +
                    ",\"w\":" + String(fb->width) +
                    ",\"h\":" + String(fb->height) + "}";
  sendMetaJson(startMsg);
  delay(25);

  // Stream binary chunks: [uint16_t chunkIndex LE][jpeg bytes...]
  uint8_t packet[2 + MAX_CHUNK_PAYLOAD];
  const uint32_t t0 = millis();
  bool aborted = false;

  for (uint16_t idx = 0; idx < totalChunks; idx++) {
    if (!bleConnected) {
      aborted = true;
      break;
    }

    const size_t offset = (size_t)idx * payloadPerChunk;
    const size_t chunkLen = std::min(payloadPerChunk, totalSize - offset);

    packet[0] = static_cast<uint8_t>(idx & 0xFF);
    packet[1] = static_cast<uint8_t>((idx >> 8) & 0xFF);
    memcpy(packet + 2, fb->buf + offset, chunkLen);

    pDataChar->setValue(packet, 2 + chunkLen);
    pDataChar->notify(true);

    // Gentle pacing prevents NimBLE mbuf exhaustion and Android GATT buffer drops
    delay(payloadPerChunk >= 200 ? 12 : 8);
  }

  esp_camera_fb_return(fb);

  if (!aborted && bleConnected) {
    delay(20);
    String endMsg = "{\"e\":\"end\",\"id\":" + String(frameSeq) +
                    ",\"size\":" + String(totalSize) +
                    ",\"crc\":" + String(crc) +
                    ",\"ms\":" + String(millis() - t0) + "}";
    sendMetaJson(endMsg);
    Serial.printf("[CAP] Sent #%u in %lu ms (crc=%08lx)\n",
                  frameSeq, (unsigned long)(millis() - t0), (unsigned long)crc);
    blinkStatus(25, 1);
  }
}

// ======================== BLE Init ========================
static void initBle() {
  NimBLEDevice::init(BLE_DEVICE_NAME);
  NimBLEDevice::setMTU(517);
  NimBLEDevice::setPower(ESP_PWR_LVL_P6);

  pServer = NimBLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());

  NimBLEService* pService = pServer->createService(SERVICE_UUID);

  pCmdChar = pService->createCharacteristic(
    CHAR_CMD_UUID,
    NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR
  );
  pCmdChar->setCallbacks(new CmdCallbacks());

  pMetaChar = pService->createCharacteristic(
    CHAR_META_UUID,
    NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY
  );
  pMetaChar->setValue("{\"e\":\"ready\"}");

  pDataChar = pService->createCharacteristic(
    CHAR_DATA_UUID,
    NIMBLE_PROPERTY::NOTIFY
  );

  pService->start();

  NimBLEAdvertising* pAdv = NimBLEDevice::getAdvertising();
  pAdv->addServiceUUID(SERVICE_UUID);
  pAdv->setScanResponse(true);
  pAdv->setMinPreferred(0x06);  // 7.5ms preferred for fast BLE negotiation
  pAdv->setMaxPreferred(0x12);  // 22.5ms
  pAdv->start();

  Serial.println("[BLE] Advertising as '" BLE_DEVICE_NAME "'");
}

// ======================== Arduino Entry Points ========================
void setup() {
  // Prevent brownout resets during simultaneous camera + BLE peak current spikes
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);

  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== ESP32-CAM Lens (BLE) ===");

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(FLASH_LED_PIN, OUTPUT);
  digitalWrite(FLASH_LED_PIN, LOW);
  pinMode(STATUS_LED_PIN, OUTPUT);
  digitalWrite(STATUS_LED_PIN, HIGH);  // OFF (active LOW)

  cameraReady = initCamera();
  initBle();

  blinkStatus(cameraReady ? 60 : 250, cameraReady ? 2 : 4);
}

void loop() {
  const uint32_t now = millis();

  // Read and debounce physical button on GPIO 13 (active LOW)
  int reading = digitalRead(BUTTON_PIN);
  if (reading != lastBtnReading) {
    lastDebounceTime = now;
    lastBtnReading = reading;
  }
  if ((now - lastDebounceTime) >= DEBOUNCE_MS && reading != stableBtnState) {
    stableBtnState = reading;
    if (stableBtnState == LOW && (now - lastTriggerTime) >= COOLDOWN_MS) {
      lastTriggerTime = now;
      Serial.println("[BTN] Pressed");
      pendingFlash = false;
      pendingFromBtn = true;
      pendingCapture = true;
    }
  }

  if (pendingPing) {
    pendingPing = false;
    String status = String("{\"e\":\"pong\",\"cam\":") + (cameraReady ? "true" : "false") +
                    ",\"mtu\":" + String(negotiatedMtu) + "}";
    sendMetaJson(status);
  }

  if (pendingCapture) {
    bool useFlash = pendingFlash;
    bool fromBtn  = pendingFromBtn;
    pendingCapture = false;
    pendingFlash   = false;
    pendingFromBtn = false;
    captureAndSend(useFlash, fromBtn);
  }

  delay(10);
}
