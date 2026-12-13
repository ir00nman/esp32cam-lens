#include <Arduino.h>
#include <algorithm>
#include <vector>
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
static constexpr uint8_t CMD_ACK_FRAME     = 0x04;  // Phone confirms full frame received -> release fb
static constexpr uint8_t CMD_RESEND_CHUNKS = 0x05;  // [0x05, count, lo0, hi0, lo1, hi1, ...]

// Transfer tuning: 240B payload fits in a SINGLE NimBLE 256B mbuf + single BLE DLE packet
static constexpr size_t   MAX_CHUNK_PAYLOAD = 240;
static constexpr uint32_t DEBOUNCE_MS       = 55;
static constexpr uint32_t COOLDOWN_MS       = 900;
static constexpr uint32_t FB_HOLD_TIMEOUT   = 25000;

// ======================== State ========================
static NimBLEServer*         pServer   = nullptr;
static NimBLECharacteristic* pCmdChar  = nullptr;
static NimBLECharacteristic* pMetaChar = nullptr;
static NimBLECharacteristic* pDataChar = nullptr;

static volatile bool     bleConnected    = false;
static volatile uint16_t activeConnId    = 0xFFFF;
static volatile uint16_t negotiatedMtu   = 23;
static volatile bool     pendingCapture  = false;
static volatile bool     pendingFlash    = false;
static volatile bool     pendingFromBtn  = false;
static volatile bool     pendingPing     = false;
static volatile bool     pendingAck      = false;
static volatile bool     pendingResend   = false;

static portMUX_TYPE      resendMux       = portMUX_INITIALIZER_UNLOCKED;
static std::vector<uint16_t> resendList;

static bool     cameraReady = false;
static uint16_t frameSeq    = 0;

// Active frame held in PSRAM for selective retransmission until phone sends CMD_ACK_FRAME
static camera_fb_t* activeFb         = nullptr;
static uint16_t     activeFrameId    = 0;
static size_t       activeChunkSize  = 18;
static uint16_t     activeTotalChunks = 0;
static uint32_t     activeFrameCrc   = 0;
static uint32_t     activeFbStamp    = 0;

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

static void releaseActiveFb() {
  if (activeFb) {
    esp_camera_fb_return(activeFb);
    activeFb = nullptr;
    activeTotalChunks = 0;
  }
}

static void sendMetaJson(const String& json) {
  if (!bleConnected || !pMetaChar) return;
  pMetaChar->setValue((const uint8_t*)json.c_str(), json.length());
  pMetaChar->notify(true);
}

static void sendSingleChunk(uint16_t idx, uint16_t paceMs) {
  if (!bleConnected || !activeFb || idx >= activeTotalChunks) return;

  const size_t offset = (size_t)idx * activeChunkSize;
  const size_t chunkLen = std::min(activeChunkSize, activeFb->len - offset);

  uint8_t packet[2 + MAX_CHUNK_PAYLOAD];
  packet[0] = static_cast<uint8_t>(idx & 0xFF);
  packet[1] = static_cast<uint8_t>((idx >> 8) & 0xFF);
  memcpy(packet + 2, activeFb->buf + offset, chunkLen);

  pDataChar->setValue(packet, 2 + chunkLen);
  pDataChar->notify(true);
  delay(paceMs);
}

static void sendEndMeta(uint32_t elapsedMs) {
  if (!activeFb) return;
  delay(140);  // Let all queued DATA notifications drain on Android before END arrives
  String endMsg = "{\"e\":\"end\",\"id\":" + String(activeFrameId) +
                  ",\"size\":" + String(activeFb->len) +
                  ",\"crc\":" + String(activeFrameCrc) +
                  ",\"ms\":" + String(elapsedMs) + "}";
  sendMetaJson(endMsg);
}

// ======================== BLE Callbacks ========================
class ServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* srv, ble_gap_conn_desc* desc) override {
    bleConnected = true;
    activeConnId = desc->conn_handle;
    negotiatedMtu = srv->getPeerMTU(desc->conn_handle);
    // Request fast connection interval (7.5ms - 15ms)
    srv->updateConnParams(desc->conn_handle, 6, 12, 0, 400);
    Serial.printf("[BLE] Connected, conn=%u initial MTU=%u\n", activeConnId, negotiatedMtu);
    blinkStatus(35, 2);
  }

  void onDisconnect(NimBLEServer* srv) override {
    bleConnected = false;
    activeConnId = 0xFFFF;
    negotiatedMtu = 23;
    pendingAck = true;  // Release held frame in main loop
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
    const uint8_t* raw = reinterpret_cast<const uint8_t*>(val.data());
    const size_t len = val.size();
    const uint8_t cmd = raw[0];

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
    } else if (cmd == CMD_ACK_FRAME) {
      pendingAck = true;
    } else if (cmd == CMD_RESEND_CHUNKS && len >= 4) {
      uint8_t count = raw[1];
      size_t maxCount = (len - 2) / 2;
      if (count > maxCount) count = static_cast<uint8_t>(maxCount);
      portENTER_CRITICAL(&resendMux);
      resendList.clear();
      resendList.reserve(count);
      for (uint8_t i = 0; i < count; i++) {
        uint16_t idx = static_cast<uint16_t>(raw[2 + i * 2]) |
                       (static_cast<uint16_t>(raw[3 + i * 2]) << 8);
        resendList.push_back(idx);
      }
      pendingResend = true;
      portEXIT_CRITICAL(&resendMux);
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
    config.frame_size   = FRAMESIZE_UXGA;   // 1600x1200 (native max for 2MP OV2640)
    config.jpeg_quality = 14;               // Crisp high-res text & formulas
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
    // If a 3MP/5MP sensor (OV3660 / OV5640) is attached, upgrade to full 1080p (1920x1080)
    if (psramFound() && (s->id.PID == OV3660_PID || s->id.PID == OV5640_PID)) {
      s->set_framesize(s, FRAMESIZE_FHD);
    }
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
    Serial.printf("[CAM] Ready (PID=0x%04x, framesize=%d, PSRAM=%s)\n",
                  s->id.PID, s->status.framesize, psramFound() ? "yes" : "no");
  } else {
    Serial.printf("[CAM] Ready (PSRAM=%s)\n", psramFound() ? "yes" : "no");
  }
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

  releaseActiveFb();
  blinkStatus(30, 1);

  if (fromButton) {
    sendMetaJson("{\"e\":\"btn\"}");
    delay(25);
  }

  if (useFlash) {
    digitalWrite(FLASH_LED_PIN, HIGH);
    delay(180);
  }

  // Flush stale buffered frame so we capture the exact current view
  camera_fb_t* stale = esp_camera_fb_get();
  if (stale) esp_camera_fb_return(stale);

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

  // Refresh actual peer MTU right before streaming
  uint16_t mtu = negotiatedMtu;
  if (pServer && activeConnId != 0xFFFF) {
    uint16_t peerMtu = pServer->getPeerMTU(activeConnId);
    if (peerMtu > mtu) mtu = peerMtu;
  }

  size_t payloadPerChunk = (mtu > 25) ? (mtu - 5) : 18;
  if (payloadPerChunk > MAX_CHUNK_PAYLOAD) payloadPerChunk = MAX_CHUNK_PAYLOAD;

  frameSeq++;
  activeFb          = fb;
  activeFrameId     = frameSeq;
  activeChunkSize   = payloadPerChunk;
  activeTotalChunks = (fb->len + payloadPerChunk - 1) / payloadPerChunk;
  activeFrameCrc    = computeCrc32(fb->buf, fb->len);
  activeFbStamp     = millis();

  Serial.printf("[CAP] #%u %ux%u %u bytes, chunks=%u, chunkPayload=%u (MTU=%u)\n",
                activeFrameId, fb->width, fb->height, (unsigned)fb->len,
                activeTotalChunks, (unsigned)activeChunkSize, mtu);

  // Send START metadata
  String startMsg = "{\"e\":\"start\",\"id\":" + String(activeFrameId) +
                    ",\"size\":" + String(fb->len) +
                    ",\"chunks\":" + String(activeTotalChunks) +
                    ",\"chunkSize\":" + String(activeChunkSize) +
                    ",\"w\":" + String(fb->width) +
                    ",\"h\":" + String(fb->height) + "}";
  sendMetaJson(startMsg);
  delay(40);

  const uint32_t t0 = millis();
  const uint16_t paceMs = (activeChunkSize >= 100) ? 16 : 12;

  for (uint16_t idx = 0; idx < activeTotalChunks; idx++) {
    if (!bleConnected || pendingCapture) {
      releaseActiveFb();
      return;
    }
    sendSingleChunk(idx, paceMs);
  }

  if (bleConnected && activeFb) {
    activeFbStamp = millis();
    sendEndMeta(millis() - t0);
    Serial.printf("[CAP] Pass 1 #%u sent in %lu ms (crc=%08lx)\n",
                  activeFrameId, (unsigned long)(millis() - t0), (unsigned long)activeFrameCrc);
  }
}

static void handleResendRequest() {
  std::vector<uint16_t> batch;
  portENTER_CRITICAL(&resendMux);
  batch.swap(resendList);
  pendingResend = false;
  portEXIT_CRITICAL(&resendMux);

  if (!bleConnected || !activeFb || batch.empty()) return;

  Serial.printf("[BLE] Resending %u missing chunks for #%u\n", (unsigned)batch.size(), activeFrameId);
  const uint32_t t0 = millis();
  for (uint16_t idx : batch) {
    if (!bleConnected || pendingCapture) return;
    sendSingleChunk(idx, 32);  // Extra-safe pacing on retransmit
  }
  activeFbStamp = millis();
  sendEndMeta(millis() - t0);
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
  pAdv->setMinPreferred(0x06);
  pAdv->setMaxPreferred(0x12);
  pAdv->start();

  Serial.println("[BLE] Advertising as '" BLE_DEVICE_NAME "'");
}

// ======================== Arduino Entry Points ========================
void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);

  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== ESP32-CAM Lens (BLE v2 lossless) ===");

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(FLASH_LED_PIN, OUTPUT);
  digitalWrite(FLASH_LED_PIN, LOW);
  pinMode(STATUS_LED_PIN, OUTPUT);
  digitalWrite(STATUS_LED_PIN, HIGH);

  cameraReady = initCamera();
  initBle();

  blinkStatus(cameraReady ? 60 : 250, cameraReady ? 2 : 4);
}

void loop() {
  const uint32_t now = millis();

  // Physical button on GPIO 13 (active LOW)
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

  if (pendingAck) {
    pendingAck = false;
    releaseActiveFb();
    blinkStatus(25, 1);
  }

  if (pendingResend) {
    handleResendRequest();
  }

  if (activeFb && (now - activeFbStamp) > FB_HOLD_TIMEOUT) {
    Serial.println("[CAP] Held frame timed out, releasing PSRAM");
    releaseActiveFb();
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

  delay(8);
}
