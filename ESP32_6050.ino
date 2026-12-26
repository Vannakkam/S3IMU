/*
 * XIAO ESP32S3 + MPU-6050 | 200 Hz Timestamped BLE Telemetry Firmware
 * -------------------------------------------------------------------
 * Hardware Wiring (I2C - SDA & SCL only):
 *   MPU-6050 VCC  -> XIAO ESP32S3 3V3
 *   MPU-6050 GND  -> XIAO ESP32S3 GND
 *   MPU-6050 SDA  -> XIAO ESP32S3 D4 (GPIO 5)
 *   MPU-6050 SCL  -> XIAO ESP32S3 D5 (GPIO 6)
 *   MPU-6050 AD0  -> GND (I2C address 0x68; connect to 3V3 for 0x69)
 *
 * Arduino IDE Setup:
 *   Board: Seeed Studio XIAO_ESP32S3
 *   ESP32 Core: 2.x (recommended 2.0.17) — 3.x may have BLE API differences
 *   Partition Scheme: Default 4MB with spiffs (or Huge APP)
 *   Libraries: Built-in Wire.h and ESP32 BLE (zero external dependencies)
 *
 * Revision notes (v2):
 *   - Packet CRC field is now documented as little-endian (matches ESP32 packed struct).
 *   - Status JSON now includes the real BLE MAC ("mac":"AA:BB:CC:DD:EE:FF") so the
 *     dashboard can tag CSV rows with a hardware identity instead of Chrome's opaque id.
 *   - Ring buffer enlarged 1024 -> 4096 samples (~20 s) to absorb host-side BLE stalls.
 *   - Overflow/I2C error counters are latched into the packet flags only for the
 *     packet in which they occur, then cleared, so the dashboard can attribute loss
 *     to the exact packet rather than seeing a permanently-set flag.
 */

#include <Arduino.h>
#include <Wire.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <esp_timer.h>
#include <esp_mac.h>

// ===================== USER CONFIGURATION =====================
#define BLE_DEVICE_NAME      "XIAO-IMU-200Hz"

static constexpr int I2C_SDA_PIN     = 5;
static constexpr int I2C_SCL_PIN     = 6;
static constexpr uint32_t I2C_FREQ   = 400000;

static constexpr uint32_t SAMPLE_RATE_HZ   = 200;
static constexpr uint32_t SAMPLE_PERIOD_US = 1000000UL / SAMPLE_RATE_HZ;

static constexpr uint8_t ACCEL_FS_IDX = 2; // ±8g
static constexpr uint8_t GYRO_FS_IDX  = 1; // ±500 °/s

#define SERVICE_UUID     "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define CTRL_CHAR_UUID   "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
#define DATA_CHAR_UUID   "6e400003-b5a3-f393-e0a9-e50e24dcca9e"
#define STATUS_CHAR_UUID "6e400004-b5a3-f393-e0a9-e50e24dcca9e"

static constexpr uint8_t CMD_START_REC  = 0x01;
static constexpr uint8_t CMD_STOP_REC   = 0x02;
static constexpr uint8_t CMD_RESET_DATA = 0x03;
static constexpr uint8_t CMD_CAL_GYRO   = 0x04;
static constexpr uint8_t CMD_PING       = 0x05;

static constexpr uint8_t PACKET_MAGIC     = 0xA5;
static constexpr uint8_t PACKET_VERSION   = 0x01;
static constexpr uint8_t FLAG_RECORDING   = 0x10;
static constexpr uint8_t FLAG_CALIBRATED  = 0x20;
static constexpr uint8_t FLAG_I2C_ERROR   = 0x40;
static constexpr uint8_t FLAG_OVERFLOW    = 0x80;

static constexpr uint8_t  HEADER_SIZE        = 12;
static constexpr uint8_t  SAMPLE_SIZE        = 14;
static constexpr uint8_t  MAX_BATCH_SAMPLES  = 16;
static constexpr uint16_t DESIRED_BLE_MTU    = 247;
static constexpr uint32_t MAX_BATCH_AGE_US   = 90000;

static constexpr uint8_t REG_SMPLRT_DIV   = 0x19;
static constexpr uint8_t REG_CONFIG       = 0x1A;
static constexpr uint8_t REG_GYRO_CONFIG  = 0x1B;
static constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;
static constexpr uint8_t REG_INT_ENABLE   = 0x38;
static constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;
static constexpr uint8_t REG_PWR_MGMT_1   = 0x6B;
static constexpr uint8_t REG_PWR_MGMT_2   = 0x6C;
static constexpr uint8_t REG_WHO_AM_I     = 0x75;

// ===================== DATA STRUCTURES =====================
struct RawSample {
  uint32_t ts_us;
  int16_t ax, ay, az;
  int16_t gx, gy, gz;
};

// Packed, little-endian on ESP32.
// Offset 0:  magic (1)
// Offset 1:  versionFlags (1)
// Offset 2:  seq (2, LE)
// Offset 4:  t0_us (4, LE)
// Offset 8:  count (1)
// Offset 9:  rangeConfig (1)
// Offset 10: crc16 (2, LE)  <-- dashboard must read little-endian
struct __attribute__((packed)) PacketHeader {
  uint8_t  magic;
  uint8_t  versionFlags;
  uint16_t seq;
  uint32_t t0_us;
  uint8_t  count;
  uint8_t  rangeConfig;
  uint16_t crc16;
};

struct __attribute__((packed)) PacketSample {
  uint16_t dt_us;
  int16_t  ax, ay, az;
  int16_t  gx, gy, gz;
};

// 4096 samples ≈ 20.5 s at 200 Hz. Each RawSample is 18 bytes → ~74 KB.
static constexpr uint32_t RING_SIZE = 4096;
static constexpr uint32_t RING_MASK = RING_SIZE - 1;
static RawSample ringBuf[RING_SIZE];
static volatile uint32_t ringHead = 0;
static volatile uint32_t ringTail = 0;

// ===================== GLOBAL STATE =====================
static uint8_t mpuAddr = 0x68;
static uint8_t mpuWhoAmI = 0x00;
static char    bleMacStr[18] = "00:00:00:00:00:00";

static BLEServer*         pServer     = nullptr;
static BLECharacteristic* pDataChar   = nullptr;
static BLECharacteristic* pCtrlChar   = nullptr;
static BLECharacteristic* pStatusChar = nullptr;

static volatile bool     deviceConnected = false;
static volatile bool     advRestartDue   = false;
static volatile uint32_t disconnectMs    = 0;
static volatile uint16_t connId          = 0;
static volatile uint16_t activeMtu       = 23;
static volatile bool     isRecording     = false;
static volatile bool     isCalibrated    = false;
static volatile bool     calRequested    = false;
static volatile bool     resetRequested  = false;
static volatile bool     statusRequested = false;
static volatile bool     flushRequested  = false;

static volatile uint32_t overflowCount = 0;
static volatile uint32_t i2cErrorCount = 0;
static volatile uint16_t packetSeq     = 0;

// Per-packet latch flags so the dashboard can attribute loss to a specific packet.
static volatile bool     pktOverflowLatch = false;
static volatile bool     pktI2cErrLatch   = false;

static int32_t calSumX = 0, calSumY = 0, calSumZ = 0;
static uint16_t calSamplesRemaining = 0;
static float gyroBiasX = 0.0f, gyroBiasY = 0.0f, gyroBiasZ = 0.0f;

static TaskHandle_t acqTaskHandle = nullptr;
static TaskHandle_t bleTaskHandle = nullptr;
static esp_timer_handle_t sampleTimer = nullptr;

static uint8_t txBuffer[HEADER_SIZE + MAX_BATCH_SAMPLES * SAMPLE_SIZE];

// ===================== CRC-16/CCITT-FALSE =====================
// Computes over bytes [0..9] then [12..end], skipping the 2-byte crc16 field.
// The result is stored in PacketHeader::crc16, which is little-endian on ESP32.
static uint16_t computePacketCrc(const uint8_t* buf, size_t payloadBytes) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < 10; i++) {
    crc ^= static_cast<uint16_t>(buf[i]) << 8;
    for (uint8_t b = 0; b < 8; b++) {
      crc = (crc & 0x8000) ? ((crc << 1) ^ 0x1021) : (crc << 1);
    }
  }
  size_t end = HEADER_SIZE + payloadBytes;
  for (size_t i = HEADER_SIZE; i < end; i++) {
    crc ^= static_cast<uint16_t>(buf[i]) << 8;
    for (uint8_t b = 0; b < 8; b++) {
      crc = (crc & 0x8000) ? ((crc << 1) ^ 0x1021) : (crc << 1);
    }
  }
  return crc;
}

static inline int16_t clampInt16(int32_t v) {
  if (v > 32767) return 32767;
  if (v < -32768) return -32768;
  return static_cast<int16_t>(v);
}

// ===================== I2C / MPU-6050 HELPERS =====================
static bool writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission(true) == 0);
}

static bool readRegs(uint8_t addr, uint8_t reg, uint8_t* dst, uint8_t len) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  uint8_t received = Wire.requestFrom(addr, len, static_cast<uint8_t>(true));
  if (received != len) {
    return false;
  }
  for (uint8_t i = 0; i < len; i++) {
    dst[i] = Wire.read();
  }
  return true;
}

static bool initMPU6050() {
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(I2C_FREQ);
  Wire.setTimeOut(5);

  uint8_t candidates[2] = {0x68, 0x69};
  bool found = false;
  for (uint8_t c : candidates) {
    uint8_t id = 0;
    if (readRegs(c, REG_WHO_AM_I, &id, 1) && id != 0x00 && id != 0xFF) {
      mpuAddr = c;
      mpuWhoAmI = id;
      found = true;
      break;
    }
  }
  if (!found) {
    Serial.println("[MPU6050] ERROR: Sensor not found on SDA=GPIO5, SCL=GPIO6");
    return false;
  }

  writeReg(mpuAddr, REG_PWR_MGMT_1, 0x80);
  delay(100);

  if (!writeReg(mpuAddr, REG_PWR_MGMT_1, 0x01)) return false;
  delay(10);
  writeReg(mpuAddr, REG_PWR_MGMT_2, 0x00);
  writeReg(mpuAddr, REG_CONFIG, 0x02);
  writeReg(mpuAddr, REG_SMPLRT_DIV, 4);
  writeReg(mpuAddr, REG_GYRO_CONFIG,  static_cast<uint8_t>(GYRO_FS_IDX << 3));
  writeReg(mpuAddr, REG_ACCEL_CONFIG, static_cast<uint8_t>(ACCEL_FS_IDX << 3));
  writeReg(mpuAddr, REG_INT_ENABLE, 0x00);

  Serial.printf("[MPU6050] Ready at 0x%02X (WHO_AM_I=0x%02X), 200 Hz, I2C=400 kHz, DLPF=94Hz\n",
                mpuAddr, mpuWhoAmI);
  return true;
}

static bool readMPU6050Burst(RawSample& s) {
  uint8_t raw[14];
  if (!readRegs(mpuAddr, REG_ACCEL_XOUT_H, raw, 14)) {
    return false;
  }
  s.ts_us = micros();
  s.ax = static_cast<int16_t>((raw[0]  << 8) | raw[1]);
  s.ay = static_cast<int16_t>((raw[2]  << 8) | raw[3]);
  s.az = static_cast<int16_t>((raw[4]  << 8) | raw[5]);
  int16_t gx = static_cast<int16_t>((raw[8]  << 8) | raw[9]);
  int16_t gy = static_cast<int16_t>((raw[10] << 8) | raw[11]);
  int16_t gz = static_cast<int16_t>((raw[12] << 8) | raw[13]);

  if (calSamplesRemaining > 0) {
    calSumX += gx;
    calSumY += gy;
    calSumZ += gz;
    calSamplesRemaining--;
    if (calSamplesRemaining == 0) {
      gyroBiasX = static_cast<float>(calSumX) / 200.0f;
      gyroBiasY = static_cast<float>(calSumY) / 200.0f;
      gyroBiasZ = static_cast<float>(calSumZ) / 200.0f;
      isCalibrated = true;
      statusRequested = true;
      Serial.printf("[CAL] Gyro bias updated: X=%.2f Y=%.2f Z=%.2f LSB\n",
                    gyroBiasX, gyroBiasY, gyroBiasZ);
    }
  }

  s.gx = clampInt16(static_cast<int32_t>(lroundf(gx - gyroBiasX)));
  s.gy = clampInt16(static_cast<int32_t>(lroundf(gy - gyroBiasY)));
  s.gz = clampInt16(static_cast<int32_t>(lroundf(gz - gyroBiasZ)));
  return true;
}

// ===================== STATUS JSON NOTIFY =====================
static void sendStatusPacket() {
  if (!deviceConnected || pStatusChar == nullptr) return;
  char json[224];
  int len = snprintf(
      json, sizeof(json),
      "{\"hz\":%lu,\"mac\":\"%s\",\"who\":\"0x%02X\",\"addr\":\"0x%02X\","
      "\"afs\":%u,\"gfs\":%u,\"rec\":%u,\"cal\":%u,\"mtu\":%u,\"seq\":%u,"
      "\"ovf\":%lu,\"i2cErr\":%lu}",
      static_cast<unsigned long>(SAMPLE_RATE_HZ),
      bleMacStr,
      mpuWhoAmI, mpuAddr, ACCEL_FS_IDX, GYRO_FS_IDX,
      isRecording ? 1U : 0U, isCalibrated ? 1U : 0U,
      activeMtu, packetSeq,
      static_cast<unsigned long>(overflowCount),
      static_cast<unsigned long>(i2cErrorCount));
  if (len > 0) {
    pStatusChar->setValue(reinterpret_cast<uint8_t*>(json), static_cast<size_t>(len));
    pStatusChar->notify();
  }
}

// ===================== BLE CALLBACKS =====================
class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* server, esp_ble_gatts_cb_param_t* param) override {
    connId = param->connect.conn_id;
    deviceConnected = true;
    advRestartDue = false;
    resetRequested = true;
    activeMtu = BLEDevice::getMTU();
    server->updateConnParams(param->connect.remote_bda, 0x06, 0x0C, 0, 400);
    statusRequested = true;
    Serial.printf("[BLE] Connected (connId=%u, initial MTU=%u)\n", connId, activeMtu);
  }

  void onDisconnect(BLEServer* server) override {
    deviceConnected = false;
    isRecording = false;
    activeMtu = 23;
    disconnectMs = millis();
    advRestartDue = true;
    Serial.println("[BLE] Disconnected — scheduling advertising restart");
  }
};

class ControlCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* pChar) override {
    const uint8_t* data = pChar->getData();
    size_t len = pChar->getLength();
    if (!data || len == 0) return;

    uint8_t cmd = data[0];
    if (len >= 2) {
      if (data[0] == 'S' && data[1] == 'T' && len >= 4 && data[2] == 'A') cmd = CMD_START_REC;
      else if (data[0] == 'S' && data[1] == 'T' && len >= 4 && data[2] == 'O') cmd = CMD_STOP_REC;
      else if (data[0] == 'R') cmd = CMD_RESET_DATA;
      else if (data[0] == 'C') cmd = CMD_CAL_GYRO;
      else if (data[0] == 'P') cmd = CMD_PING;
    }

    switch (cmd) {
      case CMD_START_REC:
        isRecording = true; statusRequested = true;
        Serial.println("[CMD] Recording STARTED");
        break;
      case CMD_STOP_REC:
        flushRequested = true; isRecording = false; statusRequested = true;
        Serial.println("[CMD] Recording STOPPED");
        break;
      case CMD_RESET_DATA:
        resetRequested = true; statusRequested = true;
        Serial.println("[CMD] Reset counters & timestamp origin");
        break;
      case CMD_CAL_GYRO:
        calRequested = true;
        Serial.println("[CMD] Gyro zero-bias calibration requested (keep stationary 1s)");
        break;
      case CMD_PING:
        statusRequested = true;
        break;
      default: break;
    }
  }
};

// ===================== 200 HZ TIMER CALLBACK =====================
static void onSampleTimerCallback(void* arg) {
  if (acqTaskHandle != nullptr) {
    xTaskNotifyGive(acqTaskHandle);
  }
}

// ===================== CORE 1: ACQUISITION TASK =====================
static void acqTask(void* param) {
  RawSample s;
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

    if (calRequested) {
      calRequested = false;
      calSumX = calSumY = calSumZ = 0;
      calSamplesRemaining = 200;
      isCalibrated = false;
    }

    if (readMPU6050Burst(s)) {
      if (deviceConnected) {
        uint32_t head = ringHead;
        uint32_t nextHead = (head + 1) & RING_MASK;
        uint32_t tail = __atomic_load_n(&ringTail, __ATOMIC_ACQUIRE);

        if (nextHead == tail) {
          overflowCount++;
          pktOverflowLatch = true;
        } else {
          ringBuf[head] = s;
          __atomic_store_n(&ringHead, nextHead, __ATOMIC_RELEASE);
        }
      }
    } else {
      i2cErrorCount++;
      pktI2cErrLatch = true;
    }
  }
}

// ===================== CORE 0: BLE PACKETIZER TASK =====================
static uint8_t computeMaxSamplesForMtu(uint16_t mtu) {
  if (mtu < (3 + HEADER_SIZE + SAMPLE_SIZE)) return 0;
  uint16_t usable = mtu - 3 - HEADER_SIZE;
  uint8_t n = static_cast<uint8_t>(usable / SAMPLE_SIZE);
  if (n > MAX_BATCH_SAMPLES) n = MAX_BATCH_SAMPLES;
  if (n < 1) n = 1;
  return n;
}

static void transmitBatch(uint8_t count, uint32_t t0_us) {
  if (count == 0 || !deviceConnected) return;

  size_t payloadBytes = static_cast<size_t>(count) * SAMPLE_SIZE;
  uint8_t flags = PACKET_VERSION;
  if (isRecording)       flags |= FLAG_RECORDING;
  if (isCalibrated)      flags |= FLAG_CALIBRATED;
  if (pktI2cErrLatch)    flags |= FLAG_I2C_ERROR;
  if (pktOverflowLatch)  flags |= FLAG_OVERFLOW;

  // Clear latches after latching into this packet so the next packet reflects
  // only new events. The cumulative counters remain in the status JSON.
  pktI2cErrLatch   = false;
  pktOverflowLatch = false;

  PacketHeader* hdr = reinterpret_cast<PacketHeader*>(txBuffer);
  hdr->magic        = PACKET_MAGIC;
  hdr->versionFlags = flags;
  hdr->seq          = packetSeq++;
  hdr->t0_us        = t0_us;
  hdr->count        = count;
  hdr->rangeConfig  = static_cast<uint8_t>((ACCEL_FS_IDX & 0x03) | ((GYRO_FS_IDX & 0x03) << 2));
  hdr->crc16        = computePacketCrc(txBuffer, payloadBytes); // stored little-endian

  pDataChar->setValue(txBuffer, HEADER_SIZE + payloadBytes);
  pDataChar->notify();
}

static void bleTask(void* param) {
  uint8_t batchCount = 0;
  uint32_t batchT0 = 0;
  uint32_t prevSampleTs = 0;
  uint32_t lastMtuCheckMs = 0;

  for (;;) {
    if (!deviceConnected) {
      batchCount = 0;
      if (advRestartDue && (millis() - disconnectMs) >= 150) {
        advRestartDue = false;
        pServer->startAdvertising();
        Serial.println("[BLE] Advertising restarted");
      }
      vTaskDelay(pdMS_TO_TICKS(20));
      continue;
    }

    uint32_t nowMs = millis();

    if ((nowMs - lastMtuCheckMs) >= 250 || activeMtu <= 23) {
      lastMtuCheckMs = nowMs;
      uint16_t peerMtu = pServer->getPeerMTU(connId);
      if (peerMtu >= 23 && peerMtu != activeMtu) {
        activeMtu = peerMtu;
        uint8_t n = computeMaxSamplesForMtu(activeMtu);
        Serial.printf("[BLE] Active MTU updated: %u bytes (batch=%u samples, pkt=%u B)\n",
                      activeMtu, n, HEADER_SIZE + n * SAMPLE_SIZE);
      }
    }

    if (resetRequested) {
      resetRequested = false;
      __atomic_store_n(&ringTail, __atomic_load_n(&ringHead, __ATOMIC_ACQUIRE), __ATOMIC_RELEASE);
      batchCount = 0;
      packetSeq = 0;
      overflowCount = 0;
      i2cErrorCount = 0;
      pktOverflowLatch = false;
      pktI2cErrLatch = false;
    }

    if (statusRequested) {
      statusRequested = false;
      sendStatusPacket();
    }

    uint8_t targetBatch = computeMaxSamplesForMtu(activeMtu);
    if (targetBatch == 0) {
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }

    uint32_t head = __atomic_load_n(&ringHead, __ATOMIC_ACQUIRE);
    uint32_t tail = ringTail;

    while (tail != head) {
      const RawSample& s = ringBuf[tail];

      if (batchCount == 0) {
        batchT0 = s.ts_us;
        prevSampleTs = s.ts_us;
      } else {
        uint32_t deltaUs = s.ts_us - prevSampleTs;
        if (deltaUs > 65535UL) {
          transmitBatch(batchCount, batchT0);
          batchCount = 0;
          batchT0 = s.ts_us;
          prevSampleTs = s.ts_us;
        }
      }

      uint16_t dt = (batchCount == 0) ? 0 : static_cast<uint16_t>(s.ts_us - prevSampleTs);
      prevSampleTs = s.ts_us;

      PacketSample* dst = reinterpret_cast<PacketSample*>(
          txBuffer + HEADER_SIZE + batchCount * SAMPLE_SIZE);
      dst->dt_us = dt;
      dst->ax = s.ax; dst->ay = s.ay; dst->az = s.az;
      dst->gx = s.gx; dst->gy = s.gy; dst->gz = s.gz;
      batchCount++;

      tail = (tail + 1) & RING_MASK;
      __atomic_store_n(&ringTail, tail, __ATOMIC_RELEASE);

      if (batchCount >= targetBatch) {
        transmitBatch(batchCount, batchT0);
        batchCount = 0;
        taskYIELD();
      }
    }

    if (batchCount > 0 && (flushRequested || (micros() - batchT0) >= MAX_BATCH_AGE_US)) {
      flushRequested = false;
      transmitBatch(batchCount, batchT0);
      batchCount = 0;
    } else if (flushRequested) {
      flushRequested = false;
    }

    vTaskDelay(pdMS_TO_TICKS(4));
  }
}

// ===================== BLE INITIALIZATION =====================
static void initBLE() {
  BLEDevice::init(BLE_DEVICE_NAME);
  BLEDevice::setMTU(DESIRED_BLE_MTU);

  // Read the real Bluetooth MAC so the dashboard can tag CSV rows with it.
  uint8_t mac[6] = {0};
  esp_read_mac(mac, ESP_MAC_BT);
  snprintf(bleMacStr, sizeof(bleMacStr), "%02X:%02X:%02X:%02X:%02X:%02X",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());

  BLEService* pService = pServer->createService(SERVICE_UUID);

  pDataChar = pService->createCharacteristic(
      DATA_CHAR_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  pDataChar->addDescriptor(new BLE2902());

  pStatusChar = pService->createCharacteristic(
      STATUS_CHAR_UUID, BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  pStatusChar->addDescriptor(new BLE2902());

  pCtrlChar = pService->createCharacteristic(
      CTRL_CHAR_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  pCtrlChar->setCallbacks(new ControlCallbacks());

  pService->start();

  BLEAdvertising* pAdv = BLEDevice::getAdvertising();
  pAdv->addServiceUUID(SERVICE_UUID);
  pAdv->setScanResponse(true);
  pAdv->setMinPreferred(0x06);
  pAdv->setMaxPreferred(0x0C);
  BLEDevice::startAdvertising();

  Serial.printf("[BLE] Advertising as '%s' (MAC=%s, target MTU=%u)\n",
                BLE_DEVICE_NAME, bleMacStr, DESIRED_BLE_MTU);
}

// ===================== SETUP & LOOP =====================
void setup() {
  Serial.begin(115200);
  delay(800);
  Serial.println("\n=== XIAO ESP32S3 + MPU-6050 200 Hz BLE Logger (v2) ===");

  if (!initMPU6050()) {
    Serial.println("[SYSTEM] Halted: check MPU-6050 SDA/SCL wiring and power (3V3/GND).");
    while (true) delay(500);
  }

  initBLE();

  xTaskCreatePinnedToCore(acqTask, "imu_acq", 4096, nullptr, 5, &acqTaskHandle, 1);
  xTaskCreatePinnedToCore(bleTask, "ble_tx", 4096, nullptr, 3, &bleTaskHandle, 0);

  const esp_timer_create_args_t timerArgs = {
    .callback = &onSampleTimerCallback,
    .arg = nullptr,
    .dispatch_method = ESP_TIMER_TASK,
    .name = "imu_200hz"
  };
  ESP_ERROR_CHECK(esp_timer_create(&timerArgs, &sampleTimer));
  ESP_ERROR_CHECK(esp_timer_start_periodic(sampleTimer, SAMPLE_PERIOD_US));

  Serial.println("[SYSTEM] 200 Hz acquisition timer active. Ready to pair.");
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000));
}