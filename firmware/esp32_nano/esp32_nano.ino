/**
 * @file esp32_nano.ino
 * @brief ESP32-S3-Nano (arduino:esp32:nano_nora) LD06 硬件串口映射与网关透传固件。
 *
 * 目标板：Arduino Nano ESP32 (FQBN: arduino:esp32:nano_nora)
 * 硬件串口：显式映射 Serial1 (UART_NUM_1) -> RX = D12 (GPIO47), TX = D11 (GPIO38), 230400 8N1
 * 严禁使用 SoftwareSerial。
 *
 * 功能说明：
 * 1. 从 CC2530 P0.4 -> ESP32 D12 (Serial1 RX) 全速非阻塞接收 LD06 230400 bps 原始字节流。
 * 2. 作为网关将字节流透传至 PC 前端：
 *    - BLE Nordic UART Service (NUS) 大 MTU 通知（与团队前端协议兼容，支持下行写回 D11）
 *    - 可选同步 USB-CDC 串口透传（供 PC 上位机 `--port COMx --baud 230400` 读取）
 * 3. 在内存中轻量化跟踪字节吞吐、47 字节帧边界计数、RX 缓冲高水位、剩余堆内存与链路状态
 *    （绝不向二进制透传流中混入 ASCII 日志；诊断日志仅在 DIAG 模式下输出至 USB Serial）。
 */

#include <Arduino.h>
#include <atomic>
#include "config.h"

#if ESP32_UPLINK_MODE == UPLINK_BLE_AND_USB || ESP32_UPLINK_MODE == UPLINK_BLE_WITH_DIAG
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLE2902.h>
#define LD06_ENABLE_BLE 1
#else
#define LD06_ENABLE_BLE 0
#endif

// ==================== 轻量链路统计与帧边界计数器 ====================
struct LinkCounters {
  uint32_t uart_rx_bytes       = 0;
  uint32_t ble_tx_bytes        = 0;
  uint32_t usb_tx_bytes        = 0;
  uint32_t ble_dropped_bytes   = 0;
  uint32_t ble_to_uart_bytes   = 0;
  uint32_t header_candidates   = 0;
  uint32_t aligned_47b_chunks  = 0;
  size_t   rx_buf_high_water   = 0;
  uint32_t last_rx_ms          = 0;
};

static LinkCounters s_stats;
static uint8_t      s_chunk_buf[READ_CHUNK_SIZE];
static size_t       s_frame_byte_pos = 0;

#if LD06_ENABLE_BLE
static BLECharacteristic *s_tx_char      = nullptr;
static BLE2902           *s_tx_cccd      = nullptr;
static std::atomic<bool>  s_ble_connected{false};
static std::atomic<bool>  s_ble_restart_adv{false};
static std::atomic<size_t> s_ble_mtu_payload{20};
static std::atomic<uint32_t> s_ble_downlink_bytes{0};

class GatewayServerCallbacks final : public BLEServerCallbacks {
  void onConnect(BLEServer *server) override {
    uint16_t peer_mtu = server->getPeerMTU(server->getConnId());
    size_t usable = (peer_mtu > 3) ? static_cast<size_t>(peer_mtu - 3) : 20;
    if (usable > BLE_MAX_FRAGMENT) {
      usable = BLE_MAX_FRAGMENT;
    }
    s_ble_mtu_payload.store(usable);
    s_ble_connected.store(true);
  }

  void onDisconnect(BLEServer *) override {
    s_ble_connected.store(false);
    s_ble_restart_adv.store(true);
  }
};

class GatewayRxCallbacks final : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *characteristic) override {
    // 下行透传：PC 前端 -> BLE RX -> Serial1 D11 (TX) -> CC2530 P0.5 (RX)
    auto value = characteristic->getValue();
    if (value.length() > 0) {
      const size_t written = LD06_UART_PORT.write(
          reinterpret_cast<const uint8_t *>(value.c_str()),
          value.length());
      s_ble_downlink_bytes.fetch_add(static_cast<uint32_t>(written));
    }
  }
};

static void init_ble_nus() {
  BLEDevice::init(BLE_DEVICE_NAME);
  BLEDevice::setMTU(BLE_PREFERRED_MTU);

  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new GatewayServerCallbacks());

  BLEService *service = server->createService(BLE_NUS_SVC_UUID);
  s_tx_char = service->createCharacteristic(
      BLE_NUS_TX_UUID,
      BLECharacteristic::PROPERTY_NOTIFY);
  s_tx_cccd = new BLE2902();
  s_tx_char->addDescriptor(s_tx_cccd);

  BLECharacteristic *rx_char = service->createCharacteristic(
      BLE_NUS_RX_UUID,
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  rx_char->setCallbacks(new GatewayRxCallbacks());

  service->start();

  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(BLE_NUS_SVC_UUID);
  adv->setScanResponse(true);
  adv->setMinPreferred(0x06);
  adv->setMaxPreferred(0x12);
  adv->start();
}
#endif

static void track_ld06_frame_boundaries(const uint8_t *data, size_t len) {
  // 轻量级边界计数（不修改也不校验 CRC，完整解析与 CRC8 交由 PC 端 LD06Parser）
  for (size_t i = 0; i < len; ++i) {
    const uint8_t b = data[i];
    if (s_frame_byte_pos == 0) {
      if (b == LD06_FRAME_HEADER) {
        s_frame_byte_pos = 1;
      }
    } else if (s_frame_byte_pos == 1) {
      if ((b & LD06_POINT_MASK) == LD06_POINTS_COUNT) {
        s_frame_byte_pos = 2;
        s_stats.header_candidates++;
      } else if (b == LD06_FRAME_HEADER) {
        s_frame_byte_pos = 1;
      } else {
        s_frame_byte_pos = 0;
      }
    } else {
      s_frame_byte_pos++;
      if (s_frame_byte_pos >= LD06_FRAME_LENGTH) {
        s_stats.aligned_47b_chunks++;
        s_frame_byte_pos = 0;
      }
    }
  }
}

void setup() {
  pinMode(PIN_STATUS_LED, OUTPUT);
  digitalWrite(PIN_STATUS_LED, LOW);

  // 初始化显式映射的硬件串口 Serial1 (UART_NUM_1): RX=D12, TX=D11, 230400 8N1
  LD06_UART_PORT.setRxBufferSize(UART_RX_BUFFER_SIZE);
  LD06_UART_PORT.setTxBufferSize(UART_TX_BUFFER_SIZE);
  LD06_UART_PORT.begin(LD06_UART_BAUD, SERIAL_CONFIG, PIN_UART_RX, PIN_UART_TX);

#if ESP32_UPLINK_MODE != UPLINK_USB_ONLY
  // USB-CDC 调试/透传串口（不干扰 Serial1 D11/D12）
  Serial.begin(LD06_UART_BAUD);
#if ENABLE_USB_STARTUP_BANNER && ESP32_UPLINK_MODE == UPLINK_BLE_AND_USB && !ENABLE_USB_PASSTHROUGH
  Serial.printf("\n[ESP32-Nano LD06 Gateway] UART1 230400 RX=D12 TX=D11, BLE NUS=%s\n", BLE_DEVICE_NAME);
#endif
#endif

#if LD06_ENABLE_BLE
  init_ble_nus();
#endif
}

void loop() {
#if LD06_ENABLE_BLE
  if (s_ble_restart_adv.exchange(false)) {
    if (s_tx_cccd) {
      s_tx_cccd->setNotifications(false);
    }
    BLEDevice::startAdvertising();
  }
#endif

  // 1. 高速非阻塞读取 Serial1 (D12 RX) 突发数据，严禁在热路径加入 delay()
  const int avail = LD06_UART_PORT.available();
  if (avail > 0) {
    const size_t avail_u = static_cast<size_t>(avail);
    if (avail_u > s_stats.rx_buf_high_water) {
      s_stats.rx_buf_high_water = avail_u;
    }

    const size_t to_read = (avail_u > READ_CHUNK_SIZE) ? READ_CHUNK_SIZE : avail_u;
    const size_t count = LD06_UART_PORT.readBytes(s_chunk_buf, to_read);
    if (count > 0) {
      s_stats.uart_rx_bytes += static_cast<uint32_t>(count);
      s_stats.last_rx_ms = millis();
      track_ld06_frame_boundaries(s_chunk_buf, count);

      // 2. 通过 BLE NUS 网关向 PC 前端转发（按协商 MTU 分片，零人为延时）
#if LD06_ENABLE_BLE
      if (s_ble_connected.load() && s_tx_char && s_tx_cccd && s_tx_cccd->getNotifications()) {
        const size_t max_frag = s_ble_mtu_payload.load();
        size_t offset = 0;
        while (offset < count) {
          size_t frag = count - offset;
          if (frag > max_frag) {
            frag = max_frag;
          }
          s_tx_char->setValue(s_chunk_buf + offset, frag);
          s_tx_char->notify();
          s_stats.ble_tx_bytes += static_cast<uint32_t>(frag);
          offset += frag;
        }
      } else {
        s_stats.ble_dropped_bytes += static_cast<uint32_t>(count);
      }
#endif

      // 3. 可选同步 USB 串口二进制透传（供 PC 上位机 `--port COMx --baud 230400` 读取）
#if ESP32_UPLINK_MODE == UPLINK_USB_ONLY || (ESP32_UPLINK_MODE == UPLINK_BLE_AND_USB && ENABLE_USB_PASSTHROUGH)
      if (Serial.availableForWrite() >= static_cast<int>(count)) {
        const size_t written = Serial.write(s_chunk_buf, count);
        s_stats.usb_tx_bytes += static_cast<uint32_t>(written);
      }
#endif
    }
  }

  // 4. 周期性链路状态诊断与心跳灯（仅在 DIAG 模式下打印文本，绝不污染透传二进制流）
  static uint32_t s_last_log_ms = 0;
  static uint32_t s_prev_rx_bytes = 0;
  static uint32_t s_prev_chunks = 0;
  const uint32_t now = millis();
  if (now - s_last_log_ms >= STATUS_LOG_MS) {
    const uint32_t dt_ms = now - s_last_log_ms;
    s_last_log_ms = now;

    const uint32_t delta_bytes = s_stats.uart_rx_bytes - s_prev_rx_bytes;
    const uint32_t delta_chunks = s_stats.aligned_47b_chunks - s_prev_chunks;
    s_prev_rx_bytes = s_stats.uart_rx_bytes;
    s_prev_chunks = s_stats.aligned_47b_chunks;

    const uint32_t bytes_per_sec = (dt_ms > 0) ? (delta_bytes * 1000UL / dt_ms) : 0;
    const char *link_state = (now - s_stats.last_rx_ms <= LINK_ACTIVE_TIMEOUT && delta_chunks > 0)
                                 ? "ACTIVE"
                                 : ((now - s_stats.last_rx_ms <= LINK_ACTIVE_TIMEOUT) ? "RECEIVING" : "IDLE");

    digitalWrite(PIN_STATUS_LED, (link_state[0] == 'A' || link_state[0] == 'R') ? HIGH : LOW);

#if ESP32_UPLINK_MODE == UPLINK_DIAG_ONLY || ESP32_UPLINK_MODE == UPLINK_BLE_WITH_DIAG
    Serial.printf(
        "[LD06-NANO] state=%s rate=%luB/s rx_bytes=%lu chunks47=%lu hdr_cand=%lu "
        "ble_conn=%u ble_tx=%lu ble_drop=%lu ble_rx=%lu usb_tx=%lu rx_hwm=%u heap=%lu\n",
        link_state,
        static_cast<unsigned long>(bytes_per_sec),
        static_cast<unsigned long>(s_stats.uart_rx_bytes),
        static_cast<unsigned long>(delta_chunks),
        static_cast<unsigned long>(s_stats.header_candidates),
        static_cast<unsigned>(LD06_ENABLE_BLE ? s_ble_connected.load() : 0),
        static_cast<unsigned long>(s_stats.ble_tx_bytes),
        static_cast<unsigned long>(s_stats.ble_dropped_bytes),
        static_cast<unsigned long>(s_ble_downlink_bytes.load()),
        static_cast<unsigned long>(s_stats.usb_tx_bytes),
        static_cast<unsigned>(s_stats.rx_buf_high_water),
        static_cast<unsigned long>(ESP.getFreeHeap()));
#endif
  }
}
