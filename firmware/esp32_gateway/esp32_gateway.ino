#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLE2902.h>
#include <atomic>
#ifdef IOT_UART_LOOPBACK
#include <driver/uart.h>
#endif

constexpr char kName[] = "IoT-Nano-Gateway";
constexpr char kService[] = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
constexpr char kRx[] = "6e400002-b5a3-f393-e0a9-e50e24dcca9e";
constexpr char kTx[] = "6e400003-b5a3-f393-e0a9-e50e24dcca9e";
constexpr size_t kFragment = 20;
constexpr uint32_t kBaud = 115200;

BLECharacteristic *notifyCharacteristic;
BLE2902 *subscription;
std::atomic<bool> connected{false};
std::atomic<bool> restartAdvertising{false};
std::atomic<uint32_t> bytesToUart{0};
uint32_t bytesToBle = 0;
uint32_t discardedBytes = 0;

class ConnectionCallbacks final : public BLEServerCallbacks {
  void onConnect(BLEServer *) override {
    connected = true;
  }

  void onDisconnect(BLEServer *) override {
    connected = false;
    restartAdvertising = true;
  }
};

class WriteCallbacks final : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *characteristic) override {
    const auto value = characteristic->getValue();
    const auto *data = reinterpret_cast<const uint8_t *>(value.c_str());
    bytesToUart += Serial1.write(data, value.length());
  }
};

void setup() {
  Serial.begin(kBaud);
  Serial1.setRxBufferSize(2048);
  Serial1.setTxBufferSize(1024);
  Serial1.begin(kBaud, SERIAL_8N1, D12, D11);
#ifdef IOT_UART_LOOPBACK
  ESP_ERROR_CHECK(uart_set_loop_back(UART_NUM_1, true));
#endif

  BLEDevice::init(kName);
  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new ConnectionCallbacks());
  BLEService *service = server->createService(kService);
  notifyCharacteristic = service->createCharacteristic(
      kTx, BLECharacteristic::PROPERTY_NOTIFY);
  subscription = new BLE2902();
  notifyCharacteristic->addDescriptor(subscription);
  BLECharacteristic *writeCharacteristic = service->createCharacteristic(
      kRx, BLECharacteristic::PROPERTY_WRITE |
               BLECharacteristic::PROPERTY_WRITE_NR);
  writeCharacteristic->setCallbacks(new WriteCallbacks());

  service->start();
  BLEAdvertising *advertising = BLEDevice::getAdvertising();
  advertising->addServiceUUID(kService);
  advertising->setScanResponse(true);
  advertising->start();
  Serial.println("NUS ready; UART1 115200 8N1 RX=D12 TX=D11");
#ifdef IOT_UART_LOOPBACK
  Serial.println("UART1 internal loopback active");
#endif
}

void loop() {
  if (restartAdvertising.exchange(false)) {
    subscription->setNotifications(false);
    BLEDevice::startAdvertising();
  }

  uint8_t data[kFragment];
  size_t count = 0;
  while (count < sizeof(data) && Serial1.available() > 0) {
    const int byte = Serial1.read();
    if (byte >= 0) {
      data[count++] = static_cast<uint8_t>(byte);
    }
  }

  if (count && connected && subscription->getNotifications()) {
    notifyCharacteristic->setValue(data, count);
    notifyCharacteristic->notify();
    bytesToBle += count;
    delay(5);
  } else if (count) {
    discardedBytes += count;
  }

  static uint32_t lastLog = 0;
  if (millis() - lastLog >= 2000) {
    lastLog = millis();
    Serial.printf("connected=%u uart_to_ble=%lu ble_to_uart=%lu discarded=%lu\n",
                  unsigned(connected.load()), static_cast<unsigned long>(bytesToBle),
                  static_cast<unsigned long>(bytesToUart.load()),
                  static_cast<unsigned long>(discardedBytes));
  }
  delay(1);
}
