#include <ioCC2530.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "AF.h"
#include "OSAL.h"
#include "ZDApp.h"
#include "hal_adc.h"
#include "GenericApp.h"

#if !IOT_COORDINATOR
#include "display.h"
#endif

#define ENDPOINT 10
#define PROFILE 0x0F08
#define CLUSTER 0x0001
#define PAYLOAD_SIZE 10
#define POLL_EVT 0x0001
#define SAMPLE_EVT 0x0002
#define DHT_READ_EVT 0x0004
#define SAMPLE_INTERVAL 2000
#define UART_BAUD_M 216
#define UART_BAUD_E 11
#define DHT_VALID 0x01
#define IR_ACTIVE 0x02

static uint8 taskId;
static devStates_t networkState;
static endPointDesc_t endpoint;
static cId_t clusters[] = { CLUSTER };
static SimpleDescriptionFormat_t descriptor = {
  ENDPOINT, PROFILE, 0x0001, 0, 0, 1, clusters, 1, clusters
};

static void debugInit(void)
{
  PERCFG &= ~0x01;
  ADCCFG &= ~0x0C;
  P0SEL |= 0x08;
  U0CSR = 0x80;
  U0UCR = 0x80;
  U0BAUD = UART_BAUD_M;
  U0GCR = UART_BAUD_E;
  U0UCR = 0x02;             /* Idle-high stop bit, 8N1. */
}

static void debugByte(uint8 byte)
{
  UTX0IF = 0;
  U0DBUF = byte;
  while (!UTX0IF) {}
}

static void debugWrite(const char *text)
{
  while (*text) debugByte(*text++);
}

#if IOT_COORDINATOR

#define UART_RX_SIZE 128
#define LINE_LIMIT 256
#define LINK_TIMEOUT 7000

static volatile uint8 rxWrite, rxRead, rxLost;
static uint8 rxQueue[UART_RX_SIZE];
static char rxLine[LINE_LIMIT];
static uint16 rxLength;
static uint8 discardLine;
static char body[218];
static uint8 alarm, buzzer;
static uint8 telemetrySeen;
static uint32 lastTelemetry;

__interrupt void gatewayUartRx(void);

static uint16 read16(const uint8 *bytes)
{
  return (uint16)bytes[0] | ((uint16)bytes[1] << 8);
}

#pragma vector = URX1_VECTOR
__interrupt void gatewayUartRx(void)
{
  uint8 byte = U1DBUF;
  uint8 next = (rxWrite + 1) & (UART_RX_SIZE - 1);

  URX1IF = 0;
  if (next == rxRead || (U1CSR & 0x18)) {
    rxLost = 1;
    U1CSR &= ~0x18;
  } else {
    rxQueue[rxWrite] = byte;
    rxWrite = next;
  }
}

static void gatewayInit(void)
{
  PERCFG &= ~0x02;          /* USART1 Alt 1, P0.4 TX and P0.5 RX */
  ADCCFG &= ~0x30;
  P0SEL |= 0x30;
  P2DIR = (P2DIR & ~0xC0) | 0x40;
  U1CSR = 0x80;
  U1UCR = 0x80;
  U1BAUD = UART_BAUD_M;
  U1GCR = UART_BAUD_E;
  U1UCR = 0x02;
  U1CSR = 0xC0;
  URX1IF = 0;
  URX1IE = 1;

  ADCCFG &= ~0x80;
  P0SEL &= ~0x80;
  P0_7 = 0;
  P0DIR |= 0x80;
  PERCFG |= 0x40;           /* Timer 1 Alt 2, channel 3 on P0.7 */
  T1CTL = 0x04;             /* 32 MHz / 8, stopped */
  T1CC0L = 0xCF;            /* 1999, about 2 kHz */
  T1CC0H = 0x07;
  T1CC3L = 0xE8;            /* 1000, approximately 50 percent */
  T1CC3H = 0x03;
  T1CCTL3 = 0x24;
}

static void gatewayByte(uint8 byte)
{
  UTX1IF = 0;
  U1DBUF = byte;
  debugByte(byte);
  while (!UTX1IF) {}
}

static void gatewayWrite(const char *text)
{
  while (*text) gatewayByte(*text++);
}

static void setBuzzer(uint8 state)
{
  buzzer = state;
  if (state) {
    T1CTL = 0x06;
    P0SEL |= 0x80;
  } else {
    P0SEL &= ~0x80;
    P0_7 = 0;
    T1CTL = 0x04;
  }
}

static const char *boolean(uint8 value)
{
  return value ? "true" : "false";
}

static uint16 crc16(const char *data, uint16 length)
{
  uint16 crc = 0xFFFF;
  uint8 bit;
  while (length--) {
    crc ^= (uint16)(uint8)*data++ << 8;
    for (bit = 0; bit < 8; ++bit) {
      crc = (crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0);
    }
  }
  return crc;
}

static void sendBody(void)
{
  char suffix[16];
  sprintf(suffix, ",\"crc\":\"%04X\"}\n", (unsigned int)crc16(body, strlen(body)));
  gatewayWrite("{\"body\":");
  gatewayWrite(body);
  gatewayWrite(suffix);
}

static void sendError(const char *code)
{
  sprintf(body, "{\"v\":1,\"type\":\"error\",\"code\":\"%s\"}", code);
  sendBody();
}

static void sendStatus(void)
{
  sprintf(body, "{\"v\":1,\"type\":\"status\",\"alarm\":%s,\"buzzer\":%s}",
          boolean(alarm), boolean(buzzer));
  sendBody();
}

static void sendAck(uint16 id, const char *code)
{
  sprintf(body, "{\"v\":1,\"type\":\"ack\",\"id\":%u,\"ok\":%s,\"code\":\"%s\","
          "\"alarm\":%s,\"buzzer\":%s}", id, boolean(strcmp(code, "OK") == 0),
          code, boolean(alarm), boolean(buzzer));
  sendBody();
}

static void handleCommand(char *command)
{
  static const char prefix[] = "{\"v\":1,\"type\":\"cmd\",\"id\":";
  static const char opPrefix[] = ",\"op\":\"";
  char *value;
  char *opEnd;
  unsigned long id;

  if (strncmp(command, prefix, sizeof(prefix) - 1) != 0) {
    sendError("BAD_COMMAND");
    return;
  }
  value = command + sizeof(prefix) - 1;
  if (*value < '1' || *value > '9') {
    sendError("BAD_COMMAND");
    return;
  }
  id = strtoul(value, &value, 10);
  if (id > 65535 || strncmp(value, opPrefix, sizeof(opPrefix) - 1) != 0) {
    sendError("BAD_COMMAND");
    return;
  }
  value += sizeof(opPrefix) - 1;
  opEnd = strchr(value, '"');
  if (!opEnd) {
    sendAck((uint16)id, "BAD_ARGUMENT");
    return;
  }
  *opEnd++ = '\0';
  if (!strcmp(value, "get_status")) {
    sendAck((uint16)id, strcmp(opEnd, "}") ? "BAD_ARGUMENT" : "OK");
  } else if (!strcmp(value, "set_buzzer")) {
    if (!strcmp(opEnd, ",\"on\":true}")) {
      setBuzzer(1);
    } else if (!strcmp(opEnd, ",\"on\":false}")) {
      setBuzzer(0);
    } else {
      sendAck((uint16)id, "BAD_ARGUMENT");
      return;
    }
    sendAck((uint16)id, "OK");
  } else {
    sendAck((uint16)id, "UNSUPPORTED");
  }
}

static void handleLine(void)
{
  static const char head[] = "{\"body\":";
  static const char tail[] = ",\"crc\":\"";
  char *json = rxLine + sizeof(head) - 1;
  char *suffix;
  uint16 expected = 0;
  uint8 i, digit;

  if (rxLength && rxLine[rxLength - 1] == '\r') --rxLength;
  if (rxLength < 24 || strncmp(rxLine, head, sizeof(head) - 1)) {
    sendError("BAD_FRAME");
    return;
  }
  suffix = rxLine + rxLength - 14;
  if (strncmp(suffix, tail, sizeof(tail) - 1) ||
      suffix[12] != '"' || suffix[13] != '}' ||
      json[0] != '{' || suffix[-1] != '}') {
    sendError("BAD_FRAME");
    return;
  }
  for (i = 8; i < 12; ++i) {
    digit = suffix[i];
    if (digit >= '0' && digit <= '9') {
      digit -= '0';
    } else if (digit >= 'A' && digit <= 'F') {
      digit = digit - 'A' + 10;
    } else {
      sendError("BAD_FRAME");
      return;
    }
    expected = (expected << 4) | digit;
  }
  if (crc16(json, suffix - json) != expected) {
    sendError("BAD_CRC");
    return;
  }
  *suffix = '\0';
  handleCommand(json);
}

static void pollGateway(void)
{
  uint8 byte, readIndex, budget = 100;

  if (rxLost) {
    URX1IE = 0;
    rxRead = rxWrite;
    rxLost = 0;
    URX1IE = 1;
    rxLength = 0;
    discardLine = 1;
    sendError("RX_OVERFLOW");
  }
  while (budget--) {
    readIndex = rxRead;
    if (readIndex == rxWrite) break;
    byte = rxQueue[readIndex];
    rxRead = (readIndex + 1) & (UART_RX_SIZE - 1);
    if (byte == '\n') {
      if (!discardLine && rxLength) handleLine();
      discardLine = 0;
      rxLength = 0;
    } else if (!discardLine) {
      if (rxLength == LINE_LIMIT - 1) {
        discardLine = 1;
        sendError("LINE_TOO_LONG");
      } else {
        rxLine[rxLength++] = byte;
      }
    }
  }
}

static void formatTenths(char *text, int16 value)
{
  unsigned int magnitude = (value < 0) ? (unsigned int)(-(long)value) : (unsigned int)value;
  sprintf(text, "%s%u.%u", (value < 0) ? "-" : "", magnitude / 10, magnitude % 10);
}

static void receiveTelemetry(const afIncomingMSGPacket_t *packet)
{
  const uint8 *data = packet->cmd.Data;
  uint8 current;
  char temperature[9], humidity[9];

  if (packet->clusterId != CLUSTER || packet->cmd.DataLength != PAYLOAD_SIZE || data[0] != 1) {
    return;
  }
  current = (data[1] & IR_ACTIVE) != 0;
  if (current != alarm) {
    alarm = current;
    setBuzzer(alarm);
  }
  lastTelemetry = osal_GetSystemClock();
  telemetrySeen = 1;
  if (data[1] & DHT_VALID) {
    formatTenths(temperature, (int16)read16(data + 4));
    formatTenths(humidity, (int16)read16(data + 6));
  } else {
    strcpy(temperature, "null");
    strcpy(humidity, "null");
  }
  sprintf(body, "{\"v\":1,\"type\":\"telemetry\",\"node\":%u,\"seq\":%u,"
          "\"temp_c\":%s,\"humidity_rh\":%s,\"distance_mm\":null,"
          "\"ir_adc\":%u,\"ir\":%s,\"alarm\":%s,\"buzzer\":%s}",
          packet->srcAddr.addr.shortAddr, read16(data + 2), temperature, humidity,
          read16(data + 8), boolean(current), boolean(alarm), boolean(buzzer));
  sendBody();
}

#else

#define IR_POLL_MS 25
#define IR_DEBOUNCE_SAMPLES 3
#define DHT_MASK 0x80

static uint8 sequenceTxn;
static uint16 sequence;
static uint8 dhtValid, irActive, irLast, irCount;
static int16 temperature;
static uint16 humidity;
static uint8 pendingTelemetry;
static uint8 buttonPressed, buttonCount;

static void write16(uint8 *bytes, uint16 value)
{
  bytes[0] = (uint8)value;
  bytes[1] = (uint8)(value >> 8);
}

static void endDeviceInit(void)
{
  P0SEL &= ~0xC2;           /* S1 on P0.1, AO on P0.6, DHT11 on P0.7 */
  P0DIR &= ~0xC2;
  P0INP &= ~0x02;
  P1SEL &= ~0x20;           /* TCRT5000 DO on P1.5 */
  P1DIR &= ~0x20;
  T1CTL = 0x05;             /* Free-running Timer 1 at 4 MHz */
  OLED_Init();
  OLED_ShowString(1, 1, "IoT terminal");
  OLED_ShowString(2, 1, "Joining ZigBee");
  debugWrite("P6 OLED SPI startup complete\r\n");
}

static uint16 timerTicks(void)
{
  uint8 low = T1CNTL;
  return (uint16)low | ((uint16)T1CNTH << 8);
}

static uint8 waitDhtLevel(uint8 level)
{
  uint16 start = timerTicks();
  while ((P0_7 != 0) != level) {
    if ((uint16)(timerTicks() - start) > 600) return 0;
  }
  return 1;
}

static uint8 readDht(void)
{
  uint8 bytes[5] = {0};
  uint8 i, bit;
  uint16 start;
  P0DIR &= ~DHT_MASK;

  if (!waitDhtLevel(1) || !waitDhtLevel(0) ||
      !waitDhtLevel(1) || !waitDhtLevel(0)) return 0;
  for (i = 0; i < sizeof(bytes); ++i) {
    for (bit = 0; bit < 8; ++bit) {
      if (!waitDhtLevel(1)) return 0;
      start = timerTicks();
      if (!waitDhtLevel(0)) return 0;
      bytes[i] = (bytes[i] << 1) | ((uint16)(timerTicks() - start) > 180);
    }
  }
  if ((uint8)(bytes[0] + bytes[1] + bytes[2] + bytes[3]) != bytes[4] ||
      bytes[0] > 100 || bytes[1] > 9 || (bytes[2] & 0x7F) > 80 || bytes[3] > 9) return 0;
  humidity = (uint16)bytes[0] * 10 + bytes[1];
  temperature = ((int16)(bytes[2] & 0x7F) * 10 + bytes[3]) * ((bytes[2] & 0x80) ? -1 : 1);
  return 1;
}

static void sendTelemetry(void)
{
  afAddrType_t destination;
  uint8 payload[PAYLOAD_SIZE];
  uint16 irAdc;

  if (networkState != DEV_END_DEVICE) return;
  irAdc = HalAdcRead(HAL_ADC_CHANNEL_6, HAL_ADC_RESOLUTION_12);
  destination.addrMode = afAddr16Bit;
  destination.addr.shortAddr = 0;
  destination.endPoint = ENDPOINT;

  payload[0] = 1;
  payload[1] = (dhtValid ? DHT_VALID : 0) | (irActive ? IR_ACTIVE : 0);
  write16(payload + 2, ++sequence);
  write16(payload + 4, (uint16)temperature);
  write16(payload + 6, humidity);
  write16(payload + 8, irAdc);
  if (AF_DataRequest(&destination, &endpoint, CLUSTER, sizeof(payload), payload,
                     &sequenceTxn, AF_ACK_REQUEST, AF_DEFAULT_RADIUS) != afStatus_SUCCESS) {
    debugWrite("AF queue rejected\r\n");
  }
}

static void sampleIr(void)
{
  uint8 current = P1_5 == 0; /* Verify module comparator polarity in hardware. */

  if (current != irLast) {
    irLast = current;
    irCount = 1;
  } else if (irCount < IR_DEBOUNCE_SAMPLES) {
    ++irCount;
  }
  if (irCount == IR_DEBOUNCE_SAMPLES && irActive != current) {
    irActive = current;
    pendingTelemetry = 1;
  }
}

static void sampleButton(void)
{
  uint8 pressed = P0_1 == 0;

  if (pressed == buttonPressed) {
    buttonCount = 0;
  } else if (++buttonCount == 2) {
    buttonPressed = pressed;
    buttonCount = 0;
    if (pressed) {
      pendingTelemetry = 1;
      debugWrite("S1 pressed\r\n");
    }
  }
}

static void showSample(void)
{
  char line[17];
  uint8 used;
  OLED_ShowString(2, 1, networkState == DEV_END_DEVICE ? "ZigBee joined   " : "Joining ZigBee  ");
  if (dhtValid) {
    used = (uint8)sprintf(line, "T:%dC H:%u%%", temperature / 10, humidity / 10);
    while (used < sizeof(line) - 1) line[used++] = ' ';
    line[used] = '\0';
    OLED_ShowString(3, 1, line);
  } else {
    OLED_ShowString(3, 1, "DHT11 --        ");
  }
  OLED_ShowString(4, 1, irActive ? "IR active       " : "IR clear        ");
}
#endif

void GenericApp_Init(uint8 id)
{
  taskId = id;
  networkState = DEV_INIT;
  endpoint.endPoint = ENDPOINT;
  endpoint.task_id = &taskId;
  endpoint.simpleDesc = &descriptor;
  endpoint.latencyReq = noLatencyReqs;
  afRegister(&endpoint);
  debugInit();

#if IOT_COORDINATOR
  gatewayInit();
  debugWrite("IoT coordinator boot\r\n");
  osal_start_timerEx(taskId, POLL_EVT, 10);
  osal_start_timerEx(taskId, SAMPLE_EVT, SAMPLE_INTERVAL);
#else
  debugWrite("IoT terminal boot\r\n");
  endDeviceInit();
  osal_start_timerEx(taskId, POLL_EVT, IR_POLL_MS);
  osal_start_timerEx(taskId, SAMPLE_EVT, SAMPLE_INTERVAL);
#endif
}

uint16 GenericApp_ProcessEvent(uint8 id, uint16 events)
{
  osal_event_hdr_t *message;
  (void)id;

  if (events & SYS_EVENT_MSG) {
    while ((message = (osal_event_hdr_t *)osal_msg_receive(taskId))) {
      if (message->event == ZDO_STATE_CHANGE) {
        networkState = (devStates_t)message->status;
#if IOT_COORDINATOR
        if (networkState == DEV_ZB_COORD) {
          debugWrite("ZigBee coordinator ready\r\n");
          sendStatus();
        }
#else
        if (networkState == DEV_END_DEVICE) debugWrite("ZigBee joined\r\n");
#endif
      }
#if IOT_COORDINATOR
      else if (message->event == AF_INCOMING_MSG_CMD) {
        receiveTelemetry((afIncomingMSGPacket_t *)message);
      }
#else
      else if (message->event == AF_DATA_CONFIRM_CMD && message->status != afStatus_SUCCESS) {
        debugWrite("AF delivery failed\r\n");
      }
#endif
      osal_msg_deallocate((uint8 *)message);
    }
    return events ^ SYS_EVENT_MSG;
  }
  if (events & POLL_EVT) {
#if IOT_COORDINATOR
    pollGateway();
    osal_start_timerEx(taskId, POLL_EVT, 10);
#else
    sampleIr();
    sampleButton();
    if (pendingTelemetry) {
      pendingTelemetry = 0;
      sendTelemetry();
    }
    osal_start_timerEx(taskId, POLL_EVT, IR_POLL_MS);
#endif
    return events ^ POLL_EVT;
  }
  if (events & SAMPLE_EVT) {
#if IOT_COORDINATOR
    if (telemetrySeen && osal_GetSystemClock() - lastTelemetry > LINK_TIMEOUT) {
      telemetrySeen = 0;
      debugWrite("ZigBee telemetry timeout\r\n");
    }
    sendStatus();
#else
    P0_7 = 0;
    P0DIR |= DHT_MASK;
    osal_start_timerEx(taskId, DHT_READ_EVT, 21);
#endif
    osal_start_timerEx(taskId, SAMPLE_EVT, SAMPLE_INTERVAL);
    return events ^ SAMPLE_EVT;
  }
#if !IOT_COORDINATOR
  if (events & DHT_READ_EVT) {
    dhtValid = readDht();
    sendTelemetry();
    showSample();
    return events ^ DHT_READ_EVT;
  }
#endif
  return 0;
}
