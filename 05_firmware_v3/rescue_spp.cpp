#include "transport_config.h"
#if RESCUE_BLUETOOTH_SPP
#include "rescue_spp.h"
#include <Arduino.h>
#include <atomic>
#include <esp_bt_device.h>
#include <esp_bt_main.h>
#include <esp_gap_bt_api.h>
#include <esp_spp_api.h>
#include <esp32-hal-bt.h>

#if !defined(CONFIG_BT_SPP_ENABLED)
#error "Rescue SPP requires Classic Bluetooth SPP and SSP (ESP32-WROOM-32E)"
#endif

// Core 2 keeps ESP32 controller RAM; core 3 releases it unless explicitly requested.
#if ESP_ARDUINO_VERSION_MAJOR >= 3
extern "C" bool btInUse() { return true; }
#endif

namespace RescueSpp {
namespace {
struct TxFrame {
  uint32_t generation;
  uint8_t length;
  uint8_t bytes[32];
};
QueueHandle_t rx, tx;
TaskHandle_t writer;
SemaphoreHandle_t started;
uint8_t pairingPin;
bool serverReady;
// SPP callbacks are serialized by Bluedroid. The motor loop and TX task
// validate the generation before consuming bytes or sending queued replies.
std::atomic<uint32_t> generation{0}, handle{0};
std::atomic<uint32_t> inFlight{0};
std::atomic<bool> congested{false};
uint32_t motorGeneration;

bool isBonded(const uint8_t *address) {
  int count = esp_bt_gap_get_bond_device_num();
  if (count <= 0) return false;
  auto *peers = static_cast<esp_bd_addr_t *>(calloc(count, sizeof(esp_bd_addr_t)));
  if (!peers) return false;
  bool known = false;
  if (esp_bt_gap_get_bond_device_list(&count, peers) == ESP_OK) {
    for (int i = 0; i < count; ++i) {
      if (memcmp(peers[i], address, sizeof(esp_bd_addr_t)) == 0) { known = true; break; }
    }
  }
  free(peers);
  return known;
}

void gapEvent(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *p) {
  if (event == ESP_BT_GAP_CFM_REQ_EVT) {
    Serial.printf("SPP pairing %06lu (hold ESTOP to confirm)\n", (unsigned long)p->cfm_req.num_val);
    esp_bt_gap_ssp_confirm_reply(p->cfm_req.bda, digitalRead(pairingPin) == LOW);
  } else if (event == ESP_BT_GAP_PIN_REQ_EVT) {
    esp_bt_pin_code_t unused = {};
    esp_bt_gap_pin_reply(p->pin_req.bda, false, 0, unused);
  }
}

void endSession() {
  handle = 0;
  ++generation;
  xQueueReset(rx);
  congested = false;
  xTaskNotifyGive(writer);
}

void sppEvent(esp_spp_cb_event_t event, esp_spp_cb_param_t *p) {
  switch (event) {
    case ESP_SPP_INIT_EVT:
      if (p->init.status != ESP_SPP_SUCCESS ||
          esp_spp_start_srv(ESP_SPP_SEC_AUTHENTICATE | ESP_SPP_SEC_ENCRYPT,
                            ESP_SPP_ROLE_SLAVE, 0, "Rescue v3") != ESP_OK) xSemaphoreGive(started);
      break;
    case ESP_SPP_START_EVT:
      serverReady = p->start.status == ESP_SPP_SUCCESS &&
                    esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE) == ESP_OK;
      xSemaphoreGive(started);
      break;
    case ESP_SPP_SRV_OPEN_EVT:
      if (p->srv_open.status != ESP_SPP_SUCCESS) break;
      if (handle || !isBonded(p->srv_open.rem_bda)) {
        esp_spp_disconnect(p->srv_open.handle);
      } else {
        ++generation;
        handle = p->srv_open.handle;
      }
      break;
    case ESP_SPP_CLOSE_EVT:
      if (p->close.handle == handle) endSession();
      break;
    case ESP_SPP_DATA_IND_EVT:
      if (p->data_ind.handle != handle) break;
      if (p->data_ind.len > uxQueueSpacesAvailable(rx)) {
        endSession();  // No partial commands or delayed motion after an RX overflow.
        esp_spp_disconnect(p->data_ind.handle);
        break;
      }
      for (unsigned i = 0; i < p->data_ind.len; ++i) xQueueSend(rx, p->data_ind.data + i, 0);
      break;
    case ESP_SPP_WRITE_EVT:
      if (p->write.handle == handle) {
        congested = p->write.cong;
        inFlight = 0;
        xTaskNotifyGive(writer);
      }
      break;
    case ESP_SPP_CONG_EVT:
      if (p->cong.handle == handle) {
        congested = p->cong.cong;
        xTaskNotifyGive(writer);
      }
      break;
    default: break;
  }
}

void writeTask(void *) {
  TxFrame frame;
  for (;;) {
    xQueueReceive(tx, &frame, portMAX_DELAY);
    while (frame.generation == generation && handle && (inFlight == frame.generation || congested))
      ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    auto target = handle.load();
    if (!target || frame.generation != generation) continue;
    inFlight = frame.generation;
    if (frame.generation == generation && esp_spp_write(target, frame.length, frame.bytes) != ESP_OK)
      inFlight = 0;
  }
}
}  // namespace

bool begin(uint8_t pin) {
  pairingPin = pin;
  rx = xQueueCreate(256, sizeof(uint8_t));
  tx = xQueueCreate(8, sizeof(TxFrame));
  started = xSemaphoreCreateBinary();
  if (!rx || !tx || !started || xTaskCreate(writeTask, "spp_tx", 4096, nullptr, 1, &writer) != pdPASS)
    return false;
  if (!btStart() || esp_bluedroid_init() != ESP_OK || esp_bluedroid_enable() != ESP_OK ||
      esp_bt_gap_register_callback(gapEvent) != ESP_OK || esp_spp_register_callback(sppEvent) != ESP_OK)
    return false;
  esp_bt_io_cap_t capability = ESP_BT_IO_CAP_IO;
  if (esp_bt_gap_set_security_param(ESP_BT_SP_IOCAP_MODE, &capability, sizeof(capability)) != ESP_OK ||
      esp_bt_dev_set_device_name("Rescue-ESP32") != ESP_OK) return false;
#if ESP_IDF_VERSION_MAJOR >= 5
  esp_spp_cfg_t config = BT_SPP_DEFAULT_CONFIG();
  config.mode = ESP_SPP_MODE_CB;
  if (esp_spp_enhanced_init(&config) != ESP_OK) return false;
#else
  if (esp_spp_init(ESP_SPP_MODE_CB) != ESP_OK) return false;
#endif
  return xSemaphoreTake(started, pdMS_TO_TICKS(5000)) == pdTRUE && serverReady;
}

bool sessionChanged() {
  auto current = generation.load();
  if (motorGeneration == current) return false;
  motorGeneration = current;
  return true;
}

int readByte() {
  uint8_t byte;
  if (motorGeneration != generation || !handle || xQueueReceive(rx, &byte, 0) != pdTRUE) return -1;
  return motorGeneration == generation ? byte : -1;
}

void send(const uint8_t *data, uint8_t length) {
  if (!handle || motorGeneration != generation || length > sizeof(TxFrame::bytes)) return;
  TxFrame frame;
  frame.generation = motorGeneration;
  frame.length = length;
  memcpy(frame.bytes, data, length);
  xQueueSend(tx, &frame, 0);  // A congested radio must never stall the control loop.
}
}  // namespace RescueSpp
#endif
