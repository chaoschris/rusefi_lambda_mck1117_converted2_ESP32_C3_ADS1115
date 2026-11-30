#include "can.h"

#include <Arduino.h>
#include <Preferences.h>
#include <cstring>

#include "status.h"
#include "pump_dac.h"

namespace wbo {

struct SampleSnapshot {
  float nernstDc;
  float pumpNominalCurrentMa;
  float lambda;
  float sensorTempC;
  float sensorEsrOhm;
};

struct HeaterSnapshot {
  bool closedLoop;
  float heaterDuty;
};

SampleSnapshot GetSampleSnapshot(int ch);
HeaterSnapshot GetHeaterSnapshot(int ch);
void SetPumpGainAdjust(float ratio);

}  // namespace wbo

#ifndef AFR_CHANNELS
#define AFR_CHANNELS 1
#endif

#ifndef WBO_TX_PERIOD_MS
#define WBO_TX_PERIOD_MS 50
#endif

#ifndef NERNST_TARGET
#define NERNST_TARGET 0.45f
#endif

#ifndef HEATER_BATTERY_OFF_VOLTAGE
#define HEATER_BATTERY_OFF_VOLTAGE 10.5f
#endif

namespace wbo {

namespace {

constexpr uint8_t kRusefiWidebandVersion = 1;
constexpr uint32_t kWbDataBaseAddr = 0x190U;
constexpr uint32_t kWbMsgEcuStatus = 0x198U;
constexpr uint32_t kWbMsgSetIndex = 0x199U;
constexpr uint32_t kWbBlEnter = 0x19AU;
constexpr uint32_t kWbAck = 0x19BU;

constexpr const char* kCanPrefsNamespace = "wbo_can";
constexpr const char* kCanIndexKey = "idx_offset";

struct __attribute__((packed)) StandardData {
  uint8_t Version;
  uint8_t Valid;
  uint16_t Lambda;
  int16_t TemperatureC;
  uint16_t Reserved;
};

struct __attribute__((packed)) DiagData {
  uint16_t Esr;
  uint16_t NernstDc;
  uint8_t PumpDuty;
  uint8_t status;
  uint8_t HeaterDuty;
  uint8_t Reserved;
};

WboCanConfig& GetCanConfigStorage() {
  static WboCanConfig s_config{};
  static bool s_loaded = false;

  if (!s_loaded) {
    Preferences prefs;
    if (prefs.begin(kCanPrefsNamespace, true)) {
      s_config.CanIndexOffset = prefs.getUChar(kCanIndexKey, 0);
      prefs.end();
    }
    s_loaded = true;
  }

  return s_config;
}

HeaterAllow g_heaterAllow = HeaterAllow::Unknown;
float g_remoteBatteryVoltage = 0.0f;
bool g_twaiStarted = false;

bool TransmitTwaiExt(uint32_t id, const uint8_t* data, uint8_t dlc) {
  if (!g_twaiStarted || dlc > 8) {
    return false;
  }

  twai_message_t msg{};
  msg.identifier = id;
  msg.extd = 1;
  msg.rtr = 0;
  msg.data_length_code = dlc;
  if (dlc > 0 && data != nullptr) {
    memcpy(msg.data, data, dlc);
  }

  return (twai_transmit(&msg, pdMS_TO_TICKS(20)) == ESP_OK);
}

void SendAck() {
  TransmitTwaiExt(kWbAck, nullptr, 0);
}

void HandleTwaiRxMessage(const twai_message_t& frame) {
  if (!frame.extd) {
    return;
  }

  if (frame.data_length_code >= 2 && frame.identifier == kWbMsgEcuStatus) {
    float vbatt = static_cast<float>(frame.data[0]) * 0.1f;
    g_remoteBatteryVoltage = vbatt;

    if (vbatt < HEATER_BATTERY_OFF_VOLTAGE) {
      g_heaterAllow = HeaterAllow::Disabled;
    } else {
      g_heaterAllow = ((frame.data[1] & 0x01U) == 0x01U) ? HeaterAllow::Allowed
                                                        : HeaterAllow::Disabled;
    }

    if (frame.data_length_code >= 3) {
      float pumpGain = static_cast<float>(frame.data[2]) * 0.01f;
      SetPumpGainAdjust(constrain(pumpGain, 0.0f, 1.0f));
    }
  } else if (frame.data_length_code == 1 && frame.identifier == kWbBlEnter) {
    if (frame.data[0] == 0xFFU || frame.data[0] == GetConfiguration()->CanIndexOffset) {
      SendAck();
      vTaskDelay(pdMS_TO_TICKS(50));
      ESP.restart();
    }
  } else if (frame.data_length_code == 1 && frame.identifier == kWbMsgSetIndex) {
    GetConfigurationMutable().CanIndexOffset = frame.data[0];
    SetConfiguration();
    SendAck();
  }
}

void CanTxTask(void* /*param*/) {
  TickType_t lastWake = xTaskGetTickCount();
  for (;;) {
    for (int ch = 0; ch < AFR_CHANNELS; ++ch) {
      SendCanForChannel(static_cast<uint8_t>(ch));
    }
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(WBO_TX_PERIOD_MS));
  }
}

void CanRxTask(void* /*param*/) {
  for (;;) {
    twai_status_info_t st{};
    if (twai_get_status_info(&st) == ESP_OK && st.state == TWAI_STATE_BUS_OFF) {
      twai_initiate_recovery();
      vTaskDelay(pdMS_TO_TICKS(50));
      twai_start();
      continue;
    }

    twai_message_t rxFrame{};
    if (twai_receive(&rxFrame, pdMS_TO_TICKS(50)) == ESP_OK) {
      HandleTwaiRxMessage(rxFrame);
    }
  }
}

}  // namespace

const WboCanConfig* GetConfiguration() {
  return &GetCanConfigStorage();
}

WboCanConfig& GetConfigurationMutable() {
  return GetCanConfigStorage();
}

bool SetConfiguration() {
  const WboCanConfig& cfg = GetCanConfigStorage();
  Preferences prefs;
  if (!prefs.begin(kCanPrefsNamespace, false)) {
    return false;
  }

  size_t written = prefs.putUChar(kCanIndexKey, cfg.CanIndexOffset);
  prefs.end();
  return (written == sizeof(cfg.CanIndexOffset));
}

HeaterAllow GetHeaterAllowed() {
  return g_heaterAllow;
}

float GetRemoteBatteryVoltage() {
  return g_remoteBatteryVoltage;
}

CanDiagSnapshot GetCanDiagSnapshot() {
  return CanDiagSnapshot{
      GetConfiguration()->CanIndexOffset,
      g_heaterAllow,
      g_remoteBatteryVoltage,
      g_twaiStarted,
  };
}

void SendRusefiFormat(uint8_t ch) {
  uint32_t baseAddress =
      kWbDataBaseAddr + 2U * static_cast<uint32_t>(ch + GetConfiguration()->CanIndexOffset);

  SampleSnapshot samp = GetSampleSnapshot(ch);
  HeaterSnapshot heat = GetHeaterSnapshot(ch);

  float nernstDc = samp.nernstDc;
  float pumpDuty = GetPumpOutputDuty(ch);
  float lambda = samp.lambda;

  bool lambdaValid = (nernstDc > (NERNST_TARGET - 0.1f)) &&
                     (nernstDc < (NERNST_TARGET + 0.1f)) &&
                     (lambda > 0.6f);

  {
    StandardData stdPayload{};
    stdPayload.Version = kRusefiWidebandVersion;
    stdPayload.Valid = (heat.closedLoop && lambdaValid) ? 0x01U : 0x00U;
    stdPayload.Lambda = lambdaValid
                            ? static_cast<uint16_t>(constrain(lambda * 10000.0f, 0.0f, 65535.0f))
                            : 0U;
    stdPayload.TemperatureC =
        static_cast<int16_t>(constrain(samp.sensorTempC, -32768.0f, 32767.0f));
    stdPayload.Reserved = 0U;

    uint8_t raw[8] = {0};
    memcpy(raw, &stdPayload, sizeof(stdPayload));
    TransmitTwaiExt(baseAddress + 0U, raw, sizeof(stdPayload));
  }

  {
    DiagData diagPayload{};
    diagPayload.Esr = static_cast<uint16_t>(
        constrain((samp.sensorEsrOhm > 0.0f) ? samp.sensorEsrOhm : 0.0f, 0.0f, 65535.0f));
    diagPayload.NernstDc =
        static_cast<uint16_t>(constrain(nernstDc * 1000.0f, 0.0f, 65535.0f));
    diagPayload.PumpDuty = static_cast<uint8_t>(constrain(pumpDuty * 255.0f, 0.0f, 255.0f));
    diagPayload.status = static_cast<uint8_t>(GetCurrentStatus(ch));
    diagPayload.HeaterDuty =
        static_cast<uint8_t>(constrain(heat.heaterDuty * 255.0f, 0.0f, 255.0f));
    diagPayload.Reserved = 0U;

    uint8_t raw[8] = {0};
    memcpy(raw, &diagPayload, sizeof(diagPayload));
    TransmitTwaiExt(baseAddress + 1U, raw, sizeof(diagPayload));
  }
}

void SendCanForChannel(uint8_t ch) {
  SendRusefiFormat(ch);
}

void InitCan(gpio_num_t txPin, gpio_num_t rxPin, twai_timing_config_t timing) {
  if (g_twaiStarted) {
    return;
  }

  (void)GetConfiguration();

  twai_general_config_t g_config =
      TWAI_GENERAL_CONFIG_DEFAULT(txPin, rxPin, TWAI_MODE_NORMAL);
  g_config.tx_queue_len = 16;
  g_config.rx_queue_len = 16;

  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g_config, &timing, &f_config) == ESP_OK &&
      twai_start() == ESP_OK) {
    g_twaiStarted = true;
    xTaskCreate(CanTxTask, "can_tx", 3072, nullptr, 2, nullptr);
    xTaskCreate(CanRxTask, "can_rx", 3072, nullptr, 2, nullptr);
  }
}

}  // namespace wbo
