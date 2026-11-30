#pragma once

#include <driver/twai.h>
#include <cstdint>

namespace wbo {

#ifndef CAN_TX_PIN
#define CAN_TX_PIN GPIO_NUM_4
#endif

#ifndef CAN_RX_PIN
#define CAN_RX_PIN GPIO_NUM_5
#endif

enum class HeaterAllow : uint8_t {
  Unknown = 0,
  Allowed = 1,
  Disabled = 2,
};

struct WboCanConfig {
  uint8_t CanIndexOffset = 0;
};

struct CanDiagSnapshot {
  uint8_t canIndexOffset;
  HeaterAllow heaterAllow;
  float remoteBatteryVoltage;
  bool twaiStarted;
};

const WboCanConfig* GetConfiguration();
WboCanConfig& GetConfigurationMutable();
bool SetConfiguration();

void InitCan(gpio_num_t txPin = static_cast<gpio_num_t>(CAN_TX_PIN),
             gpio_num_t rxPin = static_cast<gpio_num_t>(CAN_RX_PIN),
             twai_timing_config_t timing = TWAI_TIMING_CONFIG_500KBITS());

HeaterAllow GetHeaterAllowed();
float GetRemoteBatteryVoltage();
CanDiagSnapshot GetCanDiagSnapshot();
void SendRusefiFormat(uint8_t ch);
void SendCanForChannel(uint8_t ch);

}  // namespace wbo

using wbo::HeaterAllow;
using wbo::WboCanConfig;
using wbo::CanDiagSnapshot;
using wbo::GetConfiguration;
using wbo::GetConfigurationMutable;
using wbo::SetConfiguration;
using wbo::InitCan;
using wbo::GetHeaterAllowed;
using wbo::GetRemoteBatteryVoltage;
using wbo::GetCanDiagSnapshot;
using wbo::SendRusefiFormat;
using wbo::SendCanForChannel;
