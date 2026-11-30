#include "pump_dac.h"

#include <Arduino.h>

#ifndef AFR_CHANNELS
#define AFR_CHANNELS 1
#endif

#ifndef VCC_VOLTS
#define VCC_VOLTS 3.3f
#endif

#ifndef HALF_VCC
#define HALF_VCC (VCC_VOLTS * 0.5f)
#endif

#ifndef PUMP_DAC_PWM_PIN_0
#define PUMP_DAC_PWM_PIN_0 GPIO_NUM_9
#endif

namespace wbo {

namespace {

constexpr uint32_t kPumpPwmFreqHz = 50000;
constexpr uint8_t kPumpPwmResBits = 10;
constexpr uint8_t kPumpPwmBaseChannel = 1;  // Kanal 0 bleibt für den Heizer reserviert

struct PumpDacState {
  int32_t curIpump = 0;
  float lastDuty = 0.0f;
};

PumpDacState g_pumpDacState[AFR_CHANNELS];

uint8_t GetPumpDacPin(int ch) {
  static constexpr uint8_t kPumpPins[AFR_CHANNELS] = {
      static_cast<uint8_t>(PUMP_DAC_PWM_PIN_0),
  };
  int idx = (ch >= 0 && ch < AFR_CHANNELS) ? ch : 0;
  return kPumpPins[idx];
}
                          
  uint8_t GetPumpPwmChannel(int ch) {
  int idx = (ch >= 0 && ch < AFR_CHANNELS) ? ch : 0;
  return static_cast<uint8_t>(kPumpPwmBaseChannel + idx);
}                        
                          
void SetPumpVoltage(int ch, float volts) {
  int idx = (ch >= 0 && ch < AFR_CHANNELS) ? ch : 0;
  float duty = constrain(volts / VCC_VOLTS, 0.0f, 1.0f);
  uint32_t maxDuty = (1U << kPumpPwmResBits) - 1U;
  uint32_t rawDuty = static_cast<uint32_t>(duty * maxDuty);

  ledcWrite(GetPumpPwmChannel(idx), rawDuty);
  g_pumpDacState[idx].lastDuty = duty;
}

}  // namespace

void InitPumpDac() {
  for (int ch = 0; ch < AFR_CHANNELS; ++ch) {
    uint8_t pwmCh = GetPumpPwmChannel(ch);
    ledcSetup(pwmCh, kPumpPwmFreqHz, kPumpPwmResBits);
    ledcAttachPin(GetPumpDacPin(ch), pwmCh);
    SetPumpCurrentTarget(ch, 0);
  }
}

void SetPumpCurrentTarget(int ch, int32_t microamperes) {
  int idx = (ch >= 0 && ch < AFR_CHANNELS) ? ch : 0;
  g_pumpDacState[idx].curIpump = microamperes;

  float volts = (-0.000321162f * static_cast<float>(microamperes)) + HALF_VCC;
  SetPumpVoltage(idx, volts);
}

float GetPumpOutputDuty(int ch) {
  int idx = (ch >= 0 && ch < AFR_CHANNELS) ? ch : 0;
  return g_pumpDacState[idx].lastDuty;
}

float GetPumpCurrent(int ch) {
  int idx = (ch >= 0 && ch < AFR_CHANNELS) ? ch : 0;
  return static_cast<float>(g_pumpDacState[idx].curIpump) / 1000.0f;
}

}  // namespace wbo
