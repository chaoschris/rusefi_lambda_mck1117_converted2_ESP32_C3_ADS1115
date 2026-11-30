#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_ADS1X15.h>
#include <algorithm>
#include <cmath>

#include "status.h"
#include "can_helper.h"
#include "can.h"
#include "pump_dac.h"

#ifndef I2C_SDA_PIN
#define I2C_SDA_PIN GPIO_NUM_6
#endif

#ifndef I2C_SCL_PIN
#define I2C_SCL_PIN GPIO_NUM_7
#endif

#ifndef ADS1115_ADDR
#define ADS1115_ADDR 0x48
#endif

#ifndef HEATER_PWM_PIN
#define HEATER_PWM_PIN GPIO_NUM_8
#endif

#ifndef STATUS_LED_PIN
#define STATUS_LED_PIN GPIO_NUM_2
#endif

#ifndef HEATER_CONTROL_PERIOD_MS
#define HEATER_CONTROL_PERIOD_MS 100
#endif

#ifndef PUMP_CONTROL_PERIOD_MS
#define PUMP_CONTROL_PERIOD_MS 20
#endif

#ifndef SERIAL_DIAG_PERIOD_MS
#define SERIAL_DIAG_PERIOD_MS 250
#endif

// LSU 4.9 Nominalwerte
#ifndef NERNST_TARGET
#define NERNST_TARGET 0.45f
#endif

#ifndef LSU49_TARGET_TEMP_C
#define LSU49_TARGET_TEMP_C 780.0f
#endif

#ifndef LSU49_TARGET_ESR_OHM
#define LSU49_TARGET_ESR_OHM 300.0f
#endif

// Spannungsteiler- und Shunt-Konfiguration (an reale Hardware anpassen)
#ifndef UA_DIVIDER_SCALE
#define UA_DIVIDER_SCALE 1.0f
#endif

#ifndef UB_DIVIDER_SCALE
#define UB_DIVIDER_SCALE 5.7f
#endif

#ifndef UR_SHUNT_OHM
#define UR_SHUNT_OHM 61.9f
#endif

#ifndef UR_AMP_GAIN
#define UR_AMP_GAIN 1.0f
#endif

#ifndef VM_REF_VOLTS
#define VM_REF_VOLTS 1.65f
#endif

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

namespace {

struct Lsu49Point {
  float ipMa;
  float lambda;
};

constexpr Lsu49Point kLsu49Curve[] = {
    {-1.95f, 0.70f}, {-1.24f, 0.75f}, {-0.93f, 0.80f}, {-0.52f, 0.85f},
    {-0.24f, 0.90f}, {-0.10f, 0.95f}, { 0.00f, 1.00f}, { 0.14f, 1.05f},
    { 0.30f, 1.10f}, { 0.62f, 1.20f}, { 0.95f, 1.30f}, { 1.28f, 1.40f},
    { 1.55f, 1.50f}, { 1.80f, 1.60f}, { 2.02f, 1.70f},
};

float InterpolateLsu49Lambda(float ipMa) {
  constexpr size_t kCount = sizeof(kLsu49Curve) / sizeof(kLsu49Curve[0]);
  if (ipMa <= kLsu49Curve[0].ipMa) {
    return kLsu49Curve[0].lambda;
  }
  for (size_t i = 0; i + 1 < kCount; ++i) {
    const auto& p0 = kLsu49Curve[i];
    const auto& p1 = kLsu49Curve[i + 1];
    if (ipMa <= p1.ipMa) {
      float span = p1.ipMa - p0.ipMa;
      if (fabsf(span) < 1e-6f) {
        return p0.lambda;
      }
      float t = (ipMa - p0.ipMa) / span;
      return p0.lambda + t * (p1.lambda - p0.lambda);
    }
  }
  return kLsu49Curve[kCount - 1].lambda;
}

struct Lsu49TempPoint {
  float esrOhm;
  float tempC;
};

constexpr Lsu49TempPoint kLsu49TempCurve[] = {
    {1030.0f,  80.0f}, {888.0f, 150.0f}, {840.0f, 200.0f}, {806.0f, 250.0f},
    { 780.0f, 300.0f}, {761.0f, 350.0f}, {744.0f, 400.0f}, {729.0f, 450.0f},
    { 703.0f, 550.0f}, {686.0f, 650.0f}, {300.0f, 780.0f}, {260.0f, 830.0f},
    { 220.0f, 880.0f},
};

float InterpolateLsu49TempC(float esrOhm) {
  constexpr size_t kCount = sizeof(kLsu49TempCurve) / sizeof(kLsu49TempCurve[0]);
  if (esrOhm >= kLsu49TempCurve[0].esrOhm) {
    return kLsu49TempCurve[0].tempC;
  }
  for (size_t i = 0; i + 1 < kCount; ++i) {
    const auto& p0 = kLsu49TempCurve[i];
    const auto& p1 = kLsu49TempCurve[i + 1];
    if (esrOhm >= p1.esrOhm) {
      float span = p0.esrOhm - p1.esrOhm;
      if (fabsf(span) < 1e-6f) {
        return p0.tempC;
      }
      float t = (p0.esrOhm - esrOhm) / span;
      return p0.tempC + t * (p1.tempC - p0.tempC);
    }
  }
  return kLsu49TempCurve[kCount - 1].tempC;
}

struct PiController {
  float kp = 0.0f;
  float ki = 0.0f;
  float integral = 0.0f;
  float outMin = 0.0f;
  float outMax = 1.0f;
  float integralMin = -1.0f;
  float integralMax = 1.0f;
  float deadband = 0.0f;

  void Reset(float initialIntegral = 0.0f) {
    integral = constrain(initialIntegral, integralMin, integralMax);
  }

  float Update(float setpoint, float measurement, float dtSec, bool enableIntegral) {
    float error = setpoint - measurement;
    float pTerm = kp * error;

    if (enableIntegral && dtSec > 0.0f && fabsf(error) > deadband) {
      integral += ki * error * dtSec;
      integral = constrain(integral, integralMin, integralMax);
    } else if (!enableIntegral) {
      integral *= 0.9f;
    }

    return constrain(pTerm + integral, outMin, outMax);
  }
};

class Ads1115Sampler {
 public:
  bool Begin(TwoWire& wire = Wire, uint8_t addr = ADS1115_ADDR) {
    if (!m_ads.begin(addr, &wire)) {
      return false;
    }
    m_ads.setGain(GAIN_TWO);
    m_ads.setDataRate(RATE_ADS1115_860SPS);
    m_ready = true;
    return true;
  }

  void SampleStep() {
    if (!m_ready) {
      return;
    }

    int16_t rawA0 = m_ads.readADC_SingleEnded(0);
    float vA0 = m_ads.computeVolts(rawA0) * UA_DIVIDER_SCALE;

    int16_t rawA1 = m_ads.readADC_SingleEnded(1);
    float vA1 = m_ads.computeVolts(rawA1);

    int16_t rawA2 = m_ads.readADC_SingleEnded(2);
    float vA2 = m_ads.computeVolts(rawA2) * UB_DIVIDER_SCALE;

    m_nernstDc = vA0;

    float denomOhmAmp = std::max(UR_SHUNT_OHM * UR_AMP_GAIN, 0.1f);
    m_pumpNominalCurrentMa = ((vA1 - VM_REF_VOLTS) / denomOhmAmp) * 1000.0f;
    m_lambda = InterpolateLsu49Lambda(m_pumpNominalCurrentMa);

    m_batteryVoltage = constrain(vA2, 0.0f, 24.0f);
    float deltaNernst = fabsf(m_nernstDc - NERNST_TARGET);
    float esrEst = LSU49_TARGET_ESR_OHM + (deltaNernst * 250.0f);
    m_sensorEsrOhm = constrain(esrEst, 50.0f, 1500.0f);
    m_sensorTempC = InterpolateLsu49TempC(m_sensorEsrOhm);
  }

  SampleSnapshot GetSnapshot() const {
    return SampleSnapshot{
        m_nernstDc,
        m_pumpNominalCurrentMa,
        m_lambda,
        m_sensorTempC,
        m_sensorEsrOhm,
    };
  }

  float GetNernstDc() const { return m_nernstDc; }
  float GetSensorTemperature() const { return m_sensorTempC; }
  float GetInternalHeaterVoltage() const { return m_batteryVoltage; }

 private:
  Adafruit_ADS1115 m_ads;
  bool m_ready = false;
  float m_nernstDc = 0.0f;
  float m_pumpNominalCurrentMa = 0.0f;
  float m_lambda = 1.0f;
  float m_sensorTempC = 25.0f;
  float m_sensorEsrOhm = 1000.0f;
  float m_batteryVoltage = 12.6f;
};

class Esp32HeaterController {
 public:
  void Init(gpio_num_t pwmPin = static_cast<gpio_num_t>(HEATER_PWM_PIN),
            uint32_t freqHz = 200,
            uint8_t resBits = 8,
            uint8_t ledcChannel = 0) {
    m_pwmPin = pwmPin;
    m_resBits = resBits;
    m_ledcChannel = ledcChannel;

    ledcSetup(m_ledcChannel, freqHz, m_resBits);
    ledcAttachPin(static_cast<uint8_t>(m_pwmPin), m_ledcChannel);

    m_tempPi.kp = 0.035f;
    m_tempPi.ki = 0.012f;
    m_tempPi.outMin = 0.0f;
    m_tempPi.outMax = 12.0f;
    m_tempPi.integralMin = 5.5f;
    m_tempPi.integralMax = 9.5f;
    m_tempPi.deadband = 1.5f;

    ResetTimers();
    m_effVoltage = 0.0f;
    m_tempPi.Reset(7.5f);
    SetDuty(0.0f);
  }

  void UpdateStep(const Ads1115Sampler& sampler, HeaterAllow allow, float dtSec) {
    float vbatt = (allow == HeaterAllow::Unknown) ? sampler.GetInternalHeaterVoltage()
                                                  : GetRemoteBatteryVoltage();
    float tempC = sampler.GetSensorTemperature();
    uint32_t nowMs = millis();

    if (m_latchedFault != Status::Boot) {
      m_closedLoop = false;
      m_effVoltage = 0.0f;
      SetDuty(0.0f);
      SetStatus(0, m_latchedFault);
      return;
    }

    if (allow == HeaterAllow::Disabled || vbatt < 10.5f) {
      m_closedLoop = false;
      m_effVoltage = 0.0f;
      m_tempPi.Reset(7.5f);
      ResetTimers();
      SetDuty(0.0f);
      SetStatus(0, Status::Preheat);
      return;
    }

    if (tempC > 930.0f) {
      m_closedLoop = false;
      m_effVoltage = 0.0f;
      m_tempPi.Reset(5.5f);
      ResetTimers();
      SetDuty(0.0f);
      m_latchedFault = Status::SensorOverheat;
      SetStatus(0, Status::SensorOverheat);
      return;
    }

    if (!m_closedLoop) {
      if (m_warmupStartMs == 0) {
        m_warmupStartMs = nowMs;
        m_warmupStartTempC = tempC;
      }

      constexpr uint32_t kDidntHeatTimeoutMs = 25000;
      if ((nowMs - m_warmupStartMs) >= kDidntHeatTimeoutMs &&
          (tempC - m_warmupStartTempC) < 80.0f &&
          tempC < (m_targetTempC - 60.0f)) {
        m_effVoltage = 0.0f;
        SetDuty(0.0f);
        m_latchedFault = Status::SensorDidntHeat;
        SetStatus(0, Status::SensorDidntHeat);
        return;
      }

      if (tempC < (m_targetTempC - 30.0f)) {
        constexpr float kTargetWarmupV = 7.0f;
        float maxStepV = 2.5f * std::max(dtSec, 0.001f);
        if (m_effVoltage < kTargetWarmupV) {
          m_effVoltage = std::min(m_effVoltage + maxStepV, kTargetWarmupV);
        } else {
          m_effVoltage = kTargetWarmupV;
        }

        float ratio = constrain(m_effVoltage / std::max(vbatt, 1.0f), 0.0f, 1.0f);
        SetDuty(ratio * ratio);
        SetStatus(0, Status::Warmup);
        return;
      }

      m_closedLoop = true;
      m_underheatStartMs = 0;
    }

    m_effVoltage = m_tempPi.Update(m_targetTempC, tempC, dtSec, true);
    float ratio = constrain(m_effVoltage / std::max(vbatt, 1.0f), 0.0f, 1.0f);
    SetDuty(ratio * ratio);

    constexpr float kUnderheatDeltaC = 55.0f;
    constexpr uint32_t kUnderheatDurationMs = 3000;

    if (tempC < (m_targetTempC - kUnderheatDeltaC)) {
      if (m_underheatStartMs == 0) {
        m_underheatStartMs = nowMs;
      }
      if ((nowMs - m_underheatStartMs) >= kUnderheatDurationMs) {
        SetStatus(0, Status::SensorUnderheat);
        return;
      }
    } else {
      m_underheatStartMs = 0;
    }

    SetStatus(0, Status::RunningClosedLoop);
  }

   void SetDuty(float duty) {
    m_duty = constrain(duty, 0.0f, 1.0f);
    uint32_t maxVal = (1U << m_resBits) - 1U;
    uint32_t raw = static_cast<uint32_t>(m_duty * maxVal);
    ledcWrite(m_ledcChannel, raw);
  }

  HeaterSnapshot GetSnapshot() const {
    return HeaterSnapshot{m_closedLoop, m_duty};
  }

  bool IsRunningClosedLoop() const { return m_closedLoop; }
  float GetTargetTemp() const { return m_targetTempC; }

 private:
  void ResetTimers() {
    m_warmupStartMs = 0;
    m_underheatStartMs = 0;
    m_warmupStartTempC = 0.0f;
  }

  gpio_num_t m_pwmPin = static_cast<gpio_num_t>(HEATER_PWM_PIN);
  uint8_t m_resBits = 8;
  uint8_t m_ledcChannel = 0;
  float m_targetTempC = LSU49_TARGET_TEMP_C;
  float m_effVoltage = 0.0f;
  float m_duty = 0.0f;
  bool m_closedLoop = false;
  PiController m_tempPi{};

  uint32_t m_warmupStartMs = 0;
  float m_warmupStartTempC = 0.0f;
  uint32_t m_underheatStartMs = 0;
  Status m_latchedFault = Status::Boot;
};

Ads1115Sampler g_sampler;
Esp32HeaterController g_heater;
float g_pumpGainAdjust = 1.0f;

const char* StatusToString(Status st) {
  switch (st) {
    case Status::Boot:              return "BOOT";
    case Status::Preheat:           return "PREHEAT";
    case Status::Warmup:            return "WARMUP";
    case Status::RunningOpenLoop:   return "OPEN_LOOP";
    case Status::RunningClosedLoop: return "CLOSED_LOOP";
    case Status::SensorDidntHeat:   return "FAULT_NO_HEAT";
    case Status::SensorOverheat:    return "FAULT_OVERHEAT";
    case Status::SensorUnderheat:   return "FAULT_UNDERHEAT";
    case Status::AdsCommError:      return "FAULT_ADS_I2C";
    default:                        return "UNKNOWN";
  }
}

const char* HeaterAllowToString(HeaterAllow allow) {
  switch (allow) {
    case HeaterAllow::Allowed:  return "ALLOWED";
    case HeaterAllow::Disabled: return "DISABLED";
    case HeaterAllow::Unknown:
    default:                    return "UNKNOWN";
  }
}

void HeaterAndSamplingTask(void* /*param*/) {
  TickType_t lastWake = xTaskGetTickCount();
  constexpr float kDtSec = static_cast<float>(HEATER_CONTROL_PERIOD_MS) / 1000.0f;

  for (;;) {
    g_sampler.SampleStep();
    g_heater.UpdateStep(g_sampler, GetHeaterAllowed(), kDtSec);
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(HEATER_CONTROL_PERIOD_MS));
  }
}

void PumpTask(void* /*param*/) {
  PiController pumpPi{};
  pumpPi.kp = 18000.0f;
  pumpPi.ki = 45000.0f;
  pumpPi.outMin = -15000.0f;
  pumpPi.outMax = 15000.0f;
  pumpPi.integralMin = -8000.0f;
  pumpPi.integralMax = 8000.0f;
  pumpPi.deadband = 0.002f;

  TickType_t lastWake = xTaskGetTickCount();
  constexpr float kDtSec = static_cast<float>(PUMP_CONTROL_PERIOD_MS) / 1000.0f;

  for (;;) {
    bool active = g_heater.IsRunningClosedLoop() ||
                  (g_sampler.GetSensorTemperature() >= (g_heater.GetTargetTemp() - 30.0f));

    if (active) {
      float rawCmdUa = pumpPi.Update(NERNST_TARGET, g_sampler.GetNernstDc(), kDtSec, true);
      float scaledUa = rawCmdUa * constrain(g_pumpGainAdjust, 0.0f, 1.0f);
      int32_t targetUa = static_cast<int32_t>(constrain(scaledUa, -15000.0f, 15000.0f));
      SetPumpCurrentTarget(0, targetUa);
    } else {
      pumpPi.Reset(0.0f);
      SetPumpCurrentTarget(0, 0);
    }

    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(PUMP_CONTROL_PERIOD_MS));
  }
}

void StatusLedTask(void* /*param*/) {
  pinMode(STATUS_LED_PIN, OUTPUT);
  for (;;) {
    Status st = GetCurrentStatus(0);

    if (HasFault()) {
      digitalWrite(STATUS_LED_PIN, HIGH);
      vTaskDelay(pdMS_TO_TICKS(100));
      digitalWrite(STATUS_LED_PIN, LOW);
      vTaskDelay(pdMS_TO_TICKS(100));
    } else if (st == Status::RunningClosedLoop) {
      digitalWrite(STATUS_LED_PIN, HIGH);
      vTaskDelay(pdMS_TO_TICKS(200));
    } else {
      digitalWrite(STATUS_LED_PIN, HIGH);
      vTaskDelay(pdMS_TO_TICKS(500));
      digitalWrite(STATUS_LED_PIN, LOW);
      vTaskDelay(pdMS_TO_TICKS(500));
    }
  }
}

void SerialDiagTask(void* /*param*/) {
  TickType_t lastWake = xTaskGetTickCount();

  for (;;) {
    SampleSnapshot samp = g_sampler.GetSnapshot();
    HeaterSnapshot heat = g_heater.GetSnapshot();
    CanDiagSnapshot canSnap = GetCanDiagSnapshot();
    Status st = GetCurrentStatus(0);

    Serial.printf(
        "[WBO] St:%s(flt:%d) | Lam:%.4f | UA:%.3fV | Ip:%.2fmA (dac:%.2fmA) | "
        "ESR:%.1fOhm | T:%.1fC | Heat:%s(%.0f%%) | "
        "CAN:%s(idx:%u,allow:%s,vbatt:%.1fV)\n",
        StatusToString(st),
        HasFault() ? 1 : 0,
        samp.lambda,
        samp.nernstDc,
        samp.pumpNominalCurrentMa,
        GetPumpCurrent(0) * 1000.0f,
        samp.sensorEsrOhm,
        samp.sensorTempC,
        heat.closedLoop ? "CL" : "OL",
        heat.heaterDuty * 100.0f,
        canSnap.twaiStarted ? "OK" : "ERR",
        canSnap.canIndexOffset,
        HeaterAllowToString(canSnap.heaterAllow),
        canSnap.remoteBatteryVoltage);

    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(SERIAL_DIAG_PERIOD_MS));
  }
}

}  // namespace

SampleSnapshot GetSampleSnapshot(int /*ch*/) {
  return g_sampler.GetSnapshot();
}

HeaterSnapshot GetHeaterSnapshot(int /*ch*/) {
  return g_heater.GetSnapshot();
}

void SetPumpGainAdjust(float ratio) {
  g_pumpGainAdjust = constrain(ratio, 0.0f, 1.0f);
}

}  // namespace wbo

void setup() {
  Serial.begin(115200);

  wbo::SetStatus(0, wbo::Status::Boot);

  Wire.begin(static_cast<int>(I2C_SDA_PIN), static_cast<int>(I2C_SCL_PIN), 400000);
  if (!wbo::g_sampler.Begin(Wire, ADS1115_ADDR)) {
    wbo::SetStatus(0, wbo::Status::AdsCommError);
  }

wbo::InitPumpDac();
  wbo::g_heater.Init(static_cast<gpio_num_t>(HEATER_PWM_PIN), 200, 8, 0);
  wbo::InitCan(static_cast<gpio_num_t>(CAN_TX_PIN),
               static_cast<gpio_num_t>(CAN_RX_PIN),
               TWAI_TIMING_CONFIG_500KBITS());

  xTaskCreate(wbo::HeaterAndSamplingTask, "heater_samp", 4096, nullptr, 3, nullptr);
  xTaskCreate(wbo::PumpTask, "pump_ctrl", 3072, nullptr, 4, nullptr);
  xTaskCreate(wbo::StatusLedTask, "status_led", 2048, nullptr, 1, nullptr);
  xTaskCreate(wbo::SerialDiagTask, "serial_diag", 3072, nullptr, 1, nullptr);
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000));
}
