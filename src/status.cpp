#include "status.h"

#include <Arduino.h>

#ifndef AFR_CHANNELS
#define AFR_CHANNELS 1
#endif

namespace wbo {

namespace {

portMUX_TYPE g_statusMux = portMUX_INITIALIZER_UNLOCKED;
Status g_currentStatus[AFR_CHANNELS] = {};

}  // namespace

void SetStatus(int ch, Status fault) {
  int idx = (ch >= 0 && ch < AFR_CHANNELS) ? ch : 0;
  portENTER_CRITICAL(&g_statusMux);
  g_currentStatus[idx] = fault;
  portEXIT_CRITICAL(&g_statusMux);
}

Status GetCurrentStatus(int ch) {
  int idx = (ch >= 0 && ch < AFR_CHANNELS) ? ch : 0;
  portENTER_CRITICAL(&g_statusMux);
  Status s = g_currentStatus[idx];
  portEXIT_CRITICAL(&g_statusMux);
  return s;
}

bool HasFault() {
  bool fault = false;
  for (int ch = 0; ch < AFR_CHANNELS; ++ch) {
    fault |= (GetCurrentStatus(ch) >= Status::SensorDidntHeat);
  }
  return fault;
}

}  // namespace wbo
