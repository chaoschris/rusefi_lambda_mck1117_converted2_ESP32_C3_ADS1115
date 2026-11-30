#pragma once

#include <cstdint>

namespace wbo {

enum class Status : uint8_t {
  Boot = 0,
  Preheat = 1,
  Warmup = 2,
  RunningOpenLoop = 3,
  RunningClosedLoop = 4,
  SensorDidntHeat = 5,
  SensorOverheat = 6,
  SensorUnderheat = 7,
  AdsCommError = 8,
};

void SetStatus(int ch, Status fault);
bool HasFault();
Status GetCurrentStatus(int ch);

}  // namespace wbo

using wbo::SetStatus;
using wbo::HasFault;
using wbo::GetCurrentStatus;
