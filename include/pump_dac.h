#pragma once

#include <cstdint>

namespace wbo {

void InitPumpDac();
void SetPumpCurrentTarget(int ch, int32_t microamperes);
float GetPumpOutputDuty(int ch);
float GetPumpCurrent(int ch);

}  // namespace wbo

using wbo::InitPumpDac;
using wbo::SetPumpCurrentTarget;
using wbo::GetPumpOutputDuty;
using wbo::GetPumpCurrent;
