#include "can_helper.h"

#include <Arduino.h>
#include <cstring>

namespace wbo {

CanTxMessage::CanTxMessage(uint32_t eid, uint8_t dlc, bool isExtended) {
  memset(&m_msg, 0, sizeof(m_msg));
  m_msg.identifier = eid;
  m_msg.extd = isExtended ? 1 : 0;
  m_msg.rtr = 0;
  m_msg.data_length_code = (dlc > 8) ? 8 : dlc;
}

CanTxMessage::~CanTxMessage() {
  twai_transmit(&m_msg, pdMS_TO_TICKS(100));
}

uint8_t& CanTxMessage::operator[](size_t index) {
  return m_msg.data[index];
}

const uint8_t& CanTxMessage::operator[](size_t index) const {
  return m_msg.data[index];
}

}  // namespace wbo
