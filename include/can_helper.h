#pragma once

#include <driver/twai.h>
#include <cstddef>
#include <cstdint>

namespace wbo {

class CanTxMessage {
 public:
  explicit CanTxMessage(uint32_t eid, uint8_t dlc = 8, bool isExtended = false);
  ~CanTxMessage();

  CanTxMessage(const CanTxMessage&) = delete;
  CanTxMessage& operator=(const CanTxMessage&) = delete;

  uint8_t& operator[](size_t index);
  const uint8_t& operator[](size_t index) const;

 protected:
  twai_message_t m_msg{};
};

template <typename TData>
class CanTxTyped final : public CanTxMessage {
  static_assert(sizeof(TData) <= sizeof(m_msg.data),
                "CAN payload struct exceeds 8 bytes");

 public:
  explicit CanTxTyped(uint32_t eid, bool isExtended = true)
      : CanTxMessage(eid, static_cast<uint8_t>(sizeof(TData)), isExtended) {}

  TData* operator->() { return reinterpret_cast<TData*>(m_msg.data); }
  const TData* operator->() const {
    return reinterpret_cast<const TData*>(m_msg.data);
  }

  TData& get() { return *reinterpret_cast<TData*>(m_msg.data); }
  const TData& get() const { return *reinterpret_cast<const TData*>(m_msg.data); }
};

}  // namespace wbo

using wbo::CanTxMessage;
using wbo::CanTxTyped;
