#pragma once

#include "configuration.h"
#if HAS_SCREEN || defined(MESHTASTIC_INCLUDE_NICHE_GRAPHICS)
#include "MessageStore.h"
#endif
#include "mesh/generated/meshtastic/mesh.pb.h"
#include <cstddef>
#include <cstdint>

namespace QzssDcr
{
inline constexpr uint8_t MAX_DECODED_QZSS_MESSAGES = 16;

inline constexpr size_t DCR_CHAT_CAPACITY =
#if HAS_SCREEN || defined(MESHTASTIC_INCLUDE_NICHE_GRAPHICS)
    MAX_MESSAGE_SIZE;
#else
    meshtastic_Constants_DATA_PAYLOAD_LEN;
#endif
static_assert(DCR_CHAT_CAPACITY <= meshtastic_Constants_DATA_PAYLOAD_LEN);

struct DecodedQzssMessages {
    char text[MAX_DECODED_QZSS_MESSAGES][meshtastic_Constants_DATA_PAYLOAD_LEN];
    uint16_t length[MAX_DECODED_QZSS_MESSAGES];
    uint8_t count;
    uint8_t tailReserve;
};

bool formatReport(const uint8_t *frame, uint8_t messageType, uint64_t reportId, DecodedQzssMessages &messages);
bool isDcxNullMessage(const uint8_t *frame);
} // namespace QzssDcr
