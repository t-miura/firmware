#pragma once

#include "MessageStore.h"
#include "graphics/QzssChatDisplay.h"
#include <string>
#include <vector>

namespace graphics
{
struct StoredChatDisplayMessage {
    StoredMessage message;
#if defined(HAS_QZSS_DCR)
    std::vector<std::string> parts;
    std::string merged;
#endif

    const char *text() const
    {
#if defined(HAS_QZSS_DCR)
        if (!parts.empty())
            return merged.c_str();
#endif
        return MessageStore::getText(message);
    }
};

inline bool isQzssDisplayChannel(uint8_t index)
{
#if defined(HAS_QZSS_DCR)
    return QzssDcr::isDisplayChannel(index);
#else
    (void)index;
    return false;
#endif
}

#if defined(HAS_QZSS_DCR)
inline bool isQzssStoredMessage(const StoredMessage &message)
{
    return message.type == MessageType::BROADCAST && isQzssDisplayChannel(message.channelIndex);
}
#endif

inline void appendStoredChatDisplayMessage(std::vector<StoredChatDisplayMessage> &display, const StoredMessage &message)
{
    StoredChatDisplayMessage item{};
    item.message = message;
#if defined(HAS_QZSS_DCR)
    if (isQzssStoredMessage(message)) {
        const std::string_view raw = MessageStore::getText(message);
        QzssDisplayPart part;
        if (parseQzssDisplayPart(raw, part)) {
            for (auto previous = display.rbegin(); previous != display.rend(); ++previous) {
                if (previous->parts.empty() || previous->message.sender != message.sender ||
                    previous->message.channelIndex != message.channelIndex)
                    continue;
                if (mergeQzssDisplayPart(previous->parts, raw, previous->merged))
                    return;
            }
            mergeQzssDisplayPart(item.parts, raw, item.merged);
        }
    }
#endif
    display.push_back(std::move(item));
}

inline std::vector<StoredChatDisplayMessage> displayedChannelMessages(uint8_t channel)
{
    std::vector<StoredChatDisplayMessage> display;
    for (const StoredMessage &message : messageStore.getLiveMessages()) {
        if (message.type == MessageType::BROADCAST && message.channelIndex == channel)
            appendStoredChatDisplayMessage(display, message);
    }
    return display;
}

inline std::string storedMessageDisplayText(const StoredMessage &message)
{
#if defined(HAS_QZSS_DCR)
    if (isQzssStoredMessage(message)) {
        const std::string_view raw = MessageStore::getText(message);
        QzssDisplayPart part;
        if (parseQzssDisplayPart(raw, part)) {
            const auto display = displayedChannelMessages(message.channelIndex);
            for (auto item = display.rbegin(); item != display.rend(); ++item) {
                if (item->message.sender != message.sender || item->parts.size() != part.total)
                    continue;
                QzssDisplayPart candidate;
                if (parseQzssDisplayPart(item->parts[part.number - 1], candidate) && candidate.id == part.id &&
                    candidate.header == part.header && candidate.body == part.body)
                    return formatQzssDisplayMessage(item->text());
            }
        }
    }
#endif
    return formatQzssDisplayMessage(MessageStore::getText(message));
}
} // namespace graphics
