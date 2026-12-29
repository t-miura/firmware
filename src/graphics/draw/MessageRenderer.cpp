#include "configuration.h"
#if HAS_SCREEN
#include "MessageRenderer.h"

// Core includes
#include "Channels.h"
#include "MeshService.h"
#include "MessageStore.h"
#include "NodeDB.h"
#include "UIRenderer.h"
#include "UptimeClock.h"
#include "gps/RTC.h"
#include "graphics/EmoteRenderer.h"
#include "graphics/QzssCompactDisplay.h"
#include "graphics/Screen.h"
#include "graphics/ScreenFonts.h"
#include "graphics/SharedUIDisplay.h"
#include "graphics/TFTColorRegions.h"
#include "graphics/TFTPalette.h"
#include "graphics/TimeFormatters.h"
#include "graphics/draw/NotificationRenderer.h"
#include "graphics/emotes.h"
#include "main.h"
#include "meshUtils.h"
#include "modules/CannedMessageModule.h"
#include <string>
#include <vector>

// External declarations
extern bool hasUnreadMessage;
extern std::unique_ptr<graphics::Screen> screen;

using graphics::Emote;
using graphics::emotes;
using graphics::numEmotes;

namespace graphics
{
namespace MessageRenderer
{

static std::vector<std::string> cachedLines;
static std::vector<int> cachedHeights;

struct MessageBlock {
    size_t start;
    size_t end;
    bool mine;
};

static std::vector<bool> cachedIsMine;
static std::vector<bool> cachedIsHeader;
static std::vector<AckStatus> cachedAckForLine;
static std::vector<MessageBlock> cachedMessageBlocks;
static std::vector<int> cachedLineTop;

struct MessageView {
    StoredMessage message;
    char timeLabel[16];
};

static std::vector<MessageView> filteredMessages;

struct WrappedLinesCacheEntry {
    uint64_t textHash;
    int width;
    const OLEDDisplay *display;
    const Emote *emoteSet;
    int emoteCount;
    std::vector<std::string> lines;
    std::vector<graphics::EmoteRenderer::LineMetrics> metrics;
};

static std::vector<WrappedLinesCacheEntry> wrappedLinesCache;
static std::vector<graphics::EmoteRenderer::LineMetrics> renderedLineMetrics;
static bool manualScrolling = false;
static ThreadMode currentMode = ThreadMode::ALL;
static int currentChannel = -1;
static uint32_t currentPeer = 0;

// Scroll state (file scope so we can reset on new message)
float scrollY = 0.0f;
uint32_t lastTime = 0;
uint32_t scrollStartDelay = 0;
uint32_t pauseStart = 0;
bool waitingToReset = false;
bool scrollStarted = false;
static bool didReset = false;
static constexpr int MESSAGE_BLOCK_GAP = 6;
static constexpr size_t MAX_WRAPPED_LINES_PER_MSG = 20U;

static void formatMessageTime(const StoredMessage &message, uint32_t nowSecs, uint32_t bootNow, char *timeBuf)
{
    uint32_t seconds = 0;
    bool invalidTime = true;

    if (message.timestamp > 0 && nowSecs > 0) {
        if (nowSecs >= message.timestamp) {
            seconds = nowSecs - message.timestamp;
            invalidTime = (seconds > 315360000);
        } else {
            uint32_t ahead = message.timestamp - nowSecs;
            if (ahead <= 600) {
                seconds = 0;
                invalidTime = false;
            }
        }
    } else if (message.timestamp > 0 && nowSecs == 0) {
        if (message.isBootRelative && message.timestamp <= bootNow) {
            seconds = bootNow - message.timestamp;
            invalidTime = false;
        }
    }

    if (invalidTime) {
        snprintf(timeBuf, 16, "???");
    } else if (seconds < 60) {
        snprintf(timeBuf, 16, "%us", seconds);
    } else if (seconds < 3600) {
        snprintf(timeBuf, 16, "%um", seconds / 60);
    } else if (seconds < 86400) {
        snprintf(timeBuf, 16, "%uh", seconds / 3600);
    } else {
        snprintf(timeBuf, 16, "%ud", seconds / 86400);
    }
}

static uint64_t hashMessageText(const char *text)
{
    uint64_t hash = 14695981039346656037ULL;
    if (text) {
        for (const auto *byte = reinterpret_cast<const uint8_t *>(text); *byte; ++byte) {
            hash ^= *byte;
            hash *= 1099511628211ULL;
        }
    }
    return hash;
}

static const WrappedLinesCacheEntry &getWrappedLines(OLEDDisplay *display, const char *text, int width)
{
    const uint64_t textHash = hashMessageText(text);
    auto entry = std::find_if(wrappedLinesCache.begin(), wrappedLinesCache.end(), [&](const WrappedLinesCacheEntry &cached) {
        return cached.textHash == textHash && cached.width == width && cached.display == display && cached.emoteSet == emotes &&
               cached.emoteCount == numEmotes;
    });

    if (entry != wrappedLinesCache.end()) {
        if (entry + 1 != wrappedLinesCache.end()) {
            WrappedLinesCacheEntry recentlyUsed = std::move(*entry);
            wrappedLinesCache.erase(entry);
            wrappedLinesCache.push_back(std::move(recentlyUsed));
        }
        return wrappedLinesCache.back();
    }

    constexpr size_t CACHE_LIMIT = MAX_MESSAGES_SAVED > 0 ? MAX_MESSAGES_SAVED : 1;
    if (wrappedLinesCache.size() >= CACHE_LIMIT)
        wrappedLinesCache.erase(wrappedLinesCache.begin());

    std::vector<std::string> lines = generateLines(display, "", text, width, MAX_WRAPPED_LINES_PER_MSG);
    std::vector<graphics::EmoteRenderer::LineMetrics> metrics;
    metrics.reserve(lines.size());
    for (const std::string &line : lines)
        metrics.push_back(graphics::EmoteRenderer::analyzeLine(display, line, FONT_HEIGHT_SMALL, emotes, numEmotes));

    wrappedLinesCache.push_back({textHash, width, display, emotes, numEmotes, std::move(lines), std::move(metrics)});
    return wrappedLinesCache.back();
}

void scrollUp()
{
    manualScrolling = true;
    scrollY -= 12;
    if (scrollY < 0)
        scrollY = 0;
}

void scrollDown()
{
    manualScrolling = true;

    int totalHeight = 0;
    for (int h : cachedHeights)
        totalHeight += h;

    int visibleHeight = screen->getHeight() - (FONT_HEIGHT_SMALL * 2);
    int maxScroll = totalHeight - visibleHeight;
    if (maxScroll < 0)
        maxScroll = 0;

    if (graphics::isCompactPanel(screen->getDisplayDevice()) && scrollY >= maxScroll) {
        // Compact panels: scrolling past the bottom wraps back to the top.
        scrollY = 0;
        return;
    }

    scrollY += 12;
    if (scrollY > maxScroll)
        scrollY = maxScroll;
}

void drawStringWithEmotes(OLEDDisplay *display, int x, int y, const std::string &line, const Emote *emotes, int emoteCount,
                          int cachedTallestHeight)
{
    graphics::EmoteRenderer::drawStringWithEmotes(display, x, y, line, FONT_HEIGHT_SMALL, emotes, emoteCount, 1, true,
                                                  cachedTallestHeight);
}

// Reset scroll state when new messages arrive
void resetScrollState()
{
    scrollY = 0.0f;
    scrollStarted = false;
    waitingToReset = false;
    scrollStartDelay = millis();
    lastTime = millis();
    manualScrolling = false;
    didReset = false;
}

void nudgeScroll(int8_t direction)
{
    if (direction == 0)
        return;
#if BASEUI_EINK_LAYOUT
    manualScrolling = true; // or the next e-ink redraw puts the messages back at the top
#endif

    if (cachedHeights.empty()) {
        scrollY = 0.0f;
        return;
    }

    OLEDDisplay *display = (screen != nullptr) ? screen->getDisplayDevice() : nullptr;
    const int displayHeight = display ? display->getHeight() : 64;
    const int navHeight = FONT_HEIGHT_SMALL;
    const int usableHeight = std::max(0, displayHeight - navHeight);

    int totalHeight = 0;
    for (int h : cachedHeights)
        totalHeight += h;

    if (totalHeight <= usableHeight) {
        scrollY = 0.0f;
        return;
    }

    const int scrollStop = std::max(0, totalHeight - usableHeight + cachedHeights.back());
    const int step = std::max(FONT_HEIGHT_SMALL, usableHeight / 3);

    float newScroll = scrollY + static_cast<float>(direction) * static_cast<float>(step);
    if (newScroll < 0.0f)
        newScroll = 0.0f;
    if (newScroll > scrollStop)
        newScroll = static_cast<float>(scrollStop);

    if (newScroll != scrollY) {
        scrollY = newScroll;
        waitingToReset = false;
        scrollStarted = false;
        scrollStartDelay = millis();
        lastTime = millis();
    }
}

// Fully free cached message data from heap
void clearMessageCache()
{
    std::vector<std::string>().swap(cachedLines);
    std::vector<int>().swap(cachedHeights);
    std::vector<bool>().swap(cachedIsMine);
    std::vector<bool>().swap(cachedIsHeader);
    std::vector<AckStatus>().swap(cachedAckForLine);
    std::vector<MessageBlock>().swap(cachedMessageBlocks);
    std::vector<int>().swap(cachedLineTop);
    std::vector<MessageView>().swap(filteredMessages);
    std::vector<WrappedLinesCacheEntry>().swap(wrappedLinesCache);
    std::vector<graphics::EmoteRenderer::LineMetrics>().swap(renderedLineMetrics);

    // Reset scroll so we rebuild cleanly next time we enter the screen
    resetScrollState();
}

// Registry of seen threads for manual toggle
static std::vector<int> seenChannels;
static std::vector<uint32_t> seenPeers;

// Public helper so menus / store can clear stale registries
void clearThreadRegistries()
{
    seenChannels.clear();
    seenPeers.clear();
}

// Setter so other code can switch threads
void setThreadMode(ThreadMode mode, int channel /* = -1 */, uint32_t peer /* = 0 */)
{
    currentMode = mode;
    currentChannel = channel;
    currentPeer = peer;
    didReset = false; // force reset when mode changes

    // Track channels we’ve seen
    if (mode == ThreadMode::CHANNEL && channel >= 0) {
        if (std::find(seenChannels.begin(), seenChannels.end(), channel) == seenChannels.end()) {
            seenChannels.push_back(channel);
        }
    }

    // Track DMs we’ve seen
    if (mode == ThreadMode::DIRECT && peer != 0) {
        if (std::find(seenPeers.begin(), seenPeers.end(), peer) == seenPeers.end()) {
            seenPeers.push_back(peer);
        }
    }
}

ThreadMode getThreadMode()
{
    return currentMode;
}

int getThreadChannel()
{
    return currentChannel;
}

uint32_t getThreadPeer()
{
    return currentPeer;
}

// Accessors for menuHandler
const std::vector<int> &getSeenChannels()
{
    return seenChannels;
}
const std::vector<uint32_t> &getSeenPeers()
{
    return seenPeers;
}

static int centerYForRow(int y, int size)
{
    int midY = y + (FONT_HEIGHT_SMALL / 2);
    return midY - (size / 2);
}

// Helpers for drawing status marks (thickened strokes)
static void drawCheckMark(OLEDDisplay *display, int x, int y, int size)
{
    int topY = centerYForRow(y, size);
    display->setColor(WHITE);
    display->drawLine(x, topY + size / 2, x + size / 3, topY + size);
    display->drawLine(x, topY + size / 2 + 1, x + size / 3, topY + size + 1);
    display->drawLine(x + size / 3, topY + size, x + size, topY);
    display->drawLine(x + size / 3, topY + size + 1, x + size, topY + 1);
}

static void drawXMark(OLEDDisplay *display, int x, int y, int size = 8)
{
    int topY = centerYForRow(y, size);
    display->setColor(WHITE);
    display->drawLine(x, topY, x + size, topY + size);
    display->drawLine(x, topY + 1, x + size, topY + size + 1);
    display->drawLine(x + size, topY, x, topY + size);
    display->drawLine(x + size, topY + 1, x, topY + size + 1);
}

static void drawRelayMark(OLEDDisplay *display, int x, int y, int size = 8)
{
    int r = size / 2;
    int centerY = centerYForRow(y, size) + r;
    int centerX = x + r;
    display->setColor(WHITE);
    display->drawCircle(centerX, centerY, r);
    display->drawLine(centerX, centerY - 2, centerX, centerY);
    display->setPixel(centerX, centerY + 2);
    display->drawLine(centerX - 1, centerY - 4, centerX + 1, centerY - 4);
}

#if GRAPHICS_TFT_COLORING_ENABLED
static void setDarkModeBubbleRoleColors(uint32_t themeId, bool mine)
{
    uint16_t bubbleOnColor;
    uint16_t bubbleOffColor;

    if (themeId == ThemeID::Blue) {
        bubbleOnColor = mine ? TFTPalette::Navy : TFTPalette::White;
        bubbleOffColor = mine ? TFTPalette::SkyBlue : TFTPalette::DeepBlue;
    } else {
        bubbleOnColor = mine ? TFTPalette::Black : getThemeBodyFg();
        bubbleOffColor = mine ? TFTPalette::SkyBlue : TFTPalette::DarkGray;
    }

    setTFTColorRole(TFTColorRole::ActionMenuBody, bubbleOnColor, bubbleOffColor);
}

static void registerRoundedBubbleFillRegion(int x, int y, int w, int h, int radius)
{
    if (w <= 0 || h <= 0) {
        return;
    }

    if (radius <= 0 || w < 3 || h < 3) {
        registerTFTColorRegion(TFTColorRole::ActionMenuBody, x, y, w, h);
        return;
    }

    // Keep region count low so we don't churn MAX_TFT_COLOR_REGIONS while
    // scrolling long message lists (which can flatten older bubble corners).
    int capRows = 0;
    if (radius >= 4 && h >= 5) {
        capRows = 2; // 5 regions total (2 top caps + middle + 2 bottom caps)
    } else if (radius >= 2 && h >= 3) {
        capRows = 1; // 3 regions total
    }
    if (capRows <= 0) {
        registerTFTColorRegion(TFTColorRole::ActionMenuBody, x, y, w, h);
        return;
    }

    for (int row = 0; row < capRows; ++row) {
        int inset = 0;
        if (radius >= 4) {
            inset = (row == 0) ? 2 : 1;
        } else if (radius >= 2) {
            inset = 1;
        }
        const int stripW = w - (inset * 2);
        if (stripW <= 0) {
            continue;
        }

        const int topY = y + row;
        registerTFTColorRegion(TFTColorRole::ActionMenuBody, x + inset, topY, stripW, 1);

        const int bottomY = y + h - 1 - row;
        if (bottomY != topY) {
            registerTFTColorRegion(TFTColorRole::ActionMenuBody, x + inset, bottomY, stripW, 1);
        }
    }

    const int middleY = y + capRows;
    const int middleH = h - (capRows * 2);
    if (middleH > 0) {
        registerTFTColorRegion(TFTColorRole::ActionMenuBody, x, middleY, w, middleH);
    }
}
#endif

static int getDrawnLinePixelBottom(int lineTopY, bool isHeaderLine, const graphics::EmoteRenderer::LineMetrics &metrics)
{
    if (isHeaderLine) {
        return lineTopY + (FONT_HEIGHT_SMALL - 1);
    }

    const int tallest = metrics.tallestHeight;

    const int lineHeight = std::max(FONT_HEIGHT_SMALL, tallest);
    const int iconTop = lineTopY + (lineHeight - tallest) / 2;

    return iconTop + tallest - 1;
}

static void buildMessageBlocks(const std::vector<bool> &isHeaderVec, const std::vector<bool> &isMineVec,
                               std::vector<MessageBlock> &blocks)
{
    blocks.clear();
    if (isHeaderVec.empty())
        return;

    blocks.reserve(isHeaderVec.size());

    size_t start = 0;
    bool mine = isMineVec[0];

    for (size_t i = 1; i < isHeaderVec.size(); ++i) {
        if (isHeaderVec[i]) {
            MessageBlock b;
            b.start = start;
            b.end = i - 1;
            b.mine = mine;
            blocks.push_back(b);

            start = i;
            mine = isMineVec[i];
        }
    }

    MessageBlock last;
    last.start = start;
    last.end = isHeaderVec.size() - 1;
    last.mine = mine;
    blocks.push_back(last);
}

static void calculateLineHeightsFromMetrics(const std::vector<graphics::EmoteRenderer::LineMetrics> &lineMetrics,
                                            const std::vector<bool> &isHeaderVec, std::vector<int> &rowHeights)
{
    constexpr int HEADER_UNDERLINE_GAP = 0;
    constexpr int HEADER_UNDERLINE_PIX = 1;
    constexpr int BODY_LINE_LEADING = -4;
    constexpr int EMOTE_PADDING_ABOVE = 4;
    constexpr int EMOTE_PADDING_BELOW = 3;

    rowHeights.clear();
    rowHeights.reserve(lineMetrics.size());

    for (size_t idx = 0; idx < lineMetrics.size(); ++idx) {
        const int baseHeight = FONT_HEIGHT_SMALL;
        int lineHeight = baseHeight;

        const int tallestEmote = lineMetrics[idx].tallestHeight;
        const bool hasEmote = lineMetrics[idx].hasEmote;
        const bool nextHasEmote = (idx + 1 < lineMetrics.size()) && lineMetrics[idx + 1].hasEmote;

        if (isHeaderVec[idx]) {
            lineHeight = baseHeight + HEADER_UNDERLINE_PIX + HEADER_UNDERLINE_GAP;
        } else {
            int desiredBody = baseHeight + BODY_LINE_LEADING;

            if (hasEmote) {
                int overshoot = std::max(0, tallestEmote - baseHeight);
                lineHeight = desiredBody + overshoot + EMOTE_PADDING_BELOW;
            } else {
                lineHeight = desiredBody;
                if (nextHasEmote)
                    lineHeight += EMOTE_PADDING_ABOVE;
            }

            if (idx + 1 < lineMetrics.size() && isHeaderVec[idx + 1])
                lineHeight += MESSAGE_BLOCK_GAP;
        }

        rowHeights.push_back(lineHeight);
    }
}

static void drawMessageScrollbar(OLEDDisplay *display, int visibleHeight, int totalHeight, int scrollOffset, int startY)
{
    if (totalHeight <= visibleHeight)
        return; // no scrollbar needed

    int scrollbarX = display->getWidth() - 2;
    int scrollbarHeight = visibleHeight;
    int thumbHeight = std::max(6, (scrollbarHeight * visibleHeight) / totalHeight);
    int maxScroll = std::max(1, totalHeight - visibleHeight);
    int thumbY = startY + (scrollbarHeight - thumbHeight) * scrollOffset / maxScroll;

    for (int i = 0; i < thumbHeight; i++) {
        display->setPixel(scrollbarX, thumbY + i);
    }
}

void drawTextMessageFrame(OLEDDisplay *display, OLEDDisplayUiState *state, int16_t x, int16_t y)
{
    // Ensure any boot-relative timestamps are upgraded if RTC is valid
    messageStore.upgradeBootRelativeTimestamps();

    if (!didReset) {
        resetScrollState();
        didReset = true;
    }

    // Clear the unread message indicator when viewing the message
    hasUnreadMessage = false;

    // Filter messages based on thread mode
    filteredMessages.clear();
    if (filteredMessages.capacity() < static_cast<size_t>(MAX_MESSAGES_SAVED))
        filteredMessages.reserve(MAX_MESSAGES_SAVED);
    for (const auto &m : messageStore.getLiveMessages()) {
        if (!messageStore.isMessageVisible(m))
            continue;
        bool include = false;
        switch (currentMode) {
        case ThreadMode::ALL:
            include = true;
            break;
        case ThreadMode::CHANNEL:
            if (m.type == MessageType::BROADCAST && (int)m.channelIndex == currentChannel)
                include = true;
            break;
        case ThreadMode::DIRECT:
            if (m.dest != NODENUM_BROADCAST && (m.sender == currentPeer || m.dest == currentPeer))
                include = true;
            break;
        }
        if (include) {
            MessageView view{};
            view.message = m;
            filteredMessages.push_back(view);
        }
    }

    const uint32_t nowSecs = filteredMessages.empty() ? 0 : getValidTime(RTCQuality::RTCQualityDevice, true);
    const uint32_t bootNow = (nowSecs == 0 && !filteredMessages.empty()) ? Time::getUptimeSecs() : 0;
    for (MessageView &view : filteredMessages) {
        formatMessageTime(view.message, nowSecs, bootNow, view.timeLabel);
    }

    display->clear();
    display->setTextAlignment(TEXT_ALIGN_LEFT);
    display->setFont(FONT_SMALL);
    const bool compactPanel = graphics::isCompactPanel(display);
    // Compact panels: no bottom nav row anymore (see UIRenderer::drawNavigationBar), full height available.
    const int navHeight = compactPanel ? 0 : FONT_HEIGHT_SMALL + BASEUI_BELOW_HEADER_MARGIN + BASEUI_HEADER_MARGIN;
    const int scrollBottom = SCREEN_HEIGHT - navHeight;
    // Rounded screens start the body below the header margin; getTextPositions(display)[1] + BASEUI_BELOW_HEADER_MARGIN
    const int contentTop = compactPanel ? 0 : navHeight;
    const int usableHeight = compactPanel ? scrollBottom - contentTop : scrollBottom;
    constexpr int LEFT_MARGIN = 2 + BASEUI_BODY_LR_MARGIN;
    constexpr int RIGHT_MARGIN = 2 + BASEUI_BODY_LR_MARGIN;
    constexpr int SCROLLBAR_WIDTH = 3;
    constexpr int BUBBLE_PAD_X = 3;
    constexpr int BUBBLE_PAD_Y = 4;
    constexpr int BUBBLE_RADIUS = 4;
    constexpr int BUBBLE_MIN_W = 24;
    constexpr int BUBBLE_TEXT_INDENT = 2;

    // Check if bubbles are enabled
    const bool showBubbles = config.display.enable_message_bubbles && !compactPanel;
    const int textIndent = showBubbles ? (BUBBLE_PAD_X + BUBBLE_TEXT_INDENT) : LEFT_MARGIN;
    // Bubbles carry their own padding, so the rounded-screen inset has to come from here
    const int contentLeft = x + (showBubbles ? BASEUI_BODY_LR_MARGIN : 0);

    // Right edge for own (right-aligned) lines; other nodes' lines start at contentLeft + textIndent.
    const int textRight = SCREEN_WIDTH - SCROLLBAR_WIDTH - RIGHT_MARGIN - (showBubbles ? textIndent : 0);
    // Same span for both sides. Excludes the frame offset x so wrapping is stable during slide transitions.
    const int textWidth = textRight - (contentLeft - x) - textIndent;

    // Title string depending on mode
    char titleStr[48];
    snprintf(titleStr, sizeof(titleStr), "Messages");
    switch (currentMode) {
    case ThreadMode::ALL:
        snprintf(titleStr, sizeof(titleStr), "Messages");
        break;
    case ThreadMode::CHANNEL: {
        const char *cname = channels.getName(currentChannel);
        if (cname && cname[0]) {
            snprintf(titleStr, sizeof(titleStr), "#%s", cname);
        } else {
            snprintf(titleStr, sizeof(titleStr), "Ch%d", currentChannel);
        }
        break;
    }
    case ThreadMode::DIRECT: {
        meshtastic_NodeInfoLite *node = nodeDB->getMeshNode(currentPeer);
        if (nodeInfoLiteHasUser(node) && node->short_name[0]) {
            snprintf(titleStr, sizeof(titleStr), "@%s", node->short_name);
        } else {
            snprintf(titleStr, sizeof(titleStr), "@%08x", currentPeer);
        }
        break;
    }
    }

    if (filteredMessages.empty()) {
        // If current conversation is empty go back to ALL view
        if (currentMode != ThreadMode::ALL) {
            setThreadMode(ThreadMode::ALL);
            resetScrollState();
            return; // Next draw will rerun in ALL mode
        }

        // Still in ALL mode and no messages at all → show placeholder
        graphics::drawCommonHeader(display, x, y, titleStr);
        didReset = false;
        const char *messageString = "No messages";
        int center_text = (SCREEN_WIDTH / 2) - (display->getStringWidth(messageString) / 2);
        display->drawString(center_text, getTextPositions(display)[2], messageString);
        graphics::drawCommonFooter(display, x, y);
        return;
    }

    // Build lines for filtered messages (newest first)
    size_t lineCount = 0;
    auto appendLine = [&](const char *value) -> std::string & {
        if (lineCount >= cachedLines.size())
            cachedLines.emplace_back();
        std::string &line = cachedLines[lineCount++];
        line.assign(value ? value : "");
        return line;
    };
    std::vector<bool> &isMine = cachedIsMine;
    std::vector<bool> &isHeader = cachedIsHeader;
    std::vector<AckStatus> &ackForLine = cachedAckForLine;
    isMine.clear();
    isHeader.clear();
    ackForLine.clear();
    renderedLineMetrics.clear();
    // Hard limit on total cached lines to prevent unbounded growth from a single long message.
    // Reserve to the actual cache cap up front, because a single message can expand to many more
    // wrapped display lines than a small per-message estimate would predict. For a display
    // rendering only ~5-30 lines at a time, caching more than this limit wastes heap. Stop
    // appending once we reach MAX_CACHED_LINES to prevent a single message from blowing out the
    // heap.
    constexpr size_t MAX_CACHED_LINES = 100U; // ~5-6KB for std::string overhead on 32-bit (if each ~50-60 bytes avg)
    cachedLines.reserve(MAX_CACHED_LINES);
    isMine.reserve(MAX_CACHED_LINES);
    isHeader.reserve(MAX_CACHED_LINES);
    ackForLine.reserve(MAX_CACHED_LINES);
    renderedLineMetrics.reserve(MAX_CACHED_LINES);
    const int headerSuffixWidth = graphics::UIRenderer::measureStringWithEmotes(display, compactPanel ? "*@" : "  *@...");

    for (auto it = filteredMessages.rbegin(); it != filteredMessages.rend(); ++it) {
        if (lineCount >= MAX_CACHED_LINES)
            break;

        const MessageView &view = *it;
        const auto &m = view.message;

        // Channel / destination labeling
        char chanType[32] = "";
        if (currentMode == ThreadMode::ALL) {
            if (m.dest == NODENUM_BROADCAST) {
                const char *name = channels.getName(m.channelIndex);
                if (currentResolution == ScreenResolution::Low || currentResolution == ScreenResolution::UltraLow) {
                    if (strcmp(name, "ShortTurbo") == 0)
                        name = "ShortT";
                    else if (strcmp(name, "ShortSlow") == 0)
                        name = "ShortS";
                    else if (strcmp(name, "ShortFast") == 0)
                        name = "ShortF";
                    else if (strcmp(name, "MediumSlow") == 0)
                        name = "MedS";
                    else if (strcmp(name, "MediumFast") == 0)
                        name = "MedF";
                    else if (strcmp(name, "LongSlow") == 0)
                        name = "LongS";
                    else if (strcmp(name, "LongFast") == 0)
                        name = "LongF";
                    else if (strcmp(name, "LongTurbo") == 0)
                        name = "LongT";
                    else if (strcmp(name, "LongMod") == 0)
                        name = "LongM";
                }
                snprintf(chanType, sizeof(chanType), "#%s", name);
            } else {
                snprintf(chanType, sizeof(chanType), "(DM)");
            }
        }

        const char *timeBuf = view.timeLabel;

        // Build header line for this message
        meshtastic_NodeInfoLite *node = nodeDB->getMeshNode(m.sender);
        meshtastic_NodeInfoLite *node_recipient = nodeDB->getMeshNode(m.dest);

        char senderName[64] = "";
        if (nodeInfoLiteHasUser(node)) {
            if (node->long_name[0]) {
                strncpy(senderName, node->long_name, sizeof(senderName) - 1);
            } else if (node->short_name[0]) {
                strncpy(senderName, node->short_name, sizeof(senderName) - 1);
            }
            senderName[sizeof(senderName) - 1] = '\0';
        }
        if (!senderName[0]) {
            snprintf(senderName, sizeof(senderName), "(%08x)", m.sender);
        }

        // If this is *our own* message, override senderName to who the recipient was
        bool mine = (m.sender == nodeDB->getNodeNum());
        if (mine && nodeInfoLiteHasUser(node_recipient)) {
            if (node_recipient->long_name[0]) {
                strncpy(senderName, node_recipient->long_name, sizeof(senderName) - 1);
                senderName[sizeof(senderName) - 1] = '\0';
            } else if (node_recipient->short_name[0]) {
                strncpy(senderName, node_recipient->short_name, sizeof(senderName) - 1);
                senderName[sizeof(senderName) - 1] = '\0';
            }
        }
        // If recipient info is missing/empty, prefer a recipient identifier for outbound messages.
        if (mine && (!nodeInfoLiteHasUser(node_recipient) || (!node_recipient->long_name[0] && !node_recipient->short_name[0]))) {
            snprintf(senderName, sizeof(senderName), "(%08x)", m.dest);
        }

        // Shrink Sender name if needed; compact panels put it on its own line, so no sharing with timeBuf/chanType.
        int availWidth =
            compactPanel ? textWidth : textWidth - display->getStringWidth(timeBuf) - display->getStringWidth(chanType);
        // Compact panels hard-cut (no "...") so drop its width reservation too.
        availWidth -= headerSuffixWidth;
        if (availWidth < 0)
            availWidth = 0;
        char truncatedSender[64];
        graphics::UIRenderer::truncateStringWithEmotes(display, senderName, truncatedSender, sizeof(truncatedSender), availWidth,
                                                       compactPanel ? "" : "...");

        // Determine signed-message prefix before building the header line, since it needs to go
        // at the front of headerStr rather than appended after (strncat only appends at the end).
        const char *signPrefix = "";
#if !(MESHTASTIC_EXCLUDE_PKI_KEYGEN || MESHTASTIC_EXCLUDE_PKI)
        bool is_xeddsa_signed = m.xeddsaSigned;
        if (is_xeddsa_signed) {
            signPrefix = "*";
        }
#endif

        if (compactPanel) {
            // Time and sender don't fit on one line at this width - time first, name below.
            const std::string &timeLine = appendLine(timeBuf);
            renderedLineMetrics.push_back(
                graphics::EmoteRenderer::analyzeLine(display, timeLine, FONT_HEIGHT_SMALL, emotes, numEmotes));
            isMine.push_back(mine);
            isHeader.push_back(true);
            ackForLine.push_back(AckStatus::NONE); // ack mark shown on the name line instead

            char nameLine[80] = "";
            if (mine) {
                if (currentMode == ThreadMode::ALL) {
                    if (strcmp(chanType, "(DM)") == 0) {
                        snprintf(nameLine, sizeof(nameLine), "to %s", truncatedSender);
                    } else {
                        snprintf(nameLine, sizeof(nameLine), "to %s", chanType);
                    }
                }
            } else {
                snprintf(nameLine, sizeof(nameLine), chanType[0] ? "%s%s@%s" : "%s%s", signPrefix, truncatedSender, chanType);
            }

            if (nameLine[0] && lineCount < MAX_CACHED_LINES) {
                const std::string &nameLineText = appendLine(nameLine);
                renderedLineMetrics.push_back(
                    graphics::EmoteRenderer::analyzeLine(display, nameLineText, FONT_HEIGHT_SMALL, emotes, numEmotes));
                isMine.push_back(mine);
                isHeader.push_back(true);
                ackForLine.push_back(m.ackStatus);
            } else {
                // Nothing to show on a second line (e.g. "mine" in ALL mode) - move the ack mark back.
                ackForLine.back() = m.ackStatus;
            }
        } else {
            // Final header line
            char headerStr[128];
            if (mine) {
                if (currentMode == ThreadMode::ALL) {
                    if (strcmp(chanType, "(DM)") == 0) {
                        snprintf(headerStr, sizeof(headerStr), "%s to %s", timeBuf, truncatedSender);
                    } else {
                        snprintf(headerStr, sizeof(headerStr), "%s to %s", timeBuf, chanType);
                    }
                } else {
                    snprintf(headerStr, sizeof(headerStr), "%s", timeBuf);
                }
            } else {
                snprintf(headerStr, sizeof(headerStr), chanType[0] ? "%s %s@%s %s" : "%s %s@%s", timeBuf, signPrefix,
                         truncatedSender, chanType);
            }

            const std::string &headerLine = appendLine(headerStr);
            renderedLineMetrics.push_back(
                graphics::EmoteRenderer::analyzeLine(display, headerLine, FONT_HEIGHT_SMALL, emotes, numEmotes));
            isMine.push_back(mine);
            isHeader.push_back(true);
            ackForLine.push_back(m.ackStatus);
        }

        const char *msgText = MessageStore::getText(m);
#if defined(HAS_QZSS_DCR)
        std::string displayText;
        if (QzssDcr::isCompactDisplayEnabled()) {
            displayText = graphics::formatQzssDisplayMessage(msgText);
            msgText = displayText.c_str();
        }
#endif

        const WrappedLinesCacheEntry &wrapped = getWrappedLines(display, msgText, textWidth);
        // Per-message wrap-line limit: even if wrapping produces many lines, cap them to prevent
        // a single long message from consuming most or all of the cache.
        size_t wrappedCount = 0;
        for (size_t lineIndex = 0; lineIndex < wrapped.lines.size(); ++lineIndex) {
            if (lineCount >= MAX_CACHED_LINES || wrappedCount >= MAX_WRAPPED_LINES_PER_MSG)
                break; // Cache limit or per-message limit reached; stop adding lines from this message
            appendLine(wrapped.lines[lineIndex].c_str());
            renderedLineMetrics.push_back(wrapped.metrics[lineIndex]);
            isMine.push_back(mine);
            isHeader.push_back(false);
            ackForLine.push_back(AckStatus::NONE);
            ++wrappedCount;
        }
    }

    // Cache lines and heights
    cachedLines.resize(lineCount);
    calculateLineHeightsFromMetrics(renderedLineMetrics, isHeader, cachedHeights);
    if (compactPanel) {
        for (size_t i = 0; i < cachedHeights.size(); ++i) {
            if (isHeader[i]) {
                cachedHeights[i] = 10;
            }
        }
    }

    buildMessageBlocks(isHeader, isMine, cachedMessageBlocks);
    const std::vector<MessageBlock> &blocks = cachedMessageBlocks;

    // Scrolling logic (unchanged)
    int totalHeight = 0;
    for (size_t i = 0; i < cachedHeights.size(); ++i)
        totalHeight += cachedHeights[i];
    int usableScrollHeight = usableHeight;
    int scrollStop = std::max(0, totalHeight - usableScrollHeight + cachedHeights.back());

#if !BASEUI_EINK_LAYOUT
    uint32_t now = millis();
    float delta = (now - lastTime) / 400.0f;
    lastTime = now;
    const float scrollSpeed = 2.0f;

    if (scrollStartDelay == 0)
        scrollStartDelay = now;
    if (!scrollStarted && now - scrollStartDelay > 2000)
        scrollStarted = true;

    if (!manualScrolling && totalHeight > usableScrollHeight) {
        if (scrollStarted) {
            if (!waitingToReset) {
                scrollY += delta * scrollSpeed;
                if (scrollY >= scrollStop) {
                    scrollY = scrollStop;
                    waitingToReset = true;
                    pauseStart = lastTime;
                }
            } else if (lastTime - pauseStart > 3000) {
                scrollY = 0;
                waitingToReset = false;
                scrollStarted = false;
                scrollStartDelay = lastTime;
            }
        }
    } else if (!manualScrolling) {
        scrollY = 0;
    }
#else
    // E-Ink: no autoscroll (it would refresh the panel continuously), but keep where UP/DOWN scrolled to
    if (!manualScrolling)
        scrollY = 0.0f;
    waitingToReset = false;
    scrollStarted = false;
    lastTime = millis();
#endif

    int finalScroll = (int)scrollY;
    int yOffset = -finalScroll + contentTop;
    const int contentBottom = scrollBottom; // already excludes nav line
    const int rightEdge = SCREEN_WIDTH - SCROLLBAR_WIDTH - RIGHT_MARGIN;
    const int bubbleGapY = std::max(1, MESSAGE_BLOCK_GAP / 2);
#if GRAPHICS_TFT_COLORING_ENABLED
    const uint32_t themeId = getActiveTheme().id;
    // Blue is a dark variant but uses full frame inversion, Keep it on the same filled bubble style as Default Dark.
    const bool useDarkModeBubbleFill = showBubbles && (!isThemeFullFrameInvert() || themeId == ThemeID::Blue);
#endif

    std::vector<int> &lineTop = cachedLineTop;
    lineTop.resize(cachedLines.size());
    {
        int acc = 0;
        for (size_t i = 0; i < cachedLines.size(); ++i) {
            lineTop[i] = yOffset + acc;
            acc += cachedHeights[i];
        }
    }

    // Draw bubbles (only if enabled)
    if (showBubbles) {
        for (size_t bi = 0; bi < blocks.size(); ++bi) {
            const auto &b = blocks[bi];
            if (b.start >= cachedLines.size() || b.end >= cachedLines.size() || b.start > b.end)
                continue;

            int visualTop = lineTop[b.start];

            int topY;
            if (isHeader[b.start]) {
                // Header start
                constexpr int BUBBLE_PAD_TOP_HEADER = 1; // try 1 or 2
                topY = visualTop - BUBBLE_PAD_TOP_HEADER;
            } else {
                // Body start
                const bool thisLineHasEmote = renderedLineMetrics[b.start].hasEmote;
                if (thisLineHasEmote) {
                    constexpr int EMOTE_PADDING_ABOVE = 4;
                    visualTop -= EMOTE_PADDING_ABOVE;
                }
                topY = visualTop - BUBBLE_PAD_Y;
            }
            int visualBottom = getDrawnLinePixelBottom(lineTop[b.end], isHeader[b.end], renderedLineMetrics[b.end]);
            int bottomY = visualBottom + BUBBLE_PAD_Y;

            // On high-res screens, keep a 1px gap under the header
            if (currentResolution == ScreenResolution::High) {
                const int minTopY = contentTop + 1;
                if (topY < minTopY) {
                    // Preserve bubble height when we push it down from the header.
                    const int shift = minTopY - topY;
                    topY = minTopY;
                    bottomY += shift;
                }
            }

            if (bi + 1 < blocks.size()) {
                int nextHeaderIndex = (int)blocks[bi + 1].start;
                int nextTop = lineTop[nextHeaderIndex];
                int maxBottom = nextTop - 1 - bubbleGapY;
                if (bottomY > maxBottom)
                    bottomY = maxBottom;
            }

            if (bottomY <= topY + 2)
                continue;

            if (bottomY < contentTop || topY > contentBottom - 1)
                continue;

            int maxLineW = 0;

            for (size_t i = b.start; i <= b.end; ++i) {
                int w = renderedLineMetrics[i].width;
                if (isHeader[i] && b.mine)
                    w += 12; // room for ACK/NACK/relay mark
                if (w > maxLineW)
                    maxLineW = w;
            }

            int bubbleW = std::max(BUBBLE_MIN_W, maxLineW + (textIndent * 2));
            int bubbleH = (bottomY - topY) + 1;
            int bubbleX = 0;
            if (b.mine) {
                bubbleX = rightEdge - bubbleW;
            } else {
                bubbleX = contentLeft;
            }
            if (bubbleX < contentLeft)
                bubbleX = contentLeft;
            if (bubbleX + bubbleW > rightEdge)
                bubbleW = std::max(1, rightEdge - bubbleX);

            // Draw rounded rectangle bubble
            if (bubbleW > BUBBLE_RADIUS * 2 && bubbleH > BUBBLE_RADIUS * 2) {
                const int r = BUBBLE_RADIUS;
                const int bx = bubbleX;
                const int by = topY;
                const int bw = bubbleW;
                const int bh = bubbleH;
#if GRAPHICS_TFT_COLORING_ENABLED
                const bool drawBubbleOutline = !useDarkModeBubbleFill;
#else
                const bool drawBubbleOutline = true;
#endif
#if GRAPHICS_TFT_COLORING_ENABLED
                if (useDarkModeBubbleFill) {
                    setDarkModeBubbleRoleColors(themeId, b.mine);
                    registerRoundedBubbleFillRegion(bx, by, bw, bh, r);
                }
#endif

                if (drawBubbleOutline) {
                    // Draw the 4 corner arcs using drawCircleQuads
                    display->drawCircleQuads(bx + r, by + r, r, 0x2);                   // Top-left
                    display->drawCircleQuads(bx + bw - r - 1, by + r, r, 0x1);          // Top-right
                    display->drawCircleQuads(bx + r, by + bh - r - 1, r, 0x4);          // Bottom-left
                    display->drawCircleQuads(bx + bw - r - 1, by + bh - r - 1, r, 0x8); // Bottom-right

                    // Draw the 4 edges between corners
                    display->drawHorizontalLine(bx + r, by, bw - 2 * r);          // Top edge
                    display->drawHorizontalLine(bx + r, by + bh - 1, bw - 2 * r); // Bottom edge
                    display->drawVerticalLine(bx, by + r, bh - 2 * r);            // Left edge
                    display->drawVerticalLine(bx + bw - 1, by + r, bh - 2 * r);   // Right edge
                }
            } else if (bubbleW > 1 && bubbleH > 1) {
                // Fallback to simple rectangle for very small bubbles
#if GRAPHICS_TFT_COLORING_ENABLED
                const bool drawBubbleOutline = !useDarkModeBubbleFill;
#else
                const bool drawBubbleOutline = true;
#endif
#if GRAPHICS_TFT_COLORING_ENABLED
                if (useDarkModeBubbleFill) {
                    setDarkModeBubbleRoleColors(themeId, b.mine);
                    registerTFTColorRegion(TFTColorRole::ActionMenuBody, bubbleX, topY, bubbleW, bubbleH);
                }
#endif
                if (drawBubbleOutline) {
                    display->drawRect(bubbleX, topY, bubbleW, bubbleH);
                }
            }
        }
    } // end if (showBubbles)
#if GRAPHICS_TFT_COLORING_ENABLED
    if (useDarkModeBubbleFill) {
        // Restore theme role defaults so other screens keep their intended palette.
        loadThemeDefaults();
    }
#endif

    // Render visible lines
    int lineY = yOffset;
    for (size_t i = 0; i < cachedLines.size(); ++i) {

        if (lineY > -cachedHeights[i] && lineY < scrollBottom) {
            if (isHeader[i]) {

                int w = renderedLineMetrics[i].width;
                int headerX;
                if (isMine[i]) {
                    // push header left to avoid overlap with scrollbar
                    headerX = textRight - w;
                    if (headerX < LEFT_MARGIN)
                        headerX = LEFT_MARGIN;
                } else {
                    headerX = contentLeft + textIndent;
                }
                graphics::EmoteRenderer::drawStringWithEmotes(display, headerX, lineY, cachedLines[i].c_str(), FONT_HEIGHT_SMALL,
                                                              emotes, numEmotes, 1, true, renderedLineMetrics[i].tallestHeight);

                if (!compactPanel) {
                    // Draw underline just under header text
                    int underlineY = lineY + FONT_HEIGHT_SMALL;

                    int underlineW = w;
                    int maxW = rightEdge - headerX;
                    if (maxW < 0)
                        maxW = 0;
                    if (underlineW > maxW)
                        underlineW = maxW;

                    for (int px = 0; px < underlineW; ++px) {
                        display->setPixel(headerX + px, underlineY);
                    }
                }

                // Draw ACK/NACK mark for our own messages
                if (isMine[i]) {
                    int markX = headerX - 10;
                    int markY = lineY;
                    if (ackForLine[i] == AckStatus::ACKED) {
                        // Destination ACK
                        drawCheckMark(display, markX, markY, 8);
                    } else if (ackForLine[i] == AckStatus::NACKED || ackForLine[i] == AckStatus::TIMEOUT) {
                        // Failure or timeout
                        drawXMark(display, markX, markY, 8);
                    } else if (ackForLine[i] == AckStatus::RELAYED) {
                        // Relay ACK
                        drawRelayMark(display, markX, markY, 8);
                    }
                    // AckStatus::NONE → show nothing
                }

            } else {
                // Render message line
                if (isMine[i]) {
                    // Calculate actual rendered width including emotes
                    int renderedWidth = renderedLineMetrics[i].width;
                    int rightX = textRight - renderedWidth;
                    if (rightX < LEFT_MARGIN)
                        rightX = LEFT_MARGIN;

                    drawStringWithEmotes(display, rightX, lineY, cachedLines[i], emotes, numEmotes,
                                         renderedLineMetrics[i].tallestHeight);
                } else {
                    drawStringWithEmotes(display, contentLeft + textIndent, lineY, cachedLines[i], emotes, numEmotes,
                                         renderedLineMetrics[i].tallestHeight);
                }
            }
        }

        lineY += cachedHeights[i];
    }

    // Draw scrollbar
    drawMessageScrollbar(display, usableHeight, totalHeight, finalScroll, contentTop);
    if (!compactPanel) {
        graphics::drawCommonHeader(display, x, y, titleStr);
    }
    graphics::drawCommonFooter(display, x, y);
}

std::vector<std::string> generateLines(OLEDDisplay *display, const char *headerStr, const char *messageBuf, int textWidth,
                                       size_t maxLines)
{
    std::vector<std::string> lines;
    if (headerStr && headerStr[0] != '\0')
        lines.emplace_back(headerStr);
    if (maxLines && lines.size() >= maxLines)
        return lines;

    auto pushLine = [&lines](std::string &value) {
        while (!value.empty() && value.back() == ' ')
            value.pop_back();
        if (!value.empty())
            lines.push_back(value);
        value.clear();
    };

    const size_t len = strlen(messageBuf);
    std::string line, word, measured;
    int lineWidth = 0;
    int wordWidth = 0;
    bool lineIsAscii = true;
    bool wordIsAscii = true;
    const int spaceWidth = graphics::UIRenderer::measureStringWithEmotes(display, " ");

    size_t pos = 0;
    while (pos < len) {
        size_t unitLen = 0;
        char ch = messageBuf[pos];
        bool asciiUnit = false;
        if ((uint8_t)messageBuf[pos] == 0xE2 && (uint8_t)messageBuf[pos + 1] == 0x80 && (uint8_t)messageBuf[pos + 2] == 0x99) {
            ch = '\'';
            word += ch;
            pos += 3;
            unitLen = 1;
            asciiUnit = true;
        } else {
            if (ch == '\n') {
                line += word;
                pushLine(line);
                word.clear();
                lineWidth = wordWidth = 0;
                lineIsAscii = wordIsAscii = true;
                if (maxLines && lines.size() >= maxLines)
                    return lines;
                ++pos;
                continue;
            }
            if (ch == ' ') {
                line += word;
                line += ' ';
                lineIsAscii = lineIsAscii && wordIsAscii;
                lineWidth = lineIsAscii ? lineWidth + wordWidth + spaceWidth
                                        : graphics::UIRenderer::measureStringWithEmotes(display, line.c_str());
                word.clear();
                wordWidth = 0;
                wordIsAscii = true;
                ++pos;
                continue;
            }
            const bool emote = graphics::EmoteRenderer::findEmoteAt(messageBuf, len, pos, unitLen);
            if (!emote)
                unitLen = std::max<size_t>(1, std::min(graphics::EmoteRenderer::utf8CharLen((uint8_t)ch), len - pos));
            word.append(messageBuf + pos, unitLen);
            pos += unitLen;
            asciiUnit = !emote && unitLen == 1 && (uint8_t)ch >= 0x20 && (uint8_t)ch <= 0x7E;
        }

        if (asciiUnit && wordIsAscii) {
            const char charText[] = {ch, '\0'};
            wordWidth += graphics::UIRenderer::measureStringWithEmotes(display, charText);
        } else {
            wordIsAscii = false;
        }

        int combinedWidth;
        if (lineIsAscii && wordIsAscii) {
            combinedWidth = lineWidth + wordWidth;
        } else {
            measured.assign(line);
            measured.append(word);
            combinedWidth = graphics::UIRenderer::measureStringWithEmotes(display, measured.c_str());
        }
        if (combinedWidth <= textWidth)
            continue;

        if (!line.empty()) {
            pushLine(line);
            lineWidth = 0;
            lineIsAscii = true;
            if (maxLines && lines.size() >= maxLines)
                return lines;
        }
        if (word.size() > unitLen && graphics::UIRenderer::measureStringWithEmotes(display, word.c_str()) > textWidth) {
            const size_t split = word.size() - unitLen;
            lines.push_back(word.substr(0, split));
            if (maxLines && lines.size() >= maxLines)
                return lines;
            word.erase(0, split);
            wordWidth = wordIsAscii ? graphics::UIRenderer::measureStringWithEmotes(display, word.c_str()) : 0;
        }
    }

    line += word;
    pushLine(line);
    return lines;
}

std::vector<int> calculateLineHeights(const std::vector<std::string> &lines, const Emote *emotes,
                                      const std::vector<bool> &isHeaderVec)
{
    std::vector<graphics::EmoteRenderer::LineMetrics> lineMetrics;
    lineMetrics.reserve(lines.size());

    for (const auto &line : lines) {
        lineMetrics.push_back(graphics::EmoteRenderer::analyzeLine(nullptr, line, FONT_HEIGHT_SMALL, emotes, numEmotes));
    }

    std::vector<int> rowHeights;
    calculateLineHeightsFromMetrics(lineMetrics, isHeaderVec, rowHeights);
    return rowHeights;
}

void handleNewMessage(OLEDDisplay *display, const StoredMessage &sm, const meshtastic_MeshPacket &packet)
{
    if (packet.from != 0) {
        hasUnreadMessage = true;
        const bool suppressBanner =
            (cannedMessageModule && cannedMessageModule->isFreeTextActive()) || (screen && screen->isTextMessageFrameShown());
        // Don't let the pop-up clobber a menu/picker the user is interacting with; the wake below
        // still happens so a message can light the screen back up.
        const bool menuShowing = NotificationRenderer::isMenuShowing();

        const bool isMuted = isMutedForPacket(packet);

        // Banner logic
        const meshtastic_NodeInfoLite *node = nodeDB->getMeshNode(packet.from);
        char longName[64] = "?";
        if (nodeInfoLiteHasUser(node)) {
            if (node->long_name[0]) {
                strncpy(longName, node->long_name, sizeof(longName) - 1);
                longName[sizeof(longName) - 1] = '\0';
            } else if (node->short_name[0]) {
                strncpy(longName, node->short_name, sizeof(longName) - 1);
                longName[sizeof(longName) - 1] = '\0';
            }
        }
        int availWidth = display->getWidth() - ((currentResolution == ScreenResolution::High) ? 40 : 20);
        if (availWidth < 0)
            availWidth = 0;
        char truncatedLongName[64];
        graphics::UIRenderer::truncateStringWithEmotes(display, longName, truncatedLongName, sizeof(truncatedLongName),
                                                       availWidth);

        char banner[256];
        const bool isAlert = MeshService::isAlertPayload(packet);

        if (isAlert) {
            if (truncatedLongName[0])
                snprintf(banner, sizeof(banner), "Alert Received from\n%s", truncatedLongName);
            else
                strcpy(banner, "Alert Received");
        } else {
            // Skip muted channels/senders unless it's an alert
            if (isMuted)
                return;

            if (truncatedLongName[0]) {
                if (currentResolution == ScreenResolution::UltraLow) {
                    strcpy(banner, "New Message");
                } else {
                    snprintf(banner, sizeof(banner), "New Message from\n%s", truncatedLongName);
                }
            } else
                strcpy(banner, "New Message");
        }

        // Append context (which channel or DM) so the banner shows where the message arrived
        {
            char contextBuf[64] = "";
            if (sm.type == MessageType::BROADCAST) {
                const char *cname = channels.getName(sm.channelIndex);
                if (cname && cname[0])
                    snprintf(contextBuf, sizeof(contextBuf), "in #%s", cname);
                else
                    snprintf(contextBuf, sizeof(contextBuf), "in Ch%d", sm.channelIndex);
            }

            if (contextBuf[0]) {
                size_t cur = strlen(banner);
                if (cur + 1 < sizeof(banner)) {
                    if (cur > 0 && banner[cur - 1] != '\n') {
                        banner[cur] = '\n';
                        banner[cur + 1] = '\0';
                        cur++;
                    }
                    strncat(banner, contextBuf, sizeof(banner) - cur - 1);
                }
            }
        }

        // Shorter banner if already in a conversation (Channel or Direct)
        bool inThread = (getThreadMode() != ThreadMode::ALL);

        if (!suppressBanner && shouldWakeOnReceivedMessage()) {
            screen->setOn(true);
        }

        // Don't let the banner interrupt whatever the user is in the middle of -- it would cover an
        // active module/game, and worse, a transient banner replaces any interactive overlay, so it
        // would discard a half-entered picker / text entry (e.g. high-score initials). The message
        // is still stored, its thread still selected below, and the unread indicator set, so nothing
        // is lost -- the user just sees it once they're done. (isInteractionBusy() subsumes the
        // modal-module check this guard used to make.)
        if (!screen->isInteractionBusy() && !menuShowing && !suppressBanner)
            screen->showSimpleBanner(banner, inThread ? 1000 : 3000);
    }

    // Always focus into the correct conversation thread when a message with real text arrives
    const char *msgText = MessageStore::getText(sm);
    if (msgText && msgText[0] != '\0') {
        setThreadFor(sm, packet);
    }

    // Reset scroll for a clean start
    resetScrollState();
}

void setThreadFor(const StoredMessage &sm, const meshtastic_MeshPacket &packet)
{
    if (packet.to == 0 || packet.to == NODENUM_BROADCAST) {
        setThreadMode(ThreadMode::CHANNEL, sm.channelIndex);
    } else {
        uint32_t localNode = nodeDB->getNodeNum();
        uint32_t peer = (sm.sender == localNode) ? packet.to : sm.sender;
        setThreadMode(ThreadMode::DIRECT, -1, peer);
    }
}

} // namespace MessageRenderer
} // namespace graphics
#endif
