#if HAS_TFT

#include "SPILock.h"
#include "sleep.h"

#include "api/PacketAPI.h"
#include "comms/PacketClient.h"
#include "comms/PacketServer.h"
#include "graphics/DeviceScreen.h"
#include "graphics/MuiScreen.h"
#include "graphics/driver/DisplayDriver.h"
#include "graphics/driver/DisplayDriverConfig.h"
#if HAS_MUI_MIRROR
#include "NodeDB.h"
#include "graphics/DisplayMirror.h"
#include "graphics/ScreenMirror.h"
#include "input/InputBroker.h"
#include "lvgl.h"
#endif
#include "util/ISpiLock.h"

#if defined(HAS_QZSS_DCR)
#include "UptimeClock.h"
#include "generated/ui_320x240/screens.h"
#include "generated/ui_320x240/styles.h"
#include "gps/QzssDcr.h"
#include "mesh/NodeDB.h"
#include "mesh/Throttle.h"
#include <atomic>
#include <vector>
#if defined(T_DECK) || defined(T_LORA_PAGER)
#include "gps/GPS.h"
#endif
#endif

#ifdef ARCH_PORTDUINO
#include "PortduinoGlue.h"
#endif

#if defined(ARCH_PORTDUINO) || !defined(HAS_FREE_RTOS)
#include <thread>
#endif

#ifdef SENSECAP_INDICATOR
#include "input/I2CKeyboardScanner.h"
#include "mesh/IndicatorSerial.h"
#include "mesh/comms/I2CProxy.h"
#include "storage/RemoteStorage.h"

// Serves the UI storage (map tiles, key backups) from the SD card behind the
// RP2040, chunk-wise over the interdevice link.
//
// Retry policy: a lost frame (timeout) and a co-processor busy with card
// maintenance (FILE_BUSY) are transient, so they are retried; a request the
// co-processor refused (nack) or answered definitively (missing file, IO
// error) is not. Correlation ids make retrying safe, a late response to the
// first attempt is dropped as stale.
class IndicatorRemoteFS : public IRemoteFS
{
    // A lost frame is retried a couple of times. A co-processor busy with
    // card maintenance is a different story: mounting a card takes seconds,
    // and the free space scan of a large card walks its whole FAT, so wait
    // that out rather than reporting a missing tile.
    static const int LINK_ATTEMPTS = 3;
    static const int BUSY_ATTEMPTS = 20;
    // card state is answered from a cache, so it is only ever busy across a
    // mount: a much shorter wait than a file operation has to sit out
    static const int INFO_BUSY_ATTEMPTS = 10;
    static const uint32_t BUSY_BACKOFF_MS = 250;

    // Both budgets are separate and only ever count down: a co-processor that
    // stays busy must not be able to keep a caller here for ever. This runs on
    // the UI task, an unbounded wait is a frozen screen.
    struct Budget {
        int attempts = LINK_ATTEMPTS;
        int busy = BUSY_ATTEMPTS;
    };

    // Returns true when the request should be sent again. `answered` is
    // false when the link itself failed (timeout), true when the
    // co-processor replied.
    static bool retryable(bool answered, meshtastic_FileStatus status, Budget &budget)
    {
        if (!answered) {
            if (--budget.attempts <= 0)
                return false;
            return !sensecapIndicator->last_request_nacked(); // refused, not lost
        }
        if (status == meshtastic_FileStatus_FILE_BUSY) {
            if (--budget.busy <= 0)
                return false;
            delay(BUSY_BACKOFF_MS);
            return true;
        }
        return false;
    }

  public:
    IndicatorRemoteFS() : result(meshtastic_FileTransfer_init_zero), listing(meshtastic_DirectoryListing_init_zero) {}

    bool readChunk(const char *path, uint32_t offset, uint8_t *buf, uint32_t len, uint32_t *bytesRead,
                   uint32_t *fileSize) override
    {
        if (!sensecapIndicator)
            return false;
        Budget budget;
        do {
            memset(&result, 0, sizeof(result));
            bool answered = sensecapIndicator->file_read(path, offset, len, &result);
            if (answered && result.status == meshtastic_FileStatus_FILE_OK) {
                uint32_t n = result.filedata.size;
                if (n > len)
                    n = len;
                memcpy(buf, result.filedata.bytes, n);
                *bytesRead = n;
                // lv_fs positions are 32 bit, map tiles never come close
                *fileSize = (uint32_t)result.file_size;
                return true;
            }
            if (!retryable(answered, result.status, budget))
                return false;
        } while (true);
    }

    bool writeChunk(const char *path, uint32_t offset, const uint8_t *buf, uint32_t len, bool create) override
    {
        if (!sensecapIndicator)
            return false;
        Budget budget;
        bool retried = false;
        do {
            memset(&result, 0, sizeof(result));
            bool answered = sensecapIndicator->file_write(path, offset, buf, len, create, &result);
            if (answered) {
                if (result.status == meshtastic_FileStatus_FILE_OK)
                    return true;
                // An append whose first attempt landed but whose response was
                // lost is refused as an offset conflict, and the file already
                // holds this chunk: that is the outcome we wanted
                if (retried && !create && result.status == meshtastic_FileStatus_FILE_OFFSET_CONFLICT &&
                    result.file_size == (uint64_t)offset + len)
                    return true;
            }
            if (!retryable(answered, result.status, budget))
                return false;
            retried = true;
        } while (true);
    }

    bool sdInfo(RemoteSdInfo &info) override
    {
        if (!sensecapIndicator)
            return false;
        meshtastic_SdCardInfo sdState = meshtastic_SdCardInfo_init_zero;
        // A mount takes up to two seconds. Waiting it out here is worth it (an
        // empty slot reported once sticks in the UI), but this runs on the UI
        // task, so the wait is bounded well below what a user would call a
        // hang, and a card that stays busy longer is simply asked again later.
        Budget budget;
        budget.busy = INFO_BUSY_ATTEMPTS; // a mount, not a whole FAT scan
        while (true) {
            sdState = meshtastic_SdCardInfo_init_zero;
            bool answered = sensecapIndicator->sd_info(&sdState);
            if (answered && !sdState.busy)
                break;
            meshtastic_FileStatus status = answered ? meshtastic_FileStatus_FILE_BUSY : meshtastic_FileStatus_FILE_UNSPECIFIED;
            if (!retryable(answered, status, budget))
                return false;
        }
        info.present = sdState.present;
        info.cardType = (uint8_t)sdState.card_type;
        info.fatType = (uint8_t)sdState.fat_type;
        info.cardSize = sdState.card_size;
        info.usedBytes = sdState.used_bytes;
        info.freeBytes = sdState.free_bytes;
        info.statsValid = sdState.stats_valid;
        info.unformatted = sdState.unformatted;
        return true;
    }

    bool sdEject(void) override { return sdCommand(meshtastic_SdCommand_SD_EJECT); }
    bool sdMount(void) override { return sdCommand(meshtastic_SdCommand_SD_MOUNT); }
    bool sdFormat(void) override
    {
        // wiping the card takes seconds; the co-processor answers right away
        // and mounts the fresh filesystem afterwards
        return sdCommand(meshtastic_SdCommand_SD_FORMAT);
    }

    bool remove(const char *path) override
    {
        if (!sensecapIndicator)
            return false;
        Budget budget;
        do {
            memset(&result, 0, sizeof(result));
            bool answered = sensecapIndicator->file_remove(path, &result);
            // delete is idempotent on the co-processor: a file that is
            // already gone reports OK, so a retry after a lost response does
            // not have to be guessed at here
            if (answered && result.status == meshtastic_FileStatus_FILE_OK)
                return true;
            if (!retryable(answered, result.status, budget))
                return false;
        } while (true);
    }

    bool listDir(const char *path, std::set<std::string> &entries) override
    {
        if (!sensecapIndicator)
            return false;
        uint32_t offset = 0;
        while (true) {
            bool got_page = false;
            Budget budget;
            while (!got_page) {
                memset(&listing, 0, sizeof(listing));
                bool answered = sensecapIndicator->list_directory(path, offset, &listing);
                if (answered && listing.status == meshtastic_FileStatus_FILE_OK)
                    got_page = true;
                else if (!retryable(answered, listing.status, budget))
                    return false;
            }
            if (!got_page)
                return false;
            for (pb_size_t i = 0; i < listing.filenames_count; i++)
                entries.insert(listing.filenames[i]);
            offset += listing.filenames_count;
            if (listing.filenames_count == 0 || offset >= listing.total_count)
                break;
        }
        return true;
    }

  private:
    bool sdCommand(meshtastic_SdCommand command)
    {
        if (!sensecapIndicator)
            return false;
        meshtastic_SdCardInfo state = meshtastic_SdCardInfo_init_zero;
        return sensecapIndicator->sd_command(command, &state);
    }

    // Several KB each, kept off the UI task stack. All file operations
    // originate from the single UI task.
    meshtastic_FileTransfer result;
    meshtastic_DirectoryListing listing;
};
#endif

DeviceScreen *deviceScreen = nullptr;

#ifndef TFT_TASK_STACK_SIZE
#define TFT_TASK_STACK_SIZE 16384
#endif

#ifdef ARCH_ESP32
// Get notified when the system is entering light sleep
static CallbackObserver<DeviceScreen, void *> *tftSleepObserver = nullptr;
static CallbackObserver<DeviceScreen, esp_sleep_wakeup_cause_t> *endSleepObserver = nullptr;
#endif

/**
 * Lends spiLock to device-ui so it can guard its own bus traffic.
 *
 * This used to be a coarse hold around the whole UI cycle in
 * tft_task_handler(). On boards where the TFT, SD card and LoRa radio share one
 * SPI bus (T-Deck), that blocked every radio operation on the main loop for an
 * entire render+flush - tens to hundreds of milliseconds while the UI animates,
 * felt as mesh RX/TX latency. Most of that time is LVGL timer work and
 * rendering into the draw buffer, which touches no SPI at all.
 *
 * device-ui now takes the lock only around real transfers, so the bus is free
 * during the CPU-only majority of a redraw.
 *
 * Reentrant because ISpiLock requires it: device-ui guards at method
 * granularity, so a caller that already holds the bus can reach another guarded
 * method, while spiLock is a plain binary semaphore that would self-deadlock on
 * the second take. Track the owning thread and only touch the underlying lock
 * on the outermost acquire.
 *
 * Only the owner writes owner/depth, and only while holding the lock, so no
 * additional synchronization is needed: a thread that does not own it either
 * reads some other thread's id or the unowned sentinel, and in both cases
 * correctly goes on to block.
 */
class ReentrantSpiLock : public ISpiLock
{
  public:
    void lock(void) override
    {
        ThreadId self = currentThread();
        if (depth && owner == self) {
            depth++;
            return;
        }
        spiLock->lock();
        owner = self;
        depth = 1;
    }

    bool lock(uint32_t timeout) override
    {
        ThreadId self = currentThread();
        if (depth && owner == self) {
            depth++;
            return true;
        }
        // A timed-out take holds nothing: claiming ownership anyway would let this
        // thread's next lock() skip the real acquire, and its unlock() release a
        // bus it never held.
        if (!spiLock->lock(timeout))
            return false;
        owner = self;
        depth = 1;
        return true;
    }

    void unlock(void) override
    {
        if (--depth == 0) {
            owner = ThreadId();
            spiLock->unlock();
        }
    }

  private:
    // Portduino builds have no FreeRTOS, but device-ui runs there too, so the
    // reentrancy has to be portable rather than an ESP32-only path.
#ifdef HAS_FREE_RTOS
    using ThreadId = TaskHandle_t;
    static ThreadId currentThread(void) { return xTaskGetCurrentTaskHandle(); }
#else
    using ThreadId = std::thread::id;
    static ThreadId currentThread(void) { return std::this_thread::get_id(); }
#endif

    ThreadId owner = ThreadId();
    uint32_t depth = 0;
};

static ReentrantSpiLock reentrantSpiLock;

#if defined(HAS_QZSS_DCR)
namespace
{
lv_obj_t *qzssDialog = nullptr;
lv_obj_t *qzssSettingsLabel = nullptr;
lv_group_t *qzssGroup = nullptr;
std::vector<std::pair<lv_indev_t *, lv_group_t *>> qzssPreviousGroups;
bool qzssClosing = false;
#if defined(T_DECK) || defined(T_LORA_PAGER)
lv_obj_t *qzssRescanButton = nullptr;
lv_obj_t *qzssRescanButtonLabel = nullptr;
lv_obj_t *rescanPopup = nullptr;
lv_obj_t *rescanPopupPanel = nullptr;
lv_obj_t *rescanPopupLabel = nullptr;
lv_obj_t *rescanPopupDone = nullptr;
lv_obj_t *rescanPopupConfirm = nullptr;
lv_obj_t *rescanPopupCancel = nullptr;
lv_group_t *rescanPopupGroup = nullptr;
std::vector<std::pair<lv_indev_t *, lv_group_t *>> rescanPopupPreviousGroups;
bool rescanClosing = false;
bool rescanInProgress = false;
uint32_t rescanStartedAtMs = 0;
#endif

void recordPreviousGroup(std::vector<std::pair<lv_indev_t *, lv_group_t *>> &saved, lv_indev_t *input, lv_group_t *group)
{
    for (auto &[existingInput, existingGroup] : saved) {
        if (existingInput == input) {
            existingGroup = group;
            return;
        }
    }
    saved.emplace_back(input, group);
}

void defocusGroup(lv_group_t *group)
{
    if (!group)
        return;
    if (lv_obj_t *focused = lv_group_get_focused(group)) {
        lv_obj_remove_state(focused, static_cast<lv_state_t>(LV_STATE_FOCUSED | LV_STATE_FOCUS_KEY));
        lv_obj_send_event(focused, LV_EVENT_DEFOCUSED, nullptr);
        lv_obj_invalidate(focused);
    }
}

void restoreFocusVisual(lv_group_t *group, lv_indev_t *indev)
{
    if (!group)
        return;
    lv_obj_t *focused = lv_group_get_focused(group);
    if (!focused && lv_group_get_obj_count(group) > 0) {
        focused = lv_group_get_obj_by_index(group, 0);
        if (focused)
            lv_group_focus_obj(focused);
    }
    if (focused) {
        lv_obj_add_state(focused, static_cast<lv_state_t>(LV_STATE_FOCUSED | LV_STATE_FOCUS_KEY));
        if (indev)
            lv_obj_send_event(focused, LV_EVENT_FOCUSED, indev);
        lv_obj_invalidate(focused);
    }
}

void syncQzssModalFocus()
{
    const bool hasQzss = qzssDialog && !qzssClosing && qzssGroup;
#if defined(T_DECK) || defined(T_LORA_PAGER)
    const bool hasRescan = rescanPopup && !rescanClosing && rescanPopupGroup;
#else
    constexpr bool hasRescan = false;
#endif
    if (!hasQzss && !hasRescan)
        return;

    const bool onMainScreen = objects.main_screen && lv_screen_active() == objects.main_screen;
    if (!onMainScreen) {
        // Hide top-layer modals while blank/lock screens are active so they never cover wake/PIN UI.
        if (hasQzss && !lv_obj_is_hidden(qzssDialog))
            lv_obj_set_hidden(qzssDialog, true);
#if defined(T_DECK) || defined(T_LORA_PAGER)
        if (hasRescan && !lv_obj_is_hidden(rescanPopup))
            lv_obj_set_hidden(rescanPopup, true);
#endif
        return;
    }

    bool revealed = false;
    if (hasQzss && lv_obj_is_hidden(qzssDialog)) {
        lv_obj_set_hidden(qzssDialog, false);
        revealed = true;
    }
#if defined(T_DECK) || defined(T_LORA_PAGER)
    if (hasRescan && lv_obj_is_hidden(rescanPopup)) {
        lv_obj_set_hidden(rescanPopup, false);
        revealed = true;
    }
    lv_group_t *targetGroup = hasRescan ? rescanPopupGroup : qzssGroup;
#else
    lv_group_t *targetGroup = qzssGroup;
#endif

    // Re-attach keypad/encoder indevs after device-ui screenSaving/blankScreen restores panel groups.
    bool rebound = false;
    lv_indev_t *primaryIndev = nullptr;
    for (auto *input = lv_indev_get_next(nullptr); input; input = lv_indev_get_next(input)) {
        const auto type = lv_indev_get_type(input);
        if (type != LV_INDEV_TYPE_KEYPAD && type != LV_INDEV_TYPE_ENCODER)
            continue;
        if (!primaryIndev || type == LV_INDEV_TYPE_KEYPAD)
            primaryIndev = input;
        lv_group_t *currentGroup = lv_indev_get_group(input);
        if (currentGroup == targetGroup)
            continue;
        defocusGroup(currentGroup);
#if defined(T_DECK) || defined(T_LORA_PAGER)
        if (hasRescan) {
            if (hasQzss) {
                if (currentGroup != qzssGroup)
                    recordPreviousGroup(qzssPreviousGroups, input, currentGroup);
                recordPreviousGroup(rescanPopupPreviousGroups, input, qzssGroup);
            } else {
                recordPreviousGroup(rescanPopupPreviousGroups, input, currentGroup);
            }
        } else
#endif
        {
            recordPreviousGroup(qzssPreviousGroups, input, currentGroup);
        }
        lv_indev_set_group(input, targetGroup);
        rebound = true;
    }

    if (revealed || rebound)
        restoreFocusVisual(targetGroup, primaryIndev);
}

void updateQzssSettingsLabel()
{
    lv_label_set_text_fmt(qzssSettingsLabel, "QZSS: %s/%s", QzssDcr::isEnabled() ? "On" : "Off",
                          QzssDcr::isForwardingEnabled() ? "On" : "Off");
}

#if defined(T_DECK) || defined(T_LORA_PAGER)
void closeRescanPopup()
{
    if (rescanPopup && !rescanClosing) {
        rescanClosing = true;
        lv_obj_set_hidden(rescanPopup, true);
        lv_obj_delete_async(rescanPopup);
    }
}

void closeRescanPopupOnEscape(lv_event_t *event)
{
    if (lv_event_get_key(event) == LV_KEY_ESC)
        closeRescanPopup();
}

void closeRescanPopupOnCancel(lv_event_t *)
{
    closeRescanPopup();
}

void deleteRescanPopupButton(lv_obj_t *&button)
{
    if (!button)
        return;
    lv_group_remove_obj(button);
    lv_obj_delete_async(button);
    button = nullptr;
}

void addRescanPopupDoneButton(const char *buttonText)
{
    if (rescanPopupDone) {
        if (auto *label = lv_obj_get_child(rescanPopupDone, 0))
            lv_label_set_text(label, buttonText);
        lv_group_focus_obj(rescanPopupDone);
        return;
    }

    rescanPopupDone = lv_button_create(rescanPopupPanel ? rescanPopupPanel : rescanPopup);
    lv_obj_remove_flag(rescanPopupDone, LV_OBJ_FLAG_SCROLLABLE);
    add_style_settings_button_style(rescanPopupDone);
    lv_obj_set_size(rescanPopupDone, 88, 28);
    lv_obj_align(rescanPopupDone, LV_ALIGN_BOTTOM_MID, 0, rescanPopupPanel ? 0 : -8);
    auto *label = lv_label_create(rescanPopupDone);
    lv_label_set_text(label, buttonText);
    lv_obj_center(label);
    lv_group_add_obj(rescanPopupGroup, rescanPopupDone);
    lv_group_focus_obj(rescanPopupDone);
    lv_obj_add_event_cb(rescanPopupDone, closeRescanPopupOnEscape, LV_EVENT_KEY, nullptr);
    lv_obj_add_event_cb(rescanPopupDone, closeRescanPopupOnCancel, LV_EVENT_CANCEL, nullptr);
    lv_obj_add_event_cb(rescanPopupDone, [](lv_event_t *) { closeRescanPopup(); }, LV_EVENT_CLICKED, nullptr);
}

void ensureRescanPopup()
{
    if (!rescanPopup) {
        rescanPopupGroup = lv_group_create();
        rescanPopup = lv_obj_create(lv_layer_top());
        lv_obj_remove_style_all(rescanPopup);
        lv_obj_set_size(rescanPopup, LV_PCT(100), LV_PCT(100));
        lv_obj_set_style_bg_color(rescanPopup, lv_color_black(), LV_PART_MAIN);
        lv_obj_set_style_bg_opa(rescanPopup, LV_OPA_60, LV_PART_MAIN);
        lv_obj_add_flag(rescanPopup, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_set_scrollable(rescanPopup, false);

        rescanPopupPanel = lv_obj_create(rescanPopup);
        add_style_settings_panel_style(rescanPopupPanel);
        auto *reference = objects.settings_screen_lock_panel;
        lv_obj_set_style_border_width(rescanPopupPanel, lv_obj_get_style_border_width(reference, LV_PART_MAIN), LV_PART_MAIN);
        lv_obj_set_style_border_color(rescanPopupPanel, lv_obj_get_style_border_color(reference, LV_PART_MAIN), LV_PART_MAIN);
        lv_obj_set_style_radius(rescanPopupPanel, lv_obj_get_style_radius(reference, LV_PART_MAIN), LV_PART_MAIN);
        lv_obj_set_style_pad_all(rescanPopupPanel, 10, LV_PART_MAIN);
        lv_obj_set_size(rescanPopupPanel, 236, 156);
        lv_obj_set_scrollable(rescanPopupPanel, false);
        lv_obj_center(rescanPopupPanel);
        lv_label_set_text(lv_label_create(rescanPopupPanel), "M10 reset");
        rescanPopupLabel = lv_label_create(rescanPopupPanel);
        lv_obj_set_width(rescanPopupLabel, 212);
        lv_label_set_long_mode(rescanPopupLabel, LV_LABEL_LONG_WRAP);
        lv_obj_align(rescanPopupLabel, LV_ALIGN_TOP_MID, 0, 26);

        rescanClosing = false;
        for (auto *input = lv_indev_get_next(nullptr); input; input = lv_indev_get_next(input)) {
            const auto type = lv_indev_get_type(input);
            if (type == LV_INDEV_TYPE_KEYPAD || type == LV_INDEV_TYPE_ENCODER) {
                lv_group_t *currentGroup = lv_indev_get_group(input);
                defocusGroup(currentGroup);
                recordPreviousGroup(rescanPopupPreviousGroups, input, currentGroup);
                lv_indev_set_group(input, rescanPopupGroup);
            }
        }
        lv_obj_add_event_cb(rescanPopup, closeRescanPopupOnEscape, LV_EVENT_KEY, nullptr);
        lv_obj_add_event_cb(rescanPopup, closeRescanPopupOnCancel, LV_EVENT_CANCEL, nullptr);
        lv_obj_add_event_cb(
            rescanPopup,
            [](lv_event_t *) {
                for (const auto &[input, group] : rescanPopupPreviousGroups) {
                    if (lv_indev_get_group(input) == rescanPopupGroup) {
                        lv_indev_set_group(input, group);
                        restoreFocusVisual(group, input);
                    }
                }
                rescanPopupPreviousGroups.clear();
                rescanClosing = false;
                lv_group_delete(rescanPopupGroup);
                rescanPopupGroup = nullptr;
                rescanPopup = nullptr;
                rescanPopupPanel = nullptr;
                rescanPopupLabel = nullptr;
                rescanPopupDone = nullptr;
                rescanPopupConfirm = nullptr;
                rescanPopupCancel = nullptr;
            },
            LV_EVENT_DELETE, nullptr);
    }
}

void showRescanPopup(const char *text, bool searching)
{
    ensureRescanPopup();

    lv_label_set_text(rescanPopupLabel, text);
    deleteRescanPopupButton(rescanPopupConfirm);
    deleteRescanPopupButton(rescanPopupCancel);
    addRescanPopupDoneButton(searching ? "Close" : "Done");
}

void updateRescanButton()
{
    if (!qzssRescanButton)
        return;

    if (rescanInProgress)
        lv_obj_add_state(qzssRescanButton, LV_STATE_DISABLED);
    else
        lv_obj_clear_state(qzssRescanButton, LV_STATE_DISABLED);
    if (qzssRescanButtonLabel)
        lv_label_set_text(qzssRescanButtonLabel, rescanInProgress ? "Searching M10..." : "Reset M10");
}

void updateRescanStatus()
{
    if (!rescanInProgress || !gps)
        return;

    const auto status = gps->getM10ResetStatus();
    const bool timedOut = Throttle::hasElapsed(rescanStartedAtMs, 25000);
    if ((status == GPS::M10ResetStatus::Requested || status == GPS::M10ResetStatus::Running) && !timedOut)
        return;

    rescanInProgress = false;
    updateRescanButton();
    if (!rescanPopup || rescanClosing)
        return;

    if (status == GPS::M10ResetStatus::Complete) {
        showRescanPopup("", false);
        lv_label_set_text_fmt(rescanPopupLabel, "M10 reset complete at %ld baud", static_cast<long>(gps->getDetectedBaud()));
    } else {
        const char *message = "M10 not found";
        if (timedOut)
            message = "M10 reset timed out";
        else if (status == GPS::M10ResetStatus::Unavailable)
            message = "GPS unavailable";
        else if (status == GPS::M10ResetStatus::ResetFailed)
            message = "M10 reset failed";
        showRescanPopup(message, false);
    }
}

void requestM10ResetFromSettings()
{
    const bool requested = gps && gps->requestM10Reset();
    const auto status = gps ? gps->getM10ResetStatus() : GPS::M10ResetStatus::Unavailable;
    if (requested || status == GPS::M10ResetStatus::Requested || status == GPS::M10ResetStatus::Running) {
        rescanInProgress = true;
        rescanStartedAtMs = Time::getMillis();
        updateRescanButton();
        showRescanPopup("Searching M10 baud rates...", true);
        return;
    }

    const bool unavailable = status == GPS::M10ResetStatus::Unavailable;
    showRescanPopup(unavailable ? "GPS unavailable" : "M10 reset unavailable", false);
}

void showM10ResetConfirmation()
{
    ensureRescanPopup();
    lv_label_set_text(rescanPopupLabel, "Clear M10 settings and GNSS backup data? First fix may take longer.");
    deleteRescanPopupButton(rescanPopupDone);
    deleteRescanPopupButton(rescanPopupConfirm);
    deleteRescanPopupButton(rescanPopupCancel);

    lv_obj_t *buttonParent = rescanPopupPanel ? rescanPopupPanel : rescanPopup;
    rescanPopupConfirm = lv_button_create(buttonParent);
    lv_obj_remove_flag(rescanPopupConfirm, LV_OBJ_FLAG_SCROLLABLE);
    add_style_settings_button_style(rescanPopupConfirm);
    lv_obj_set_size(rescanPopupConfirm, 84, 28);
    lv_obj_align(rescanPopupConfirm, LV_ALIGN_BOTTOM_MID, -48, rescanPopupPanel ? 0 : -8);
    auto *resetLabel = lv_label_create(rescanPopupConfirm);
    lv_label_set_text(resetLabel, "Reset");
    lv_obj_center(resetLabel);
    lv_group_add_obj(rescanPopupGroup, rescanPopupConfirm);
    lv_obj_add_event_cb(rescanPopupConfirm, closeRescanPopupOnEscape, LV_EVENT_KEY, nullptr);
    lv_obj_add_event_cb(rescanPopupConfirm, closeRescanPopupOnCancel, LV_EVENT_CANCEL, nullptr);
    lv_obj_add_event_cb(
        rescanPopupConfirm,
        [](lv_event_t *) {
            deleteRescanPopupButton(rescanPopupConfirm);
            deleteRescanPopupButton(rescanPopupCancel);
            requestM10ResetFromSettings();
        },
        LV_EVENT_CLICKED, nullptr);

    rescanPopupCancel = lv_button_create(buttonParent);
    lv_obj_remove_flag(rescanPopupCancel, LV_OBJ_FLAG_SCROLLABLE);
    add_style_settings_button_style(rescanPopupCancel);
    lv_obj_set_size(rescanPopupCancel, 84, 28);
    lv_obj_align(rescanPopupCancel, LV_ALIGN_BOTTOM_MID, 48, rescanPopupPanel ? 0 : -8);
    auto *cancelLabel = lv_label_create(rescanPopupCancel);
    lv_label_set_text(cancelLabel, "Cancel");
    lv_obj_center(cancelLabel);
    lv_group_add_obj(rescanPopupGroup, rescanPopupCancel);
    lv_obj_add_event_cb(rescanPopupCancel, closeRescanPopupOnEscape, LV_EVENT_KEY, nullptr);
    lv_obj_add_event_cb(rescanPopupCancel, closeRescanPopupOnCancel, LV_EVENT_CANCEL, nullptr);
    lv_obj_add_event_cb(rescanPopupCancel, closeRescanPopupOnCancel, LV_EVENT_CLICKED, nullptr);
    lv_group_focus_obj(rescanPopupConfirm);
}
#endif

void closeQzssDialog()
{
    if (qzssDialog && !qzssClosing) {
        qzssClosing = true;
        lv_obj_set_hidden(qzssDialog, true);
        lv_obj_delete_async(qzssDialog);
    }
}

void closeQzssOnEscape(lv_event_t *event)
{
    if (lv_event_get_key(event) == LV_KEY_ESC)
        closeQzssDialog();
}

void closeQzssOnCancel(lv_event_t *)
{
    closeQzssDialog();
}

bool setQzssReceptionEnabled(bool enabled)
{
    QzssDcr::setReceptionEnabled(enabled);
    return QzssDcr::isEnabled() == enabled;
}

template <bool (*GetEnabled)(), bool (*SetEnabled)(bool)> void addQzssSwitch(lv_obj_t *panel, const char *text, int y)
{
#if defined(T_LORA_PAGER)
    (void)y;
    panel = lv_obj_create(panel);
    lv_obj_remove_style_all(panel);
    lv_obj_set_scrollable(panel, false);
    lv_obj_set_clickable(panel, false);
    lv_obj_set_size(panel, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(panel, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(panel, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
#endif
    auto *label = lv_label_create(panel);
    lv_label_set_text(label, text);
#if !defined(T_LORA_PAGER)
    lv_obj_align(label, LV_ALIGN_TOP_LEFT, 0, y + 4);
#endif

    auto *toggle = lv_switch_create(panel);
#if defined(T_LORA_PAGER)
    lv_obj_set_size(toggle, 50, 22);
#else
    lv_obj_set_size(toggle, 50, 25);
    lv_obj_align(toggle, LV_ALIGN_TOP_RIGHT, 0, y);
#endif
    lv_obj_set_style_bg_color(toggle, lv_color_hex(0xb4b4b4), LV_PART_MAIN);
    lv_obj_set_style_border_width(toggle, 2, LV_PART_MAIN);
    lv_obj_set_style_border_color(toggle, lv_color_hex(0x606060), LV_PART_MAIN);
    lv_obj_set_style_bg_color(toggle, lv_color_white(), LV_PART_KNOB);
    lv_obj_set_style_bg_color(toggle, lv_color_hex(0x67ea94), LV_PART_INDICATOR | LV_STATE_CHECKED);
    lv_obj_set_state(toggle, LV_STATE_CHECKED, GetEnabled());
    lv_obj_remove_flag(toggle, LV_OBJ_FLAG_SCROLLABLE);
    lv_group_add_obj(qzssGroup, toggle);
    lv_obj_add_event_cb(toggle, closeQzssOnEscape, LV_EVENT_KEY, nullptr);
    lv_obj_add_event_cb(toggle, closeQzssOnCancel, LV_EVENT_CANCEL, nullptr);
    lv_obj_add_event_cb(
        toggle,
        [](lv_event_t *event) {
            auto *target = lv_event_get_target_obj(event);
            const bool enabled = lv_obj_has_state(target, LV_STATE_CHECKED);
            SetEnabled(enabled);
            lv_obj_set_state(target, LV_STATE_CHECKED, GetEnabled());
            updateQzssSettingsLabel();
        },
        LV_EVENT_VALUE_CHANGED, nullptr);
}

void openQzssSettings(lv_event_t *event)
{
    lv_event_stop_processing(event);
    if (qzssDialog)
        return;

    qzssClosing = false;
    qzssGroup = lv_group_create();
    qzssDialog = lv_obj_create(lv_layer_top());
    lv_obj_remove_style_all(qzssDialog);
    lv_obj_set_size(qzssDialog, LV_PCT(100), LV_PCT(100));
    lv_obj_set_style_bg_color(qzssDialog, lv_color_black(), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(qzssDialog, LV_OPA_60, LV_PART_MAIN);
    lv_obj_add_flag(qzssDialog, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_scrollable(qzssDialog, false);

    auto *panel = lv_obj_create(qzssDialog);
    add_style_settings_panel_style(panel);
    auto *reference = objects.settings_screen_lock_panel;
    lv_obj_set_style_border_width(panel, lv_obj_get_style_border_width(reference, LV_PART_MAIN), LV_PART_MAIN);
    lv_obj_set_style_border_color(panel, lv_obj_get_style_border_color(reference, LV_PART_MAIN), LV_PART_MAIN);
    lv_obj_set_style_radius(panel, lv_obj_get_style_radius(reference, LV_PART_MAIN), LV_PART_MAIN);
#if defined(T_LORA_PAGER)
    lv_obj_set_size(panel, 228, LV_SIZE_CONTENT);
    lv_obj_set_style_pad_top(panel, 6, LV_PART_MAIN);
    lv_obj_set_style_pad_bottom(panel, 6, LV_PART_MAIN);
    lv_obj_set_style_pad_left(panel, 8, LV_PART_MAIN);
    lv_obj_set_style_pad_right(panel, 8, LV_PART_MAIN);
    lv_obj_set_style_pad_row(panel, 4, LV_PART_MAIN);
    lv_obj_set_flex_flow(panel, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(panel, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_START);
#elif defined(T_DECK)
    lv_obj_set_style_pad_all(panel, 10, LV_PART_MAIN);
    lv_obj_set_size(panel, lv_obj_get_style_width(reference, LV_PART_MAIN), 186);
#else
    lv_obj_set_style_pad_all(panel, 10, LV_PART_MAIN);
    lv_obj_set_size(panel, 228, 210);
#endif
    lv_obj_set_scrollable(panel, false);
    lv_obj_center(panel);
    lv_label_set_text(lv_label_create(panel), "QZSS");
    addQzssSwitch<QzssDcr::isEnabled, setQzssReceptionEnabled>(panel, "L1S Reception", 25);
    addQzssSwitch<QzssDcr::isForwardingEnabled, QzssDcr::setForwardingEnabled>(panel, "LoRa Forwarding", 55);
    addQzssSwitch<QzssDcr::isWakeOnMessageEnabled, QzssDcr::setWakeOnMessageEnabled>(panel, "Wake on Message", 85);
    addQzssSwitch<QzssDcr::isCompactDisplayEnabled, QzssDcr::setCompactDisplayEnabled>(panel, "Compact Display", 115);

    auto *buttonParent = panel;
#if defined(T_DECK)
    buttonParent = lv_obj_create(panel);
    lv_obj_remove_style_all(buttonParent);
    lv_obj_set_scrollable(buttonParent, false);
    lv_obj_set_clickable(buttonParent, false);
    lv_obj_set_size(buttonParent, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_align(buttonParent, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_set_flex_flow(buttonParent, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(buttonParent, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_column(buttonParent, 8, LV_PART_MAIN);
#endif

#if defined(T_DECK) || defined(T_LORA_PAGER)
    qzssRescanButton = lv_button_create(buttonParent);
    lv_obj_remove_flag(qzssRescanButton, LV_OBJ_FLAG_SCROLLABLE);
#if defined(T_LORA_PAGER)
    add_style_settings_button_style(qzssRescanButton);
#endif
    lv_obj_set_style_shadow_width(qzssRescanButton, 0, LV_PART_MAIN);
#if defined(T_LORA_PAGER)
    lv_obj_set_size(qzssRescanButton, LV_SIZE_CONTENT, 22);
    lv_obj_set_style_pad_top(qzssRescanButton, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_bottom(qzssRescanButton, 0, LV_PART_MAIN);
#endif
    qzssRescanButtonLabel = lv_label_create(qzssRescanButton);
    updateRescanButton();
    lv_obj_center(qzssRescanButtonLabel);
    lv_group_add_obj(qzssGroup, qzssRescanButton);
    lv_obj_add_event_cb(qzssRescanButton, closeQzssOnEscape, LV_EVENT_KEY, nullptr);
    lv_obj_add_event_cb(qzssRescanButton, closeQzssOnCancel, LV_EVENT_CANCEL, nullptr);
    lv_obj_add_event_cb(qzssRescanButton, [](lv_event_t *) { showM10ResetConfirmation(); }, LV_EVENT_CLICKED, nullptr);
#endif

    auto *back = lv_button_create(buttonParent);
    lv_obj_remove_flag(back, LV_OBJ_FLAG_SCROLLABLE);
#if !defined(T_DECK)
    add_style_settings_button_style(back);
#endif
    lv_obj_set_style_shadow_width(back, 0, LV_PART_MAIN);
#if defined(T_LORA_PAGER)
    lv_obj_set_size(back, 80, 22);
    lv_obj_set_style_pad_top(back, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_bottom(back, 0, LV_PART_MAIN);
#elif defined(T_DECK)
    auto *referenceButton = objects.obj13__ok_button_w;
    for (auto *button : {qzssRescanButton, back}) {
        lv_obj_set_size(button, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
        lv_obj_set_style_pad_left(button, 8, LV_PART_MAIN);
        lv_obj_set_style_pad_right(button, 8, LV_PART_MAIN);
        lv_obj_set_style_bg_color(button, lv_obj_get_style_bg_color(referenceButton, LV_PART_MAIN), LV_PART_MAIN);
        lv_obj_set_style_radius(button, lv_obj_get_style_radius(referenceButton, LV_PART_MAIN), LV_PART_MAIN);
        lv_obj_set_style_clip_corner(button, true, LV_PART_MAIN);
    }
#else
    lv_obj_set_size(back, 80, 28);
    lv_obj_align(back, LV_ALIGN_BOTTOM_MID, 0, 0);
#endif
    auto *backLabel = lv_label_create(back);
    lv_label_set_text(backLabel, "Back");
    lv_obj_center(backLabel);
    lv_group_add_obj(qzssGroup, back);
    lv_obj_add_event_cb(back, closeQzssOnEscape, LV_EVENT_KEY, nullptr);
    lv_obj_add_event_cb(back, closeQzssOnCancel, LV_EVENT_CANCEL, nullptr);
    lv_obj_add_event_cb(back, closeQzssOnCancel, LV_EVENT_CLICKED, nullptr);

    lv_indev_t *primaryIndev = nullptr;
    for (auto *input = lv_indev_get_next(nullptr); input; input = lv_indev_get_next(input)) {
        const auto type = lv_indev_get_type(input);
        if (type == LV_INDEV_TYPE_KEYPAD || type == LV_INDEV_TYPE_ENCODER) {
            if (!primaryIndev || type == LV_INDEV_TYPE_KEYPAD)
                primaryIndev = input;
            lv_group_t *currentGroup = lv_indev_get_group(input);
            defocusGroup(currentGroup);
            recordPreviousGroup(qzssPreviousGroups, input, currentGroup);
            lv_indev_set_group(input, qzssGroup);
        }
    }
    restoreFocusVisual(qzssGroup, primaryIndev);
    lv_obj_add_event_cb(
        qzssDialog,
        [](lv_event_t *) {
            for (const auto &[input, group] : qzssPreviousGroups) {
                if (lv_indev_get_group(input) == qzssGroup) {
                    lv_indev_set_group(input, group);
                    restoreFocusVisual(group, input);
                }
            }
            qzssPreviousGroups.clear();
            qzssClosing = false;
#if defined(T_DECK) || defined(T_LORA_PAGER)
            qzssRescanButton = nullptr;
            qzssRescanButtonLabel = nullptr;
#endif
            lv_group_delete(qzssGroup);
            qzssGroup = nullptr;
            qzssDialog = nullptr;
        },
        LV_EVENT_DELETE, nullptr);
}

void addQzssSettings()
{
    static bool added = false;
    if (added || !objects.basic_settings_reset_button || !objects.home_location_button || !objects.settings_screen_lock_panel)
        return;
    auto *reset = objects.basic_settings_reset_button;
    auto *group = lv_obj_get_group(reset);
    if (!group)
        return;
#if defined(T_DECK)
    // Keep the bottom action row close to the timezone picker.
    lv_obj_set_height(objects.settings_timezone, 160);
#endif
    added = true;

    auto *button = lv_button_create(lv_obj_get_parent(reset));
    lv_obj_remove_flag(button, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_pos(button, 0, 0);
    lv_obj_set_size(button, LV_PCT(95), 30);
    lv_obj_set_event_bubble(button, true);
    lv_obj_set_scroll_on_focus(button, true);
    lv_obj_set_scroll_with_arrow(button, false);
    add_style_settings_button_style(button);
    lv_obj_set_style_align(button, LV_ALIGN_TOP_MID, LV_PART_MAIN);
    lv_obj_set_style_shadow_width(button, 0, LV_PART_MAIN);
    lv_obj_set_style_bg_color(button, lv_color_hex(0x4db270), LV_PART_MAIN | LV_STATE_PRESSED);
    lv_obj_set_style_text_color(button, lv_color_hex(0x015114), LV_PART_MAIN | LV_STATE_PRESSED);
    lv_obj_move_to_index(button, lv_obj_get_index(reset));

    auto *focused = lv_group_get_focused(group);
    lv_group_add_obj(group, button);
    for (uint32_t i = lv_group_get_obj_count(group) - 1; i > 0; --i) {
        auto *previous = lv_group_get_obj_by_index(group, i - 1);
        lv_group_swap_obj(button, previous);
        if (previous == reset)
            break;
    }
    if (focused)
        lv_group_focus_obj(focused);

    qzssSettingsLabel = lv_label_create(button);
    updateQzssSettingsLabel();
    lv_obj_set_width(qzssSettingsLabel, LV_PCT(100));
    lv_label_set_long_mode(qzssSettingsLabel, LV_LABEL_LONG_DOT);
    lv_obj_set_style_text_align(qzssSettingsLabel, LV_TEXT_ALIGN_CENTER, LV_PART_MAIN);
    lv_obj_center(qzssSettingsLabel);
    lv_obj_add_event_cb(button, openQzssSettings, LV_EVENT_CLICKED, nullptr);
    lv_obj_add_event_cb(objects.home_location_button, openQzssSettings,
                        static_cast<lv_event_code_t>(LV_EVENT_SHORT_CLICKED | LV_EVENT_PREPROCESS), nullptr);
}
} // namespace
#endif

#if HAS_MUI_MIRROR
namespace graphics
{
// MUI builds have no BaseUI `screen`, so the logical (rotated) geometry comes from LVGL.
bool muiDisplayInfo(uint16_t &width, uint16_t &height, bool &hasTouch)
{
    if (config.display.displaymode != meshtastic_Config_DisplayConfig_DisplayMode_COLOR)
        return false;
    lv_display_t *disp = lv_display_get_default();
    if (!disp)
        return false;
    width = (uint16_t)lv_display_get_horizontal_resolution(disp);
    height = (uint16_t)lv_display_get_vertical_resolution(disp);
#if HAS_TOUCHSCREEN
    hasTouch = true;
#else
    hasTouch = false;
#endif
    return width > 0 && height > 0;
}

// Broker and LVGL key codes disagree (LEFT/RIGHT are swapped), so map by name.
bool muiInjectInputEvent(uint32_t eventCode, uint32_t kbChar, uint32_t touchX, uint32_t touchY)
{
    if (config.display.displaymode != meshtastic_Config_DisplayConfig_DisplayMode_COLOR)
        return false;

    // arrows go in as D-pad keys; device-ui's input policy decides focus traversal per context
    switch (eventCode) {
    case INPUT_BROKER_UP:
        DisplayMirror::injectKey(LV_KEY_UP);
        break;
    case INPUT_BROKER_DOWN:
        DisplayMirror::injectKey(LV_KEY_DOWN);
        break;
    case INPUT_BROKER_LEFT:
        DisplayMirror::injectKey(LV_KEY_LEFT);
        break;
    case INPUT_BROKER_RIGHT:
        DisplayMirror::injectKey(LV_KEY_RIGHT);
        break;
    case INPUT_BROKER_SELECT:
        // with coordinates this is a touch long-press, as the physical touch driver emits it
        if (touchX || touchY)
            DisplayMirror::injectLongPress(touchX, touchY);
        else
            DisplayMirror::injectKey(LV_KEY_ENTER);
        break;
    case INPUT_BROKER_SELECT_LONG:
        DisplayMirror::injectLongPressKey(LV_KEY_ENTER);
        break;
    case INPUT_BROKER_USER_PRESS:
        DisplayMirror::injectTouch(touchX, touchY);
        break;
    case INPUT_BROKER_BACK:
    case INPUT_BROKER_CANCEL:
        DisplayMirror::injectKey(LV_KEY_ESC);
        break;
    default:
        if (kbChar)
            DisplayMirror::injectKey(kbChar);
        else
            return false;
        break;
    }
    return true;
}
} // namespace graphics
#endif

#if defined(HAS_QZSS_DCR)
namespace graphics
{
namespace
{
constexpr uint32_t MUI_MESSAGE_SCREEN_TIMEOUT_MS = 5 * 1000;
std::atomic<bool> muiMessageWakeRequested{false};
bool muiMessageWakeActive = false;
uint32_t muiMessageWakeStartedAt = 0;
uint16_t muiMessagePreviousScreenTimeout = 0;

void serviceMuiMessageScreenWake()
{
    if (!deviceScreen)
        return;

    auto *driver = deviceScreen->getDisplayDriver();
    if (!driver)
        return;

    if (config.display.displaymode != meshtastic_Config_DisplayConfig_DisplayMode_COLOR) {
        muiMessageWakeRequested.store(false, std::memory_order_release);
        if (muiMessageWakeActive && driver->getScreenTimeout() == MUI_MESSAGE_SCREEN_TIMEOUT_MS / 1000)
            driver->setScreenTimeout(muiMessagePreviousScreenTimeout);
        muiMessageWakeActive = false;
        return;
    }

    auto *display = driver->getDisplay();
    if (muiMessageWakeRequested.exchange(false, std::memory_order_acq_rel)) {
        const bool wasPowersaving = driver->isPowersaving();
        // Preserve the normal idle timeout when a message arrives while the display is already on.
        if (wasPowersaving) {
            if (!muiMessageWakeActive || driver->getScreenTimeout() != MUI_MESSAGE_SCREEN_TIMEOUT_MS / 1000)
                muiMessagePreviousScreenTimeout = driver->getScreenTimeout();
            muiMessageWakeStartedAt = Time::getMillis();
            muiMessageWakeActive = true;
            driver->setScreenTimeout(MUI_MESSAGE_SCREEN_TIMEOUT_MS / 1000);
        } else {
            if (muiMessageWakeActive && driver->getScreenTimeout() == MUI_MESSAGE_SCREEN_TIMEOUT_MS / 1000)
                driver->setScreenTimeout(muiMessagePreviousScreenTimeout);
            muiMessageWakeActive = false;
        }
        if (display)
            lv_display_trigger_activity(display);
        if (wasPowersaving)
            deviceScreen->forceWakeup();
    }

    const bool userActive = display && lv_display_get_inactive_time(display) < MUI_MESSAGE_SCREEN_TIMEOUT_MS;
    // Restoring the longer timeout while asleep makes the driver wake itself again.
    if (muiMessageWakeActive && Throttle::hasElapsed(muiMessageWakeStartedAt, MUI_MESSAGE_SCREEN_TIMEOUT_MS) && userActive &&
        !driver->isPowersaving()) {
        if (driver->getScreenTimeout() == MUI_MESSAGE_SCREEN_TIMEOUT_MS / 1000)
            driver->setScreenTimeout(muiMessagePreviousScreenTimeout);
        muiMessageWakeActive = false;
    }
}
} // namespace

void showMuiScreenForReceivedMessage()
{
    if (QzssDcr::isWakeOnMessageEnabled() && config.display.displaymode == meshtastic_Config_DisplayConfig_DisplayMode_COLOR)
        muiMessageWakeRequested.store(true, std::memory_order_release);
}
} // namespace graphics
#endif

void tft_task_handler(void *param = nullptr)
{
    while (true) {
        // No lock held here on purpose - device-ui guards its own SPI access.
        deviceScreen->task_handler();
#if defined(HAS_QZSS_DCR)
        graphics::serviceMuiMessageScreenWake();
        addQzssSettings();
#if defined(T_DECK) || defined(T_LORA_PAGER)
        updateRescanStatus();
#endif
        syncQzssModalFocus();
#endif
        deviceScreen->sleep();
    }
}

void startTftTask(void)
{
    if (!deviceScreen)
        return;

#if defined(ARCH_ESP32)
    xTaskCreatePinnedToCore(tft_task_handler, "tft", TFT_TASK_STACK_SIZE, NULL, 1, NULL, 0);
#elif defined(ARCH_PORTDUINO)
    std::thread *tft_task = new std::thread([] { tft_task_handler(); });
#endif
}

void tftSetup(void)
{
#ifdef SENSECAP_INDICATOR
    RemoteStorage::setBackend(new IndicatorRemoteFS());
    // the second bus is bridged to the RP2040, keep the keyboard scan off the
    // uninitialized local Wire1
    I2CKeyboardScanner::setSecondaryBus(i2cProxy);
#endif
#ifndef ARCH_PORTDUINO
    deviceScreen = &DeviceScreen::create(reentrantSpiLock);
    PacketAPI::create(PacketServer::init());
    deviceScreen->init(new PacketClient);
#else
    if (portduino_config.displayPanel != no_screen) {
        DisplayDriverConfig displayConfig;
        static char *panels[] = {"NOSCREEN", "X11",     "FB",      "ST7789",  "ST7735",  "ST7735S",
                                 "ST7796",   "ILI9341", "ILI9342", "ILI9486", "ILI9488", "HX8357D"};
        static char *touch[] = {"NOTOUCH", "XPT2046", "STMPE610", "GT911", "FT5x06"};
#if defined(USE_X11)
        if (portduino_config.displayPanel == x11) {
            if (portduino_config.displayWidth && portduino_config.displayHeight)
                displayConfig = DisplayDriverConfig(DisplayDriverConfig::device_t::X11, (uint16_t)portduino_config.displayWidth,
                                                    (uint16_t)portduino_config.displayHeight);
            else
                displayConfig.device(DisplayDriverConfig::device_t::X11);
        } else
#elif defined(USE_FRAMEBUFFER)
        if (portduino_config.displayPanel == fb) {
            // Rotation from yaml Display.OffsetRotate: 1=90, 2=180, 3=270 deg
            displayConfig.device(DisplayDriverConfig::device_t::FB)
                .panel(DisplayDriverConfig::panel_config_t{.type = panels[portduino_config.displayPanel],
                                                           .panel_width = (uint16_t)portduino_config.displayWidth,
                                                           .panel_height = (uint16_t)portduino_config.displayHeight,
                                                           .offset_rotation = (uint8_t)portduino_config.displayOffsetRotate});
        } else
#endif
        {
            displayConfig.device(DisplayDriverConfig::device_t::CUSTOM_TFT)
                .panel(DisplayDriverConfig::panel_config_t{.type = panels[portduino_config.displayPanel],
                                                           .panel_width = (uint16_t)portduino_config.displayWidth,
                                                           .panel_height = (uint16_t)portduino_config.displayHeight,
                                                           .rotation = (bool)portduino_config.displayRotate,
                                                           .pin_cs = (int16_t)portduino_config.displayCS.pin,
                                                           .pin_rst = (int16_t)portduino_config.displayReset.pin,
                                                           .offset_x = (uint16_t)portduino_config.displayOffsetX,
                                                           .offset_y = (uint16_t)portduino_config.displayOffsetY,
                                                           .offset_rotation = (uint8_t)portduino_config.displayOffsetRotate,
                                                           .invert = portduino_config.displayInvert ? true : false,
                                                           .rgb_order = (bool)portduino_config.displayRGBOrder,
                                                           .dlen_16bit = portduino_config.displayPanel == ili9486 ||
                                                                         portduino_config.displayPanel == ili9488})
                .bus(DisplayDriverConfig::bus_config_t{.freq_write = (uint32_t)portduino_config.displayBusFrequency,
                                                       .freq_read = 16000000,
                                                       .spi{.pin_dc = (int8_t)portduino_config.displayDC.pin,
                                                            .use_lock = true,
                                                            .spi_host = (uint16_t)portduino_config.display_spi_dev_int}})
                .input(DisplayDriverConfig::input_config_t{.keyboardDevice = portduino_config.keyboardDevice,
                                                           .pointerDevice = portduino_config.pointerDevice})
                .light(DisplayDriverConfig::light_config_t{.pin_bl = (int16_t)portduino_config.displayBacklight.pin,
                                                           .pwm_channel = (int8_t)portduino_config.displayBacklightPWMChannel.pin,
                                                           .invert = (bool)portduino_config.displayBacklightInvert});
            if (portduino_config.touchscreenI2CAddr == -1) {
                displayConfig.touch(
                    DisplayDriverConfig::touch_config_t{.type = touch[portduino_config.touchscreenModule],
                                                        .freq = (uint32_t)portduino_config.touchscreenBusFrequency,
                                                        .pin_int = (int16_t)portduino_config.touchscreenIRQ.pin,
                                                        .offset_rotation = (uint8_t)portduino_config.touchscreenRotate,
                                                        .spi{
                                                            .spi_host = (int8_t)portduino_config.touchscreen_spi_dev_int,
                                                        },
                                                        .pin_cs = (int16_t)portduino_config.touchscreenCS.pin});
            } else {
                displayConfig.touch(DisplayDriverConfig::touch_config_t{
                    .type = touch[portduino_config.touchscreenModule],
                    .freq = (uint32_t)portduino_config.touchscreenBusFrequency,
                    .x_min = 0,
                    .x_max = (int16_t)((portduino_config.touchscreenRotate & 1 ? portduino_config.displayWidth
                                                                               : portduino_config.displayHeight) -
                                       1),
                    .y_min = 0,
                    .y_max = (int16_t)((portduino_config.touchscreenRotate & 1 ? portduino_config.displayHeight
                                                                               : portduino_config.displayWidth) -
                                       1),
                    .pin_int = (int16_t)portduino_config.touchscreenIRQ.pin,
                    .offset_rotation = (uint8_t)portduino_config.touchscreenRotate,
                    .i2c{.i2c_addr = (uint8_t)portduino_config.touchscreenI2CAddr}});
            }
        }
        deviceScreen = &DeviceScreen::create(&displayConfig, &reentrantSpiLock);
        PacketAPI::create(PacketServer::init());
        deviceScreen->init(new PacketClient);
    } else {
        LOG_INFO("Running without TFT display");
    }
#endif

    if (deviceScreen) {
#if defined(T_LORA_PAGER)
        if (auto *displayDriver = deviceScreen->getDisplayDriver()) {
            // Paint the boot screen immediately without starting input polling during early I2C init.
            lv_refr_now(displayDriver->getDisplay());
        }
#endif
#if HAS_MUI_MIRROR
        // LVGL is up and the UI task has not started, which DisplayMirror::start needs
        DisplayMirror::start(deviceScreen->getDisplayDriver());
        {
            lv_display_t *disp = lv_display_get_default();
            graphics::screenMirror.setMuiSource(
                []() { DisplayMirror::requestFullRefresh(); }, disp ? (uint16_t)lv_display_get_horizontal_resolution(disp) : 0,
                disp ? (uint16_t)lv_display_get_vertical_resolution(disp) : 0, DisplayMirror::pixelsByteSwapped());
        }
        DisplayMirror::setFrameObserver([](int16_t x, int16_t y, uint16_t w, uint16_t h, const uint16_t *px, uint16_t stride) {
            graphics::screenMirror.onMuiRect(x, y, w, h, px, stride);
        });
#endif
#ifdef ARCH_ESP32
        if (!tftSleepObserver) {
            tftSleepObserver = new CallbackObserver<DeviceScreen, void *>(deviceScreen, &DeviceScreen::prepareSleep);
        }
        if (!endSleepObserver) {
            endSleepObserver = new CallbackObserver<DeviceScreen, esp_sleep_wakeup_cause_t>(deviceScreen, &DeviceScreen::wakeUp);
        }
        tftSleepObserver->observe(&notifyLightSleep);
        endSleepObserver->observe(&notifyLightSleepEnd);
#endif
    }
#if !defined(T_LORA_PAGER)
    startTftTask();
#endif
}

#endif
