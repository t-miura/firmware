#pragma once

#include "MeshTypes.h"

class RadioInterface;

/**
 * A module's hook into the radio driver's per-packet TX lifecycle.
 *
 * The driver knows this interface and nothing about who implements it: a module needing per-packet
 * radio state (MeshBeacon's preset switch) subclasses this, and one instance registers itself for
 * the life of the program.
 */
class RadioTxHook
{
    friend class RadioTxHooks;

  public:
    enum class HookOrder : uint8_t { Head, Tail };

  private:
    RadioTxHook *nextHook = nullptr;
    const HookOrder hookOrder;
    const bool carrierSenseHook;
    bool linked = false;
    static RadioTxHook *hookList;
    static uint8_t carrierSenseHookCount;

  public:
    /// What the driver should do with the packet at the head of the TX queue.
    enum PreTxAction {
        PRETX_SEND,  ///< nothing pending, transmit as usual
        PRETX_DEFER, ///< the radio config changed, re-run the transmit delay before sending
        PRETX_DROP   ///< this packet must not go out on the current radio config
    };

    explicit RadioTxHook(HookOrder order = HookOrder::Head, bool isCarrierSense = false);
    virtual ~RadioTxHook();

    void linkHook();
    void unlinkHook();
    bool isLinked() const { return linked; }

    /// The driver is about to transmit p (NULL when the queue is empty): set up any state it needs.
    virtual PreTxAction beforeTransmit(RadioInterface *iface, meshtastic_MeshPacket *p) { return PRETX_SEND; }

    /// Lightweight pre-stage hook at ISR_TX: defaults to beforeTransmit(); carrier-sense hooks skip LBT here.
    virtual PreTxAction preStageTransmit(RadioInterface *iface, meshtastic_MeshPacket *p) { return beforeTransmit(iface, p); }

    /// Post-CAD, pre-key-up carrier sense check inside RadioSequence (only called when carrierSenseHookCount > 0).
    virtual PreTxAction checkCarrierSense(RadioInterface *iface, meshtastic_MeshPacket *p) { return PRETX_SEND; }

    /// Remaining delay (ms) requested by this hook after PRETX_DEFER, or 0 for default CSMA.
    virtual uint32_t getDeferDelayMs(uint32_t now) const { return 0; }

    /// True while p needs the radio left on its own config, so the driver must not listen instead.
    virtual bool holdsRadio(const meshtastic_MeshPacket *p) { return false; }

    /// The driver completed transmitting p.
    virtual void postTransmit(RadioInterface *iface, const meshtastic_MeshPacket *p) {}

    virtual void onTransmit(const meshtastic_MeshPacket *p, bool completed) {}

    /// The driver is done with p - sent, cancelled or dropped. Release anything held for it.
    virtual void packetReleased(RadioInterface *iface, const meshtastic_MeshPacket *p) {}
};

/// Driver-side fan-out over the registered hooks; every call is a no-op when none are registered.
class RadioTxHooks
{
  public:
    /// The first hook not returning PRETX_SEND decides, and the rest are not consulted.
    static RadioTxHook::PreTxAction beforeTransmit(RadioInterface *iface, meshtastic_MeshPacket *p);
    static RadioTxHook::PreTxAction preStageTransmit(RadioInterface *iface, meshtastic_MeshPacket *p);
    static RadioTxHook::PreTxAction checkCarrierSense(RadioInterface *iface, meshtastic_MeshPacket *p)
    {
        if (RadioTxHook::carrierSenseHookCount == 0)
            return RadioTxHook::PRETX_SEND;
        return runCarrierSenseHooks(iface, p);
    }
    static uint8_t getCarrierSenseHookCount() { return RadioTxHook::carrierSenseHookCount; }
    static uint32_t getDeferDelayMs(uint32_t now);
    static bool holdsRadio(const meshtastic_MeshPacket *p);
    static void postTransmit(RadioInterface *iface, const meshtastic_MeshPacket *p);
    static void onTransmit(const meshtastic_MeshPacket *p, bool completed);
    static void packetReleased(RadioInterface *iface, const meshtastic_MeshPacket *p);

  private:
    static RadioTxHook::PreTxAction runCarrierSenseHooks(RadioInterface *iface, meshtastic_MeshPacket *p);
};
