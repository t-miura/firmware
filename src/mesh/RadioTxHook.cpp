#include "RadioTxHook.h"

RadioTxHook *RadioTxHook::hookList = nullptr;
uint8_t RadioTxHook::carrierSenseHookCount = 0;

RadioTxHook::RadioTxHook(HookOrder order, bool isCarrierSense) : hookOrder(order), carrierSenseHook(isCarrierSense)
{
    linkHook();
}

void RadioTxHook::linkHook()
{
    if (linked)
        return;
    if (hookOrder == HookOrder::Head) {
        nextHook = hookList;
        hookList = this;
    } else {
        RadioTxHook **tail = &hookList;
        while (*tail)
            tail = &(*tail)->nextHook;
        nextHook = nullptr;
        *tail = this;
    }
    linked = true;
    if (carrierSenseHook)
        ++carrierSenseHookCount;
}

void RadioTxHook::unlinkHook()
{
    if (!linked)
        return;
    for (RadioTxHook **slot = &hookList; *slot; slot = &(*slot)->nextHook) {
        if (*slot == this) {
            *slot = nextHook;
            break;
        }
    }
    nextHook = nullptr;
    linked = false;
    if (carrierSenseHook && carrierSenseHookCount > 0)
        --carrierSenseHookCount;
}

RadioTxHook::~RadioTxHook()
{
    unlinkHook();
}

RadioTxHook::PreTxAction RadioTxHooks::beforeTransmit(RadioInterface *iface, meshtastic_MeshPacket *p)
{
    for (RadioTxHook *h = RadioTxHook::hookList; h;) {
        RadioTxHook *next = h->nextHook;
        if (h->linked) {
            const RadioTxHook::PreTxAction action = h->beforeTransmit(iface, p);
            if (action != RadioTxHook::PRETX_SEND)
                return action;
        }
        h = h->linked ? h->nextHook : next;
    }
    return RadioTxHook::PRETX_SEND;
}

RadioTxHook::PreTxAction RadioTxHooks::preStageTransmit(RadioInterface *iface, meshtastic_MeshPacket *p)
{
    for (RadioTxHook *h = RadioTxHook::hookList; h;) {
        RadioTxHook *next = h->nextHook;
        if (h->linked) {
            const RadioTxHook::PreTxAction action = h->preStageTransmit(iface, p);
            if (action != RadioTxHook::PRETX_SEND)
                return action;
        }
        h = h->linked ? h->nextHook : next;
    }
    return RadioTxHook::PRETX_SEND;
}

RadioTxHook::PreTxAction RadioTxHooks::runCarrierSenseHooks(RadioInterface *iface, meshtastic_MeshPacket *p)
{
    for (RadioTxHook *h = RadioTxHook::hookList; h;) {
        RadioTxHook *next = h->nextHook;
        if (h->linked) {
            const RadioTxHook::PreTxAction action = h->checkCarrierSense(iface, p);
            if (action != RadioTxHook::PRETX_SEND)
                return action;
        }
        h = h->linked ? h->nextHook : next;
    }
    return RadioTxHook::PRETX_SEND;
}

uint32_t RadioTxHooks::getDeferDelayMs(uint32_t now)
{
    uint32_t maxDelay = 0;
    for (RadioTxHook *h = RadioTxHook::hookList; h;) {
        RadioTxHook *next = h->nextHook;
        if (h->linked) {
            const uint32_t d = h->getDeferDelayMs(now);
            if (d > maxDelay)
                maxDelay = d;
        }
        h = h->linked ? h->nextHook : next;
    }
    return maxDelay;
}

bool RadioTxHooks::holdsRadio(const meshtastic_MeshPacket *p)
{
    for (RadioTxHook *h = RadioTxHook::hookList; h;) {
        RadioTxHook *next = h->nextHook;
        if (h->linked && h->holdsRadio(p))
            return true;
        h = h->linked ? h->nextHook : next;
    }
    return false;
}

void RadioTxHooks::postTransmit(RadioInterface *iface, const meshtastic_MeshPacket *p)
{
    for (RadioTxHook *h = RadioTxHook::hookList; h;) {
        RadioTxHook *next = h->nextHook;
        if (h->linked)
            h->postTransmit(iface, p);
        h = h->linked ? h->nextHook : next;
    }
}

void RadioTxHooks::onTransmit(const meshtastic_MeshPacket *p, bool completed)
{
    for (RadioTxHook *h = RadioTxHook::hookList; h;) {
        RadioTxHook *next = h->nextHook;
        if (h->linked)
            h->onTransmit(p, completed);
        h = h->linked ? h->nextHook : next;
    }
}

void RadioTxHooks::packetReleased(RadioInterface *iface, const meshtastic_MeshPacket *p)
{
    for (RadioTxHook *h = RadioTxHook::hookList; h;) {
        RadioTxHook *next = h->nextHook;
        if (h->linked)
            h->packetReleased(iface, p);
        h = h->linked ? h->nextHook : next;
    }
}
