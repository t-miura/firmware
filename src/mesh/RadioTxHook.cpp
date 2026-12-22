#include "RadioTxHook.h"

RadioTxHook *RadioTxHook::hookList = nullptr;
uint8_t RadioTxHook::carrierSenseHookCount = 0;

RadioTxHook::RadioTxHook(HookOrder order, bool isCarrierSense) : carrierSenseHook(isCarrierSense)
{
    if (order == HookOrder::Head) {
        nextHook = hookList;
        hookList = this;
    } else {
        RadioTxHook **tail = &hookList;
        while (*tail)
            tail = &(*tail)->nextHook;
        nextHook = nullptr;
        *tail = this;
    }
    if (carrierSenseHook)
        ++carrierSenseHookCount;
}

RadioTxHook::~RadioTxHook()
{
    for (RadioTxHook **slot = &hookList; *slot; slot = &(*slot)->nextHook) {
        if (*slot == this) {
            *slot = nextHook;
            break;
        }
    }
    nextHook = nullptr;
    if (carrierSenseHook && carrierSenseHookCount > 0)
        --carrierSenseHookCount;
}

RadioTxHook::PreTxAction RadioTxHooks::beforeTransmit(RadioInterface *iface, meshtastic_MeshPacket *p)
{
    for (RadioTxHook *h = RadioTxHook::hookList; h; h = h->nextHook) {
        const RadioTxHook::PreTxAction action = h->beforeTransmit(iface, p);
        if (action != RadioTxHook::PRETX_SEND)
            return action;
    }
    return RadioTxHook::PRETX_SEND;
}

RadioTxHook::PreTxAction RadioTxHooks::preStageTransmit(RadioInterface *iface, meshtastic_MeshPacket *p)
{
    for (RadioTxHook *h = RadioTxHook::hookList; h; h = h->nextHook) {
        const RadioTxHook::PreTxAction action = h->preStageTransmit(iface, p);
        if (action != RadioTxHook::PRETX_SEND)
            return action;
    }
    return RadioTxHook::PRETX_SEND;
}

RadioTxHook::PreTxAction RadioTxHooks::runCarrierSenseHooks(RadioInterface *iface, meshtastic_MeshPacket *p)
{
    for (RadioTxHook *h = RadioTxHook::hookList; h; h = h->nextHook) {
        const RadioTxHook::PreTxAction action = h->checkCarrierSense(iface, p);
        if (action != RadioTxHook::PRETX_SEND)
            return action;
    }
    return RadioTxHook::PRETX_SEND;
}

uint32_t RadioTxHooks::getDeferDelayMs(uint32_t now)
{
    uint32_t maxDelay = 0;
    for (RadioTxHook *h = RadioTxHook::hookList; h; h = h->nextHook) {
        const uint32_t d = h->getDeferDelayMs(now);
        if (d > maxDelay)
            maxDelay = d;
    }
    return maxDelay;
}

bool RadioTxHooks::holdsRadio(const meshtastic_MeshPacket *p)
{
    for (RadioTxHook *h = RadioTxHook::hookList; h; h = h->nextHook)
        if (h->holdsRadio(p))
            return true;
    return false;
}

void RadioTxHooks::postTransmit(RadioInterface *iface, const meshtastic_MeshPacket *p)
{
    for (RadioTxHook *h = RadioTxHook::hookList; h; h = h->nextHook)
        h->postTransmit(iface, p);
}

void RadioTxHooks::onTransmit(const meshtastic_MeshPacket *p, bool completed)
{
    for (RadioTxHook *h = RadioTxHook::hookList; h; h = h->nextHook)
        h->onTransmit(p, completed);
}

void RadioTxHooks::packetReleased(RadioInterface *iface, const meshtastic_MeshPacket *p)
{
    for (RadioTxHook *h = RadioTxHook::hookList; h; h = h->nextHook)
        h->packetReleased(iface, p);
}
