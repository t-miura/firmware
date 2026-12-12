#pragma once
#include "configuration.h"
#if defined(TRACKER_T1000_E) || defined(L1S_AT6668)
#include "SinglePortModule.h"

// L1S settings via text commands on the user-created "l1s-cmd" secondary channel.
class L1sCommandModule : public SinglePortModule
{
  public:
    L1sCommandModule();

  protected:
    virtual ProcessMessage handleReceived(const meshtastic_MeshPacket &mp) override;

  private:
    bool remoteAllowed = false;
    bool langEnglish = false; // default Japanese, persisted in l1s_cmd.dat
    bool remoteLoaded = false;
    bool hasRemoteMs = false;
    uint32_t lastRemoteMs = 0;
    unsigned lastMinutes = 5;
    struct Seen {
        uint32_t from = 0;
        uint32_t id = 0;
    };
    Seen seen[16];
    unsigned seenIdx = 0;

    void loadRemote();
    bool saveRemote();
    bool alreadySeen(uint32_t from, uint32_t id);
    void reply(const meshtastic_MeshPacket &mp, bool local, const char *text);
    void replyStatus(const meshtastic_MeshPacket &mp, bool local, const char *prefix);
    void replyHelp(const meshtastic_MeshPacket &mp, bool local);
};

extern L1sCommandModule *l1sCommandModule;
#endif // TRACKER_T1000_E || L1S_AT6668
