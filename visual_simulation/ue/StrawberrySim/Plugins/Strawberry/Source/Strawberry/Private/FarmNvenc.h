// Direct Linux research outputs. Only the game thread advances the per-lens
// ticket counters. The RHI thread fills a slot and one worker consumes it.
#pragma once
#include "FarmState.h"

#if PLATFORM_LINUX
class FRHICommandListBase;
class FRHITexture;
struct FFarmNvencApi;

struct FFarmNvencLens
{
    static void ConfigureVulkan();
    bool Open(const FFarmCamera& Camera);
    ~FFarmNvencLens();
    bool Full() const;
    bool Copy(FRHICommandListBase& Cmd, FRHITexture* Texture, uint32 Ticket);
    bool Deliver(const FFarmCapture& Capture, FReceiver& Peer, uint32 Ticket, int64& Bytes, double& Encoded);

    uint32 Submitted = 0;
    uint32 Retired = 0;

private:
    const FFarmNvencApi* Api = nullptr;
    void* Lens = nullptr;
};
#endif
