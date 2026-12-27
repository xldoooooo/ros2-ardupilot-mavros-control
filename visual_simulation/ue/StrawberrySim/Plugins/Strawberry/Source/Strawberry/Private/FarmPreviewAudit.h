// Optional offscreen checks for the local rig's immediate scene captures.
#pragma once

#include "CoreMinimal.h"

struct FFarmCapture;
struct FFarmFrame;
class FSceneView;
class UStaticMeshComponent;

class FFarmPreviewAudit
{
public:
    FFarmPreviewAudit(const FString& Output, const FFarmCapture& Shot, const FFarmFrame* Source,
                      const TMap<FString, TObjectPtr<UStaticMeshComponent>>& Body, bool Warmup);
    ~FFarmPreviewAudit();
    FFarmPreviewAudit(const FFarmPreviewAudit&) = delete;
    FFarmPreviewAudit& operator=(const FFarmPreviewAudit&) = delete;

    // This stamp travels with the immutable shadow update. Never sample GT
    // state from a view callback or compare the GT and RT frame counters.
    struct FShadow
    {
        uint64 Tick = 0;
        uint32 Root = 0;
        TArray<FVector> Eyes;
    };

    static bool Enabled();
    static void Observe(const FSceneView& View, const FShadow* Shadow, FVector4f Aircraft,
                        TConstArrayView<FVector4f> Rows, int32 Phases, int32 Draws);

private:
    bool bEnabled = false;
};
