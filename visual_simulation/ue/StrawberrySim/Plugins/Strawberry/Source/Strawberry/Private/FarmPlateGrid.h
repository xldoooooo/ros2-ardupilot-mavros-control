// Opt-in direct-light grid experiment for the local hardware benchmark.
#pragma once

#include "SceneViewExtension.h"

struct FFarmSiteInstance;
struct FProcMeshSection;
class FRHIGPUBufferReadback;

class FFarmPlateGrid final : public FWorldSceneViewExtension
{
public:
    static bool Matches(const FProcMeshSection& Deck);
    FFarmPlateGrid(const FAutoRegister& Auto, UWorld* World, TConstArrayView<FFarmSiteInstance> Plan);

private:
    TArray<FVector4f> Plates;
    TSharedPtr<FRHIGPUBufferReadback, ESPMode::ThreadSafe> Audit;
    uint32 AuditFrame = 0;
    bool bPending = false;
    bool bCheckReceiver = false;

    void PostRenderBasePassDeferred_RenderThread(FRDGBuilder& Graph, FSceneView& View,
        const FRenderTargetBindingSlots& Targets, TRDGUniformBufferRef<FSceneTextureUniformParameters> Textures) override;
};
