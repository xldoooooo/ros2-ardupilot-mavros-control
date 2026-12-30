// Opt-in direct-light grid experiment for the local hardware benchmark.
#pragma once

#include "SceneViewExtension.h"

struct FFarmSiteInstance;
class FFarmSiteLights;
struct FProcMeshSection;
class FRHIGPUBufferReadback;

class FFarmPlateGrid final : public FWorldSceneViewExtension
{
public:
    static bool Matches(const FProcMeshSection& Deck);
    FFarmPlateGrid(const FAutoRegister& Auto, UWorld* World, TConstArrayView<FFarmSiteInstance> Plan,
                   const FFarmSiteLights& Lights);

private:
    TArray<FVector4f> Plates;
    TArray<FVector4f> Emitters;
    TRefCountPtr<class FRDGPooledBuffer> StaticEmitters;
    void BuildEmitters(const FFarmSiteLights& Lights);
    // Optional regular array of validated, complete tiers (world centimetres).
    FVector4f SpanXY = FVector4f(0,0,0,0);
    FVector4f SpanYZ = FVector4f(0,0,0,0);
    uint32 SpanLayers = 0;
    void FindArray();
    TSharedPtr<FRHIGPUBufferReadback, ESPMode::ThreadSafe> Audit;
    uint32 AuditFrame = 0;
    bool bPending = false;
    bool bCheckReceiver = false;
    bool bMeasureOnly = false;

    void PostRenderBasePassDeferred_RenderThread(FRDGBuilder& Graph, FSceneView& View,
        const FRenderTargetBindingSlots& Targets, TRDGUniformBufferRef<FSceneTextureUniformParameters> Textures) override;
};
