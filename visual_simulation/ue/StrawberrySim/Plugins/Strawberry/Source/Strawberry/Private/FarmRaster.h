// World-scoped deferred rack lights. Never constructed for a research camera.
#pragma once

#include "FarmTransfer.h"
#include "FarmShadow.h"
#include "SceneViewExtension.h"

class FFarmRaster final : public FWorldSceneViewExtension
{
public:
    FFarmRaster(const FAutoRegister& Auto, UWorld* World, UTexture2D* Table, UTexture2D* Indices);
    FFarmShadow Shadow;
    void Aircraft(const TMap<FString, TObjectPtr<UStaticMeshComponent>>& Body,
                  const TMap<FString, TObjectPtr<UStaticMesh>>& Blades);
    void Install(TSharedRef<FFarmTransfer> Data, FLinearColor Rack, FLinearColor Top,
                 float Shoulder, float Haze, float Throw, float InnerThrow, float Opal);
    void Set(int32 Index, float Value);
    float Power(int32 Index) const;
    void Close();

private:
    struct FRenderState;
    TSharedRef<FRenderState, ESPMode::ThreadSafe> State;
    struct FInstanceOcclusion;
    TSharedPtr<FInstanceOcclusion> InstanceOcclusion;
    TSharedPtr<const FFarmTransfer> Layout;
    TArray<FVector4f> Drivers;
    FVector3f Rated[2];
    bool bDirty = true;

    void SetupView(FSceneViewFamily& Family, FSceneView& View) override;
    void BeginRenderViewFamily(FSceneViewFamily& Family) override;
    void PreRenderView_RenderThread(FRDGBuilder& Graph, FSceneView& View) override;
    static void GuardFarmHZB(FRDGBuilder& Graph, FSceneView& View);
    void PostRenderBasePassDeferred_RenderThread(FRDGBuilder& Graph, FSceneView& View,
        const FRenderTargetBindingSlots& Targets, TRDGUniformBufferRef<FSceneTextureUniformParameters> Textures) override;
};
