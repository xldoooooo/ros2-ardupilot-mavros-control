// Primary-view instance culling shared by the two exhibition renderers.
#pragma once

#include "SceneViewExtension.h"

class FFarmOcclusion final : public FWorldSceneViewExtension
{
public:
    FFarmOcclusion(const FAutoRegister& Auto, UWorld* World);
    void Close();

private:
    struct FInstanceOcclusion;
    TSharedPtr<FInstanceOcclusion> InstanceOcclusion;
    TSharedRef<bool, ESPMode::ThreadSafe> GuardEdges;
    void BeginRenderViewFamily(FSceneViewFamily& Family) override;
    void PreRenderView_RenderThread(FRDGBuilder& Graph, FSceneView& View) override;
};
