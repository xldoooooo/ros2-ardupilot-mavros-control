// Fresh, locally projected plant depth for the raster rack lights.
#pragma once

#include "CoreMinimal.h"
#include "ShaderParameterStruct.h"

class FSceneView;
class UStaticMesh;
class UStaticMeshComponent;
class UTexture2D;

BEGIN_SHADER_PARAMETER_STRUCT(FFarmShadowParameters, )
    SHADER_PARAMETER_RDG_TEXTURE(Texture2D, FarmShadowAtlas)
    SHADER_PARAMETER_SAMPLER(SamplerComparisonState, FarmShadowSampler)
    SHADER_PARAMETER_RDG_BUFFER_SRV(StructuredBuffer<float4>, FarmShadowWindows)
    SHADER_PARAMETER(FVector4f, FarmShadowInfo)
    SHADER_PARAMETER(FVector4f, FarmShadowAircraft)
    SHADER_PARAMETER(uint32, FarmShadowPhases)
END_SHADER_PARAMETER_STRUCT()

class FFarmShadow
{
public:
    FFarmShadow();
    void Open(UTexture2D* Table, UTexture2D* Indices = nullptr);
    // Axis follows the tubes. (-Axis.Y, Axis.X) faces the aisle in UE.
    // HalfRail is measured between lit endpoints, not between posts.
    void Group(int32 Index, FVector CenterCm, float SpanCm, FVector Axis,
               float HalfSpanCm, float HalfRailCm, FVector2f LedgeCm,
               FVector2f CeilingCm = FVector2f::ZeroVector);

    // Sample components keep their own per-view LOD selection and organ offset.
    void Add(UStaticMeshComponent* Canopy, int32 First, int32 Group);

    // The full site chooses a single-LOD prototype per placement across all views.
    void BeginFrame();
    void Add(UStaticMesh* Mesh, const FTransform& Placement, float SignedBase, int32 Group, float BendCm);
    void Aircraft(const TMap<FString, TObjectPtr<UStaticMeshComponent>>& Body,
                  const TMap<FString, TObjectPtr<UStaticMesh>>& Blades);
    void FinishFrame(FVector Eye, TConstArrayView<FVector> Others);
    FVector4f MovingBounds_RenderThread() const;
    void Close();

    void Render(FRDGBuilder& GraphBuilder, const FSceneView& View, FFarmShadowParameters& Out,
                TConstArrayView<FVector4f> Power = {}, bool Direct = true, bool AircraftOnly = false) const;

private:
    struct FState;
    const TSharedRef<FState, ESPMode::ThreadSafe> State;
};
