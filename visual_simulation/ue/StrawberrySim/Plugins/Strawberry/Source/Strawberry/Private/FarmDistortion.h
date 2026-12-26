// Brown-Conrady output is sampled from an overscanned pinhole render, never the observer.
#pragma once
#include "CoreMinimal.h"

struct FFarmCamera;
class FTextureRenderTargetResource;

struct FFarmDistortion
{
    FIntPoint Size, Padding = FIntPoint::ZeroValue;
    FVector4f Intrinsics, Coefficients;
    float K3 = 0;
    bool Init(const FFarmCamera& Camera);
    bool Enabled() const { return Padding != FIntPoint::ZeroValue; }
    void Render(FTextureRenderTargetResource* Source, FTextureRenderTargetResource* Destination) const;
};
