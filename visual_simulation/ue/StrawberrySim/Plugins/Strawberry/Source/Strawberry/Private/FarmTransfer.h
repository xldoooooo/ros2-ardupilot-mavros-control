// The display lighting solve only consumes static, validated geometry.
// All coordinates are Unreal world centimetres. A strip is one electrical circuit.
#pragma once

#include "CoreMinimal.h"
#include "FarmLightCache.h"

struct FFarmBallast
{
    float X, Width, Loss;
};

struct FFarmStrip
{
    TArray<FFarmBallast> Bays;
    float Y = 0, Z = 0, Lip = 0, Face = 0, Side = 0, Depth = 70;
    float HalfSpan = 0, Height = 0, MinX = 0, MaxX = 0;
    // End hardware for live direct lighting only. The static solve uses
    // the assembled triangles, including the fan when actually fitted.
    float BayLength = 0;
    bool bWestFan = false;
    // Side points into the rack. Zero denotes a ceiling circuit.
    bool Add(FVector CenterCm, float WidthCm, float HeightCm, float Reduction);
    void Finish();
    float Standby(float X) const;
    float RatedLength() const;
private:
    float LoY = 0, HiY = 0;
};

struct FFarmLane
{
    float CenterY = 0;
    int32 First = 0, Count = 0;  // the final entry is the ceiling
};

struct FFarmTransfer
{
    static constexpr int32 Inputs = 12; // packed (half transfer, circuit)
    TArray<FFarmStrip> Strips;
    TArray<FFarmLane> Lanes;
    FVector2f ThrowCm{0, 0}; // outer, inner; the ceiling remains fixed
    FVector3f Origin, Step;
    FIntVector Size;
    TArray<uint32> Weights;
    FString Key;
    int64 Bytes = 0;
    bool bHit = false;

    bool Solve(FFarmLightCache& Cache, const FString& Root, const FFarmMap* Map,
               TFunctionRef<bool()> Cancelled,
               TFunctionRef<void(float)> Progress, FString& Error);
    // Static fixture placement and driver grouping, never the slider values.
    FString Version() const;
};
