// Build the presentation lookup table without changing the solver's organ IDs.
#pragma once

#include "CoreMinimal.h"
#include "FarmAmbient.h"

class FJsonObject;
struct FFarmMap;
struct FFarmSiteInstance;

class FFarmBinding
{
public:
    // A null scene is a local static layout. Its flowers still have world anchors.
    bool Open(const FFarmMap& Map, const FJsonObject* Scene, const FString& FieldFolder, FString& Error);
    bool Place(const FFarmSiteInstance& Instance, const FJsonObject& Part, float& Base, FString& Error);

    int32 Organs = 0;
    TArray<float> Indices;
    TArray<FFarmBloom> Flowers;

private:
    struct FOrgan
    {
        FVector Root, Tip; // world UE centimetres
        int32 Id;
    };
    struct FRow
    {
        bool bNorth = false;
        double AisleY = 0;
        FString Crop;
        TArray<FOrgan> ByKind[4];
        int32 Nearest(int32 Kind, const FVector& Root, const FVector& Tip) const;
    };
    TMap<FIntVector, FRow> Rows; // (aisle, rack, zero-based level)
};
