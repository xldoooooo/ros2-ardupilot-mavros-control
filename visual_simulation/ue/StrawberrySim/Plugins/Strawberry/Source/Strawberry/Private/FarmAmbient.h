// Optional visual detail for the local player. Never owns or advances a source clock.
#pragma once

#include "CoreMinimal.h"

class AActor;
struct FFarmFrame;

// Flower surface and horizontal direction to the aisle in UE world space, centimetres.
// Lever is a vector in the same basis. Motion remains the original ENU metre table.
struct FFarmBloom
{
    FVector Center = FVector::ZeroVector;
    FVector Normal = FVector::UpVector;
    FVector ToAisle = FVector::RightVector;
    double FloorZ = 0;
    int32 Joint = INDEX_NONE;
    double AisleDistance = 50;
    float Weight = 1;
    FVector Lever = FVector::ZeroVector;
};

class FFarmAmbient
{
public:
    FFarmAmbient();
    ~FFarmAmbient();
    bool Open(AActor& Owner, TConstArrayView<FFarmBloom> Flowers, int32 Seed, bool bBees, bool bPetals);
    void Update(const FVector& Eye, TConstArrayView<FFarmFrame> Replay, int32 Step,
                TConstArrayView<FVector4f> Motion = {}, double WalkSeconds = 0);
    void Close();

private:
    struct FPopulation;
    TUniquePtr<FPopulation> Population;
};
