#pragma once

#include "CoreMinimal.h"
#include "ProceduralMeshComponent.h"

enum class ELabMat : uint8
{
    Paint, Metal, Glass, Glow, Breathe, Screen, Rubber, Water, Foam, Tile, Sky, Net, Wood, Ceiling, City, Facade, Count
};

// Centimetres, sRGB 0xRRGGBB. Each removable object owns one batch per finish.
struct FLabBuilder
{
    FProcMeshSection Sections[int32(ELabMat::Count)];
    FTransform Transform = FTransform::Identity;

    void Box(FVector Center, FVector FullSize, uint32 RGB, ELabMat Mat = ELabMat::Paint,
             FRotator R = FRotator::ZeroRotator, double Bevel = 0);
    void Rod(FVector A, FVector End, double Radius, uint32 RGB, ELabMat Mat = ELabMat::Paint,
             int32 Sides = 12);
    void Ring(FVector Center, FVector Normal, double Radius, double TubeRadius, uint32 RGB,
              ELabMat Mat = ELabMat::Paint, int32 Sides = 32);
    // The visible side faces (C1 - A) cross (C2 - A).
    void Quad(FVector A, FVector C1, FVector C2, FVector D, uint32 RGB, ELabMat Mat = ELabMat::Paint);
};
