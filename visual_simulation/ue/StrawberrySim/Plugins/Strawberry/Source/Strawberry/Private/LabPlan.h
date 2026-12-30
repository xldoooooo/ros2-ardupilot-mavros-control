#pragma once
#include "CoreMinimal.h"

// The tiled end bay tapers at the console. Estimated from the diagonal tile joints.
// One plane clips both horizontal finishes and the walking camera.
namespace LabPlan
{
constexpr double Length = 1800, Width = 800, Cut = 242;
constexpr double Line = Length + Width - Cut;
constexpr double Side = Length - Cut, End = Width - Cut;

inline double LimitX(double Y)
{
    return FMath::Min(Length,Line-Y);
}

inline FTransform ConsoleWall()
{
    return FTransform(FRotator(0,-45,0),FVector(Side,Width,0));
}

inline FVector Inside(FVector P)
{
    constexpr double Margin = 10;
    P = P.BoundToBox(FVector(Margin,Margin,Margin),FVector(Length-Margin,Width-Margin,290-Margin));
    // Project along the normal so looking and walking along the slant stays smooth.
    const double D = FMath::Max(0., (P.X+P.Y-Line+Margin*UE_SQRT_2)*.5);
    return P - FVector(D,D,0);
}
}
