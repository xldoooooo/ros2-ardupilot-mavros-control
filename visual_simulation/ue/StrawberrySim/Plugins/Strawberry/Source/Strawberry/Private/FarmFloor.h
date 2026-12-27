// The epoxy is continuous across floor instances. Derive the polished areas
// from the same metre coordinates as the two doorways and the column feet.
#pragma once

#include "FarmMap.h"
#include "Materials/MaterialInstanceDynamic.h"

inline void BindFarmFloor(UMaterialInstanceDynamic& Floor, const FFarmMap& Map)
{
    const double Mid = .5 * (Map.South + Map.North);
    Floor.SetVectorParameterValue(TEXT("FloorRoom"), FLinearColor(float(Map.West), float(Map.East), float(Mid)));

    // On an irregular edited layout keep the door and cleaning variations,
    // without extrapolating imaginary rows of columns into open floor.
    if (Map.Aisles.IsEmpty() || Map.Racks.Num() != Map.Aisles.Num() + 1) return;
    const auto& First = Map.Racks[0];
    const double Width = Map.Aisles[0].Width;
    if (Width <= 0. || First.BayLength <= 0.) return;
    const double Pitch = First.Depth + Width;
    const double South = Mid - .5 * (Map.Racks.Num() - 1) * Pitch;
    TArray<double, TInlineAllocator<8>> Centres;
    for (const auto& R : Map.Racks)
    {
        if (R.X != First.X || R.Depth != First.Depth || R.BayLength != First.BayLength ||
            R.Bays != First.Bays || R.Yaw != 0.) return;
        Centres.Add(R.Y);
    }
    Centres.Sort();
    for (int32 I = 0; I < Centres.Num(); ++I)
        if (!FMath::IsNearlyEqual(Centres[I], South + I * Pitch, .0001)) return;

    Floor.SetVectorParameterValue(TEXT("FloorRows"), FLinearColor(float(First.X),
        float(First.X + First.Length()), float(South + .5 * Pitch)));
    Floor.SetVectorParameterValue(TEXT("FloorGrid"), FLinearColor(float(Pitch),
        float(.5 * Width), float(First.BayLength)));
}
