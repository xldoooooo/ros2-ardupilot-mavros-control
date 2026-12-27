// Site assembly and the live plan view share fixture placement in ENU metres.
#pragma once

#include "FarmMap.h"

struct FFarmLampBank
{
    const TCHAR* Suffix = TEXT("");
    double Offset;
    FVector Scale;

    FFarmLampBank(const FFarmMapRack& R, bool Extended)
    {
        // Preserve lens diameters on shallow racks and the clearance to the posts.
        if (Extended && R.Depth < .69)
            Suffix = R.Depth >= .55 ? TEXT("-55") : R.Depth >= .50 ? TEXT("-50") : TEXT("-45");
        const double Half = R.Depth * .5, X = R.BayLength / 2.;
        const double Y = Extended ? 1. : FMath::Min(1., Half / .339);
        Offset = Extended ? 0. : FMath::Min(0., Half - .345 * Y);
        Scale = FVector(FMath::Min(X, (X - .0225) / .9775), Y, 1.);
    }

    FVector2D At(const FFarmMapRack& R, bool North, int32 Bay) const
    {
        return R.At((Bay + .5) * R.BayLength, (North ? 1. : -1.) * (Offset - R.Depth * .5));
    }

    static double Deck(const FFarmMapRack& R, int32 Level)
    {
        return R.FirstLip + Level * R.Pitch + R.Pitch - (Level + 1 == R.Levels ? .045 : .1245);
    }
};

struct FFarmCeilingRun
{
    int32 Count;
    double Step;
    FVector Scale;

    FFarmCeilingRun(const FFarmMap& Map, const FFarmMapAisle& A, const FFarmMapRack& S, const FFarmMapRack& N)
    {
        // Keep the duct outside the racks if a tall row reaches the ceiling.
        const double Top = FMath::Max(S.TopLip() + S.Pitch, N.TopLip() + N.Pitch) - .035;
        const double SY = Map.Height - Top >= .17 ? 1. : FMath::Min(1., A.Width / 1.24);
        const double Span = Map.East - Map.West;
        Count = FMath::Max(1, FMath::RoundToInt(Span / 3.));
        Step = Span / Count;
        Scale = FVector(Step / 3., SY, 1.);
    }

    FVector2D At(const FFarmMap& Map, const FFarmMapAisle& A, int32 Index) const
    {
        return {Map.West + (Index + .5) * Step, A.Y};
    }
};
