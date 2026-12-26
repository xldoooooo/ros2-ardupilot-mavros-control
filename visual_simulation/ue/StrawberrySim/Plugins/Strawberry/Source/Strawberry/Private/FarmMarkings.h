// Visible print surfaces for a validated L1 exhibition layout.
#pragma once

#include "CoreMinimal.h"

class AActor;
struct FFarmMap;
struct FFarmMapTag;
struct FFarmMapLine;

struct FFarmMarkings
{
    static bool Build(AActor& Owner, const FFarmMap& Map, const FString& DataRoot, FString& Error);

    // The plan and the printed world share one upright 320x320 sRGB raster.
    // Cell rows store the leftmost pixel in bit 7 and use 1 for white.
    static bool ReadCells(const FString& DataRoot, TArray<uint8>& Cells);
    static bool TagPixels(const FFarmMapTag& Tag, const TArray<uint8>& Cells, TArray<FColor>& Pixels);

    // World corners in directed TL/TR/BR/BL order. Reject off-screen patches
    // before rasterisation. The callback owns no pixel storage after it returns.
    static bool TapePatches(const FFarmMapLine& Line, FVector2D Origin,
        TFunctionRef<bool(const TArray<FVector2D>& Corners, int32 Cols, int32 Rows)> Visible,
        TFunctionRef<void(const TArray<FVector2D>& Corners, int32 Cols, int32 Rows, const TArray<FColor>& Pixels)> Visit);
};
