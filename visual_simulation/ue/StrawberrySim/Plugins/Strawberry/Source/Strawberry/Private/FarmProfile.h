// Shared presentation settings for observer, lenses, lights and scene import.
#pragma once

#include "CoreMinimal.h"

// Engine and sensor command lines stay untouched. An invalid profile fails before import.
const TCHAR* FarmArguments();

// Actual presentation path after RHI initialisation, including unsupported hardware.
bool FarmRaster();
// Stable Explore.json values: hardware, raster, high-frame-rate hardware.
int32 FarmRendererIndex();
bool FarmFastSite();

// Process-local experiments for the built-in site benchmark only.
bool FarmTraceTrial(const TCHAR* Switch);
bool FarmTransferTrial();

// Off, screen space, local probe, or filtered local probe. Presentation only.
void FarmRasterReflections(int32 Level);

// Resolve the pending Explore room without changing the active presentation.
FVector2f FarmExploreThrow(const FString& Site);

// Rebuild only the local presentation defaults before a world switch.
void SelectFarmSite(const FString& Name, bool Fast);
