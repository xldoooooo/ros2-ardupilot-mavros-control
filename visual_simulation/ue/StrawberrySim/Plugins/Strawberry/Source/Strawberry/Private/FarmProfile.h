// Shared presentation settings for observer, lenses, lights and scene import.
#pragma once

#include "CoreMinimal.h"

// Engine and sensor command lines stay untouched. An invalid profile fails before import.
const TCHAR* FarmArguments();

// Rebuild only the local presentation defaults before a world switch.
void SelectFarmSite(const FString& Name);
