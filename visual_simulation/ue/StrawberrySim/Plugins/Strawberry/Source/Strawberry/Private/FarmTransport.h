// Cache build only. No world, renderer, UObjects or live lighting state.
#pragma once

#include "CoreMinimal.h"

struct FFarmMap;
struct FFarmTransfer;

struct FFarmTransport
{
    static bool Build(FFarmTransfer& Grid, const FString& Root, const FFarmMap* Map,
                      TFunctionRef<bool()> Cancelled, TFunctionRef<void(float)> Progress, FString& Error);
};
