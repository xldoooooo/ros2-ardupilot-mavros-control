// Optional Unreal CSV capture. Only recorded source steps carry a nonzero marker.
#pragma once

#include "CoreMinimal.h"
#include "Async/Future.h"

struct FFarmTiming
{
    void Begin(const FString& Output);
    void Mark(int32 Step) const;
    bool Finished();

private:
    bool bEnabled = false;
    int32 ExcludedCategory = INDEX_NONE;
    TSharedFuture<FString> Write;
    int32 TreeStep = INDEX_NONE;
    FString TreeFile;
#if PLATFORM_WINDOWS && !UE_BUILD_SHIPPING
    bool bTraceStep = false;
    int32 CaptureStep = INDEX_NONE;
    FString CaptureFile;
#endif
};
