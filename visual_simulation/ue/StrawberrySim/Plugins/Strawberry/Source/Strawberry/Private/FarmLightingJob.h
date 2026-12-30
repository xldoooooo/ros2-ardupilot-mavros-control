// EnterSite only consumes a completed job. The old world remains live until then.
#pragma once

#include "CoreMinimal.h"

struct FFarmMap;
struct FFarmTransfer;

struct FFarmLightingJob
{
    enum class EStage : uint8 { Layout, Hash, Transfer, Publish, Done };
    TAtomic<EStage> Stage{EStage::Layout};
    TAtomic<int32> Percentage{0};
    TAtomic<bool> Cancel{false};
    bool bFast = false;
    FVector2f ThrowMetres{0, 0}; // outer, inner; captured before the worker starts
    FString Error;
    TSharedPtr<FFarmTransfer> Output;
    double Milliseconds = 0;

    bool Run(const FFarmMap& Map, const FString& Root);
    bool Sample(const FString& Folder);
    bool Compute(TSharedRef<FFarmTransfer> Grid, const FString& Root, const FFarmMap* Map);
};
