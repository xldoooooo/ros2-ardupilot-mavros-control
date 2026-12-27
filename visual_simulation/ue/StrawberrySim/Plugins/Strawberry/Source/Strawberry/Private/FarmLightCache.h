// One worker's cache entry. No runtime dimmers or playback state.
#pragma once

#include "CoreMinimal.h"

struct FFarmMap;

struct FFarmLightCache
{
    FString Key;
    int64 Bytes = 0;
    // Set on the worker if LightingCheck cancels during a staged write.
    bool CheckCancelled = false;

    // Include the solver, fixture mapping, photometry and payload format in AlgorithmAndOptions.
    bool Open(const FFarmMap& Map, const FString& DataRoot, const FString& AlgorithmAndOptions,
              TFunctionRef<bool()> Cancelled, FString& Error);
    // SampleRoot is the directory containing the six-metre scene.json.
    bool OpenSample(const FString& SampleRoot, const FString& AlgorithmAndOptions,
                    TFunctionRef<bool()> Cancelled, FString& Error);
    // A missing entry returns false with an empty Error. Rebuild malformed entries.
    bool Load(TArray<uint8>& Out, TFunctionRef<bool()> Cancelled, FString& Error);
    bool Save(const TArray<uint8>& Data, TFunctionRef<bool()> Cancelled, FString& Error);

private:
    bool OpenFiles(const FFarmMap* Map, const FString& Root, const FString& Options,
                   TFunctionRef<bool()> Cancelled, FString& Error);
    FString File;
    FSHA256Signature Identity{};
};
