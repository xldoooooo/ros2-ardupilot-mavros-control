// Viewer-only recorded sessions. No live receiver, sensor or simulation clock.
#pragma once

#include "FarmMode.h"

class FFarmRecording
{
public:
    // Called by a worker before the old scene is retired. Only the small pose
    // index stays in memory. Sparse organ states are read on demand.
    static TSharedPtr<FFarmRecording> Open(const FString& Folder, const FString& Farm,
        const FString& Layout, int32 Revision, const FString& Hash, int32 Organs);
    TArray<FFarmFrame> Frames;
    bool Audit(const FString& Folder);
    bool Payload(const FFarmFrame& Frame, TConstArrayView<uint8>& Data);

private:
    struct FVolume
    {
        FString Path;
        int32 First, Last;
        int64 Bytes;
    };
    TArray<FVolume> Volumes;
    TUniquePtr<FArchive> File;
    int32 Current = INDEX_NONE;
    int64 Begin = 0;
    TArray<uint8> Window;
};
