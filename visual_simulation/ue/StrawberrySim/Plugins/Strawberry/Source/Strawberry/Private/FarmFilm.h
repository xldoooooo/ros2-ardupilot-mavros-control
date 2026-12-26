// Offline main-viewport recording. No wall clock or sensor stream enters the schedule.
#pragma once

#include "CoreMinimal.h"

class ACameraActor;
class FFarmSite;
struct FFarmFrame;

class FFarmFilm
{
public:
    // A bare -FarmFilm requests a real follow shot. Only an explicit tour
    // detaches the local replay, before indexing or importing any states.
    static FString Request(const TCHAR* Cmd);
    static bool Bind(const TCHAR* Cmd, FFarmSite& Site);
    // Endpoints are inclusive global state indices or, on tour, camera ticks.
    // Only an explicit FilmStride opts out of real-time source selection.
    bool Open(const TCHAR* Cmd, const FString& Folder, const FString& Mode,
              const FFarmSite& Site, TConstArrayView<FFarmFrame> Replay, const FString& Airframe);
    int32 Count() const { return Frames; }
    int32 Sample(TConstArrayView<FFarmFrame> Replay) const;
    double TargetTime() const;
    bool Append(const FFarmSite& Site, const FFarmFrame& State, const ACameraActor& Camera, double Shutter);
    bool Finish();

    FString View;
    bool bBench = false;
    bool bTour = false, bCut = false, bSourceClock = false, bBlended = false;
    int32 Start = 0, End = INDEX_NONE, Stride = 1, Index = 0;
    int32 Settle = 24, Hold = 0, Wait = INDEX_NONE;
    double FPS = 30;
    FIntPoint Size = FIntPoint::ZeroValue;
    FVector Previous = FVector::ZeroVector;
    FQuat Rotation = FQuat::Identity;

private:
    FString Output, Model, Buffer;
    int32 Frames = 0, PreviousState = INDEX_NONE;
    double FirstTime = 0, LastTime = 0, Bias = 0, ShutterSeconds = 0;
    bool Flush(bool bCreate = false);
};
