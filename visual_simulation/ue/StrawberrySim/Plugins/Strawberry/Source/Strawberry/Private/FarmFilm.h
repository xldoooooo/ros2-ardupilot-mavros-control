// Offline main-viewport recording. No wall clock or sensor stream enters the schedule.
#pragma once

#include "CoreMinimal.h"

class ACameraActor;
class FFarmSite;
struct FFarmFrame;

class FFarmFilm
{
public:
    // Start and End are inclusive indices. A tour has an independent FPS grid;
    // a tracking shot uses the exact source indices, even for irregular recordings.
    bool Open(const TCHAR* Cmd, const FString& Folder, const FString& Mode,
              const FFarmSite& Site, int32 States, const FString& Airframe);
    int32 Count() const { return 1 + (End - Start) / Stride; }
    int32 Sample() const { return Start + Index * Stride; }
    double TourTime(double Duration) const { return FMath::Min(Duration, Sample() / FPS); }
    bool Append(const FFarmSite& Site, const FFarmFrame& State, const ACameraActor& Camera);
    bool Finish();

    FString View;
    bool bTour = false, bCut = false;
    int32 Start = 0, End = INDEX_NONE, Stride = 1, Index = 0;
    int32 Settle = 24, Hold = 0, Wait = INDEX_NONE;
    double FPS = 30;
    FIntPoint Size = FIntPoint::ZeroValue;
    FVector Previous = FVector::ZeroVector;
    FQuat Rotation = FQuat::Identity;

private:
    FString Output, Model, Buffer;
    bool Flush(bool bCreate = false);
};
