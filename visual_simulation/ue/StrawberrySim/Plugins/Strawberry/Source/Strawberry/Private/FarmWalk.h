// Observer-only rails, framing and movement. Coordinates exposed to UE are centimetres.
#pragma once

#include "CoreMinimal.h"

struct FFarmMap;
struct FFarmFrame;
enum class EFarmCamera;

struct FFarmWalkShot
{
    FVector Eye = FVector::ZeroVector;
    FRotator Look = FRotator::ZeroRotator;
    float Fov = 78, Focus = 0;
    FString Aisle;
    float Progress = 0;
};

class FFarmWalk
{
public:
    // Free-look velocity and direction. Each scene owns its own navigable bounds.
    static FVector FreeMove(FVector Eye, FRotator& Look, FVector& Velocity, float Speed, float Dt,
                            const FVector& Axis, const FVector2D& Mouse, bool Fast);
    // The validated layout is copied into a small set of independent bounds.
    bool Open(const FFarmMap& Map, FString& Error);
    double Duration() const { return Seconds; }
    FFarmWalkShot Tour(double Time) const;
    // When a parked model has no recording, pass its single held pose and an observation
    // clock for Orbit. Recorded poses always use the source time, including pause/seek.
    FFarmWalkShot Track(TConstArrayView<FFarmFrame> Replay, int32 Step, EFarmCamera Mode,
                        double OrbitSeconds = -1) const;
    // Linear source time between adjacent local follow/orbit samples.
    bool InterpolateTrack(FFarmWalkShot& Shot, const FFarmWalkShot& Next,
                          const FVector& Target, double Fraction) const;
    FVector Move(const FVector& From, const FVector& To) const;
    FString Aisle(const FVector& Eye) const;
    // Interpolate local changes only. A different room or a blocked line requires a cut.
    FFarmWalkShot Blend(const FFarmWalkShot& From, const FFarmWalkShot& To, double Alpha) const;
    bool Check(const FString& Output, FString& Error, TConstArrayView<FFarmFrame> Replay = {}) const;

private:
    struct FLane
    {
        FString Id;
        double West, East, Y, Half;
        bool WestOpen, EastOpen;
    };
    struct FSection
    {
        FVector2D Start, Forward;
        double Sweep = 0, Radius = 0; // zero sweep for a line, zero radius for an in-place turn
        double Time = 0, Duration = 0, Length = 0;
        double In = 0, Peak = 0, Out = 0, Rise = 0, Fall = 0;
        int32 Lane = INDEX_NONE;
        double Fraction(double Elapsed) const;
        FVector2D At(double U) const;
        FVector2D Tangent(double U) const;
    };
    TArray<FLane> Lanes;
    TArray<FBox2D> Limits;
    TArray<FSection> Sections;
    FString Label;
    FVector Min = FVector::ZeroVector, Max = FVector::ZeroVector;
    double Seconds = 0;

    const FSection& Section(double Time) const;
    bool Clear(const FVector& Eye) const;
    double Sweep(const FVector2D& Origin, const FVector2D& Delta, int32& HitAxis) const;
    double Reach(const FVector2D& Origin, const FVector2D& Delta) const;
};
