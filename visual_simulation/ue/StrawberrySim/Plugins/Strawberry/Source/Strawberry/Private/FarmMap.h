// One versioned layout, in ENU metres. Never writes back to a source template.
#pragma once

#include "CoreMinimal.h"

class FJsonObject;

namespace FarmMapGeometry
{
    double Survey(double Value);
}

enum class EFarmMapKind : uint8 { None, Rack, Aisle, Line, Tag, Pad, Target };
struct FFarmMapRef
{
    EFarmMapKind Kind = EFarmMapKind::None;
    int32 Index = INDEX_NONE;
    bool operator==(const FFarmMapRef&) const = default;
};

// X,Y are the centre of the west end, not the rack centre.
struct FFarmMapRack
{
    FString Id;
    double X = 0, Y = 0, Yaw = 0;
    int32 Bays = 1, Levels = 1;
    double BayLength = 2, Depth = .7, FirstLip = .235, Pitch = .5;
    FString Species; // empty inherits the whole-site crop
    double CropHeight = -1, MinReach = -1, MaxReach = -1, PlantsPerM = -1;
    TSharedPtr<FJsonObject> Source;
    double Length() const { return Bays * BayLength; }
    double TopLip() const { return FirstLip + (Levels - 1) * Pitch; }
    FVector2D At(double Along, double Across = 0) const
    {
        return FVector2D(X, Y) + FVector2D(Along, Across).GetRotated(Yaw);
    }
    FVector2D Centre() const { return At(Length() / 2); }
};

struct FFarmMapAisle
{
    FString Id, SouthRack, NorthRack;
    bool WestOpen = true, EastOpen = true;
    // Derived from the two rack faces on validation.
    double West = 0, East = 0, Y = 0, Width = 0;
    TSharedPtr<FJsonObject> Source;
};

// Normalised image coordinates. The task's line and tag conventions differ.
struct FFarmMapDefect
{
    FString Kind;
    FVector2D Min = FVector2D::ZeroVector, Max = FVector2D(1, 1);
    double Strength = 1;
    int32 Seed = 0;
    bool operator==(const FFarmMapDefect&) const = default;
};

struct FFarmMapTag
{
    int32 Id = 0;
    FString Aisle, Anchor = TEXT("world"), Surface = TEXT("floor");
    FVector2D Centre = FVector2D::ZeroVector;
    double Size = .15, Yaw = 0;
    TArray<FFarmMapDefect> Defects;
    TSharedPtr<FJsonObject> Source;
    FVector2D Corner(int32 I) const
    {
        // Official TL/TR/BR/BL. +X points up the printed paper, +Y points left.
        return Centre + FVector2D(I < 2 ? .5 : -.5, (I == 0 || I == 3) ? .5 : -.5).GetRotated(Yaw) * Size;
    }
};

struct FFarmMapLine
{
    FString Id, Aisle, Anchor = TEXT("world"), Material = TEXT("tape");
    FVector2D Start = FVector2D::ZeroVector, End = FVector2D::ZeroVector;
    TArray<FVector2D> Knots;
    double Width = .015, Offset = 0, Bend = 0;
    FColor Colour = FColor(12, 12, 12);
    TArray<FFarmMapDefect> Defects;
    TSharedPtr<FJsonObject> Source;
    TArray<FVector2D> Path(FVector2D Origin) const;
    void Translate(FVector2D Delta);
    void Rotate(double Degrees);
};

struct FFarmMapTarget
{
    int32 Id = 0, Level = 1;
    FString Aisle, Side;
    FVector Centre = FVector::ZeroVector, Size = FVector(.045, .006, .045);
    bool bCentre = false, bSize = false;
    TSharedPtr<FJsonObject> Source;
};

struct FFarmMapDisplay
{
    double Vigor = .5;
    double FruitSet = .5, BloomRate = .5, Ripeness = .5, LeafAge = .15;
    bool Drip = true, Cables = true, Bees = true, Petals = true;
};

struct FFarmMapIssue
{
    FFarmMapRef Object;
    FString Message;
};

struct FFarmMapWaypoint
{
    FVector2D XY = FVector2D::ZeroVector;
    FString Aisle, Kind;
    int32 TagId = INDEX_NONE;
};

struct FFarmMapVisit
{
    int32 Lane = INDEX_NONE, Levels = 0;
    bool FromEast = false, ToEast = false, ReturnPass = false;
};

struct FFarmMap
{
    FString Farm, LayoutId, Generator;
    int32 Revision = 0, Seed = 0;
    FVector Origin = FVector::ZeroVector;
    double West = 0, East = 0, South = 0, North = 0, Height = 0;
    FVector2D Pad = FVector2D::ZeroVector;
    double Radius = .6;
    FString Species;
    double CropHeight = 0, MinReach = 0, MaxReach = 0, PlantsPerM = 0;
    bool Rails = true, Lights = true, FollowTags = true, LoadedDraft = false;
    TArray<FFarmMapRack> Racks;
    TArray<FFarmMapAisle> Aisles;
    TArray<FFarmMapTag> Tags, ConfiguredTags;
    TArray<FFarmMapLine> Lines;
    TArray<FFarmMapTarget> Targets, Derived; // explicit overrides and the resolved plan
    TArray<FString> Route;
    TArray<int32> RouteLevels; // Empty means inspect every available level.
    TArray<FFarmMapWaypoint> Waypoints;
    bool HasWaypoints = false;
    TArray<FFarmMapVisit> Visits;
    int32 PointCount = 0;
    FString Direction, Calibration;
    int32 RouteVersion = 1;
    FFarmMapDisplay Display;
    TArray<FFarmMapIssue> Issues;
    TSharedPtr<FJsonObject> Root; // immutable input; copied before serialisation

    // Only the editor may opt into reading structurally valid, non-flyable drafts.
    bool Read(const FString& File, FString& Error, bool bAllowDraft = false);
    bool ReadDocument(TSharedPtr<FJsonObject> Document, FString& Error, bool bAllowDraft = false);
    bool Save(const FString& File, FString& Error, bool bDraft = false, bool bPresentationOnly = false,
              TSharedPtr<FJsonObject>* Published = nullptr) const;
    void Validate();
    bool WithinLampPrecision() const;
    int32 RackIndex(const FString& Id) const;
    int32 AisleIndex(const FString& Id) const;
    int32 Count(EFarmMapKind Kind) const;
    bool Has(FFarmMapRef Ref) const { return Ref.Index >= 0 && Ref.Index < Count(Ref.Kind); }
    FVector2D Centre(FFarmMapRef Ref) const;
    FString Name(FFarmMapRef Ref) const;
    double FreeWidth(const FFarmMapAisle& Aisle) const;
    double Reach(const FString& RackId) const;
    FVector2D Anchor(const FString& Id) const;
    FVector2D World(const FFarmMapTag& Tag) const { return Anchor(Tag.Anchor) + Tag.Centre; }
    FVector2D World(const FFarmMapTarget& Target) const { return FVector2D(Target.Centre); }
    TArray<FFarmMapTarget> Plates() const;
};
