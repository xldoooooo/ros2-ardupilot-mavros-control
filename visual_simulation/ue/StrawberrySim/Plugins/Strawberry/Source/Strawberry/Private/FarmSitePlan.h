// A placement references one immutable part of the site-art-v1 library.
#pragma once

#include "CoreMinimal.h"

struct FFarmMap;
class FJsonObject;

struct FFarmSiteInstance
{
    FString Name;
    FTransform Placement = FTransform::Identity; // local UE centimetres to world UE centimetres
    int32 Aisle = INDEX_NONE, Rack = INDEX_NONE, Level = INDEX_NONE;
    bool bNorth = false; // north rack's south face, local +Y points into the rack in ENU
    bool bAlternateLeaves = false; // optional pose, shared root and organ identities
    int32 Bay = INDEX_NONE, Patch = INDEX_NONE; // zero-based from west, Patch within Bay
    // West-to-east ordinal within one face and level. Local X is reversed on
    // the south rack, so match individual roots by transformed position.
    int32 FirstPlant = INDEX_NONE, PlantCount = 0;
    FVector2f CropTone = FVector2f::ZeroVector; // leaf warmth and fruit maturity, local exhibition only
};

// Per-crown reproductive load and available silhouettes of a half-metre part.
struct FFarmHarvestProfile
{
    double Fruit, Flowers, Compact, Alternate;
    double Setback, AlternateSetback;
};

// The decal painter samples the very same slab atlas column at worn edges.
int32 FarmFloorVariant(int32 Seed, int32 IX, int32 IY);

// Requires a validated map with resolved aisle extents. Never changes the map.
// The extended kit contains narrow lamp banks and single-plant clusters.
// Static light jobs need all rigid geometry but no transient plant placements.
bool MakeFarmSitePlan(const FFarmMap& Map, TArray<FFarmSiteInstance>& Instances, FString& Error,
                      bool bExtended = false, bool bFuyangKit = false, bool bStaticOnly = false,
                      TFunctionRef<bool()> Cancelled = []{ return false; }, bool bMixedHarvest = false,
                      TConstArrayView<FFarmHarvestProfile> Profiles = {});

namespace FarmSiteData
{
// The transfer worker has its own parsed library. Share the same selection and
// placement logic, including alternate poses, fruit load and the soil variants.
bool PlaceDisplay(const FFarmMap& Map, const FJsonObject& Library,
                  const TMap<FString, TSharedPtr<FJsonObject>>& Parts, bool Exhibit, int32 Alternates,
                  TArray<FFarmSiteInstance>& Plan, TFunctionRef<bool()> Cancelled, FString& Error);
bool HiddenVertices(FJsonObject& Part, const FFarmMap& Map, TArray<FIntPoint>& Hidden);
}
