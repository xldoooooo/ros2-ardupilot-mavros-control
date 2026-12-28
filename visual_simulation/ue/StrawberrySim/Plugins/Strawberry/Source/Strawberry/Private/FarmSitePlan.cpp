// Build a site in ENU metres. Only Put crosses the handedness and unit boundary.
#include "FarmSitePlan.h"
#include "FarmLampPlacement.h"
#include "FarmMap.h"

int32 FarmFloorVariant(int32 Seed, int32 IX, int32 IY)
{
    uint32 H = uint32(Seed) ^ (uint32(IX) * 0x9e3779b9u) ^ (uint32(IY) * 0x85ebca6bu);
    H ^= H >> 16;
    H *= 0x7feb352du;
    return int32((H ^ (H >> 15)) % 3u);
}

namespace FarmSitePlanning
{
constexpr double Eps = 1.e-6;

static uint32 Mix(uint32 X)
{
    X ^= X >> 16;
    X *= 0x7feb352du;
    X ^= X >> 15;
    X *= 0x846ca68bu;
    return X ^ (X >> 16);
}

static double SignedSample(uint32 Key)
{
    return double(Mix(Key)) / 2147483648. - 1.;
}

// Smooth value noise in metres from the start of this rack face. Random
// phase and wavelength keep the extrema away from the two-metre post grid.
static double Band(uint32 Seed, double Metres, double Min, double Max)
{
    const double Span = Min + (Max - Min) * (.5 + .5 * SignedSample(Seed));
    const double X = Metres / Span + .5 + .5 * SignedSample(Seed ^ 0x85ebca6bu);
    const uint32 I = uint32(X);
    const double T = X - I;
    return FMath::Lerp(SignedSample(Seed + (I+1u)*0x9e3779b9u),
                       SignedSample(Seed + (I+2u)*0x9e3779b9u), T*T*(3. - 2.*T));
}

struct FStand
{
    double Cover = 0., Fruit = 0., Flowers = 0., Compact = 0., Setback = 0.;
    double FruitBoost = 0., BloomBoost = 0.;
    FVector2f Tone = FVector2f::ZeroVector;

    static FStand Sample(uint32 Shelf, double Metres, const FFarmMapDisplay& Display)
    {
        auto Field = [Metres](uint32 Key)
        {
            return .57 * SignedSample(Key ^ 0xaa7312f1u) + .92 * Band(Key, Metres, 2., 5.)
                 + .40 * Band(Key ^ 0xc5219aafu, Metres, .5, 1.);
        };
        // Leaves, flowering and ripening have different phases. A bare
        // stretch of gutter can have abundant foliage immediately above it.
        FStand S;
        S.Cover = FMath::Clamp(Field(Shelf), -1., 1.);
        S.Compact = FMath::Clamp(.39 - .81 * S.Cover, 0., 1.);
        // The aisle edge has its own phase. Low fans can spill over the
        // lip directly below a neighbouring tall but recessed crown.
        S.Setback = FMath::Clamp(.46 - .40 * S.Cover - .80 * Field(Shelf ^ 0xbe7358adu), 0., 1.);
        const double Yield = Field(Shelf ^ 0x930df06du);
        // Below standard, trim whole pedicels on the assigned prototypes.
        // Above it, prefer heavier trusses without adding mesh variants.
        S.FruitBoost = FMath::Max(0., 2. * Display.FruitSet - 1.);
        S.BloomBoost = FMath::Max(0., 2. * Display.BloomRate - 1.);
        S.Fruit = FMath::Lerp(FMath::Clamp(.46 + .88 * Yield, 0., 1.), 1., S.FruitBoost);
        S.Flowers = FMath::Lerp(FMath::Clamp(.47 + .75 * Field(Shelf ^ 0xa041712bu), 0., 1.), 1., S.BloomBoost);
        const double Warmth = .78 * SignedSample(Shelf ^ 0x7cc36b91u)
                            + .33 * Band(Shelf ^ 0x96e8f56bu, Metres, 2., 5.) - .17 * S.Cover;
        const double Maturity = FMath::Clamp(.33 * Yield + .86 * Field(Shelf ^ 0x5362bcbdu), -1., 1.);
        const double Bias = 2. * Display.Ripeness - 1.;
        S.Tone = FVector2f(float(FMath::Clamp(Warmth, -1., 1.)),
                           float(2. * Bias + (1. - FMath::Abs(Bias)) * Maturity));
        return S;
    }

    double Shape(double Height, double Inset) const
    {
        return .93 * FMath::Abs(Height-Compact) + 1.15 * FMath::Abs(Inset-Setback);
    }

    double Cost(const FFarmHarvestProfile& P) const
    {
        // Score counts per plant so the alternating two- and three-root
        // trays do not dictate the location of the fruiting patches.
        const double Pose = FMath::Min(Shape(P.Compact, P.Setback), Shape(P.Alternate, P.AlternateSetback));
        return (2.65 + 2. * FruitBoost) * FMath::Abs(P.Fruit-Fruit)
             + (.85 + 3.8 * BloomBoost) * FMath::Abs(P.Flowers-Flowers) + Pose;
    }
};

// A pair of neighbouring, repeated crowns is more noticeable than a single
// recurrence. Avoid periodic ABC strips when only three variants of each
// plant count fit. Earlier entries in the row have already replaced Below.
static double RepeatCost(const TArray<int32>& Below, int32 K, int32 Option, uint32 Key)
{
    constexpr int32 Penalty[] = {6, 3, 2, 1};
    double Cost = double(Mix(Key + uint32(Option))) / 2147483648.;
    for (int32 I = 0; I < UE_ARRAY_COUNT(Penalty); ++I)
    {
        const int32 Earlier = K - 2 * (I + 1);
        if (Earlier < 0) break;
        if (Below[Earlier] != Option) continue;
        Cost += Penalty[I];
        if (Earlier > 0 && Below[Earlier - 1] == Below[K - 1]) Cost += 5.;
    }
    return Cost;
}

// Six fruiting patterns per crown count. A rigid exclusion over the whole
// history would replace the original three-metre cycle with a longer one.
static double HarvestCost(const TArray<int32>& Row, int32 K, int32 Option, uint32 Key)
{
    double Cost = double(Mix(Key ^ ((Option + 1u) * 0x632be5abu))) / 4294967296.;
    for (int32 D = 2; D <= 26 && D <= K; D += 2)
    {
        const int32 J = K - D;
        if (Row[J] != Option) continue;
        // Spread the remaining repeats over multiple distances. Discourage
        // a third equal interval even if the neighbouring pose is different.
        Cost += 1.3 / (1. + .23 * D);
        if (J >= D && Row[J-D] == Option) Cost += 1.55;
        if (J > 0 && Row[J-1] == Row[K-1]) Cost += D <= 12 ? 1.75 : .50;
    }
    return Cost;
}

// Keep the original seed for the root, fruit and wind binding. Shuffle only
// the leaf pose. Penalize nearby repeats, then keep tracking pairs at half
// weight for another ten metres. Only [0, K) is written on this level.
static bool AlternateLeaves(const TArray<int32>& Seeds, const TArray<uint8>& Poses, int32 K, uint32 Key,
                            double Preference)
{
    int32 Bias = int32(Mix(Key ^ 0x5bd1e995u) & 63u) - 32;
    for (int32 D = 1; D <= 40 && D <= K; ++D)
    {
        const int32 J = K - D;
        if (Seeds[J] != Seeds[K]) continue;
        int32 Cost = D <= 20 ? 22 - D : 0;
        if (J > 0 && Seeds[J-1] == Seeds[K-1] && Poses[J-1] == Poses[K-1])
            Cost += D <= 20 ? 96 : 48;
        Bias += Poses[J] ? Cost : -Cost;
    }
    return Bias + 110. * Preference < 0.;
}

static FString Variant(const TCHAR* Base, int32 Index)
{
    return Index == 0 ? FString(Base) : FString::Printf(TEXT("%s-%d"), Base, Index);
}

// Keep full-size texture repeats and shorten only the final piece.
template <typename F>
static void Tiles(double From, double To, double Step, F Visit)
{
    const int32 Count = FMath::CeilToInt((To - From - Eps) / Step);
    for (int32 I = 0; I < Count; ++I)
    {
        const double Start = From + I * Step;
        const double Length = FMath::Min(Step, To - Start);
        Visit(Start + .5 * Length, Length / Step, I);
    }
}

struct FBuilder
{
    const FFarmMap& Map;
    TArray<FFarmSiteInstance>& Instances;
    bool Extended;
    bool FuyangKit;
    bool StaticOnly;
    TFunctionRef<bool()> Cancelled;
    bool MixedHarvest;
    TConstArrayView<FFarmHarvestProfile> Profiles;

    FFarmSiteInstance& Put(const FString& Name, FVector2D Point, double Z, double Yaw = 0.,
                           FVector Scale = FVector::OneVector)
    {
        auto& Part = Instances.AddDefaulted_GetRef();
        Part.Name = Name;
        Part.Placement = FTransform(FRotator(0., -Yaw, 0.), FVector(Point.X, -Point.Y, Z) * 100., Scale);
        return Part;
    }

    void Wall(double X, double From, double To, double Yaw)
    {
        Tiles(From, To, 2., [&](double Y, double Scale, int32)
        {
            Put(TEXT("wall"), {X, Y}, 0., Yaw, {Scale, 1., Map.Height / 3.5});
        });
    }

    void Room()
    {
        const TCHAR* Slab = Map.Farm == TEXT("jiande") ? TEXT("floor-jiande") : TEXT("floor");
        Tiles(Map.South, Map.North, 1.7, [&](double Y, double SY, int32 IY)
        {
            if (Cancelled()) return;
            Tiles(Map.West, Map.East, 2.8, [&](double X, double SX, int32 IX)
            {
                Put(Variant(Slab, FarmFloorVariant(Map.Seed, IX, IY)), {X, Y}, 0., 0., {SX, SY, 1.});
            });
            Tiles(Map.West, Map.East, 2., [&](double X, double SX, int32)
            {
                Put(TEXT("roof"), {X, Y}, Map.Height, 0., {SX, SY, 1.});
            });
        });
        if (Cancelled()) return;
        Tiles(Map.West, Map.East, 2., [&](double X, double SX, int32)
        {
            const FVector Scale(SX, 1., Map.Height / 3.5);
            Put(TEXT("wall"), {X, Map.South}, 0., 180., Scale);
            Put(TEXT("wall"), {X, Map.North}, 0., 0., Scale);
        });

        // The closed door replaces the wall panels across its full width.
        const double Half = FMath::Min(1.70, (Map.North - Map.South) * .5);
        const double Mid = (Map.South + Map.North) * .5;
        for (bool East : {false, true})
        {
            const double X = East ? Map.East : Map.West;
            const double Yaw = East ? -90. : 90.;
            Wall(X, Map.South, Mid - Half, Yaw);
            Put(TEXT("door"), {X, Mid}, 0., East ? 180. : 0., {1., Half / 1.7, Map.Height / 3.5});
            Wall(X, Mid + Half, Map.North, Yaw);
        }
    }

    void Corridor(int32 I)
    {
        const auto& A = Map.Aisles[I];
        if (Map.Rails)
        {
            Put(TEXT("return"), {A.West, A.Y}, 0.).Aisle = I;
            Put(TEXT("return"), {A.East, A.Y}, 0., 180.).Aisle = I;
            Tiles(A.West + .09, A.East - .09, 2., [&](double X, double SX, int32 J)
            {
                for (double Offset : {-.19, .19})
                {
                    const int32 Side = 2 * I + (Offset > 0. ? 1 : 0);
                    const FString Rail = FuyangKit
                        ? Variant(TEXT("fy-rail"), FarmFloorVariant(Map.Seed, J, Side)) : FString(TEXT("rail"));
                    Put(Rail, {X, A.Y + Offset}, 0., 0., {SX, 1., 1.}).Aisle = I;
                }
            });
        }

        // A closed end is an extra 40 mm partition, independent of the outside wall.
        if (!A.EastOpen)
            Put(TEXT("wall"), {A.East + 1.5, A.Y}, 0., -90., {A.Width / 2., .04 / .3, Map.Height / 3.5}).Aisle = I;
        if (!A.WestOpen)
            Put(TEXT("wall"), {A.West - 1.5, A.Y}, 0., 90., {A.Width / 2., .04 / .3, Map.Height / 3.5}).Aisle = I;
        if (!Map.Lights) return;

        const auto& S = Map.Racks[Map.RackIndex(A.SouthRack)];
        const auto& N = Map.Racks[Map.RackIndex(A.NorthRack)];
        const FFarmCeilingRun Run(Map, A, S, N);
        for (int32 J = 0; J < Run.Count; ++J)
            Put(TEXT("ceiling"), Run.At(Map, A, J), Map.Height, 0., Run.Scale).Aisle = I;
    }

    void Column(const FFarmMapRack& R, FVector2D P, double Yaw)
    {
        const double Height = R.TopLip() + R.Pitch - .035;
        double Z = 0.;
        if (Height >= 3.2 - Eps)
        {
            Put(TEXT("post"), P, 0., Yaw);
            Z = 3.2;
        }
        else Put(TEXT("foot"), P, 0., Yaw);
        if (FuyangKit) Put(TEXT("fy-anchor"), P, 0., Yaw);
        // Keep the 50 mm punch pitch in all complete sections.
        for (; Z + .5 <= Height + Eps; Z += .5) Put(TEXT("post05"), P, Z, Yaw);
        for (; Z < Height - Eps; Z += .1)
            Put(TEXT("post01"), P, Z, Yaw, {1., 1., FMath::Min(1., (Height - Z) * 10.)});
        for (int32 L = 0; L < R.Levels; ++L)
            Put(TEXT("cleat"), P, R.FirstLip + R.Pitch * L, Yaw, {1., R.Depth / .70, 1.});
    }

    void Frame(int32 I)
    {
        const auto& R = Map.Racks[I];
        const int32 Begin = Instances.Num();
        const FVector Shelf(R.BayLength / 2., R.Depth / .70, 1.);
        for (int32 B = 0; B <= R.Bays; ++B)
        {
            if (Cancelled()) return;
            const double X = B * R.BayLength;
            Column(R, R.At(X, -.5 * R.Depth), R.Yaw);
            Column(R, R.At(X, .5 * R.Depth), R.Yaw + 180.);
            if (B == R.Bays) break;

            const auto Mid = R.At(X + R.BayLength * .5);
            Put(TEXT("cap"), Mid, R.TopLip() + R.Pitch, R.Yaw, Shelf).Bay = B;
            for (int32 L = 0; L < R.Levels; ++L)
            {
                auto& Deck = Put(TEXT("deck"), Mid, R.FirstLip + R.Pitch * L, R.Yaw, Shelf);
                Deck.Level = L;
                Deck.Bay = B;
            }
        }
        const FVector End(1., Shelf.Y, 1.);
        for (int32 L = 0; L < R.Levels; ++L)
        {
            const double Lip = R.FirstLip + R.Pitch * L;
            Put(TEXT("end"), R.At(0.), Lip, R.Yaw, End).Level = L;
            Put(TEXT("end"), R.At(R.Length()), Lip, R.Yaw + 180., End).Level = L;
            if (R.X - Map.West >= .28)
                Put(TEXT("fan"), R.At(0.), Lip, R.Yaw, {1., 1., FMath::Min(1., R.Pitch / .478)}).Level = L;
        }
        for (int32 J = Begin; J < Instances.Num(); ++J) Instances[J].Rack = I;
    }

    void Face(int32 Aisle, bool bNorth)
    {
        const auto& A = Map.Aisles[Aisle];
        const int32 Rack = Map.RackIndex(bNorth ? A.NorthRack : A.SouthRack);
        const auto& R = Map.Racks[Rack];
        const FString& Crop = R.Species.IsEmpty() ? Map.Species : R.Species;
        const bool Berry = Crop == TEXT("strawberry");
        const double Density = R.PlantsPerM < 0. ? Map.PlantsPerM : R.PlantsPerM;
        const double CropHeight = R.CropHeight < 0. ? Map.CropHeight : R.CropHeight;
        const double Reach = R.MaxReach < 0. ? Map.MaxReach : R.MaxReach;
        const double Yaw = R.Yaw + (bNorth ? 0. : 180.);
        const double Sign = bNorth ? 1. : -1.;
        const double Half = R.Depth * .5;
        auto Point = [&](double X, double Inset = 0.) { return R.At(X, Sign * (Inset - Half)); };
        // Reserve the upright's rear web before resizing the trough. Otherwise
        // the supply main would run through every post on a shallow rack.
        const double Web = Extended && Half < .35 ? .044 : 0.;
        // Extra depth belongs to the central service gap. Keep a normal
        // trough, its supply rail and the straps next to the upright.
        const double Trough = Extended ? FMath::Min(Half, .35) : Half;
        const FVector Size(R.BayLength / 2., (Trough - Web) / (.35 - Web), 1.);
        const double Edge = Web * (1. - Size.Y);
        const FFarmLampBank Bank(R, Extended);
        const FString Lamp = FString(TEXT("lamp")) + Bank.Suffix, Cable = FString(TEXT("power")) + Bank.Suffix;
        const double PlantY = FMath::Min(1., Size.Y);
        const double Inset = Berry ? FMath::Max(Edge, .055 * PlantY - Reach) : Edge;
        const double PlantZ = CropHeight / (Berry ? .287 : .220);
        const double Lift = (PlantZ - 1.) * (Berry ? .006 : .055);
        const double Vigor = Map.Display.Vigor * 2.;
        const bool Fuyang = Extended && Berry && Map.Farm == TEXT("fuyang");
        const bool Jiande = Extended && Berry && Map.Farm == TEXT("jiande");

        // Round on the whole face, not on each bay, so short bays do not
        // accumulate a density error. A strawberry cluster carries 2 or 3
        // crowns. Nursery cassettes have two plugs each.
        const double Target = R.Length() * Density;
        const int32 Plants = FMath::Max(Extended ? 1 : 2, FMath::RoundToInt(Target));
        const double Repeat = R.BayLength * (Berry ? 1. : 2.);
        const bool Single = Extended && (FMath::Abs(Density - (Berry ? 5. : 4.)) > Eps ||
                                         FMath::Abs(Repeat - FMath::RoundToInt(Repeat)) > Eps);
        const int32 Clusters = Single ? Plants :
            (Berry ? FMath::Clamp(FMath::RoundToInt(Plants / 2.5), (Plants + 2) / 3, Plants / 2)
                   : FMath::Max(1, FMath::RoundToInt(Target * .5)));
        const int32 Triples = Berry && !Single ? Plants - 2 * Clusters : 0;
        const bool MixCrops = MixedHarvest && Extended && Berry && !Single && !StaticOnly;
        const bool Vary = MixCrops && Profiles.Num() == 12;
        TArray<int32> Below;
        if (!StaticOnly) Below.Init(INDEX_NONE, Clusters);
        TArray<int32> TwoBelow;
        if (MixCrops) TwoBelow.Init(INDEX_NONE, Clusters);
        TArray<uint8> Poses;
        if (!StaticOnly && Extended && Berry && !Single) Poses.SetNumUninitialized(Clusters);

        // Do not key variation to array order, camera position, LOD or vigor.
        uint32 Seed = uint32(Map.Seed);
        for (int32 J = 0; J < R.Id.Len(); ++J) Seed = Mix(Seed ^ uint32(R.Id[J]));
        Seed = Mix(Seed ^ (bNorth ? 0x85ebca6bu : 0x9e3779b9u));
        const int32 Begin = Instances.Num();
        if (Map.Display.Drip)
            Put(TEXT("riser"), Point(bNorth ? R.Length() : 0., Edge), 0., Yaw, {1., Size.Y, R.TopLip() - .089});
        for (int32 L = 0; L < R.Levels; ++L)
        {
            // Change 2/3 versus 3/2 only for a complete shelf. The two
            // half-spacings still sum to 20 cm at every module boundary.
            const uint32 Shelf = Mix(Seed ^ (0x7f4a7c15u * (L + 1)));
            const bool Reverse = MixCrops && (Shelf & 1u);
            auto First = [&](int32 K)
            {
                if (Single) return K;
                const int32 N = Reverse ? Clusters - K : K;
                const int32 Count = 2 * N + int32(int64(N) * Triples / Clusters);
                return Reverse ? Plants - Count : Count;
            };
            int32 PreviousCluster = INDEX_NONE;
            const double Lip = R.FirstLip + L * R.Pitch;
            const double Deck = FFarmLampBank::Deck(R, L);
            for (int32 B = 0; B < R.Bays; ++B)
            {
                if ((B & 31) == 0 && Cancelled()) return;
                const int32 Start = Instances.Num();
                const double X = (B + .5) * R.BayLength;
                const uint32 Local = Mix(Mix(Seed ^ uint32(L)) ^ uint32(B));
                // Vigor .5 represents the observed site. The endpoints always
                // select the same sparse and full crowns, without moving roots.
                const double Along = (B + .5) / R.Bays;
                double Standard = 1.;
                if (Jiande) Standard = .26 + .39 * Along * Along;
                if (Fuyang && R.Levels == 6)
                    Standard = L == 0 ? .50 : L == 1 ? .80 : L == 5 ? 1.30 : 1.;
                const double Growth = Vigor <= 1. ? Standard * Vigor : Standard + (Vigor - 1.) * (2. - Standard);
                const int32 Style = int32(Local % 3u);
                Put(Berry ? Variant(TEXT("bed"), Style) : FString(TEXT("tray")), Point(X, Edge), Lip, Yaw, Size);
                if (Map.Display.Drip)
                    Put(Variant(TEXT("irrigation"), Style), Point(X, Edge), Lip, Yaw, Size);
                if (Map.Lights)
                {
                    const auto Mount = Bank.At(R, bNorth, B);
                    Put(Lamp, Mount, Deck, Yaw, Bank.Scale);
                    if (Map.Display.Cables) Put(Cable, Mount, Deck, Yaw, Bank.Scale);
                }

                const int32 From = int32(int64(Clusters) * B / R.Bays);
                const int32 To = StaticOnly ? From : int32(int64(Clusters) * (B + 1) / R.Bays);
                const int32 LastFrom = B > 0 ? int32(int64(Clusters) * (B - 1) / R.Bays) : From;
                const double Cell = R.BayLength / FMath::Max(1, To - From);
                // A single strawberry crown needs 85 mm around the stem for
                // fruit and leaves on the aisle side, plus the 22 mm upright.
                const double Margin = Single && Berry ? FMath::Max(.5 * Cell, .108) : .5 * Cell;
                const double Pitch = (R.BayLength - 2. * Margin) / FMath::Max(1, To - From - 1);
                const double PlantX = Single && Berry ? 1. : FMath::Min(1., Cell / (Single ? .25 : .50));
                const FVector PlantScale(PlantX, PlantY, PlantZ);
                for (int32 K = From; K < To; ++K)
                {
                    const uint32 Key = Vary ? Mix(Shelf + uint32(K + 1) * 0x9e3779b9u)
                                            : Mix(Local + uint32(K - From) * 0x9e3779b9u);
                    const int32 Count = First(K + 1) - First(K);
                    const double Centre = B * R.BayLength + Margin + (K - From) * Pitch;
                    const FStand Stand = Vary ? FStand::Sample(Shelf, Centre, Map.Display) : FStand{};
                    // Completed columns already contain this level's variants,
                    // while the current column still holds the level below.
                    const int32 Across = LastFrom + (K - From);
                    const int32 PreviousBay = Across < From ? Below[Across] : INDEX_NONE;
                    const int32 Choices = !MixCrops && (Single || Berry) ? 3 : 6;
                    const int32 Base = Single ? 6 : Berry ? Count - 2 : 0;
                    const int32 Step = !Single && Berry ? 2 : 1;
                    int32 V = INDEX_NONE;
                    double Best = DBL_MAX;
                    for (int32 Try = 0; Try < Choices; ++Try)
                    {
                        const int32 Offset = (Key & 0x100u) ? Try : Choices - Try;
                        const int32 Option = Base + Step * ((int32(Key % uint32(Choices)) + Offset) % Choices);
                        if (Option == Below[K]) continue;
                        if (MixCrops)
                        {
                            if (Option == TwoBelow[K]) continue;
                            // One post pitch is four half-metre patches.
                            // Each parity has six choices. Two vertical
                            // neighbours and the previous pitch exclude at
                            // most three, leaving a choice even at full set.
                            if (K >= 4 && Below[K-4] == Option) continue;
                            double Cost = HarvestCost(Below, K, Option, Key);
                            if (Vary)
                            {
                                const auto& Profile = Profiles[Option];
                                Cost += Stand.Cost(Profile);
                                // Even a custom kit without loaded trusses
                                // must still have a valid placement.
                                if ((Stand.FruitBoost == 1. && Profile.Fruit == 0.) ||
                                    (Stand.BloomBoost == 1. && Profile.Flowers == 0.)) Cost += 100.;
                            }
                            if (Cost < Best) { V = Option; Best = Cost; }
                            continue;
                        }
                        if (Extended && Berry && !Single)
                        {
                            const double Cost = RepeatCost(Below, K, Option, Key);
                            if (Cost < Best) { V = Option; Best = Cost; }
                            continue;
                        }
                        if (Option == PreviousBay) continue;
                        V = Option;
                        // At least one variant remains after the two hard
                        // exclusions, even for an odd number of nursery cells.
                        if (V != PreviousCluster) break;
                    }
                    if (MixCrops) TwoBelow[K] = Below[K];
                    Below[K] = V;
                    PreviousCluster = V;
                    // Keep both slider endpoints and the site-specific
                    // baseline. Select identity independently of vigor.
                    const double Response = FMath::Min(Vigor, 2. - Vigor) * FMath::Min(1., Standard * 1.6);
                    const double LocalGrowth = FMath::Clamp(Growth + .59 * Stand.Cover * Response, 0., 2.);
                    const int32 Low = FMath::FloorToInt(LocalGrowth);
                    const double Phase = !Vary && (Fuyang || Jiande) ?
                        FMath::Frac(double(Local) / 4294967296. + (K - From) * .381966011250105) :
                        double(Mix(Key)) / 4294967296.;
                    const int32 Tier = Low + (Phase < LocalGrowth - Low ? 1 : 0);
                    const bool Extra = MixCrops && V >= 6;
                    const FString Name = FString::Printf(TEXT("crop-%s-%d-%d%s"), *Crop, Tier,
                                                         Extra ? V - 6 : V, Extra ? TEXT("-truss") : TEXT(""));
                    auto& Plant = Put(Name, Point(Centre, Inset), Lip + Lift, Yaw, PlantScale);
                    Plant.CropTone = Stand.Tone;
                    if (!Poses.IsEmpty())
                    {
                        const double Preference = Vary ? Stand.Shape(Profiles[V].Alternate, Profiles[V].AlternateSetback)
                                                       - Stand.Shape(Profiles[V].Compact, Profiles[V].Setback) : 0.;
                        Plant.bAlternateLeaves = !Extra && AlternateLeaves(Below, Poses, K, Key, Preference);
                        Poses[K] = Plant.bAlternateLeaves;
                    }
                    if (!Vary && MixedHarvest && Berry)
                        Plant.CropTone.Y = float(4. * Map.Display.Ripeness - 2.);
                    Plant.Patch = K - From;
                    Plant.FirstPlant = First(K);
                    Plant.PlantCount = Count;
                }
                for (int32 J = Start; J < Instances.Num(); ++J)
                {
                    Instances[J].Bay = B;
                    Instances[J].Level = L;
                }
            }
        }
        for (int32 J = Begin; J < Instances.Num(); ++J)
        {
            Instances[J].Aisle = Aisle;
            Instances[J].Rack = Rack;
            Instances[J].bNorth = bNorth;
        }
    }
};
} // namespace FarmSitePlanning

bool MakeFarmSitePlan(const FFarmMap& Map, TArray<FFarmSiteInstance>& Instances, FString& Error, bool bExtended,
                      bool bFuyangKit, bool bStaticOnly, TFunctionRef<bool()> Cancelled, bool bMixedHarvest,
                      TConstArrayView<FFarmHarvestProfile> Profiles)
{
    Instances.Reset();
    Error.Reset();
    if (!Map.Issues.IsEmpty())
    {
        Error = Map.Issues[0].Message;
        return false;
    }
    const double Length = Map.East - Map.West, Width = Map.North - Map.South;
    if (!(Length > 0. && Width > 0. && Map.Height > 0.) || Map.Aisles.IsEmpty() ||
        !(Map.Display.Vigor >= 0. && Map.Display.Vigor <= 1.))
    {
        Error = TEXT("厂房范围、走廊或作物茂盛度无效，请先检查布局。");
        return false;
    }

    // Check the size before converting tile and cluster counts to int32.
    const bool FuyangKit = bFuyangKit && Map.Farm == TEXT("fuyang");
    double Estimate = (Length + 4.) * (Width + 4.) + Map.Aisles.Num() * (2. * Length + 10.);
    for (const auto& R : Map.Racks)
    {
        const FString& Species = R.Species.IsEmpty() ? Map.Species : R.Species;
        if (Species != TEXT("strawberry") && Species != TEXT("lettuce") && Species != TEXT("tomato"))
        {
            Error = FString::Printf(TEXT("%s 的作物 %s 暂无展示模型，请选择草莓、绿叶生菜或番茄幼苗。"), *R.Id, *Species);
            return false;
        }
        const double Density = R.PlantsPerM < 0. ? Map.PlantsPerM : R.PlantsPerM;
        const double Height = R.CropHeight < 0. ? Map.CropHeight : R.CropHeight;
        if (!(R.Bays > 0 && R.Levels > 0 && R.BayLength > 0. && R.Depth > 0. && R.FirstLip > .089 &&
              R.Pitch > 0. && Density > 0. && Height > 0. && R.TopLip() + R.Pitch - .035 <= Map.Height + 1.e-6))
        {
            Error = R.Id + TEXT(" 的尺寸、层高或作物参数无效，请核对架顶与净高。");
            return false;
        }
        if (FuyangKit) Estimate += 2. * (R.Bays + 1.);
        Estimate += (R.Bays + 1.) * (16. * R.Levels + 5. * (R.TopLip() + R.Pitch) + 16.) +
                    (bExtended ? 2. : 1.) * R.Length() * Density * R.Levels;
    }
    if (!(Estimate < double(MAX_int32) / sizeof(FFarmSiteInstance)))
    {
        Error = TEXT("布局部件数量过大，请缩小厂房、层数或种植规模。");
        return false;
    }
    for (const auto& A : Map.Aisles)
    {
        if (A.East - A.West <= .18 || A.Width <= 0. || Map.RackIndex(A.SouthRack) == INDEX_NONE ||
            Map.RackIndex(A.NorthRack) == INDEX_NONE)
        {
            Error = A.Id + TEXT(" 缺少有效的走廊边界或架排，请先检查布局。");
            return false;
        }
    }
    FarmSitePlanning::FBuilder Build{Map, Instances, bExtended, FuyangKit, bStaticOnly, Cancelled, bMixedHarvest,
                                     Profiles};
    if (Cancelled()) return false;
    Build.Room();
    for (int32 I = 0; I < Map.Racks.Num(); ++I)
    {
        if (Cancelled()) return false;
        Build.Frame(I);
    }
    for (int32 I = 0; I < Map.Aisles.Num(); ++I)
    {
        if (Cancelled()) return false;
        Build.Corridor(I);
        Build.Face(I, false);
        Build.Face(I, true);
    }
    return !Cancelled();
}
