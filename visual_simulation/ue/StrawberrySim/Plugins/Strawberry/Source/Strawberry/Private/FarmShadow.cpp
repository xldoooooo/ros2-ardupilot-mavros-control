// Rack lighting only. Use the colour pass's resident mesh streams and current
// organ texture. A motion-only update must produce a new silhouette, too.
#include "FarmShadow.h"
#include "FarmProfile.h"
#include "FarmPreviewAudit.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/Texture2D.h"
#include "GlobalShader.h"
#include "Materials/MaterialInterface.h"
#include "Misc/CommandLine.h"
#include "PipelineStateCache.h"
#include "PixelShaderUtils.h"
#include "ProfilingDebugging/RealtimeGPUProfiler.h"
#include "RenderGraphBuilder.h"
#include "RenderGraphUtils.h"
#include "RHIStaticStates.h"
#include "SceneManagement.h"
#include "ShaderParameterUtils.h"
#include "StaticMeshResources.h"
#include "TextureResource.h"
#include "UnrealEngine.h"

DECLARE_GPU_STAT(FarmShadow);

namespace FarmShadow
{
constexpr int32 Width = 2048, Height = 256, MaxRows = 64;
// Preserve the 256-texel angular scale. |angle| <= .95 leaves 6.4 texels
// on either side. After removing four per side the PCF footprint (<= 2.051
// texels including bilinear filtering) stays inside its own projection.
constexpr int32 WindowStride = 5, TubePitch = 248, LedgeHeight = 32;
// Two rotated 400 cm projections beside the tubes. All three tubes
// retain their sampling grid, including when the atlas is full.
constexpr int32 SkyWidth = 128, SkyLength = 1280;
static_assert(((MaxRows * Height / (3 * TubePitch) + 1) / 2) * SkyLength <= MaxRows * Height);
constexpr float HalfLength = 320.f;

struct FZone
{
    FVector Center, Axis;
    float Span = 0, HalfSpan = 0, HalfRail = 0;
    FVector2f Ledge = FVector2f::ZeroVector; // Local aisle and down offsets from the strip.
    FVector2f Ceiling = FVector2f::ZeroVector; // Towards the aisle, upwards from the strip.
};

struct FSample
{
    TWeakObjectPtr<UStaticMeshComponent> Component;
    int32 First, Circuit;
};

struct FPatch
{
    UStaticMesh* Mesh;
    FTransform Placement;
    float Base;
    int32 Circuit;
    float BendCm;
};

struct FPart
{
    UStaticMesh* Mesh;
    FTransform Pose;
    float Sweep; // Negative for rigid parts, otherwise in periods of the three-blade rotor.
};

struct FInstance
{
    FVector4f X, Y, Z, Address;
};

struct FCaster
{
    const FStaticMeshRenderData* Data;
    FBoxSphereBounds Bounds;
    int32 Forced;
    FInstance Instance;
    float BendCm = -1;
};

struct FCapture
{
    FTextureRHIRef Motion, Indices;
    TUniquePtr<FFarmPreviewAudit::FShadow> Audit;
    TArray<FCaster> Casters;
    TArray<FVector4f> Windows;
    int32 Rows = 0, Circuits = 0, Skies = 0;
    FVector4f Aircraft = FVector4f(0, 0, 0, 0);
    FBox2D MovingXY{ForceInit};
    uint32 Phases = 0;

    void Locate(const TArray<FZone>& Zones, FVector Eye, TConstArrayView<FVector> Others,
                int32 Capacity, bool DrawLedges, bool Compact)
    {
        Circuits = Zones.Num();
        Windows.SetNumZeroed(Circuits);
        struct FWindow
        {
            int32 Circuit;
            FVector Center;
            float Strength, Detail, Priority;

            float CenterScore() const { return Strength * (1.25f + .75f * Priority); }
        };
        TArray<FWindow, TInlineAllocator<32>> Candidates;
        for (int32 I = 0; I < Circuits; ++I)
        {
            const FZone& Zone = Zones[I];
            if (Zone.Span <= 0) continue;
            const int32 Start = Candidates.Num();
            for (int32 J = -1; J < Others.Num(); ++J)
            {
                const FVector P = (J < 0 ? Eye : Others[J]) - Zone.Center;
                const double Across = FMath::Abs(P.Y * Zone.Axis.X - P.X * Zone.Axis.Y);
                const double Vertical = FMath::Abs(P.Z + 24.);
                float Fade = float((1 - FMath::SmoothStep(101., 170., Across)) *
                                   (1 - FMath::SmoothStep(115., 212., Vertical)));
                if (Compact)
                    Fade = float((1 - FMath::SmoothStep(75., 139., Across)) *
                                 (1 - FMath::SmoothStep(61., 137., Vertical)));
                if (Fade <= 0) continue;
                float Detail = float((1 - FMath::SmoothStep(70., 128., Across)) *
                                     (1 - FMath::SmoothStep(52., 115., Vertical)));
                // Keep full three-tube coverage around the camera and the drone.
                // Outside it blend into the centre projection, then baked cover.
                if (Compact)
                    Detail = float((1 - FMath::SmoothStep(38., 86., Across)) *
                                   (1 - FMath::SmoothStep(31., 71., Vertical)));
                const float Priority = float(1 / (1 + .00008 * (Across * Across + Vertical * Vertical)));
                // No camera-relative subpixel drift when walking sideways.
                const double X = FMath::GridSnap(P.Dot(Zone.Axis), 2. * HalfLength / Width);
                if (Zone.HalfRail > 0 && FMath::Abs(X) > Zone.HalfRail + HalfLength) continue;
                const FVector Center = Zone.Center + X * Zone.Axis;
                for (int32 W = Start; W < Candidates.Num(); ++W)
                {
                    auto& Prior = Candidates[W];
                    const float Separation = float(FVector::Dist2D(Prior.Center, Center));
                    const float Extra = FMath::SmoothStep(45.f, 130.f, Separation);
                    Prior.Strength = FMath::Max(Prior.Strength, Fade * (1 - Extra));
                    Prior.Detail = FMath::Max(Prior.Detail, Detail * (1 - Extra));
                    Prior.Priority = FMath::Max(Prior.Priority, Priority * (1 - Extra));
                    Fade *= Extra;
                }
                if (Fade > 0) Candidates.Add({I, Center, Fade, Detail, Priority});
            }
        }
        // Share the height budget between all observers. A new window with
        // infinitesimal coverage must not evict a fully visible tube pair.
        // Its centre always outranks its own pair. Pack the ledge with that
        // pair so the same threshold works for all projections.
        const int32 Available = Capacity * Height;
        struct FCost { float Score; int32 Pixels; };
        TArray<FCost, TInlineAllocator<64>> Costs;
        int32 Requested = 0;
        for (const auto& W : Candidates)
        {
            Costs.Add({W.CenterScore(), TubePitch});
            Requested += TubePitch;
            if (W.Detail <= 0) continue;
            // The diagnostic ledge toggle must leave tube allocation intact.
            const bool Ledge = Zones[W.Circuit].Ledge.Y > 0;
            const int32 Pixels = 2 * TubePitch + (Ledge ? LedgeHeight : 0);
            Costs.Add({W.Strength * W.Detail * W.Priority, Pixels});
            Requested += Pixels;
        }
        if (Requested > Available)
        {
            Costs.Sort([](const FCost& A, const FCost& B) { return A.Score > B.Score; });
            int32 Free = Available;
            float Cut = 0;
            for (const auto& Item : Costs)
            {
                Free -= Item.Pixels;
                if (Free >= 0) continue;
                Cut = Item.Score;
                break;
            }
            // If even the strongest centre would fade, the atlas is full
            // of nearly equivalent centres. Keep the nearest set at full
            // weight, breaking equal scores in input order.
            if (Cut > 1.f && Costs[0].Score - Cut < .08f)
            {
                Candidates.StableSort([](const FWindow& A, const FWindow& B) { return A.CenterScore() > B.CenterScore(); });
                Candidates.SetNum(Available / TubePitch);
                Candidates.StableSort([](const FWindow& A, const FWindow& B) { return A.Circuit < B.Circuit; });
                for (auto& W : Candidates) W.Detail = 0;
                Cut = 0;
            }
            // The first excluded score varies continuously, including ties
            // and the point where the entire set fits again.
            auto Attenuation = [Cut](float Score)
            {
                return Score > Cut ? FMath::SmoothStep(0.f, FMath::Min(.08f, Score), Score - Cut) : 0.f;
            };
            for (auto& W : Candidates)
            {
                W.Detail *= Attenuation(W.Strength * W.Detail * W.Priority);
                W.Strength *= Attenuation(W.CenterScore());
            }
            Candidates.RemoveAll([](const FWindow& W) { return W.Strength <= 0; });
        }
        // Narrow projections start immediately after the last tube. The
        // aircraft retains its full 256-pixel row after these strips.
        int32 BaseRows = Candidates.Num();
        for (const FWindow& W : Candidates)
            if (W.Detail > 0) BaseRows += 2;
        int32 Ledges = 0;
        Windows.Reserve(Circuits + WindowStride * Candidates.Num());
        for (const auto& Candidate : Candidates)
        {
            const auto& Zone = Zones[Candidate.Circuit];
            auto& List = Windows[Candidate.Circuit];
            if (!List.Y) List.X = float(Windows.Num());
            ++List.Y;
            Windows.Emplace(FVector3f(Candidate.Center), Candidate.Strength);
            Windows.Emplace(float(Zone.Axis.X), float(Zone.Axis.Y), Zone.HalfSpan, 1.f / HalfLength);
            const float Mid = float((Zone.Center - Candidate.Center).Dot(Zone.Axis));
            const float Rail = Zone.HalfRail > 0 ? Zone.HalfRail : 1.e6f;
            Windows.Emplace(float(Rows), Candidate.Detail, Mid - Rail, Mid + Rail);
            Rows += Candidate.Detail > 0 ? 3 : 1;
            const float Score = Candidate.Strength * Candidate.Detail * Candidate.Priority;
            const float Weight = DrawLedges && Zone.Ledge.Y > 0 ? FMath::SmoothStep(0.f, .06f, Score) : 0.f;
            Windows.Emplace(float(BaseRows * TubePitch + Ledges * LedgeHeight), Weight, Zone.Ledge.X, Zone.Ledge.Y);
            if (Weight > 0) ++Ledges;
            if (Candidate.Detail > 0 && Zone.Ceiling.X > 0)
            {
                Windows.Emplace(float(Width + (Skies % 2) * SkyWidth), float((Skies / 2) * SkyLength),
                                Zone.Ceiling.X, Zone.Ceiling.Y);
                ++Skies;
            }
            else Windows.Add(FVector4f(0, 0, 0, 0));
        }
        check(Rows == BaseRows);
        Rows = FMath::DivideAndRoundUp(BaseRows * TubePitch + Ledges * LedgeHeight, Height);
        check(Rows <= Capacity);
    }

    void Place(UStaticMesh* Mesh, const FTransform& Placement, float First, float Base, int32 Circuit,
               const UStaticMeshComponent* Sample = nullptr, float BendCm = -1)
    {
        if (!Mesh || Circuit < 0 || Circuit >= Circuits) return;
        const FVector4f List = Windows[Circuit];
        if (!List.Y) return;
        const FBoxSphereBounds Bounds = Sample ? Sample->Bounds : Mesh->GetBounds().TransformBy(Placement);
        for (int32 W = int32(List.X); W < int32(List.X + List.Y * WindowStride); W += WindowStride)
        {
            const FVector Delta = Bounds.Origin - FVector(Windows[W]);
            const FVector4f Basis = Windows[W + 1];
            const float Margin = Windows[W + 2].Y > 0 ? 102.f : 12.f;
            if (FMath::Abs(Delta.X * Basis.X + Delta.Y * Basis.Y) > HalfLength + Bounds.SphereRadius + Margin)
                continue;
            const auto* Data = Mesh->GetRenderData();
            if (!Data || Data->LODResources.IsEmpty()) continue;
            auto& Caster = Casters.AddDefaulted_GetRef();
            Caster.Data = Data;
            Caster.Bounds = Bounds;
            Caster.Forced = Sample ? Sample->GetForcedLodModel() - 1 : 0;
            Caster.BendCm = BendCm;
            FMatrix44f(Placement.ToMatrixWithScale()).To3x4MatrixTranspose(&Caster.Instance.X.X);
            Caster.Instance.Address = FVector4f(First, Base, float(W), 0);
        }
    }

    void Fly(const FVector& Origin, const TArray<FPart>& Parts)
    {
        if (Parts.IsEmpty()) return;
        Aircraft = FVector4f(FVector3f(Origin), float(++Rows));
        // Eight square tiles share one row. The centre pose already includes
        // source phase, and Sweep comes from the same material as the shutter.
        for (const auto& Part : Parts)
            if (Part.Sweep >= 0) Phases = FMath::Max(Phases, Part.Sweep > 0 ? 7u : 1u);
        for (const auto& Part : Parts)
        {
            const auto* Data = Part.Mesh->GetRenderData();
            if (!Data || Data->LODResources.IsEmpty()) continue;
            const bool Rotor = Part.Sweep >= 0;
            const int32 Samples = Rotor ? int32(Phases) : 1;
            for (int32 I = 0; I < Samples; ++I)
            {
                FTransform Transform = Part.Pose;
                if (Rotor && Samples > 1)
                {
                    // Integrate one full period after a complete sweep. Extra
                    // revolutions must not alias back to a stationary blade.
                    const double T = (I + .5) / Samples - .5;
                    const double Angle = T * FMath::Min(1.f, Part.Sweep) * (2 * UE_DOUBLE_PI / 3);
                    Transform.SetRotation(Part.Pose.GetRotation() * FQuat(FVector::UpVector, Angle));
                }
                auto& Caster = Casters.AddDefaulted_GetRef();
                Caster.Data = Data;
                Caster.Forced = 0;
                FMatrix44f(Transform.ToMatrixWithScale()).To3x4MatrixTranspose(&Caster.Instance.X.X);
                Caster.Instance.Address = FVector4f(0, 0, 0, Rotor ? float(I + 2) : 1.f);
            }
        }
    }
};

struct FDraw
{
    // Null UV means the position-only declaration and shader.
    FBufferRHIRef Position, UV, Index;
    uint32 Vertices, FirstIndex, Triangles, Offset, Count;
    uint32 PositionStride, Channels;
    bool FullUV;
};

constexpr double Slant = 1.22474487139;

// Local tubes and the ledge translate along their X axis by whole texels.
// Keep one completed depth atlas. Whole rows require an exact caster list.
// Partial reuse invalidates the footprint of every removed or moving caster.
struct FDepthRow
{
    // A bit covers 64 columns in the previous frame. All projection
    // endpoints use the same basis as FarmShadowProject.
    static uint32 Coverage(double Left, double Right)
    {
        if (Left > HalfLength || Right < -HalfLength) return 0;
        constexpr double Scale = 32. / (2. * HalfLength);
        const int32 A = FMath::Clamp(FMath::FloorToInt((Left + HalfLength) * Scale), 0, 31);
        const int32 B = FMath::Clamp(FMath::FloorToInt((Right + HalfLength) * Scale), 0, 31);
        return (~0u << A) & (~0u >> (31 - B));
    }

    struct FCasterKey
    {
        FBufferRHIRef Positions, Indices;
        FVector4f X, Y, Z;
        uint32 Columns = 0;
        bool operator==(const FCasterKey& B) const
        {
            return Positions == B.Positions && Indices == B.Indices && X == B.X && Y == B.Y && Z == B.Z;
        }
    };

    TArray<FCasterKey> Keys;
    FVector4f Projection;
    FVector3f Center;
    int32 Top = 0;
    int32 Kind = 0;
    bool Moving = false;
    uint32 LiveColumns = 0;

    bool Match(const FDepthRow& Old, int32& Shift, bool Partial) const
    {
        if (Kind != Old.Kind || Projection != Old.Projection ||
            Center.Y != Old.Center.Y || Center.Z != Old.Center.Z) return false;
        const double Dx = (double(Center.X) - Old.Center.X) * Projection.X * Width / (2. * HalfLength);
        if (FMath::Abs(Dx) >= Width) return false;
        Shift = FMath::RoundToInt(Dx);
        return Dx == Shift && (Partial || Keys == Old.Keys);
    }
};

struct FHistory
{
    TRefCountPtr<IPooledRenderTarget> Atlas;
    TArray<FDepthRow> Rows;
};

struct FScroll
{
    struct FItem
    {
        const FStaticMeshLODResources* LOD;
        FInstance Instance;
        double Left, Right;
    };
    struct FBand
    {
        FDepthRow Row;
        TArray<FItem> Items;
    };
    TArray<FBand> Bands;
    TArray<FIntVector4> Copies;
    FHistory Next;
    bool Partial = false;
    bool StaticOnly = false;

    // Cache only axis-aligned projections from the primary exhibition view.
    // Aircraft, ceiling and deformed instances always use the live draw.
    void Add(const FCapture& Frame, const FCaster& C, const FStaticMeshLODResources& LOD,
             int32 Window, int32 Kind, bool AtRest)
    {
        if (!AtRest && StaticOnly) return;
        auto& Band = Bands[4 * ((Window - Frame.Circuits) / WindowStride) + Kind];
        auto& Row = Band.Row;
        if (!AtRest && !Partial)
        {
            Row.Moving = true;
            return;
        }
        const auto& Basis = Frame.Windows[Window + 1];
        const auto& Narrow = Frame.Windows[Window + 3];
        if (Row.Keys.IsEmpty())
        {
            Row.Center = FVector3f(Frame.Windows[Window]);
            Row.Kind = Kind;
            Row.Top = Kind == 3 ? int32(Narrow.X) : (int32(Frame.Windows[Window + 2].X) + Kind) * TubePitch;
            Row.Projection = FVector4f(Basis.X, Basis.Z, Narrow.Z, Narrow.W);
        }
        const FVector D = C.Bounds.Origin - FVector(Row.Center);
        const double Bend = AtRest ? 0. : C.BendCm >= 0 ? C.BendCm : 34.;
        const FVector E = C.Bounds.BoxExtent + FVector(Bend);
        const double X = D.X * Basis.X;
        // Include both ends of the projected triangle and an extra cm for
        // floating point conversion, clipping and the rasterization edge.
        double Left = X - E.X - 1., Right = X + E.X + 1.;
        if (Kind == 1 || Kind == 2)
        {
            const double Side = Kind == 1 ? 1. : -1.;
            const double Cross = FMath::Abs(D.Y * Basis.X - Side * Basis.Z) + E.Y;
            const double Depth = FMath::Abs(D.Z) + E.Z;
            const double Travel = Slant * FMath::Sqrt(Cross * Cross + Depth * Depth + .01);
            const double NearY = FMath::Max(0., FMath::Abs(D.Y * Basis.X - Side * Basis.Z) - E.Y);
            const double NearZ = FMath::Max(0., FMath::Abs(D.Z) - E.Z);
            const double Nearest = Partial ? Slant * FMath::Sqrt(NearY * NearY + NearZ * NearZ) : 0.;
            if (Kind == 1) { Left += Nearest; Right += Travel; }
            else { Left -= Travel; Right -= Nearest; }
        }
        const uint32 Columns = Partial ? FDepthRow::Coverage(Left, Right) : 0;
        if (!AtRest)
        {
            Row.LiveColumns |= Columns;
            return;
        }
        const auto& I = C.Instance;
        Row.Keys.Add({LOD.VertexBuffers.PositionVertexBuffer.VertexBufferRHI, LOD.IndexBuffer.IndexBufferRHI, I.X, I.Y, I.Z, Columns});
        auto& Item = Band.Items.Add_GetRef({&LOD, I, Left, Right});
        Item.Instance.Address.W = -float(Kind);
    }

    void Resolve(const FCapture& Frame, const FHistory& Previous,
                 TMap<const FStaticMeshLODResources*, TArray<FInstance>>& Resting)
    {
        constexpr double Texel = 2. * HalfLength / Width;
        static_assert(TubePitch % 8 == 0 && LedgeHeight % 8 == 0);
        for (auto& Band : Bands)
        {
            auto& Row = Band.Row;
            if (Band.Items.IsEmpty()) continue;
            int32 Shift = 0;
            const auto* Source = Previous.Atlas && !Row.Moving ?
                Previous.Rows.FindByPredicate([&](const FDepthRow& Old) { return Row.Match(Old, Shift, Partial); }) : nullptr;
            const int32 Lo = FMath::Max(0, -Shift);
            const int32 Hi = FMath::Min(Width, Width - Shift);
            uint32 Dirty = 0;
            if (Partial && Source)
            {
                Dirty = Source->LiveColumns;
                // A caster leaving the frustum or changing LOD can uncover
                // another surface. Never carry its old depth into the new row.
                for (const auto& Old : Source->Keys)
                    if (!Row.Keys.Contains(Old)) Dirty |= Old.Columns;
                if (Dirty == ~0u) Source = nullptr;
            }
            if (Source)
            {
                if (Copies.IsEmpty()) Copies.SetNumZeroed(Frame.Rows * Height / 8);
                const int32 Lines = Row.Kind == 3 ? LedgeHeight : TubePitch;
                for (int32 Y = Row.Top; Y < Row.Top + Lines; Y += 8)
                    Copies[Y / 8] = FIntVector4(Shift, Source->Top - Row.Top, Lo | (Hi << 16), int32(Dirty));
            }
            for (int32 I = 0; I < Band.Items.Num(); ++I)
            {
                const auto& Item = Band.Items[I];
                // Redraw complete meshes crossing any invalidated span,
                // including the newly exposed end after a whole-texel shift.
                const bool Changed = Partial && Source &&
                    ((Dirty & FDepthRow::Coverage(Item.Left + Shift * Texel, Item.Right + Shift * Texel)) ||
                     !Source->Keys.Contains(Row.Keys[I]));
                if (!Source || Changed || (Lo && Item.Left < Lo * Texel - HalfLength) ||
                    (Hi < Width && Item.Right > Hi * Texel - HalfLength))
                    Resting.FindOrAdd(Item.LOD).Add(Item.Instance);
            }
            if (!Row.Moving) Next.Rows.Add(MoveTemp(Row));
        }
    }
};

// Along-rail atlas pixels reachable by the current view. FarmTubeDepth
// samples a lower half-disc of radius <126 cm. The lookup coordinate is
// receiver X + tube * sqrt(3/2) * radius. For each plane, maximize its
// clearance over that disc, retaining the correlation with the slant.
struct FTubeReach
{
    double From = -HalfLength, To = HalfLength;

    void Clip(const FConvexVolume& Frustum, FVector Origin, FVector Axis, FVector Across, int32 Tube,
              FVector Canopy = FVector::ZeroVector)
    {
        for (const FPlane& P : Frustum.Planes)
        {
            const FVector N(P.X, P.Y, P.Z);
            const double Along = N.Dot(Axis);
            const double Cross = FMath::Sqrt(FMath::Square(N.Dot(Across)) + FMath::Square(FMath::Max(0., N.Z)));
            // Frustum interiors have non-positive plane distance. Leave
            // an extra cm here in addition to the existing PCF margin.
            double Support = 126. * FMath::Max(0., Cross + Tube * Slant * Along);
            if (Canopy.Z > 0.)
            {
                // Only the leaf return consumes tube coverage on this path.
                // Bound the same projection on its receiver box. A positive
                // slant term is convex, so the maximum lies at a corner.
                auto At = [&](double Y, double Z)
                {
                    return -N.Dot(Across) * Y + N.Z * Z +
                           FMath::Max(0., Tube * Slant * Along) * FMath::Sqrt(Y * Y + Z * Z + .01);
                };
                const double Upper = FMath::Max(At(Canopy.X,0.), At(Canopy.Y,0.));
                const double Lower = FMath::Max(At(Canopy.X,Canopy.Z), At(Canopy.Y,Canopy.Z));
                Support = FMath::Min(Support, FMath::Max(Upper, Lower));
            }
            const double Space = 1. - P.PlaneDot(Origin) + Support;
            if (Canopy.Z > 0. && Space < -FMath::Abs(Along) * HalfLength)
            {
                From = 1.;
                To = 0.;
                return;
            }
            if (Along > 1.e-6) To = FMath::Min(To, Space / Along);
            if (Along < -1.e-6) From = FMath::Max(From, Space / Along);
        }
    }

    bool Overlaps(double Left, double Right) const { return From <= To && Left <= To && Right >= From; }
};

// Receiver bounds along a rail, in the local coordinates of its atlas window.
// An empty interval means a dark circuit. Nothing here persists across frames.
struct FReach
{
    float From = 1, To = 0;
    FTubeReach Central, Front, Back;
};

using FReachList = TArray<FReach, TInlineAllocator<MaxRows>>;

bool FindReceivers(const FCapture& Frame, TConstArrayView<FVector4f> Power, FReachList& Reach,
                   const FConvexVolume* Frustum, bool CanopyOnly)
{
    const int32 Count = Frame.Circuits;
    Reach.SetNum((Frame.Windows.Num() - Count) / WindowStride);
    // A dark strip can still shade the canopy from a lit neighbour. Build
    // coverage independently of the mix, except when all lights are off.
    bool AnyLight = Power.IsEmpty();
    for (int32 K = 0; K < Power.Num(); K += 2)
        AnyLight |= Power[K].X > 0 || Power[K].Z > 0;
    if (!AnyLight) return false;
    for (int32 G = 0; G < Count; ++G)
    {
        const auto& List = Frame.Windows[G];
        const int32 Start = int32(List.X), End = Start + WindowStride * int32(List.Y);
        for (int32 W = Start; W < End; W += WindowStride)
        {
            const FVector4f& Origin = Frame.Windows[W];
            const FVector4f& Basis = Frame.Windows[W + 1];
            const float Detail = Frame.Windows[W + 2].Y;
            FReach& Range = Reach[(W - Count) / WindowStride];
            Range.From = -HalfLength;
            Range.To = HalfLength;
            if (Frustum)
            {
                const FVector Axis(Basis.X, Basis.Y, 0.), Across(-Basis.Y, Basis.X, 0.);
                const FVector Offset = Across * Basis.Z;
                auto Receivers = [&](int32 Tube)
                {
                    if (!CanopyOnly || !Power.IsValidIndex(2 * G + 1)) return FVector::ZeroVector;
                    const auto& Ledge = Frame.Windows[W + 3];
                    // Undo the ledge projection offset from FFarmRaster::Install.
                    // FarmStripLight's aperture and unresolved return vanish
                    // outside [-36, .85 * rack depth] and below lip - 19 cm.
                    const double Inset = Ledge.Z + 5.75 - Tube * Basis.Z;
                    return FVector(Inset - .85 * Power[2 * G + 1].Z, Inset + 36., Ledge.W - 12.05 + 19.);
                };
                Range.Central.Clip(*Frustum, FVector(Origin), Axis, Across, 0, Receivers(0));
                if (Detail > 0)
                {
                    Range.Front.Clip(*Frustum, FVector(Origin) + Offset, Axis, Across, 1, Receivers(1));
                    Range.Back.Clip(*Frustum, FVector(Origin) - Offset, Axis, Across, -1, Receivers(-1));
                }
            }
            for (int32 I = Start; I < End; I += WindowStride)
            {
                if (I == W) continue;
                const FVector4f& Neighbor = Frame.Windows[I];
                const float OtherDetail = Frame.Windows[I + 2].Y;
                // FarmTubeVisibility chooses the first maximum of strength *
                // detail, or of strength if both have only a central tube.
                const bool Fine = Detail > 0 || OtherDetail > 0;
                const float Score = Fine ? Origin.W * Detail : Origin.W;
                const float Other = Fine ? Neighbor.W * OtherDetail : Neighbor.W;
                if (Other < Score || (Other == Score && I > W)) continue;
                if (Other != Score && Other - Score < .00001f) continue;
                const float D = (Neighbor.X - Origin.X) * Basis.X + (Neighbor.Y - Origin.Y) * Basis.Y;
                // The stronger window wins wherever it is closer, or where
                // it has full weight. Stay 2 cm inside both analytical bounds.
                // Keep the union of the tube and ceiling receiver ranges.
                const float Full = Frame.Windows[W + 4].X > 0 ? 144.f : .61f * HalfLength;
                if (D < 0) Range.From = FMath::Max(Range.From, FMath::Max(.5f * D, D + Full) - 2);
                if (D > 0) Range.To = FMath::Min(Range.To, FMath::Min(.5f * D, D - Full) + 2);
            }
        }
    }
    return true;
}
}

struct FFarmShadow::FState
{
    bool Enabled = false, Ledges = true, Ceiling = true, ClipTubes = false;
    bool Scroll = false, MotionBounds = false;
    bool Partial = false, StaticOnly = false, TrackMoving = false, Compact = false;
    FarmShadow::FHistory History;
    bool CanopyOnly = false, ClipLedges = false;
    TWeakObjectPtr<UTexture2D> Motion, Indices;
    TArray<FarmShadow::FZone> Zones;
    TArray<FarmShadow::FSample> Samples;
    TArray<FarmShadow::FPatch> Patches;
    TArray<FarmShadow::FPart> Parts;
    FVector Origin = FVector::ZeroVector;
    uint32 AuditRoot = 0;
    FarmShadow::FCapture Current; // Render thread only.
};

FFarmShadow::FFarmShadow() : State(MakeShared<FState, ESPMode::ThreadSafe>()) {}

void FFarmShadow::Open(UTexture2D* Table, UTexture2D* Indices)
{
    Close();
    State->Enabled = Table && !FParse::Param(FCommandLine::Get(), TEXT("NoFarmShadow"));
    const bool Fast = FarmFastSite();
    State->Compact = Fast && !FarmTraceTrial(TEXT("FarmFastWide"));
    State->Scroll = Indices && (Fast || FParse::Param(FCommandLine::Get(), TEXT("FarmNanitePlants"))) &&
        FParse::Param(FCommandLine::Get(), TEXT("Explore")) && !FParse::Param(FCommandLine::Get(), TEXT("Research")) &&
        !FParse::Param(FCommandLine::Get(), TEXT("NoFarmScroll"));
    State->MotionBounds = State->Scroll && !FParse::Param(FCommandLine::Get(), TEXT("NoFarmMotionBounds"));
    State->Partial = State->MotionBounds && (Fast || (FarmTransferTrial() && FarmTraceTrial(TEXT("FarmShadowRegions"))));
    State->TrackMoving = Indices && FarmTraceTrial(TEXT("FarmSurfaceDirect"));
    State->StaticOnly = State->Partial && (Fast || FarmTraceTrial(TEXT("FarmRestDepth")));
    State->CanopyOnly = Indices && FarmTraceTrial(TEXT("FarmLeafReceivers")) &&
        FarmTraceTrial(TEXT("FarmBounceCache")) && FarmTraceTrial(TEXT("FarmCanopyReturn")) &&
        !FarmTraceTrial(TEXT("FarmCircuitCache"));
    State->ClipLedges = State->MotionBounds && (Fast || (FarmTransferTrial() && FarmTraceTrial(TEXT("FarmLedgeBounds"))));
    State->Ledges = !FParse::Param(FCommandLine::Get(), TEXT("NoFarmLedge"));
    State->Ceiling = !FParse::Param(FCommandLine::Get(), TEXT("NoFarmCeilingShadow"));
    State->ClipTubes = Indices && FParse::Param(FCommandLine::Get(), TEXT("Explore")) &&
        !FParse::Param(FCommandLine::Get(), TEXT("Research")) &&
        !FParse::Param(FCommandLine::Get(), TEXT("NoFarmTubeClip"));
    UE_LOG(LogTemp, Display, TEXT("FarmShadow enabled=%d indexed=%d tile=%dx%d width_cm=%.0f"),
           int32(State->Enabled), int32(Indices != nullptr), FarmShadow::Width, FarmShadow::Height, 2 * FarmShadow::HalfLength);
    State->Motion = Table;
    State->Indices = Indices;
}

void FFarmShadow::Group(int32 Index, FVector CenterCm, float SpanCm, FVector Axis,
                        float HalfSpanCm, float HalfRailCm, FVector2f LedgeCm, FVector2f CeilingCm)
{
    if (Index < 0 || SpanCm <= 0 || Axis.IsNearlyZero() || HalfSpanCm < 0 || HalfRailCm < 0) return;
    if (Index >= State->Zones.Num()) State->Zones.SetNum(Index + 1);
    Axis = Axis.GetSafeNormal2D();
    State->Zones[Index] = {CenterCm, Axis, SpanCm, HalfSpanCm, HalfRailCm, LedgeCm,
                           State->Ceiling ? CeilingCm : FVector2f::ZeroVector};
}

void FFarmShadow::Add(UStaticMeshComponent* Canopy, int32 First, int32 Circuit)
{
    State->Samples.Add({Canopy, First, Circuit});
}

void FFarmShadow::BeginFrame()
{
    State->Patches.Reset();
    State->Parts.Reset();
}

void FFarmShadow::Add(UStaticMesh* Mesh, const FTransform& Placement, float SignedBase, int32 Circuit, float BendCm)
{
    if (State->Enabled) State->Patches.Add({Mesh, Placement, SignedBase, Circuit, BendCm});
}

void FFarmShadow::Aircraft(const TMap<FString, TObjectPtr<UStaticMeshComponent>>& Body,
                           const TMap<FString, TObjectPtr<UStaticMesh>>& Blades)
{
    State->Parts.Reset();
    if (!State->Enabled) return;
    const auto* Root = Body.FindRef(TEXT("airframe")).Get();
    if (!Root || !Root->IsVisible()) return;
    State->Origin = Root->GetComponentLocation();
    if (FFarmPreviewAudit::Enabled()) State->AuditRoot = Root->GetUniqueID();
    for (const auto& Pair : Body)
    {
        const auto* Component = Pair.Value.Get();
        if (!Component || !Component->IsVisible() || !Component->CastShadow) continue;
        UStaticMesh* Mesh = Component->GetStaticMesh();
        if (!Mesh) continue;
        float Sweep = -1.f;
        if (auto* Blade = Blades.FindRef(Pair.Key).Get())
        {
            Sweep = 0;
            if (Blade != Mesh)
                if (const UMaterialInterface* Film = Mesh->GetMaterial(1))
                    Film->GetScalarParameterValue(FMaterialParameterInfo(TEXT("Sweep")), Sweep);
            Mesh = Blade; // The translucent shutter bounding cylinder must never cast.
        }
        State->Parts.Add({Mesh, Component->GetComponentTransform(), Sweep});
    }
}

void FFarmShadow::FinishFrame(FVector Eye, TConstArrayView<FVector> Others)
{
    if (!State->Enabled) return;
    auto* Table = State->Motion.Get();
    auto* Lookup = State->Indices.Get();
    auto* Motion = Table ? Table->GetResource() : nullptr;
    auto* Indices = Lookup ? Lookup->GetResource() : nullptr;
    FarmShadow::FCapture Capture;
    if (Motion && (Indices || !State->Samples.IsEmpty() || !State->Parts.IsEmpty()))
    {
        Capture.Locate(State->Zones, Eye, Others, FarmShadow::MaxRows - int32(!State->Parts.IsEmpty()), State->Ledges, State->Compact);
        // Do not cull by view here. An offscreen plant can still cast onto
        // a cached receiver. Invalidate the swept bounds of moving geometry.
        if (State->TrackMoving)
        {
            if (!State->Parts.IsEmpty())
            {
                Capture.MovingXY += FVector2D(State->Origin) - FVector2D(100,100);
                Capture.MovingXY += FVector2D(State->Origin) + FVector2D(100,100);
            }
            for (const auto& Patch : State->Patches)
            {
                if (Patch.Base == 0) continue;
                if (!Patch.Mesh || Patch.BendCm < 0)
                {
                    Capture.MovingXY += FVector2D(-1.e8,-1.e8);
                    Capture.MovingXY += FVector2D(1.e8,1.e8);
                    break;
                }
                const auto Bounds = Patch.Mesh->GetBounds().TransformBy(Patch.Placement);
                const FVector2D P(Bounds.Origin), E(Bounds.BoxExtent + FVector(Patch.BendCm + 5.f));
                Capture.MovingXY += P - E;
                Capture.MovingXY += P + E;
            }
        }
        for (const auto& Patch : State->Patches)
            // A negative first joint skips the displacement fetch. Samples
            // below still use a real, zero-based start in their organ table.
            Capture.Place(Patch.Mesh, Patch.Placement, Patch.Base == 0 ? -1.f : 0.f, Patch.Base, Patch.Circuit, nullptr, Patch.BendCm);
        for (const auto& Sample : State->Samples)
            if (const auto* C = Sample.Component.Get(); C && C->CastShadow && C->IsVisible())
                Capture.Place(C->GetStaticMesh(), C->GetComponentTransform(), float(Sample.First), 0, Sample.Circuit, C);
        Capture.Fly(State->Origin, State->Parts);
        if (FFarmPreviewAudit::Enabled())
        {
            Capture.Audit = MakeUnique<FFarmPreviewAudit::FShadow>();
            Capture.Audit->Tick = GFrameCounter;
            Capture.Audit->Root = State->Parts.IsEmpty() ? 0 : State->AuditRoot;
            Capture.Audit->Eyes.Append(Others.GetData(), Others.Num());
        }
    }
    State->Parts.Reset();
    // Ordered with the engine's resource init/release commands. The view never
    // dereferences UObjects, and deferred RDG commands retain their buffer refs.
    ENQUEUE_RENDER_COMMAND(FarmShadowUpdate)(
        [Shared = State, Motion, Indices, Next = MoveTemp(Capture)](FRHICommandListImmediate&) mutable
        {
            if (Motion) Next.Motion = Motion->TextureRHI;
            Next.Indices = Indices ? Indices->TextureRHI : Next.Motion;
            Shared->Current = MoveTemp(Next);
        });
}

FVector4f FFarmShadow::MovingBounds_RenderThread() const
{
    const auto& F = State->Current;
    if (!F.Motion || !F.Indices) return FVector4f(-1.e8f, -1.e8f, 1.e8f, 1.e8f);
    const auto& B = F.MovingXY;
    return B.bIsValid ? FVector4f(B.Min.X, B.Min.Y, B.Max.X, B.Max.Y) : FVector4f(1.e8f, 1.e8f, -1.e8f, -1.e8f);
}

void FFarmShadow::Close()
{
    State->Enabled = false;
    State->Motion.Reset();
    State->Indices.Reset();
    State->Samples.Empty();
    State->Patches.Empty();
    State->Parts.Empty();
    State->Zones.Empty();
    ENQUEUE_RENDER_COMMAND(FarmShadowRelease)([Shared = State](FRHICommandListImmediate&)
    {
        Shared->Current = FarmShadow::FCapture();
        Shared->History = FarmShadow::FHistory();
    });
}

class FFarmShadowVS : public FGlobalShader
{
    DECLARE_GLOBAL_SHADER(FFarmShadowVS);
    SHADER_USE_PARAMETER_STRUCT(FFarmShadowVS, FGlobalShader);
public:
    class FPositionOnly : SHADER_PERMUTATION_BOOL("FARM_SHADOW_POSITION_ONLY");
    using FPermutationDomain = TShaderPermutationDomain<FPositionOnly>;

    static bool ShouldCompilePermutation(const FGlobalShaderPermutationParameters& Parameters)
    {
        return IsFeatureLevelSupported(Parameters.Platform, ERHIFeatureLevel::SM5);
    }

    BEGIN_SHADER_PARAMETER_STRUCT(FParameters, )
        SHADER_PARAMETER_TEXTURE(Texture2D, StateTex)
        SHADER_PARAMETER_TEXTURE(Texture2D, Indices)
        SHADER_PARAMETER_RDG_BUFFER_SRV(StructuredBuffer<float4>, FarmShadowWindows)
        SHADER_PARAMETER(FVector4f, FarmShadowInfo)
        SHADER_PARAMETER(FVector4f, FarmShadowAircraft)
    END_SHADER_PARAMETER_STRUCT()
};

IMPLEMENT_GLOBAL_SHADER(FFarmShadowVS, "/Plugin/Strawberry/Private/FarmShadow.usf", "FarmShadowVS", SF_Vertex);

class FFarmScrollPS : public FGlobalShader
{
    DECLARE_GLOBAL_SHADER(FFarmScrollPS);
    SHADER_USE_PARAMETER_STRUCT(FFarmScrollPS, FGlobalShader);
public:
    BEGIN_SHADER_PARAMETER_STRUCT(FParameters, )
        SHADER_PARAMETER_RDG_TEXTURE(Texture2D, FarmPreviousDepth)
        SHADER_PARAMETER_RDG_BUFFER_SRV(StructuredBuffer<int4>, FarmScrollLines)
        RENDER_TARGET_BINDING_SLOTS()
    END_SHADER_PARAMETER_STRUCT()
};
IMPLEMENT_GLOBAL_SHADER(FFarmScrollPS, "/Plugin/Strawberry/Private/FarmShadow.usf", "FarmScrollPS", SF_Pixel);

BEGIN_SHADER_PARAMETER_STRUCT(FFarmShadowPass, )
    SHADER_PARAMETER_STRUCT_INCLUDE(FFarmShadowVS::FParameters, VS)
    RDG_BUFFER_ACCESS(Instances, ERHIAccess::VertexOrIndexBuffer)
    RENDER_TARGET_BINDING_SLOTS()
END_SHADER_PARAMETER_STRUCT()

void FFarmShadow::Render(FRDGBuilder& GraphBuilder, const FSceneView& View, FFarmShadowParameters& Out,
                         TConstArrayView<FVector4f> Power, bool Direct, bool AircraftOnly) const
{
    using namespace FarmShadow;
    const auto& Frame = State->Current;
    // A mesh may be shared by active and resting clusters. Split only
    // by stream layout, keeping all projections in one draw per mesh LOD.
    using FBatches = TMap<const FStaticMeshLODResources*, TArray<FInstance>>;
    FBatches Resting, Moving;
    const float Scale = GetCachedScalabilityCVars().StaticMeshLODDistanceScale;
    FReachList Reach;
    const bool Clip = State->ClipTubes && !View.bIsSceneCapture;
    const bool Lit = Direct && FindReceivers(Frame, Power, Reach, Clip ? &View.ViewFrustum : nullptr, State->CanopyOnly);
    const bool Reuse = State->Scroll && !View.bIsSceneCapture && Lit && !AircraftOnly && Frame.Motion && Frame.Indices;
    FScroll Scroll;
    Scroll.Partial = State->Partial;
    Scroll.StaticOnly = State->StaticOnly;
    if (Reuse) Scroll.Bands.SetNum(4 * ((Frame.Windows.Num() - Frame.Circuits) / WindowStride));
    for (const auto& C : Lit ? MakeConstArrayView(Frame.Casters) : TConstArrayView<FCaster>())
    {
        // Include the projected receiver below each patch, even if the
        // originating leaf is outside the view. Keep slack for WPO and PCF.
        const bool Crop = C.Instance.Address.W == 0;
        if (Crop && AircraftOnly) continue;
        const bool AtRest = Crop && C.Instance.Address.X < 0;
        const int32 Window = int32(C.Instance.Address.Z);
        bool Center = true, Front = false, Back = false, Ledge = false, Sky = false;
        if (Crop)
        {
            const FReach& Range = Reach[(Window - Frame.Circuits) / WindowStride];
            if (Range.From > Range.To) continue;
            const bool Detail = Frame.Windows[Window + 2].Y > 0;
            if (!View.ViewFrustum.IntersectBox(C.Bounds.Origin - FVector(0, 0, 60),
                        C.Bounds.BoxExtent + FVector(Detail ? 105 : 24, 65, 74))) continue;
            const FVector4f& Basis = Frame.Windows[Window + 1];
            const FVector Axis(Basis.X, Basis.Y, 0);
            const FVector Origin(Frame.Windows[Window]);
            const double X = (C.Bounds.Origin - Origin).Dot(Axis);
            // Bound the complete line-source footprint. The shipped solver's
            // maximum bend and twist move any vertex along the rail by at most
            // 7.3 + 0.65 * 40.12 cm. Reserve additional space for PCF.
            const bool Bounded = Reuse && State->MotionBounds && !AtRest && C.BendCm >= 0.f;
            const double Pad = C.Bounds.BoxExtent.Dot(Axis.GetAbs()) + (AtRest ? 5. : Bounded ? C.BendCm + 5. : 38.);
            const double Left = X - Pad, Right = X + Pad;
            const FVector Projected = Origin + X * Axis - FVector(0, 0, 63);
            const FVector Extent = Pad * Axis.GetAbs() + (127. + Basis.Z) * FVector(-Basis.Y, Basis.X, 0).GetAbs()
                                   + FVector(0, 0, 64);
            Center = Left <= Range.To && Right >= Range.From &&
                     (!Detail || View.ViewFrustum.IntersectBox(Projected, Extent));
            if (Detail)
            {
                // For each oblique tube x + slope * radius is constant on a
                // ray. A receiver farther away can only extend the silhouette
                // in one direction. Radius < 126 cm; 156 > 126 * sqrt(3/2).
                constexpr double Travel = 156.;
                const FVector Shift = Axis * (.5 * Travel);
                const FVector Wide = Extent + Shift.GetAbs();
                // Projection adds a positive radius to x for the front
                // tube and subtracts it for the back tube (FarmShadowProject).
                Front = (!AtRest || Left <= HalfLength) && Left - Travel <= Range.To && Right >= Range.From &&
                        View.ViewFrustum.IntersectBox(Projected - Shift, Wide);
                Back = (!AtRest || Right >= -HalfLength) && Left <= Range.To && Right + Travel >= Range.From &&
                       View.ViewFrustum.IntersectBox(Projected + Shift, Wide);
            }
            const auto& Narrow = Frame.Windows[Window + 3];
            if (Narrow.Y > 0 && Right + 5.5 >= Range.From && Left - 5.5 <= Range.To)
            {
                const FVector Outward(-Basis.Y, Basis.X, 0);
                const FVector LedgeCenter = Origin + X * Axis + Narrow.Z * Outward - FVector(0, 0, Narrow.W);
                const FVector LedgeExtent = (Pad + 5.5) * Axis.GetAbs() + 7. * Outward.GetAbs() + FVector(0, 0, 2);
                Ledge = View.ViewFrustum.IntersectBox(LedgeCenter, LedgeExtent);
                if (Ledge && State->ClipLedges && (AtRest || Bounded))
                {
                    // FarmLedgeProject clips at +/-6 cm. Reject the caster only
                    // if every vertex, including its possible bend, is outside
                    // the same clip plane. Keep a full cm of numerical slack.
                    const FVector Gradient = Outward - FVector(0, 0, 1.9);
                    const double Bend = AtRest ? 0. : C.BendCm;
                    const double Support = Gradient.GetAbs().Dot(C.Bounds.BoxExtent + FVector(Bend));
                    Ledge = FMath::Abs(Gradient.Dot(C.Bounds.Origin - LedgeCenter)) <= Support + 7.;
                }
            }
            // The ceiling line is parallel to the row. The horizontal
            // coordinate of a caster does not change along a central ray.
            Sky = Frame.Windows[Window + 4].X > 0 && Left <= 200. && Right >= -200. && Center;
            if (Clip)
            {
                // Test the projected caster, including off-screen leaves.
                // Every vertex of a clipped triangle is inside this interval
                // since projected X is linearly interpolated. Keep the sky
                // and ledge tests independent of the three tube windows.
                Center &= Range.Central.Overlaps(Left, Right);
                if (Detail && (Front || Back))
                {
                    const FVector Across(-Basis.Y, Basis.X, 0.);
                    const FVector Delta = C.Bounds.Origin - Origin;
                    const double Y = Delta.Dot(Across);
                    const double ExtentY = C.Bounds.BoxExtent.Dot(Across.GetAbs());
                    const double Bend = AtRest ? 0. : Bounded ? C.BendCm : 34.;
                    const double Z = FMath::Max(0., FMath::Abs(Delta.Z) - C.Bounds.BoxExtent.Z - Bend);
                    auto Radius = [&](double Offset)
                    {
                        const double Gap = FMath::Max(0., FMath::Abs(Y - Offset) - ExtentY - Bend);
                        return FMath::Sqrt(Gap * Gap + Z * Z);
                    };
                    // Depth is clipped at 128 cm. Beyond that a fragment
                    // cannot win the shadow comparison.
                    auto FarRadius = [&](double Offset)
                    {
                        if (!Reuse || !State->MotionBounds) return 128.;
                        const double Gap = FMath::Abs(Y - Offset) + ExtentY + Bend;
                        const double Drop = FMath::Abs(Delta.Z) + C.Bounds.BoxExtent.Z + Bend;
                        return FMath::Min(128., FMath::Sqrt(Gap * Gap + Drop * Drop + .01) + 1.);
                    };
                    Front &= Range.Front.Overlaps(Left + Slant * Radius(Basis.Z), Right + Slant * FarRadius(Basis.Z));
                    Back &= Range.Back.Overlaps(Left - Slant * FarRadius(-Basis.Z), Right - Slant * Radius(-Basis.Z));
                }
            }
            if (!Center && !Front && !Back && !Ledge && !Sky) continue;
        }
        const int32 Model = C.Forced >= 0 ? C.Forced :
            ComputeStaticMeshLOD(C.Data, C.Bounds.Origin, float(C.Bounds.SphereRadius), View, 0, Scale);
        const auto& LOD = C.Data->LODResources[FMath::Clamp(Model, 0, C.Data->LODResources.Num() - 1)];
        if (Reuse && Crop && FMath::Abs(Frame.Windows[Window + 1].X) == 1.f &&
            Frame.Windows[Window + 1].Y == 0.f)
        {
            if (Center) Scroll.Add(Frame, C, LOD, Window, 0, AtRest);
            if (Front) Scroll.Add(Frame, C, LOD, Window, 1, AtRest);
            if (Back) Scroll.Add(Frame, C, LOD, Window, 2, AtRest);
            if (Ledge) Scroll.Add(Frame, C, LOD, Window, 3, AtRest);
            if (AtRest)
            {
                if (Sky) Resting.FindOrAdd(&LOD).Add_GetRef(C.Instance).Address.W = -4;
                continue;
            }
        }
        auto& Batch = (AtRest ? Resting : Moving).FindOrAdd(&LOD);
        if (Center) Batch.Add(C.Instance);
        if (Front) Batch.Add_GetRef(C.Instance).Address.W = -1;
        if (Back) Batch.Add_GetRef(C.Instance).Address.W = -2;
        if (Ledge) Batch.Add_GetRef(C.Instance).Address.W = -3;
        if (Sky) Batch.Add_GetRef(C.Instance).Address.W = -4;
    }
    if (Reuse) Scroll.Resolve(Frame, State->History, Resting);
    const bool Copied = !Scroll.Copies.IsEmpty();
    TArray<FInstance> Sources;
    TArray<FDraw> Draws;
    Sources.Reserve(Frame.Casters.Num());
    Draws.Reserve(Resting.Num() + Moving.Num());
    auto AppendDraws = [&](const FBatches& Batches, bool PositionOnly)
    {
        for (const auto& Entry : Batches)
        {
            const auto& LOD = *Entry.Key;
            const auto& Position = LOD.VertexBuffers.PositionVertexBuffer;
            if (!Position.VertexBufferRHI || !LOD.IndexBuffer.IndexBufferRHI ||
                !ensure(Position.GetStride() >= sizeof(FVector3f))) continue;
            FDraw Draw{Position.VertexBufferRHI, {}, LOD.IndexBuffer.IndexBufferRHI,
                       Position.GetNumVertices(), 0, uint32(LOD.GetNumTriangles()), uint32(Sources.Num() * sizeof(FInstance)),
                       uint32(Entry.Value.Num()), Position.GetStride(), 0, false};
            if (!PositionOnly)
            {
                const auto& UV = LOD.VertexBuffers.StaticMeshVertexBuffer;
                if (!UV.TexCoordVertexBuffer.VertexBufferRHI ||
                    !ensureMsgf(UV.GetNumTexCoords() >= 4, TEXT("FarmShadow invalid UV channels=%u"), UV.GetNumTexCoords()))
                    continue;
                Draw.UV = UV.TexCoordVertexBuffer.VertexBufferRHI;
                Draw.Channels = UV.GetNumTexCoords();
                Draw.FullUV = UV.GetUseFullPrecisionUVs();
            }
            if (Entry.Value[0].Address.W == 1)
            {
                // Camera covers on the body and gimbals transmit light. Mesh
                // sections on the separately addressed real blades are retained.
                for (const auto& Section : LOD.Sections)
                    if (Section.bCastShadow && Section.MaterialIndex == 0)
                    {
                        Draw.FirstIndex = Section.FirstIndex;
                        Draw.Triangles = Section.NumTriangles;
                        Draws.Add(Draw);
                    }
            }
            else Draws.Add(Draw);
            Sources.Append(Entry.Value);
        }
    };
    AppendDraws(Resting, true);
    const int32 StaticDraws = Draws.Num();
    AppendDraws(Moving, false);
    static const bool ProjectionAudit = FarmTraceTrial(TEXT("FarmProjectionAudit"));
    if (ProjectionAudit && !View.bIsSceneCapture)
    {
        int64 Count[3][5] = {};
        for (const auto& D : Draws)
        {
            const uint32 First = D.Offset / sizeof(FInstance);
            for (uint32 N = 0; N < D.Count; ++N)
            {
                const float W = Sources[First + N].Address.W;
                Count[W > 0 ? 2 : D.UV ? 1 : 0][W > 0 ? 0 : int32(-W)] += D.Triangles;
            }
        }
        UE_LOG(LogTemp, Display, TEXT("FarmProjection static=%lld,%lld,%lld,%lld,%lld moving=%lld,%lld,%lld,%lld,%lld body=%lld draws=%d"),
               Count[0][0], Count[0][1], Count[0][2], Count[0][3], Count[0][4],
               Count[1][0], Count[1][1], Count[1][2], Count[1][3], Count[1][4], Count[2][0], Draws.Num());
    }
    const int32 DrawCount = Draws.Num();
    const bool Active = Frame.Motion && Frame.Indices && (DrawCount > 0 || Copied);
    if (View.bIsSceneCapture && FFarmPreviewAudit::Enabled())
    {
        // Compare the actual upload, including the central rotor sample.
        TArray<FVector4f> Poses;
        for (const FInstance& I : Sources)
            if (I.Address.W == 1 || I.Address.W == float(2 + Frame.Phases / 2))
            {
                Poses.Add(I.X);
                Poses.Add(I.Y);
                Poses.Add(I.Z);
            }
        FFarmPreviewAudit::Observe(View, Frame.Audit.Get(), Frame.Aircraft, Poses,
                                  int32(Frame.Phases), Active ? DrawCount : 0);
    }
    const int32 SkyRows = FMath::DivideAndRoundUp(Frame.Skies, 2) * (SkyLength / Height);
    const int32 Rows = Align(FMath::Max(Frame.Rows, SkyRows), 4);
    const int32 Columns = Width + (Frame.Skies ? 2 * SkyWidth : 0);
    const FIntPoint Size = Active ? FIntPoint(Columns, Rows * Height) : FIntPoint(1, 1);
    Out.FarmShadowInfo = FVector4f(1.f / Size.X, 1.f / Size.Y, Active ? float(Frame.Circuits) : 0.f, float(TubePitch));
    Out.FarmShadowAircraft = Active ? Frame.Aircraft : FVector4f(0, 0, 0, 0);
    Out.FarmShadowPhases = Active ? Frame.Phases : 0;
    Out.FarmShadowWindows = GraphBuilder.CreateSRV(CreateStructuredBuffer(GraphBuilder, TEXT("Farm.LightWindows"),
                                                                         MakeArrayView(Frame.Windows)));
    Out.FarmShadowSampler = TStaticSamplerState<SF_Bilinear, AM_Clamp, AM_Clamp, AM_Clamp, 0, 0, 0, SCF_Less>::GetRHI();
    Out.FarmShadowAtlas = GraphBuilder.CreateTexture(FRDGTextureDesc::Create2D(Size, PF_ShadowDepth,
        FClearValueBinding::DepthOne, TexCreate_DepthStencilTargetable | TexCreate_ShaderResource), TEXT("Farm.CropDepth"));
    if (!Active)
    {
        // The load-action overload in 5.9 always requests stencil write access.
        // PF_ShadowDepth only has a depth plane, including the empty first view.
        AddClearDepthStencilPass(GraphBuilder, Out.FarmShadowAtlas, true, 1.f, false, 0);
        return;
    }
    RDG_EVENT_SCOPE_STAT(GraphBuilder, FarmShadow, "FarmShadow");
    auto* ShaderMap = GetGlobalShaderMap(View.GetShaderPlatform());
    if (Copied)
    {
        auto* Copy = GraphBuilder.AllocParameters<FFarmScrollPS::FParameters>();
        Copy->FarmPreviousDepth = GraphBuilder.RegisterExternalTexture(State->History.Atlas);
        Copy->FarmScrollLines = GraphBuilder.CreateSRV(CreateStructuredBuffer(GraphBuilder, TEXT("Farm.ScrollLines"),
            MakeConstArrayView(Scroll.Copies)));
        Copy->RenderTargets.DepthStencil = FDepthStencilBinding(Out.FarmShadowAtlas, ERenderTargetLoadAction::EClear,
            FExclusiveDepthStencil::DepthWrite_StencilNop);
        TShaderMapRef<FFarmScrollPS> Shader(ShaderMap);
        FPixelShaderUtils::AddFullscreenPass(GraphBuilder, ShaderMap, RDG_EVENT_NAME("Scroll farm depth"), Shader,
            Copy, FIntRect(0, 0, Width, Frame.Rows * Height), TStaticBlendState<CW_NONE>::GetRHI(), nullptr,
            TStaticDepthStencilState<true, CF_Always>::GetRHI());
    }
    if (Reuse)
    {
        Scroll.Next.Atlas = GraphBuilder.ConvertToExternalTexture(Out.FarmShadowAtlas);
        State->History = MoveTemp(Scroll.Next);
    }
    if (DrawCount == 0) return;
    const auto Instances = CreateVertexBuffer(GraphBuilder, TEXT("Farm.CropInstances"),
        FRDGBufferDesc::CreateBufferDesc(sizeof(FInstance), Sources.Num()), Sources.GetData(), Sources.Num() * sizeof(FInstance));
    FFarmShadowVS::FPermutationDomain Permutation;
    Permutation.Set<FFarmShadowVS::FPositionOnly>(false);
    TShaderMapRef<FFarmShadowVS> MovingVS(ShaderMap, Permutation);
    Permutation.Set<FFarmShadowVS::FPositionOnly>(true);
    TShaderMapRef<FFarmShadowVS> RestingVS(ShaderMap, Permutation);
    const auto AllDraws = MakeConstArrayView(*GraphBuilder.AllocObject<TArray<FDraw>>(MoveTemp(Draws)));
    auto DrawDepth = [&](TConstArrayView<FDraw> Commands, bool Load)
    {
        if (Commands.IsEmpty()) return;
        auto* Pass = GraphBuilder.AllocParameters<FFarmShadowPass>();
        Pass->VS.StateTex = Frame.Motion;
        Pass->VS.Indices = Frame.Indices;
        Pass->VS.FarmShadowWindows = Out.FarmShadowWindows;
        Pass->VS.FarmShadowInfo = Out.FarmShadowInfo;
        Pass->VS.FarmShadowAircraft = Out.FarmShadowAircraft;
        Pass->Instances = Instances;
        Pass->RenderTargets.DepthStencil = FDepthStencilBinding(Out.FarmShadowAtlas,
            Load ? ERenderTargetLoadAction::ELoad : ERenderTargetLoadAction::EClear,
            FExclusiveDepthStencil::DepthWrite_StencilNop);
        GraphBuilder.AddPass(RDG_EVENT_NAME("FarmShadow %dx%d draws=%d", Size.X, Size.Y, Commands.Num()),
            Pass, ERDGPassFlags::Raster, [Pass, MovingVS, RestingVS, Size, Commands](FRHICommandList& RHICmdList)
        {
            FGraphicsPipelineStateInitializer PSO;
            RHICmdList.ApplyCachedRenderTargets(PSO);
            PSO.RasterizerState = TStaticRasterizerState<FM_Solid, CM_None>::GetRHI();
            PSO.BlendState = TStaticBlendState<CW_NONE>::GetRHI();
            PSO.DepthStencilState = TStaticDepthStencilState<true, CF_LessEqual>::GetRHI();
            PSO.PrimitiveType = PT_TriangleList;
            RHICmdList.SetViewport(0, 0, 0, Size.X, Size.Y, 1);
            const FDraw* Previous = nullptr;
            for (const auto& Draw : Commands)
            {
                const uint32 InstanceStream = Draw.UV ? 2 : 1;
                // UE 5.9's MakeConstMeshBuildVertexView includes unused UVs
                // through MAX_STATIC_TEXCOORDS. Read the real resident stride.
                if (!Previous || Previous->PositionStride != Draw.PositionStride ||
                    Previous->Channels != Draw.Channels || Previous->FullUV != Draw.FullUV)
                {
                    const auto& VS = Draw.UV ? MovingVS : RestingVS;
                    PSO.BoundShaderState.VertexShaderRHI = VS.GetVertexShader();
                    FVertexDeclarationElementList Elements;
                    Elements.Add(FVertexElement(0, 0, VET_Float3, 0, Draw.PositionStride));
                    if (Draw.UV)
                    {
                        const uint32 Pair = Draw.FullUV ? 8 : 4;
                        const uint32 Stride = Pair * Draw.Channels;
                        Elements.Add(FVertexElement(1, Pair, Draw.FullUV ? VET_Float4 : VET_Half4, 1, Stride));
                        Elements.Add(FVertexElement(1, 3 * Pair, Draw.FullUV ? VET_Float2 : VET_Half2, 2, Stride));
                    }
                    for (int32 I = 0; I < 4; ++I)
                        Elements.Add(FVertexElement(InstanceStream, I * 16, VET_Float4, I + 3, sizeof(FInstance), true));
                    PSO.BoundShaderState.VertexDeclarationRHI = PipelineStateCache::GetOrCreateVertexDeclaration(Elements);
                    SetGraphicsPipelineState(RHICmdList, PSO, 0);
                    SetShaderParameters(RHICmdList, VS, VS.GetVertexShader(), Pass->VS);
                    Previous = &Draw;
                }
                RHICmdList.SetStreamSource(0, Draw.Position, 0);
                if (Draw.UV) RHICmdList.SetStreamSource(1, Draw.UV, 0);
                RHICmdList.SetStreamSource(InstanceStream, Pass->Instances->GetRHI(), Draw.Offset);
                RHICmdList.DrawIndexedPrimitive(Draw.Index, 0, 0, Draw.Vertices, Draw.FirstIndex, Draw.Triangles, Draw.Count);
            }
        });
    };
    if (Reuse && State->StaticOnly && StaticDraws < DrawCount && !State->History.Rows.IsEmpty())
    {
        // Keep moving silhouettes out of history. Copy all depth bits once
        // before adding this frame's deformed plants, airframe and rotors.
        DrawDepth(AllDraws.Left(StaticDraws), Copied);
        FRDGTextureRef Live = GraphBuilder.CreateTexture(Out.FarmShadowAtlas->Desc, TEXT("Farm.LiveDepth"));
        AddCopyTexturePass(GraphBuilder, Out.FarmShadowAtlas, Live);
        Out.FarmShadowAtlas = Live;
        DrawDepth(AllDraws.RightChop(StaticDraws), true);
    }
    else DrawDepth(AllDraws, Copied);
}
