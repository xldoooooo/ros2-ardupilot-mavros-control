// Static, per-circuit diffuse transfer. Run only when the disk cache misses.
// Coordinates and distances below are Unreal world centimetres.
#include "FarmTransport.h"
#include "FarmMap.h"
#include "FarmSitePlan.h"
#include "FarmTransfer.h"
#include "Async/ParallelFor.h"
#include "Dom/JsonObject.h"
#include "HAL/FileManager.h"
#include "ImageUtils.h"
#include "Math/Float16.h"
#include "Misc/FileHelper.h"
#include "Misc/ScopeLock.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"

// Reassociation here can send a reflected segment to a different triangle.
// Keep distance tests and irradiance sums in the same order in all builds.
#if defined(_MSC_VER)
#pragma float_control(precise, on, push)
#endif

namespace FarmTransport
{
using FVec = FVector3f;
using FCancel = TFunctionRef<bool()>;
using FProgress = TFunctionRef<void(float)>;

constexpr float Bias = .03f;  // 0.3 mm. Keep thin lips and lamp covers.
constexpr float Far = 1.e20f;

struct FRay
{
    FVec P, D, Inv;
    FRay(FVec Point, FVec Direction) : P(Point), D(Direction)
    {
        for (int K = 0; K < 3; ++K)
            Inv[K] = 1.f / (FMath::Abs(D[K]) > 1.e-15f ? D[K] : 1.e-20f);
    }
};

struct FBounds
{
    FVec Lo = FVec(Far), Hi = FVec(-Far);
    void Add(FVec P) { Lo = Lo.ComponentMin(P); Hi = Hi.ComponentMax(P); }
    void Add(const FBounds& B) { Add(B.Lo); Add(B.Hi); }

    FORCEINLINE float Entry(const FRay& Ray, float& End) const
    {
        const FVec A = (Lo - Ray.P) * Ray.Inv, B = (Hi - Ray.P) * Ray.Inv;
        const float Near = FMath::Max(0.f, A.ComponentMin(B).GetMax());
        End = FMath::Min(End, A.ComponentMax(B).GetMin());
        return Near <= End ? Near : Far;
    }
};

// One tree per immutable mesh plus a tree over placements. Child pairs
// occupy adjacent slots. Median-by-count fallback bounds the stack depth.
struct FTree
{
    struct FNode { FBounds Box; int32 First = 0, Count = 0; };
    TArray<FNode> Nodes;
    TArray<int32> Order;

    bool Build(const TArray<FBounds>& Boxes, FCancel Cancelled)
    {
        if (Boxes.IsEmpty()) return false;
        Order.Reserve(Boxes.Num());
        for (int32 I = 0; I < Boxes.Num(); ++I) Order.Add(I);
        Nodes.Reserve(Boxes.Num() / 2 + 4);
        Nodes.AddDefaulted();
        return Split(Boxes, 0, 0, Boxes.Num(), 0, Cancelled);
    }

    bool Split(const TArray<FBounds>& Boxes, int32 Node, int32 Begin, int32 End, int Depth, FCancel Cancelled)
    {
        if ((Node & 1023) == 0 && Cancelled()) return false;
        FBounds Bounds, Centers;
        for (int32 J = Begin; J < End; ++J)
        {
            const auto& B = Boxes[Order[J]];
            Bounds.Add(B);
            Centers.Add(B.Lo + B.Hi);
        }
        Bounds.Lo -= FVec(.002f);
        Bounds.Hi += FVec(.002f);
        const int32 Count = End - Begin;
        if (Count <= 6 || Depth >= 40)
        {
            Nodes[Node] = {Bounds, Begin, Count};
            return true;
        }
        const FVec Span = Centers.Hi - Centers.Lo;
        int Axis = Span.X >= Span.Y ? 0 : 1;
        if (Span.Z > Span[Axis]) Axis = 2;
        const float Pivot = .5f * (Centers.Lo[Axis] + Centers.Hi[Axis]);
        int32 Mid = Begin;
        for (int32 J = Begin; J < End; ++J)
        {
            const auto& B = Boxes[Order[J]];
            if (B.Lo[Axis] + B.Hi[Axis] < Pivot) Swap(Order[Mid++], Order[J]);
        }
        if (Mid == Begin || Mid == End || Depth >= 28) Mid = Begin + Count / 2;
        const int32 Left = Nodes.AddDefaulted(2);
        Nodes[Node] = {Bounds, Left, 0};
        return Split(Boxes, Left, Begin, Mid, Depth + 1, Cancelled) &&
               Split(Boxes, Left + 1, Mid, End, Depth + 1, Cancelled);
    }

    template<typename FVisit>
    void Trace(const FRay& Ray, float& Limit, FVisit Visit) const
    {
        struct FItem { int32 Index; float At; };
        FItem Stack[42];
        float End = Limit;
        Stack[0] = {0, Nodes[0].Box.Entry(Ray, End)};
        int Top = 1;
        while (Top)
        {
            const FItem Item = Stack[--Top];
            if (Item.At >= Limit) continue;
            const FNode& Node = Nodes[Item.Index];
            if (Node.Count)
            {
                for (int32 J = 0; J < Node.Count; ++J) Visit(Order[Node.First + J]);
                continue;
            }
            float A = Limit, B = Limit;
            FItem First{Node.First, Nodes[Node.First].Box.Entry(Ray, A)};
            FItem Last{Node.First + 1, Nodes[Node.First + 1].Box.Entry(Ray, B)};
            if (First.At > Last.At) Swap(First, Last);
            if (Last.At < Limit) Stack[Top++] = Last;
            if (First.At < Limit) Stack[Top++] = First;
        }
    }
};

struct FHit
{
    float T, Rho = 0;
    FVec Normal = FVec(0.f);
};

struct FMesh
{
    struct FFace { uint32 A, B, C; float Rho; };
    TArray<FVec> Vertices;
    TArray<FFace> Faces;
    FTree Tree;

    bool Build(FCancel Cancelled)
    {
        TArray<FBounds> Boxes;
        Boxes.Reserve(Faces.Num());
        for (const auto& F : Faces)
        {
            auto& Box = Boxes.AddDefaulted_GetRef();
            Box.Add(Vertices[F.A]); Box.Add(Vertices[F.B]); Box.Add(Vertices[F.C]);
        }
        return Tree.Build(Boxes, Cancelled);
    }

    void Trace(const FRay& Ray, FHit& Hit) const
    {
        Tree.Trace(Ray, Hit.T, [&](int32 I)
        {
            const auto& F = Faces[I];
            const auto& A = Vertices[F.A];
            const FVec U = Vertices[F.B] - A, V = Vertices[F.C] - A;
            const FVec P = FVec::CrossProduct(Ray.D, V);
            const float Det = FVec::DotProduct(U, P);
            if (FMath::Abs(Det) < 1.e-10f) return;
            const float Inv = 1.f / Det;
            const FVec Delta = Ray.P - A;
            const float X = FVec::DotProduct(Delta, P) * Inv;
            if (X < 0 || X > 1) return;
            const FVec Q = FVec::CrossProduct(Delta, U);
            const float Y = FVec::DotProduct(Ray.D, Q) * Inv;
            if (Y < 0 || X + Y > 1) return;
            const float T = FVec::DotProduct(V, Q) * Inv;
            if (T > Bias * .25f && T < Hit.T) Hit = {T, F.Rho, FVec::CrossProduct(U, V)};
        });
    }
};

struct FPlacement
{
    int32 Mesh;
    FVec Center, InverseScale;
    float Cos, Sin;

    FVec Local(FVec V) const
    {
        return FVec(Cos * V.X + Sin * V.Y, Cos * V.Y - Sin * V.X, V.Z) * InverseScale;
    }
    FVec Rotate(FVec V) const
    {
        return FVec(Cos * V.X - Sin * V.Y, Cos * V.Y + Sin * V.X, V.Z);
    }
};

uint32 Mix(uint32 V)
{
    V ^= V >> 16; V *= 0x7feb352du;
    V ^= V >> 15; V *= 0x846ca68bu;
    return V ^ (V >> 16);
}

struct FScene
{
    TArray<FMesh> Meshes;
    TArray<FPlacement> Parts;
    TArray<FBounds> Boxes;
    FTree Tree;
    int32 FirstCanopy = 0;

    // MakeFarmSitePlan uses yaw plus nonuniform scale. Positions are inverse
    // transformed without renormalizing D, so every hit T is still in world cm.
    void Place(int32 Index, FVec Center, FVec Scale, float Cos, float Sin)
    {
        Parts.Add({Index, Center, FVec(1.f) / Scale, Cos, Sin});
        auto& Box = Boxes.AddDefaulted_GetRef();
        const auto& B = Meshes[Index].Tree.Nodes[0].Box;
        for (int K = 0; K < 8; ++K)
        {
            const FVec P(K & 1 ? B.Hi.X : B.Lo.X, K & 2 ? B.Hi.Y : B.Lo.Y, K & 4 ? B.Hi.Z : B.Lo.Z);
            Box.Add(Center + Parts.Last().Rotate(P * Scale));
        }
    }

    bool Build(const FFarmTransfer& Grid, const FFarmMap* Map, FCancel Cancelled)
    {
        if (Parts.IsEmpty()) return false;
        // Fixed bulk envelope from bounce.py, independent of the live plant
        // population, wind and leaf silhouettes. No leaves enter either tree.
        FirstCanopy = Parts.Num();
        for (int32 I = 0; I < Grid.Lanes.Num(); ++I)
        {
            if (Cancelled()) return false;
            const auto& Lane = Grid.Lanes[I];
            if (Map && !Map->Aisles.IsValidIndex(I)) return false;
            for (int32 J = 0; J < Lane.Count; ++J)
            {
                const auto& S = Grid.Strips[Lane.First + J];
                if (!S.Side) continue;
                // The sample has a single planted face on each rack. In a
                // two-sided site rack stop at the physical trough midpoint.
                float Depth = 60.f;
                if (Map)
                {
                    const auto& A = Map->Aisles[I];
                    const int32 Rack = Map->RackIndex(S.Side > 0 ? A.SouthRack : A.NorthRack);
                    if (!Map->Racks.IsValidIndex(Rack)) return false;
                    Depth = FMath::Min(35.f, float(50. * Map->Racks[Rack].Depth));
                }
                Parts.Add({INDEX_NONE, FVec(0.f), FVec(1.f), 1.f, 0.f});
                auto& B = Boxes.AddDefaulted_GetRef();
                B.Add(FVec(S.MinX, S.Face, S.Lip + 6.f));
                B.Add(FVec(S.MaxX, S.Face + S.Side * Depth, S.Lip + 22.f));
            }
        }
        return Tree.Build(Boxes, Cancelled);
    }

    FHit Trace(const FRay& Ray, float Range, uint32 Seed) const
    {
        FHit Hit{Range};
        Tree.Trace(Ray, Hit.T, [&](int32 I)
        {
            float End = Hit.T;
            const float Near = Boxes[I].Entry(Ray, End);
            if (Near >= End) return;
            const auto& P = Parts[I];
            if (P.Mesh == INDEX_NONE)
            {
                // Independent Beer-Lambert event for each intersected tier.
                const float U = ((Mix(Seed ^ uint32(I - FirstCanopy)) >> 9) + .5f) / 8388608.f;
                constexpr float Extinction = 7.66f / 100.f;  // inverse cm
                constexpr float LeafY = .0766f;  // Rec.709 Y of bounce.py LEAF_ALBEDO
                const float T = Near - FMath::Loge(U) / Extinction;
                if (T < End) Hit = {T, LeafY, FVec(0, 0, Ray.D.Z > 0 ? -1.f : 1.f)};
                return;
            }
            const float Before = Hit.T;
            Meshes[P.Mesh].Trace(FRay(P.Local(Ray.P - P.Center), P.Local(Ray.D)), Hit);
            if (Hit.T < Before)
            {
                Hit.Normal = P.Rotate(Hit.Normal * P.InverseScale).GetSafeNormal();
                if (Hit.Normal.SizeSquared() < .5f) Hit.Rho = 0;
                if (FVec::DotProduct(Hit.Normal, Ray.D) > 0) Hit.Normal = -Hit.Normal;
            }
        });
        return Hit;
    }
};

struct FPalette
{
    int32 Columns, Rows;
    TArray<float> Cells;

    float Reflectance(const float* V) const
    {
        // Emissive faces terminate a path, like black absorbers. Average
        // sRGB albedo is in linear Rec.709 Y before the material's metal loss.
        const int32 Kind = FMath::RoundToInt(V[13]);
        if (Kind == 2 || Kind == 10) return 0;
        const int32 X = FMath::Clamp(FMath::FloorToInt(V[6] * Columns), 0, Columns - 1);
        const int32 Y = FMath::Clamp(FMath::FloorToInt(V[7] * Rows), 0, Rows - 1);
        return Cells[Y * Columns + X] * (Kind == 1 ? .22f : .995f);
    }
};

bool Decode(FMesh& Mesh, const FPalette& Palette, const TArray<float>& Vertices,
            const TArray<uint32>& Indices, FCancel Cancelled)
{
    const int32 Count = Vertices.Num() / 14;
    Mesh.Vertices.Reserve(Count);
    for (int32 I = 0; I < Count; ++I)
    {
        const float* V = &Vertices[I * 14];
        const FVec P(V[0] * 100.f, V[1] * -100.f, V[2] * 100.f);
        if (P.ContainsNaN() || !FMath::IsFinite(V[6] + V[7] + V[13])) return false;
        Mesh.Vertices.Add(P);
    }
    Mesh.Faces.Reserve(Indices.Num() / 3);
    for (int32 I = 0; I < Indices.Num(); I += 3)
    {
        const uint32 A = Indices[I], B = Indices[I+1], C = Indices[I+2];
        if (FMath::Max3(A, B, C) >= uint32(Count)) return false;
        // Primary triangles never cross atlas cells or surface IDs.
        Mesh.Faces.Add({A, B, C, Palette.Reflectance(&Vertices[A * 14])});
    }
    return Mesh.Build(Cancelled);
}

// Only the interior tile averages survive the atlas load.
bool ReadPalette(const FString& Path, FPalette& Palette)
{
    FImage Pixels;
    if (!FImageUtils::LoadImage(*Path, Pixels) || Pixels.SizeX < 1 || Pixels.SizeY < 1) return false;
    Pixels.GammaSpace = EGammaSpace::sRGB;
    Pixels.ChangeFormat(ERawImageFormat::BGRA8, Pixels.GammaSpace);
    const FColor* Data = reinterpret_cast<const FColor*>(Pixels.RawData.GetData());
    constexpr int32 Samples = 32;
    auto Coordinate = [](int32 Cell, int32 Point, int32 Size, int32 Divisions)
    {
        const float U = .027f + .946f * (Point + .5f) / Samples;
        return FMath::FloorToInt((Cell + U) * Size / Divisions);
    };
    for (int Y = 0; Y < Palette.Rows; ++Y)
    for (int X = 0; X < Palette.Columns; ++X)
    {
        double Sum = 0;
        for (int J = 0; J < Samples; ++J)
        for (int I = 0; I < Samples; ++I)
        {
            const int32 U = Coordinate(X, I, Pixels.SizeX, Palette.Columns);
            const int32 V = Coordinate(Y, J, Pixels.SizeY, Palette.Rows);
            const FLinearColor C = FLinearColor::FromSRGBColor(Data[int64(V) * Pixels.SizeX + U]);
            Sum += .2126 * C.R + .7152 * C.G + .0722 * C.B;
        }
        Palette.Cells.Add(float(Sum / (Samples * Samples)));
    }
    return true;
}

bool ReadMesh(FArchive& File, const FJsonObject& Desc, const FPalette& Palette, FMesh& Out, FCancel Cancelled)
{
    int64 Offset = -1;
    int32 N = 0, M = 0;
    if (!Desc.TryGetNumberField(TEXT("offset"), Offset) ||
        !Desc.TryGetNumberField(TEXT("vertices"), N) ||
        !Desc.TryGetNumberField(TEXT("indices"), M) ||
        Offset < 0 || Offset % 4 || N <= 0 || N > MAX_int32 / 14 || M <= 0 || M % 3 ||
        int64(N) * 56 + int64(M) * 4 > File.TotalSize() - Offset) return false;
    TArray<float> Vertices;
    TArray<uint32> Indices;
    Vertices.SetNumUninitialized(14 * N);
    Indices.SetNumUninitialized(M);
    File.Seek(Offset);
    File.Serialize(Vertices.GetData(), int64(N) * 56);
    File.Serialize(Indices.GetData(), int64(M) * 4);
    return !File.IsError() && !Cancelled() && Decode(Out, Palette, Vertices, Indices, Cancelled);
}

bool Load(FScene& Scene, const FString& Root, const FFarmMap* Map, FCancel Cancelled,
          FProgress Progress, FString& Error)
{
    const FString Folder = Map ? Root / TEXT("site") : Root;
    const FString Hall = Map ? Root / TEXT("fuyang") : Root / TEXT("..");
    FPalette Structure{8, 8, {}}, Slab{Map ? 3 : 1, Map ? 2 : 1, {}};
    Error = TEXT("无法读取静态光照所需的墙板或地面贴图");
    if (Cancelled() || !ReadPalette(Hall / TEXT("hall-fine.png"), Structure)) return false;
    Progress(.05f);
    if (Cancelled() || !ReadPalette((Map ? Folder : Hall) / TEXT("slab-fine.png"), Slab)) return false;
    Progress(.10f);
    Error = TEXT("静态光照几何文件或索引无效");
    FString Text;
    TSharedPtr<FJsonObject> Json;
    const TArray<TSharedPtr<FJsonValue>> *Parts = nullptr, *Meshes = nullptr;
    TUniquePtr<FArchive> File(IFileManager::Get().CreateFileReader(*(Folder / TEXT("geometry.bin"))));
    if (Cancelled() || !File || !FFileHelper::LoadFileToString(Text, *(Folder / TEXT("scene.json"))) ||
        !FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text), Json) || !Json ||
        !Json->TryGetArrayField(TEXT("parts"), Parts) || !Parts ||
        !Json->TryGetArrayField(TEXT("meshes"), Meshes) || !Meshes) return false;
    TMap<FString, int32> Modules;
    TMap<int32, int32> Loaded;
    for (int32 J = 0; J < Parts->Num(); ++J)
    {
        if (Cancelled()) return false;
        const auto Part = (*Parts)[J]->AsObject();
        FString Name, Texture;
        bool Body = false;
        int32 Count = 0, Index = INDEX_NONE;
        if (!Part || !Part->TryGetStringField(TEXT("name"), Name) ||
            !Part->TryGetBoolField(TEXT("body"), Body) || !Part->TryGetNumberField(TEXT("count"), Count)) return false;
        if (Body || Count || Name.StartsWith(TEXT("crop-"))) continue;
        if (!Part->TryGetStringField(TEXT("texture"), Texture) ||
            !Part->TryGetNumberField(TEXT("mesh"), Index) || !Meshes->IsValidIndex(Index)) return false;
        const bool Floor = Texture == TEXT("slab.jpg");
        if (!Floor && Texture != TEXT("hall.jpg")) continue;  // sample markers
        int32* Id = Loaded.Find(Index);
        if (!Id)
        {
            const auto Desc = (*Meshes)[Index]->AsObject();
            const int32 New = Scene.Meshes.AddDefaulted();
            if (!Desc || !ReadMesh(*File, *Desc, Floor ? Slab : Structure, Scene.Meshes[New], Cancelled)) return false;
            Id = &Loaded.Add(Index, New);
        }
        if (Map) Modules.Add(Name, *Id);
        else
        {
            const TArray<TSharedPtr<FJsonValue>>* Position = nullptr;
            if (!Part->TryGetArrayField(TEXT("center"), Position) || !Position || Position->Num() != 3) return false;
            FVec P;
            for (int K = 0; K < 3; ++K)
                if (!(*Position)[K]->TryGetNumber(P[K])) return false;
            if (P.ContainsNaN()) return false;
            Scene.Place(*Id, P * FVec(100, -100, 100), FVec(1.f), 1, 0);
        }
        Progress(.10f + .14f * (J + 1) / Parts->Num());
    }
    if (Map)
    {
        const bool FullKit = Modules.Contains(TEXT("fy-rail")) && Modules.Contains(TEXT("fy-rail-1")) &&
                             Modules.Contains(TEXT("fy-rail-2")) && Modules.Contains(TEXT("fy-anchor"));
        TArray<FFarmSiteInstance> Plan;
        if (!MakeFarmSitePlan(*Map, Plan, Error, Modules.Contains(TEXT("lamp-45")), FullKit, true, Cancelled)) return false;
        for (const auto& Item : Plan)
        {
            const int32* Id = Modules.Find(Item.Name);
            if (Cancelled()) return false;
            if (!Id)
            {
                Error = FString::Printf(TEXT("静态光照缺少场景部件 %s"), *Item.Name);
                return false;
            }
            const auto& T = Item.Placement;
            const FVec Axis(T.GetUnitAxis(EAxis::X)), Scale(T.GetScale3D());
            if (T.ContainsNaN() || Scale.X == 0 || Scale.Y == 0 || Scale.Z == 0) return false;
            Scene.Place(*Id, FVec(T.GetTranslation()), Scale, Axis.X, Axis.Y);
        }
    }
    Error.Reset();
    return !Cancelled();
}

// A strip owns its scratch grid. Integrate the length of every reflected
// segment in each cell until its next surface, with no inverse-square
// multiplier here: cosine emission and geometric falloff are in the path PDF.
struct FField
{
    FBounds Bounds;
    FIntVector Start, Size;
    FVec Step;
    TArray<float> Energy;

    void Init(const FFarmTransfer& Grid, const FFarmStrip& S)
    {
        Step = Grid.Step;
        // Preserve the calibrated reflection window for shorter primary rays.
        // Extend both axes by the extra first-segment reach for longer rays.
        const float Extra = FMath::Max(0.f, FMath::Max(Grid.ThrowCm.X, Grid.ThrowCm.Y) - 420.f);
        const float Range = S.Side ? 420.f + Extra : 600.f;
        const float Reach = S.Side ? 260.f + Extra : Range;
        const FVec Lo(S.MinX - Range, S.Y - Reach, 0);
        const FVec Hi(S.MaxX + Range, S.Y + Reach, 0);
        for (int K = 0; K < 3; ++K)
        {
            Start[K] = FMath::FloorToInt(FMath::Max(0.f, (Lo[K] - Grid.Origin[K]) / Step[K]));
            const int32 Last = K == 2 ? Grid.Size[K] - 1 :
                FMath::CeilToInt(FMath::Min(float(Grid.Size[K] - 1), (Hi[K] - Grid.Origin[K]) / Step[K]));
            Size[K] = Last - Start[K] + 1;
            Bounds.Lo[K] = Grid.Origin[K] + (Start[K] - .5f) * Step[K];
            Bounds.Hi[K] = Bounds.Lo[K] + Size[K] * Step[K];
        }
        Energy.SetNumZeroed(Size.X * Size.Y * Size.Z);
    }

    void Deposit(const FRay& Ray, float End, float Flux)
    {
        float At = Bounds.Entry(Ray, End);
        if (At >= End) return;
        const FVec Begin = (Ray.P + Ray.D * At - Bounds.Lo) / Step;
        FIntVector Cell, Sign;
        FVec Next, Interval;
        for (int K = 0; K < 3; ++K)
        {
            Cell[K] = FMath::Clamp(FMath::FloorToInt(Begin[K]), 0, Size[K] - 1);
            Sign[K] = Ray.D[K] < 0 ? -1 : 1;
            const float Plane = Bounds.Lo[K] + (Cell[K] + (Sign[K] > 0 ? 1 : 0)) * Step[K];
            Interval[K] = FMath::Abs(Step[K] * Ray.Inv[K]);
            Next[K] = FMath::Abs(Ray.D[K]) <= 1.e-15f ? Far : (Plane - Ray.P[K]) * Ray.Inv[K];
        }
        const int32 Stride[] = {1, Size.X, Size.X * Size.Y};
        int32 Index = (Cell.Z * Size.Y + Cell.Y) * Size.X + Cell.X;
        while (At < End)
        {
            int K = Next.X < Next.Y ? 0 : 1;
            if (Next.Z < Next[K]) K = 2;
            const float Until = FMath::Clamp(Next[K], At, End);
            Energy[Index] += (Until - At) * Flux;
            At = Until;
            Cell[K] += Sign[K];
            if (uint32(Cell[K]) >= uint32(Size[K])) break;
            Index += Stride[K] * Sign[K];
            Next[K] += Interval[K];
        }
    }

    // Separable binomial filter. Smooth the transverse axis twice for
    // sparsely lit side walls. Limit Z to one pass to keep tiers distinct.
    bool Filter(FCancel Cancelled)
    {
        TArray<float> Tmp;
        Tmp.SetNumUninitialized(Energy.Num());
        for (int K : {0, 1, 1, 2})
        {
            const int32 Stride = K == 0 ? 1 : K == 1 ? Size.X : Size.X * Size.Y;
            const int32 Span = Stride * Size[K];
            for (int32 I = 0; I < Energy.Num(); ++I)
            {
                if ((I & 65535) == 0 && Cancelled()) return false;
                const int32 J = I % Span;
                const int32 A = J >= Stride ? I - Stride : I;
                const int32 B = J + Stride < Span ? I + Stride : I;
                Tmp[I] = .25f * (Energy[A] + 2.f * Energy[I] + Energy[B]);
            }
            Swap(Tmp, Energy);
        }
        return true;
    }
};

// Scrambled starts in separate Halton dimensions. The same physical bank
// always gets the same sequence, independent of worker count and frame rate.
float Sample(uint32 N, uint32 Base, uint32 Shift)
{
    float V = float(Mix(Shift) >> 8) * (1.f / 16777216.f);
    float F = 1.f;
    while (N)
    {
        F /= float(Base);
        V += F * float(N % Base);
        N /= Base;
    }
    return V >= 1.f ? V - 1.f : V;
}

FVec Cosine(FVec Normal, float U, float V)
{
    const FVec Axis = FMath::Abs(Normal.X) > .95f ? FVec(0, 1, 0) : FVec(1, 0, 0);
    const FVec Tangent = FVec::CrossProduct(Axis, Normal).GetSafeNormal();
    float S, C;
    FMath::SinCos(&S, &C, 2.f * UE_PI * V);
    return (Tangent * C + FVec::CrossProduct(Normal, Tangent) * S) * FMath::Sqrt(U) +
           Normal * FMath::Sqrt(FMath::Max(0.f, 1.f - U));
}

bool Scatter(const FScene& Scene, const FFarmTransfer& Grid, int32 Group, FField& Field, FCancel Cancelled)
{
    const auto& S = Grid.Strips[Group];
    Field.Init(Grid, S);
    const int32 Paths = S.Side ? 512 : 1536;
    const float Coverage = S.RatedLength() * 100.f / (S.MaxX - S.MinX);
    // At one cd/m the tube emits pi * width (metres) lumens. Convert
    // path length / cell volume from cm to m, average incident irradiance
    // over receiver normals (1/4), and undo the shader's coverage factor.
    const float Unit = 25.f * UE_PI / (Paths * Coverage * Grid.Step.X * Grid.Step.Y * Grid.Step.Z);
    for (int32 J = 0; J < S.Bays.Num(); ++J)
    for (int32 Tube = 0; Tube < (S.Side ? 3 : 1); ++Tube)
    {
        const auto& Bay = S.Bays[J];
        const FVec Center(Bay.X, S.Y + S.Side * (Tube - 1) * S.HalfSpan, S.Z);
        const float Throw = !S.Side ? 600.f : Tube == 0 ? Grid.ThrowCm.X : Grid.ThrowCm.Y;
        const uint32 Seed = Mix(0x9e3779b9u * uint32(Group + 1) + uint32(J * 3 + Tube));
        for (int32 K = 0; K < Paths; ++K)
        {
            if ((K & 63) == 0 && Cancelled()) return false;
            const uint32 N = K + 1;
            const FVec Origin = Center + FVec(((K + .5f) / Paths - .5f) * Bay.Width,
                (Sample(N, 2, Seed) - .5f) * S.Height, -.2f);
            const FVec D = Cosine(FVec(0, 0, -1), Sample(N, 3, Seed+1), Sample(N, 5, Seed+2));
            const uint32 Path = Mix(Seed + N);
            FHit Hit = Scene.Trace(FRay(Origin, D), Throw, Path);
            if (Hit.Rho <= 0) continue;
            FVec P = Origin + D * Hit.T;
            const float Dist2 = (P - Center).SizeSquared() / (Throw * Throw);
            float Flux = Unit * Bay.Width * FMath::Square(FMath::Max(0.f, 1.f - Dist2 * Dist2));
            // Trace only the two reflected segments. Never deposit direct light.
            for (int Order = 0; Order < 2 && Hit.Rho > 0; ++Order)
            {
                Flux *= Hit.Rho;
                const float U = Sample(N, Order ? 13 : 7, Seed + 3 + Order * 2);
                const float V = Sample(N, Order ? 17 : 11, Seed + 4 + Order * 2);
                const FRay Out(P + Hit.Normal * Bias, Cosine(Hit.Normal, U, V));
                Hit = Scene.Trace(Out, 750.f, Mix(Path + 1 + Order));
                Field.Deposit(Out, Hit.T, Flux);
                P = Out.P + Out.D * Hit.T;
            }
        }
    }
    return Field.Filter(Cancelled);
}

// Radiance from a diffuse line, per candela/metre of the incident strip.
// Occlusion at a shelf edge spans the finite width of the growing bed.
// No instantaneous state or individual leaf silhouette enters this solve.
float Transfer(const FFarmStrip& S, float Y, float Z)
{
    const float H = S.Z - Z;
    const float DY = Y - S.Y;
    if (!S.Side)
    {
        // Ceiling light reflected by the slab and surrounding white panels.
        const float D = FMath::Sqrt(DY * DY + FMath::Square(Z + 95.f));
        return .107f * 100.f / D + .023f / (1.f + .000021f * DY * DY);
    }
    const float Into = S.Side * (Y - S.Face);
    const float Above = Z - S.Lip;
    const float Depth = S.Z - S.Lip;
    const float Distance = FMath::Sqrt(DY * DY + Above * Above + 21.f * 21.f);
    const float Side = 1.f - FMath::SmoothStep(28.f, 46.f, Into);
    const float Open = FMath::SmoothStep(-4.f, 5.f, Above) *
                       (1.f - FMath::SmoothStep(Depth - 1.f, Depth + 6.f, Above));
    // Rays that leave their own level must first clear the lip and deck.
    const float Gap = FMath::Max(0.f, -Into);
    const float Clear = FMath::SmoothStep(-5.f, 11.f, Above + .40f * Gap) *
                        FMath::SmoothStep(-3.f, 12.f, H + 1.25f * Gap);
    const float View = Side * FMath::Max(Open, Clear);
    const float Bed = (.18f + .28f * FMath::Max(0.f, Above / Distance)) * 100.f / Distance;
    const float Panel = .090f * 100.f / FMath::Sqrt(DY * DY + H * H + 15.f * 15.f);
    const float Facing = 1.f - FMath::SmoothStep(0.f, 230.f, Gap);
    // Secondary diffuse light after a second reflection in the aisle.
    const float Spill = .067f * Facing / (1.f + FMath::Square((Above - 16.f) * .0075f));
    return (Bed + Panel) * View * Facing + Spill * (1.f - FMath::SmoothStep(0.f, 36.f, Into));
}

// The display shader was calibrated on a continuous row. Use that smooth
// result as the low-sample prior. Raise the return directly below a shelf
// independently of aisle and floor exposure. No driver values enter here.
float Combine(const FFarmStrip& S, float Y, float Z, float Prior, float Measured)
{
    if (Measured <= 0.f) return 0.f;
    // The volume samples isotropic incident irradiance. Match the old
    // receiver response in the open aisle, then bound Monte Carlo contrast.
    constexpr float RackResponse = 7.f, CeilingResponse = 5.f, Contrast = .40f;
    const float Estimate = Measured * (S.Side ? RackResponse : CeilingResponse);
    const float Support = FMath::SmoothStep(0.f, .03f * (Prior + .003f), Estimate);
    const float Relative = (Estimate - Prior) / (.025f + Estimate + Prior);
    float Value = Prior * (1.f + Contrast * Relative) + FMath::Min(.015f, .05f * Estimate);
    if (S.Side)
    {
        // The hanging bank is 4.6 cm below its mount. The lower deck is
        // 12.45 cm below the lip. Blend over a cell on either side.
        constexpr float MountGain = .34f, DeckGain = .40f, BedGain = .20f;
        const float Into = (Y - S.Face) * S.Side;
        const float Near = FMath::SmoothStep(-15.f, 6.f, Into) * (1.f - FMath::SmoothStep(31.f, 48.f, Into));
        auto Band = [Z](float H) { return 1.f - FMath::SmoothStep(3.f, 15.f, FMath::Abs(Z - H)); };
        const float Bed = FMath::SmoothStep(0.f, 9.f, Z - S.Lip) * (1.f - FMath::SmoothStep(18.f, 28.f, Z - S.Lip));
        const float Gain = MountGain * Band(S.Z + 4.6f) + DeckGain * Band(S.Lip - 12.45f) + BedGain * Bed;
        Value += FMath::Min(.55f, Near * Estimate * Gain);
    }
    // At the slab only the upper hemisphere is visible. Compensate the
    // isotropic receiver near the ground.
    constexpr float GroundGain = .14f;
    return Support * Value * (1.f + GroundGain * (1.f - FMath::SmoothStep(10.f, 24.f, Z)));
}

void Insert(uint32* Cell, int32 Group, float Weight)
{
    if (Weight < .00001f) return;
    constexpr int32 Last = FFarmTransfer::Inputs - 1;
    const uint32 Half = FFloat16(Weight).Encoded;
    if (Half <= (Cell[Last] >> 16)) return;
    int32 At = Last;
    while (At && Half > (Cell[At-1] >> 16))
    {
        Cell[At] = Cell[At-1];
        --At;
    }
    Cell[At] = (Half << 16) | uint32(Group);
}

// Merge by group in a fixed order; equal half values keep the earlier
// circuit. This also leaves all zero entries contiguous for FarmTransferCS.
void MergeSlice(const FFarmTransfer& Grid, int32 Group, const FField& Field, TArray<uint32>& Out, int32 IZ)
{
    const auto& S = Grid.Strips[Group];
    const int32 K = IZ - Field.Start.Z;
    if (K < 0 || K >= Field.Size.Z) return;
    int32 J = K * Field.Size.X * Field.Size.Y;
    const float Z = Grid.Origin.Z + IZ * Grid.Step.Z;
    for (int32 I = 0; I < Field.Size.Y; ++I)
    {
        const int32 IY = I + Field.Start.Y;
        const float Y = Grid.Origin.Y + IY * Grid.Step.Y;
        const float Profile = .5f * Transfer(S, Y, Z);
        const float Inv = FMath::InvSqrt(FMath::Square(Y - S.Y) +
            FMath::Square(Z - (S.Side ? S.Lip + 17.f : 95.f)) + 31.f * 31.f);
        const int32 Row = (IZ * Grid.Size.Y + IY) * Grid.Size.X + Field.Start.X;
        for (int32 X = 0; X < Field.Size.X; ++X, ++J)
        {
            if (Field.Energy[J] <= 0) continue;
            const float P = Grid.Origin.X + (X + Field.Start.X) * Grid.Step.X;
            const float A = (P - S.MinX) * Inv;
            const float B = (S.MaxX - P) * Inv;
            const float Prior = Profile * (A * FMath::InvSqrt(1.f + A*A) + B * FMath::InvSqrt(1.f + B*B));
            const float Weight = Combine(S, Y, Z, Prior, Field.Energy[J]);
            Insert(&Out[(Row + X) * FFarmTransfer::Inputs], Group, Weight);
        }
    }
}

bool Solve(FScene& Scene, FFarmTransfer& Grid, const FFarmMap* Map, FCancel Cancelled, FProgress Progress)
{
    if (!Scene.Build(Grid, Map, Cancelled)) return false;
    Progress(.25f);
    if (Cancelled()) return false;
    TArray<uint32> Result;
    const int32 Cells = Grid.Size.X * Grid.Size.Y * Grid.Size.Z;
    Result.SetNumZeroed(Cells * FFarmTransfer::Inputs);
    // Two float buffers per worker. Even fully overlapping grids use at
    // most 128 MiB of scratch over the caller's supported grid sizes.
    constexpr int32 MaxBatch = 12;
    const int32 Batch = FMath::Clamp((16 * 1024 * 1024) / Cells, 1, MaxBatch);
    FCriticalSection Gate;
    for (int32 Begin = 0; Begin < Grid.Strips.Num(); Begin += Batch)
    {
        if (Cancelled()) return false;
        const int32 Count = FMath::Min(Batch, Grid.Strips.Num() - Begin);
        FField Fields[MaxBatch];
        bool Ready[MaxBatch]{};
        ParallelFor(Count, [&](int32 I)
        {
            auto Stop = [&]{ FScopeLock Lock(&Gate); return Cancelled(); };
            Ready[I] = Scatter(Scene, Grid, Begin + I, Fields[I], Stop);
        }, EParallelForFlags::BackgroundPriority);
        for (int32 I = 0; I < Count; ++I) if (!Ready[I]) return false;
        if (Cancelled()) return false;
        ParallelFor(Grid.Size.Z, [&](int32 Z)
        {
            for (int32 I = 0; I < Count; ++I) MergeSlice(Grid, Begin + I, Fields[I], Result, Z);
        }, EParallelForFlags::BackgroundPriority);
        if (Cancelled()) return false;
        Progress(.25f + .75f * (Begin + Count) / Grid.Strips.Num());
    }
    if (Cancelled()) return false;
    Grid.Weights = MoveTemp(Result);
    return true;
}
} // namespace FarmTransport

bool FFarmTransport::Build(FFarmTransfer& Grid, const FString& Root, const FFarmMap* Map,
                           TFunctionRef<bool()> Cancelled, TFunctionRef<void(float)> Progress, FString& Error)
{
    FarmTransport::FScene Scene;
    if (!FarmTransport::Load(Scene, Root, Map, Cancelled, Progress, Error))
    {
        if (Cancelled()) Error.Reset();
        else if (Error.IsEmpty()) Error = TEXT("静态光照的场景部件无效");
        return false;
    }
    if (FarmTransport::Solve(Scene, Grid, Map, Cancelled, Progress)) return true;
    if (!Cancelled()) Error = TEXT("无法计算场景的静态间接光");
    return false;
}

#if defined(_MSC_VER)
#pragma float_control(pop)
#endif
