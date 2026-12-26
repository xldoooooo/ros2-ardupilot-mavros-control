// World-space prints for the local viewer. The independent configured_tags table
// only affects the simulator's estimator and must never draw a second set of tags.
#include "FarmMarkings.h"
#include "FarmMap.h"
#include "FarmMesh.h"
#include "FarmMode.h"
#include "FarmSitePlan.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/Texture2D.h"
#include "GameFramework/Actor.h"
#include "ImageCore.h"
#include "ImageUtils.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Misc/Crc.h"
#include "Misc/FileHelper.h"
#include "ProceduralMeshComponent.h"
#include <bit>
#include <cmath>

// This is also used by the editor on incomplete drafts. Do not depend on cached
// aisle extents or re-number a target when an inspection level is disabled.
TArray<FFarmMapTarget> FFarmMap::Plates() const
{
    TArray<FFarmMapTarget> Result;
    int32 PhysicalId = 0;
    auto Round8 = [](double X) { return std::nearbyint(X * 1.e8) / 1.e8; };
    TMap<int32, const FFarmMapTarget*> Changes;
    for (const auto& T : Targets) Changes.Add(T.Id, &T);
    for (const auto& A : Aisles)
    {
        const int32 NI = RackIndex(A.NorthRack), SI = RackIndex(A.SouthRack);
        if (NI == INDEX_NONE || SI == INDEX_NONE || NI == SI) continue;
        const auto& N = Racks[NI];
        const auto& S = Racks[SI];
        if (N.Bays < 1 || S.Bays < 1 || N.BayLength <= 0 || S.BayLength <= 0) continue;
        // Physical IDs come from the south rack even when the mission flies
        // the aisles in reverse or only uses a subset of levels.
        const int32 Stations = S.Bays > 1 ? 2 : 1;
        for (int32 L = 0; L < FMath::Max(N.Levels, S.Levels); ++L)
        {
            if (L >= N.Levels || L >= S.Levels || (!RouteLevels.IsEmpty() && !RouteLevels.Contains(L + 1)))
            {
                PhysicalId += 2 * Stations;
                continue;
            }
            const double NorthLip = N.FirstLip + L * N.Pitch, SouthLip = S.FirstLip + L * S.Pitch;
            const double NorthHeight = N.CropHeight > 0 ? N.CropHeight : CropHeight;
            const double SouthHeight = S.CropHeight > 0 ? S.CropHeight : CropHeight;
            const double Floor = Round8(FMath::Max(NorthLip, SouthLip));
            const double Ceiling = Round8(FMath::Min(NorthLip + NorthHeight, SouthLip + SouthHeight));
            const double StationZ = Floor <= Ceiling ? FMath::Min(Floor + .225, Ceiling) : .5 * (Floor + Ceiling);
            for (int32 I = 0; I < Stations; ++I)
            {
                auto Place = [&](const FFarmMapRack& R, bool IsNorth, double Lip, double HeightM)
                {
                    const double X = S.X + (I ? S.Bays - .5 : .5) * S.BayLength;
                    const double Side = IsNorth ? -1. : 1.;
                    const double Y = Round8(R.Y + Side * (R.Depth * .5 + Reach(R.Id) + .012));
                    const double Z = Round8(FMath::Clamp(StationZ, Round8(Lip), Round8(Lip + HeightM)));
                    auto& T = Result.AddDefaulted_GetRef();
                    T.Id = ++PhysicalId;
                    T.Level = L + 1;
                    T.Aisle = A.Id;
                    T.Side = IsNorth ? TEXT("north") : TEXT("south");
                    T.Centre = FVector(X, Y, Z);
                    if (const auto* O = Changes.FindRef(T.Id))
                    {
                        if (O->bCentre) T.Centre = O->Centre;
                        if (O->bSize) T.Size = O->Size;
                        T.bCentre = O->bCentre;
                        T.bSize = O->bSize;
                    }
                };
                Place(N, true, NorthLip, NorthHeight);
                Place(S, false, SouthLip, SouthHeight);
            }
        }
    }
    return Result;
}

namespace FarmPrint
{
constexpr int32 TagCount = 587;
constexpr int32 SheetWidth = 10 * 384, SheetHeight = 4 * 320;

// Keep survey positions in metres until the UE mesh boundary.
FVector World(const FVector& Point)
{
    return 100 * FVector(Point.X, -Point.Y, Point.Z);
}

void PrintVertex(FProcMeshSection& Section, FVector P, FVector Normal, FVector2D UV)
{
    auto& V = Section.ProcVertexBuffer.AddDefaulted_GetRef();
    V.Position = World(P);
    V.Normal = FVector(Normal.X, -Normal.Y, Normal.Z);
    V.Tangent = FProcMeshTangent(FMath::Abs(V.Normal.X) < .95 ? FVector::ForwardVector : FVector::RightVector, false);
    V.UV0 = UV;
    V.UV3.Y = 6; // PRINT, shared with export._layers
    V.Color = FColor::White;
    Section.SectionLocalBox += V.Position;
}

void Quad(FProcMeshSection& Section, FVector A, FVector B, FVector C, FVector D, FVector Normal,
          FVector2D Min = {0, 0}, FVector2D Max = {1, 1})
{
    const uint32 Base = Section.ProcVertexBuffer.Num();
    PrintVertex(Section, A, Normal, Min);
    PrintVertex(Section, B, Normal, {Max.X, Min.Y});
    PrintVertex(Section, C, Normal, Max);
    PrintVertex(Section, D, Normal, {Min.X, Max.Y});
    // The ENU-to-UE reflection flips the original outward winding.
    if ((((B - A) ^ (C - A)) | Normal) > 0)
        Section.ProcIndexBuffer.Append({Base, Base+1, Base+2, Base, Base+2, Base+3});
    else
        Section.ProcIndexBuffer.Append({Base, Base+2, Base+1, Base, Base+3, Base+2});
}

UTexture2D* PrintTexture(FImage& Image, int32 Levels)
{
    Image.ChangeFormat(ERawImageFormat::BGRA8, EGammaSpace::sRGB);
    auto* Texture = UTexture2D::CreateTransient(Image.SizeX, Image.SizeY, PF_B8G8R8A8, NAME_None, Image.RawData);
    if (!Texture) return nullptr;
    Texture->SRGB = true;
    Texture->AddressX = Texture->AddressY = TA_Clamp;
    Texture->Filter = TF_Trilinear;
    for (int32 I = 1; I < Levels && Image.SizeX > 1 && Image.SizeY > 1; ++I)
    {
        FImageCore::ResizeImageInPlace(Image, Image.SizeX / 2, Image.SizeY / 2);
        auto* Mip = new FTexture2DMipMap();
        Mip->SizeX = Image.SizeX;
        Mip->SizeY = Image.SizeY;
        Mip->SizeZ = 1;
        Mip->BulkData.Lock(LOCK_READ_WRITE);
        FMemory::Memcpy(Mip->BulkData.Realloc(Image.RawData.Num()), Image.RawData.GetData(), Image.RawData.Num());
        Mip->BulkData.Unlock();
        Texture->GetPlatformData()->Mips.Add(Mip);
    }
    Texture->UpdateResource();
    return Texture;
}

struct FCover
{
    FVector2D P[3];
    FBox2D Bounds{ForceInit};

    FCover(FVector2D A, FVector2D B, FVector2D C) : P{A, B, C}
    {
        if (((B - A) ^ (C - A)) < 0) Swap(P[1], P[2]);
        for (auto Point : P) Bounds += Point;
    }
};

struct FPrintBatch
{
    static constexpr int32 MaxClipPieces = 4096;
    AActor& Owner;
    UMaterialInterface* Base;
    int32 Triangles = 0;
    int32 Surfaces = 0;
    int32 PeakClipPieces = 0;
    int64 Texels = 0;
    TArray<FCover> Covers = {};

    bool Surface(const FProcMeshSection& Section, FImage& Image, int32 Mips, uint8 Roughness, bool bShadow)
    {
        if (Section.ProcIndexBuffer.IsEmpty()) return true;
        Texels += int64(Image.SizeX) * Image.SizeY;
        UTexture2D* Atlas = PrintTexture(Image, Mips);
        if (!Atlas) return false;
        auto* Material = UMaterialInstanceDynamic::Create(Base, &Owner);
        if (!Material) return false;
        Material->SetTextureParameterValue(TEXT("Atlas"), Atlas);
        Material->SetScalarParameterValue(TEXT("Roughness"), Roughness / 255.f);
        auto* Mesh = BuildFarmMesh({&Section}, Material);
        if (!Mesh) return false;
        auto* Component = NewObject<UStaticMeshComponent>(&Owner);
        Component->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Component->SetMobility(EComponentMobility::Static);
        Component->SetStaticMesh(Mesh);
        Component->SetCastShadow(bShadow);
        Component->RegisterComponent();
        ++Surfaces;
        Triangles += Section.ProcIndexBuffer.Num() / 3;
        return true;
    }
};

bool ReadDictionary(const FString& File, TArray<uint8>& Cells, FImage* Plates)
{
    constexpr int32 Offset = 8 + TagCount * 8;
    TArray<uint8> Data;
    Cells.Reset();
    if (!FFileHelper::LoadFileToArray(Data, *File) || Data.Num() <= Offset + 4 ||
        FMemory::Memcmp(Data.GetData(), "FARMMK1", 8) != 0) return false;
    uint32 Check;
    FMemory::Memcpy(&Check, Data.GetData() + Data.Num() - 4, 4);
    if (FCrc::MemCrc32(Data.GetData(), Data.Num() - 4) != Check) return false;
    if (Plates && (!FImageUtils::DecompressImage(Data.GetData() + Offset, Data.Num() - Offset - 4, *Plates) ||
                   Plates->SizeX != SheetWidth || Plates->SizeY != SheetHeight)) return false;
    Cells.Append(Data.GetData() + 8, TagCount * 8);
    return true;
}

void Box(FProcMeshSection& Frame, const FVector& Centre, const FVector& Size, int32 PrintedSide = 0)
{
    for (int32 Axis = 0; Axis < 3; ++Axis)
    for (int32 Sign : {-1, 1})
    {
        if (Axis == 1 && Sign == PrintedSide) continue;
        FVector N(0), U(0), V(0);
        N[Axis] = Sign;
        U[(Axis+1)%3] = .5 * Size[(Axis+1)%3];
        V[(Axis+2)%3] = .5 * Size[(Axis+2)%3];
        const FVector Middle = Centre + N * (.5 * Size[Axis]);
        Quad(Frame, Middle-U-V, Middle+U-V, Middle+U+V, Middle-U+V, N);
    }
}

bool DisplayPlates(FPrintBatch& Batch, const FFarmMap& Map, FImage& Atlas)
{
    FProcMeshSection Faces, Frames;
    // Each printed glyph comes from _plate, with the original print's bearings
    // and anti-aliased edges. Only the bottom progress strip uses the last digit.
    static constexpr int32 Cuts[][6] = {
        {0,170,350}, {0,127,213,350}, {0,107,172,237,350}, {0,94,146,198,250,350}};
    for (const auto& T : Map.Derived)
    {
        const int32 I = Map.AisleIndex(T.Aisle);
        if (I == INDEX_NONE || T.Id < 1 || T.Id > 99999 || T.Size.GetMin() <= 0) return false;
        const bool North = T.Side == TEXT("north");
        const auto& A = Map.Aisles[I];
        const int32 RackIndex = Map.RackIndex(North ? A.NorthRack : A.SouthRack);
        if (RackIndex == INDEX_NONE) return false;
        const auto& Rack = Map.Racks[RackIndex];
        const int32 NormalY = North ? -1 : 1;
        const FVector Normal(0, NormalY, 0);
        const FVector Front = T.Centre + Normal * (.5 * T.Size.Y);
        const FString Digits = FString::Printf(TEXT("%02d"), T.Id);
        const int32 Row = Digits.Len() - 2;
        auto Point = [&](int32 X, int32 Y)
        {
            return Front + FVector(-NormalY * (X / 350. - .5) * T.Size.X, 0, (.5 - Y / 300.) * T.Size.Z);
        };
        auto Strip = [&](int32 X0, int32 Y0, int32 X1, int32 Y1, int32 Digit)
        {
            const double U = 384 * Digit + 17, V = 320 * Row + 10;
            Quad(Faces, Point(X0,Y0), Point(X1,Y0), Point(X1,Y1), Point(X0,Y1), Normal,
                 {(U + X0) / SheetWidth, (V + Y0) / SheetHeight},
                 {(U + X1) / SheetWidth, (V + Y1) / SheetHeight});
        };
        for (int32 J = 0; J < Digits.Len(); ++J)
            Strip(Cuts[Row][J], 0, Cuts[Row][J+1], 249, Digits[J] - '0');
        Strip(0, 249, 350, 300, T.Id % 10);
        // Match the tray bracket but keep it behind the forward-facing printed plane.
        Box(Frames, T.Centre, T.Size, NormalY);
        const double Shelf = Rack.FirstLip + (T.Level - 1) * Rack.Pitch - .055;
        const double Stem = T.Centre.Y - NormalY * (.5 * T.Size.Y + .0035);
        const double Support = Rack.Y + NormalY * (.5 * Rack.Depth - .08);
        Box(Frames, {T.Centre.X, Stem, .5 * (T.Centre.Z + Shelf)},
            {.011, .007, FMath::Abs(T.Centre.Z - Shelf) + .006});
        Box(Frames, {T.Centre.X, .5 * (Stem + Support), Shelf},
            {.011, FMath::Abs(Stem - Support) + .007, .006});
    }
    FImage Grey(1, 1, ERawImageFormat::BGRA8, EGammaSpace::sRGB);
    Grey.AsBGRA8()[0] = FColor(81, 94, 105);
    return Batch.Surface(Faces, Atlas, 5, 156, true) && Batch.Surface(Frames, Grey, 1, 130, true);
}

// Match default_rng([seed, tile]) without embedding Python in the viewer. The
// SeedSequence mixing parameters and PCG64 multiplier follow the NumPy 1.26
// specifications in numpy/random/{bit_generator.pyx,src/pcg64/pcg64.h}.
class FPrintNoise
{
    uint64 High, Low, AddHigh, AddLow;
    uint32 Spare = 0;
    bool bSpare = false;

    void Step()
    {
        // Portable upper half of a 64-bit product, including Windows x64.
        constexpr uint64 A = 0x2360ed051fc65da4ull, B = 0x4385df649fccf645ull;
        const uint64 X = Low >> 32, Y = uint32(Low), U = B >> 32, V = B & 0xffffffffu;
        const uint64 Across = X * V + ((Y * V) >> 32);
        const uint64 Upper = X * U + (Across >> 32) + ((Y * U + uint32(Across)) >> 32);
        High = A * Low + B * High + Upper + AddHigh;
        Low = B * Low + AddLow;
        High += Low < AddLow;
    }

public:
    FPrintNoise(uint32 Seed, uint32 Tile)
    {
        uint32 Pool[4] = {Seed, Tile, 0, 0}, Salt = 0x43b0d7e5u;
        auto Scramble = [&](uint32 Word, uint32 Factor)
        {
            Word ^= Salt;
            Salt *= Factor;
            Word *= Salt;
            return Word ^ (Word >> 16);
        };
        for (uint32& Word : Pool) Word = Scramble(Word, 0x931e8875u);
        for (int32 I = 0; I < 4; ++I)
        for (int32 J = 0; J < 4; ++J)
        {
            if (I == J) continue;
            const uint32 Word = Pool[J] * 0xca01f9ddu - Scramble(Pool[I], 0x931e8875u) * 0x4973f715u;
            Pool[J] = Word ^ (Word >> 16);
        }
        Salt = 0x8b51f9ddu;
        uint64 Words[4] = {};
        for (int32 I = 0; I < 8; ++I)
            Words[I / 2] |= uint64(Scramble(Pool[I % 4], 0x58f38dedu)) << (32 * (I % 2));
        AddHigh = (Words[2] << 1) | (Words[3] >> 63);
        AddLow = (Words[3] << 1) | 1;
        Low = Words[1] + AddLow;
        High = Words[0] + AddHigh + (Low < AddLow);
        Step();
    }

    float Unit()
    {
        bSpare = !bSpare;
        if (!bSpare) return float(Spare >> 8) / 16777216.f;
        Step();
        const uint64 Pair = std::rotr(High ^ Low, int(High >> 58));
        Spare = uint32(Pair >> 32);
        return float(uint32(Pair) >> 8) / 16777216.f;
    }
};

// defects._regions clips in directed arclength. On a return pass both local
// axes reverse. A repeated traverse of the same physical tape is drawn once.
struct FRegion
{
    const FFarmMapDefect* Item;
    FVector2D Min, Max;
};

void Regions(TArray<FRegion>& Out, const TArray<FFarmMapDefect>& Defects, double Start, double Stop,
             bool bDeduplicate)
{
    const bool Reverse = Start > Stop;
    if (Reverse) Swap(Start, Stop);
    for (const auto& D : Defects)
    {
        const double Left = FMath::Max(Start, D.Min.X), Right = FMath::Min(Stop, D.Max.X);
        if (D.Strength <= 0 || Left >= Right) continue;
        const double A = (Left - Start) / (Stop - Start), B = (Right - Start) / (Stop - Start);
        const FVector2D Lo = Reverse ? FVector2D(1 - B, 1 - D.Max.Y) : FVector2D(A, D.Min.Y);
        const FVector2D Hi = Reverse ? FVector2D(1 - A, 1 - D.Min.Y) : FVector2D(B, D.Max.Y);
        if (bDeduplicate && Out.ContainsByPredicate([&](const FRegion& R)
        {
            return R.Item == &D && R.Min == Lo && R.Max == Hi;
        })) continue;
        Out.Add({&D, Lo, Hi});
    }
}

// cv2.resize with linear filtering. Coordinates are pixel centres and samples
// outside the first or last centre are extended using the closest texel.
struct FLinearSample
{
    int32 I, J;
    float T;

    FLinearSample(int32 X, int32 Src, int32 Dst)
    {
        const double Pos = FMath::Clamp((X + .5) * (double(Src) / Dst) - .5, 0., double(Src - 1));
        I = int32(Pos);
        J = FMath::Min(I + 1, Src - 1);
        T = float(Pos - I);
    }

    float Blend(float A, float B) const { return std::fma(B - A, T, A); }
    float Read(const float* Row) const { return Blend(Row[I], Row[J]); }
};

// Match defects._surface. NumPy generates a new noise field for each clipped
// integer ROI, so even a one-cell change in a rectangle changes its whole field.
// The default OpenCV plate uses white paper. A chipped line instead reveals
// the actual concrete, unless a later layer also covers the missing paint.
template<typename FSampleSlab>
bool Distress(FColor* Pixels, int32 Stride, int32 Height, const TArray<FRegion>& Parts, int32 Margin,
              int32 Tile, FSampleSlab SampleSlab)
{
    const int32 W = Stride - 2 * Margin, H = Height - 2 * Margin;
    for (const auto& R : Parts)
    {
        const int32 Left = int32(std::ceil(R.Min.X * W - .5)), Top = int32(std::ceil(R.Min.Y * H - .5));
        const int32 Width = int32(std::ceil(R.Max.X * W - .5)) - Left;
        const int32 Rows = int32(std::ceil(R.Max.Y * H - .5)) - Top;
        if (Width <= 0 || Rows <= 0) continue;
        if (Left < 0 || Top < 0 || Left + Width > W || Top + Rows > H) return false;

        const auto& D = *R.Item;
        const bool Wear = D.Kind == TEXT("wear");
        const bool Dust = D.Kind == TEXT("dust");
        const FColor Layer = Dust ? FColor(176,165,148) : FColor(219,214,207);
        const int32 Spacing = Dust ? 17 : 6;
        const int32 NX = Width / Spacing + 2, NY = Rows / Spacing + 2;
        FPrintNoise Generator(D.Seed, Tile);
        TArray<float> Coarse;
        TArray<FLinearSample> Columns;
        if (Wear || Dust)
        {
            Coarse.SetNumUninitialized(NX * NY);
            for (float& V : Coarse) V = Generator.Unit();
            Columns.Reserve(Width);
            for (int32 X = 0; X < Width; ++X) Columns.Emplace(X, NX, Width);
        }
        for (int32 Y = 0; Y < Rows; ++Y)
        {
            const FLinearSample Row(Y, NY, Rows);
            FColor* Target = Pixels + (Y + Top + Margin) * Stride + Left + Margin;
            for (int32 X = 0; X < Width; ++X)
            {
                FColor& Pixel = Target[X];
                float Amount = float(D.Strength);
                if (Wear || Dust)
                {
                    const float A = Columns[X].Read(Coarse.GetData() + Row.I * NX);
                    const float B = Columns[X].Read(Coarse.GetData() + Row.J * NX);
                    const float Noise = .8f * Row.Blend(A, B) + .2f * Generator.Unit();
                    if (Wear)
                    {
                        if (Noise < Amount)
                        {
                            if (Margin) Pixel = FColor::White;
                            else Pixel.A = 0;
                        }
                        continue;
                    }
                    Amount *= .65f + .35f * Noise;
                }
                if (!Pixel.A && Amount < 1.f)
                {
                    Pixel = SampleSlab((Left + X + .5) / W, (Top + Y + .5) / H);
                    if (!Pixel.A) return false;
                }
                // np.rint uses round-to-even. The image product is float32,
                // while multiplying the BGR tuple promotes its term to float64.
                auto Mix = [Amount](uint8 A, uint8 B)
                {
                    return uint8(std::nearbyint(A * (1.f - Amount) + double(B) * Amount));
                };
                Pixel = FColor(Mix(Pixel.R, Layer.R), Mix(Pixel.G, Layer.G), Mix(Pixel.B, Layer.B));
            }
        }
    }
    return true;
}

bool PaintTag(const FFarmMapTag& Tag, const TArray<uint8>& Cells, FColor* Pixels)
{
    if (Tag.Id < 0 || Tag.Id >= TagCount || Cells.Num() != 8 * TagCount) return false;
    for (int32 Y = 0; Y < 320; ++Y)
    for (int32 X = 0; X < 320; ++X)
    {
        const bool Margin = X < 32 || Y < 32 || X >= 288 || Y >= 288;
        const bool White = Margin || (Cells[8 * Tag.Id + (Y / 32 - 1)] & (128 >> (X / 32 - 1)));
        Pixels[Y * 320 + X] = White ? FColor::White : FColor::Black;
    }
    TArray<FRegion> Parts;
    Regions(Parts, Tag.Defects, 0., 1., false);
    return Distress(Pixels, 320, 320, Parts, 32, 0, [](double, double) { return FColor::White; });
}

// A masked ink layer exposes real floor pixels without extra triangles per chip.
struct FStrip
{
    FVector2D TL, TR, BR, BL;

    FVector2D At(double U, double V) const
    {
        return (1 - V) * (TL + U * (TR - TL)) + V * (BL + U * (BR - BL));
    }

    FStrip Cut(double A, double B) const { return {At(A,0), At(B,0), At(B,1), At(A,1)}; }
};

// Only a partially translucent coating over already missing tape needs the
// local concrete colour. All other worn areas use the real slab directly.
struct FSlab
{
    const FFarmMap& Map;
    const FString& Root;
    FImage Image;

    FColor Sample(const FVector2D& WorldXY)
    {
        if (!Image.SizeX)
        {
            if (!FImageUtils::LoadImage(*(Root / TEXT("site/slab-fine.png")), Image) ||
                Image.SizeX != 3072 || Image.SizeY != 1280) return FColor::Transparent;
            Image.ChangeFormat(ERawImageFormat::BGRA8, EGammaSpace::sRGB);
        }
        // site_art._floors uses a 16-pixel gutter and stretches the last tile
        // over the remainder of a row. Sample the very same texel centres.
        int32 IX, IY;
        auto Local = [](double Pos, double Start, double End, double Tile, int32& Index)
        {
            Index = FMath::Max(0, FMath::Min(int32((Pos - Start) / Tile),
                                              FMath::CeilToInt((End - Start - 1.e-6) / Tile) - 1));
            const double Origin = Start + Index * Tile;
            return FMath::Clamp((Pos - Origin) / FMath::Min(Tile, End - Origin), 0., 1.);
        };
        const double U = Local(WorldXY.X, Map.West, Map.East, 2.8, IX);
        const double V = Local(WorldXY.Y, Map.South, Map.North, 1.70, IY);
        const int32 Col = FarmFloorVariant(Map.Seed, IX, IY);
        const int32 Row = Map.Farm == TEXT("jiande") ? 1 : 0;
        const double X = 1024 * Col + 16 + 991 * U, Y = 640 * Row + 16 + 607 * (1 - V);
        const FColor* Row0 = Image.AsBGRA8().GetData() + int32(Y) * Image.SizeX + int32(X);
        const FColor* Row1 = Row0 + Image.SizeX;
        auto Channel = [&](uint8 FColor::*C)
        {
            const double A = FMath::Lerp(double(Row0[0].*C), double(Row0[1].*C), X - int32(X));
            const double B = FMath::Lerp(double(Row1[0].*C), double(Row1[1].*C), X - int32(X));
            return uint8(std::nearbyint(FMath::Lerp(A, B, Y - int32(Y))));
        };
        return FColor(Channel(&FColor::R), Channel(&FColor::G), Channel(&FColor::B));
    }
};

// Labels and tape are both surveyed at z=0. Cut covered parts out of the
// lower layer in XY to avoid coincident depth values or a camera-dependent
// offset. Split each original triangle separately to preserve its UV mapping.
struct FCorner
{
    FVector2D XY, UV;
};
using FPolygon = TArray<FCorner, TInlineAllocator<8>>;

void Exclude(FPolygon Poly, const FCover& Cover, TArray<FPolygon>& Outside)
{
    for (int32 I = 0; I < 3 && Poly.Num() >= 3; ++I)
    {
        const auto A = Cover.P[I], Edge = Cover.P[(I + 1) % 3] - A;
        auto Score = [&](const FCorner& Point)
        {
            const double D = Edge ^ (Point.XY - A);
            return FMath::Abs(D) < 1.e-13 ? 0. : D;
        };
        FPolygon Inner, Outer;
        FCorner Previous = Poly.Last();
        double D0 = Score(Previous);
        for (const auto& Point : Poly)
        {
            const double D1 = Score(Point);
            if (D0 * D1 < 0)
            {
                const double U = D0 / (D0 - D1);
                const FCorner Cut{FMath::Lerp(Previous.XY, Point.XY, U), FMath::Lerp(Previous.UV, Point.UV, U)};
                Inner.Add(Cut);
                Outer.Add(Cut);
            }
            if (D1 >= 0) Inner.Add(Point);
            if (D1 <= 0) Outer.Add(Point);
            Previous = Point;
            D0 = D1;
        }
        if (Outer.Num() >= 3) Outside.Add(MoveTemp(Outer));
        Poly = MoveTemp(Inner);
    }
}

bool AddGroundFace(FPrintBatch& Batch, FProcMeshSection& Mesh, FCorner A, FCorner B, FCorner C)
{
    const FCover Footprint(A.XY, B.XY, C.XY);
    if (FMath::Abs((B.XY - A.XY) ^ (C.XY - A.XY)) < 1.e-13) return true;
    TArray<FPolygon> Visible{{A, B, C}}, Next;
    for (const auto& Higher : Batch.Covers)
    {
        if (!Footprint.Bounds.Intersect(Higher.Bounds)) continue;
        Next.Reset();
        for (auto& Poly : Visible) Exclude(MoveTemp(Poly), Higher, Next);
        if (Next.IsEmpty()) return true;
        if (Next.Num() > FPrintBatch::MaxClipPieces)
        {
            UE_LOG(LogFarm, Warning, TEXT("Print exceeded %d pieces on one triangle"), FPrintBatch::MaxClipPieces);
            return false;
        }
        Swap(Visible, Next);
        Batch.PeakClipPieces = FMath::Max(Batch.PeakClipPieces, Visible.Num());
    }
    Batch.Covers.Add(Footprint);
    for (const auto& Poly : Visible)
    {
        const uint32 Start = Mesh.ProcVertexBuffer.Num();
        for (const auto& P : Poly) PrintVertex(Mesh, FVector(P.XY, 0.), FVector::UpVector, P.UV);
        for (int32 I = 2; I < Poly.Num(); ++I)
        {
            const double Area = (Poly[I-1].XY - Poly[0].XY) ^ (Poly[I].XY - Poly[0].XY);
            if (FMath::Abs(Area) < 1.e-13) continue;
            const uint32 End = Start + I;
            Mesh.ProcIndexBuffer.Append({Start, Area > 0 ? End - 1 : End, Area > 0 ? End : End - 1});
        }
    }
    return true;
}

bool GroundPrint(FPrintBatch& Batch, FImage& Image, const TArray<FStrip>& Sections, uint8 Finish)
{
    FProcMeshSection Mesh;
    for (const auto& S : Sections)
    {
        const FCorner A{S.TL, {0, 0}}, B{S.TR, {1, 0}}, C{S.BR, {1, 1}}, D{S.BL, {0, 1}};
        if (!AddGroundFace(Batch, Mesh, A, B, C) || !AddGroundFace(Batch, Mesh, A, C, D)) return false;
    }
    return Batch.Surface(Mesh, Image, 9, Finish, false);
}

bool DisplayTag(FPrintBatch& Batch, const FFarmMapTag& Tag, const FVector2D& Centre,
                const TArray<uint8>& Dictionary)
{
    if (Tag.Surface != TEXT("floor") || Tag.Size <= 0) return false;
    FImage Paper(320, 320, ERawImageFormat::BGRA8, EGammaSpace::sRGB);
    if (!PaintTag(Tag, Dictionary, Paper.AsBGRA8().GetData())) return false;
    auto Corner = [&](int32 I) { return Centre + 1.25 * (Tag.Corner(I) - Tag.Centre); };
    return GroundPrint(Batch, Paper, {{Corner(0), Corner(1), Corner(2), Corner(3)}}, 145);
}

struct FSpan
{
    FStrip Sheet;
    double Metres;
    TArray<FVector2D> Intervals;
};

bool TapeSpans(const TArray<FVector2D>& Points, double Width, TArray<FSpan>& Spans)
{
    const int32 Count = Points.Num() - 1;
    if (Count < 1 || Width <= 0) return false;
    TArray<FVector2D> Normals;
    TArray<double> Lengths, Distances{0.};
    for (int32 I = 0; I < Count; ++I)
    {
        const FVector2D Delta = Points[I + 1] - Points[I];
        const double Step = Delta.Size();
        if (Step <= 0) return false;
        Normals.Add(FVector2D(-Delta.Y, Delta.X) / Step);
        Lengths.Add(Step);
        Distances.Add(Distances.Last() + Step);
    }
    TMap<TPair<FVector2D, FVector2D>, int32> Members;
    for (int32 I = 0; I < Count; ++I)
    {
        const FVector2D A = Points[I], B = Points[I + 1];
        const double U = Distances[I] / Distances.Last(), V = Distances[I + 1] / Distances.Last();
        if (const int32* Back = Members.Find({B, A}))
        {
            Spans[*Back].Intervals.Add({V, U});
            continue;
        }
        if (const int32* Earlier = Members.Find({A, B}))
        {
            Spans[*Earlier].Intervals.Add({U, V});
            continue;
        }
        const FVector2D N = Normals[I];
        auto Join = [&](int32 Other)
        {
            if (!Normals.IsValidIndex(Other) || (N | Normals[Other]) < -.5) return N;
            const FVector2D M = .5 * (N + Normals[Other]);
            return M / FMath::Max(.25, M.SizeSquared());
        };
        const FVector2D From = Join(I - 1) * (.5 * Width);
        const FVector2D To = Join(I + 1) * (.5 * Width);
        Members.Add({A, B}, Spans.Num());
        Spans.Add({{A + From, B + To, B - To, A - From}, Lengths[I], {{U,V}}});
    }
    return true;
}

template<typename FVisit>
bool TapeTiles(const FFarmMapLine& Line, const TArray<FVector2D>& Points, FVisit Visit)
{
    TArray<FSpan> Spans;
    if (!TapeSpans(Points, Line.Width, Spans)) return false;
    const bool Active = Line.Defects.ContainsByPredicate([](const auto& D) { return D.Strength > 0; });
    const int32 Rows = FMath::Clamp(FMath::CeilToInt(Line.Width * 1600.), 2, 8192);
    int32 Tile = 0;
    for (const auto& Span : Spans)
    {
        // defects.tape_patches partitions each edge into equal pieces. Tile IDs
        // advance even for unaffected pieces to keep the other seeds invariant.
        const int32 Count = Active ? FMath::CeilToInt(Span.Metres * 1600. / 8192.) : 1;
        if (Count <= 0) return false;
        const int32 Cols = Active ? FMath::Max(2, FMath::CeilToInt(Span.Metres * 1600. / Count)) : 2;
        for (int32 J = 0; J < Count; ++J, ++Tile)
        {
            const FStrip Strip = Span.Sheet.Cut(double(J) / Count, double(J + 1) / Count);
            TArray<FRegion> Parts;
            for (const auto& UV : Span.Intervals)
            {
                const double Start = UV.X + (UV.Y - UV.X) * J / Count;
                const double Stop = UV.X + (UV.Y - UV.X) * (J + 1) / Count;
                Regions(Parts, Line.Defects, Start, Stop, Span.Intervals.Num() > 1);
            }
            const bool Solid = Parts.IsEmpty();
            if (!Visit(Strip, Solid ? 2 : Cols, Solid ? 2 : Rows, MoveTemp(Parts), Tile)) return false;
        }
    }
    return true;
}

bool DisplayLine(FPrintBatch& Batch, const FFarmMapLine& Line, FSlab& Slab)
{
    const FFarmMap& Map = Slab.Map;
    const auto Points = Line.Path(Map.Anchor(Line.Anchor));
    const uint8 Finish = Line.Material == TEXT("paint") ? 192 : 145;
    // Map the texture tiles in travel order, then draw the last one first.
    // This also gives self-crossing patches the same precedence as Ground.draw.
    struct FTapePatch
    {
        FStrip Strip;
        int32 Cols, Rows, Tile;
        TArray<FRegion> Parts;
    };
    TArray<FTapePatch> Tiles;
    auto Queue = [&](const FStrip& Strip, int32 Cols, int32 Rows, TArray<FRegion>&& Parts, int32 Tile)
    {
        Tiles.Add({Strip, Cols, Rows, Tile, MoveTemp(Parts)});
        return true;
    };
    if (!TapeTiles(Line, Points, Queue)) return false;
    TArray<FStrip> Clean;
    auto FlushClean = [&]()
    {
        if (Clean.IsEmpty()) return true;
        FImage Solid(2, 2, ERawImageFormat::BGRA8, EGammaSpace::sRGB);
        for (auto& Pixel : Solid.AsBGRA8()) Pixel = Line.Colour;
        if (!GroundPrint(Batch, Solid, Clean, Finish)) return false;
        Clean.Reset();
        return true;
    };
    for (int32 I = Tiles.Num() - 1; I >= 0; --I)
    {
        const auto& Patch = Tiles[I];
        if (Patch.Parts.IsEmpty())
        {
            Clean.Add(Patch.Strip);
            continue;
        }
        if (!FlushClean()) return false;
        FImage Image(Patch.Cols, Patch.Rows, ERawImageFormat::BGRA8, EGammaSpace::sRGB);
        for (auto& Pixel : Image.AsBGRA8()) Pixel = Line.Colour;
        auto Sample = [&](double X, double Y) { return Slab.Sample(Patch.Strip.At(X, Y)); };
        if (!Distress(Image.AsBGRA8().GetData(), Patch.Cols, Patch.Rows, Patch.Parts, 0, Patch.Tile, Sample) ||
            !GroundPrint(Batch, Image, {Patch.Strip}, Finish)) return false;
    }
    return FlushClean();
}
}

bool FFarmMarkings::TapePatches(const FFarmMapLine& Line, FVector2D Origin,
    TFunctionRef<bool(const TArray<FVector2D>&, int32, int32)> Visible,
    TFunctionRef<void(const TArray<FVector2D>&, int32, int32, const TArray<FColor>&)> Visit)
{
    using namespace FarmPrint;
    TArray<FColor> Pixels;
    auto Preview = [&](const FStrip& Strip, int32 Cols, int32 Rows, const TArray<FRegion>& Parts, int32 Tile)
    {
        const TArray<FVector2D> Corners{Strip.TL, Strip.TR, Strip.BR, Strip.BL};
        if (!Visible(Corners, Cols, Rows)) return true;
        Pixels.Init(Line.Colour, Cols * Rows);
        // The plan has a flat background instead of the physical concrete.
        auto Background = [](double, double) { return FColor(23, 37, 45); };
        if (!Distress(Pixels.GetData(), Cols, Rows, Parts, 0, Tile, Background)) return false;
        Visit(Corners, Cols, Rows, Pixels);
        return true;
    };
    return TapeTiles(Line, Line.Path(Origin), Preview);
}

bool FFarmMarkings::ReadCells(const FString& DataRoot, TArray<uint8>& Cells)
{
    return FarmPrint::ReadDictionary(DataRoot / TEXT("site/marks.bin"), Cells, nullptr);
}

bool FFarmMarkings::TagPixels(const FFarmMapTag& Tag, const TArray<uint8>& Cells, TArray<FColor>& Pixels)
{
    Pixels.SetNumUninitialized(320 * 320);
    if (FarmPrint::PaintTag(Tag, Cells, Pixels.GetData())) return true;
    Pixels.Reset();
    return false;
}

bool FFarmMarkings::Build(AActor& Owner, const FFarmMap& Map, const FString& DataRoot, FString& Error)
{
    using namespace FarmPrint;
    const FString File = DataRoot / TEXT("site/marks.bin");
    TArray<uint8> Dictionary;
    FImage Plates;
    auto* Material = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Farm/M_Print.M_Print"));
    if (!Material || !ReadDictionary(File, Dictionary, &Plates))
    {
        Error = FString::Printf(TEXT("缺少标记材质或图集损坏，请检查 %s 与 M_Print"), *File);
        return false;
    }
    FPrintBatch Batch{Owner, Material};
    FSlab Slab{Map, DataRoot, {}};
    // Top to bottom, the reverse of Ground.draw's painter order.
    for (int32 I = Map.Tags.Num() - 1; I >= 0; --I)
    {
        const auto& T = Map.Tags[I];
        if (!DisplayTag(Batch, T, Map.World(T), Dictionary))
        {
            Error = FString::Printf(TEXT("无法生成地面 Tag %d，请检查编号、边长和安装面"), T.Id);
            return false;
        }
    }
    for (bool Active : {true, false})
    for (int32 I = Map.Lines.Num() - 1; I >= 0; --I)
    {
        const auto& L = Map.Lines[I];
        if (Active != L.Defects.ContainsByPredicate([](const auto& D) { return D.Strength > 0; })) continue;
        if (!DisplayLine(Batch, L, Slab))
        {
            Error = FString::Printf(TEXT("无法生成标线 %s，请检查宽度、折点和磨损范围"), *L.Id);
            return false;
        }
    }
    if (!DisplayPlates(Batch, Map, Plates))
    {
        Error = TEXT("无法生成目标牌，请检查目标尺寸、架排和通道");
        return false;
    }
    UE_LOG(LogFarm, Display, TEXT("Markings tags=%d lines=%d plates=%d meshes=%d triangles=%d texels=%lld clip=%d/%d"),
           Map.Tags.Num(), Map.Lines.Num(), Map.Derived.Num(), Batch.Surfaces, Batch.Triangles,
           Batch.Texels, Batch.PeakClipPieces, FPrintBatch::MaxClipPieces);
    return true;
}
