// Static strip geometry and validation of cached per-circuit irradiance.
#include "FarmTransfer.h"
#include "FarmMode.h"
#include "FarmMap.h"
#include "FarmTransport.h"
#include "Algo/BinarySearch.h"
#include "Misc/SecureHash.h"
#include "Misc/Compression.h"

// Keep the baked grid identical in the editor and the /fp:fast Windows game.
#if defined(_MSC_VER)
#pragma float_control(precise, on, push)
#endif

bool FFarmStrip::Add(FVector P, float Width, float H, float Reduction)
{
    if (P.ContainsNaN() || !FMath::IsFinite(Width + H + Reduction) || Width <= 0 || H <= 0) return false;
    if (Bays.IsEmpty())
    {
        Z = P.Z;
        Height = H;
        LoY = HiY = P.Y;
    }
    if (FMath::Abs(Z - P.Z) > .1 || FMath::Abs(H - Height) > .1f) return false;
    LoY = FMath::Min(LoY, float(P.Y));
    HiY = FMath::Max(HiY, float(P.Y));
    Bays.Add({float(P.X), Width, Reduction});
    return true;
}

void FFarmStrip::Finish()
{
    // All three tubes share a driver. Sort once, even if the module faces
    // the other way or the sample lists all outside tubes first.
    Bays.StableSort([](const FFarmBallast& A, const FFarmBallast& B){ return A.X < B.X; });
    int32 Count = 0;
    for (const auto& Bay : Bays)
        if (!Count || Bay.X - Bays[Count - 1].X >= .1f) Bays[Count++] = Bay;
    Bays.SetNum(Count, EAllowShrinking::No);
    MinX = Bays[0].X - .5f * Bays[0].Width;
    MaxX = Bays.Last().X + .5f * Bays.Last().Width;
    Y = .5f * (LoY + HiY);
    HalfSpan = .5f * (HiY - LoY);
}

float FFarmStrip::Standby(float X) const
{
    const int32 I = Algo::LowerBoundBy(Bays, X, &FFarmBallast::X);
    if (I == 0) return Bays[0].Loss;
    if (I == Bays.Num()) return Bays.Last().Loss;
    const FFarmBallast& A = Bays[I-1];
    const FFarmBallast& B = Bays[I];
    return FMath::Lerp(A.Loss, B.Loss, FMath::SmoothStep(A.X, B.X, X));
}

float FFarmStrip::RatedLength() const
{
    float Len = 0;
    for (const auto& Bay : Bays) Len += Bay.Width;
    return .01f * Len;
}

FString FFarmTransfer::Version() const
{
    // Hash an explicit sequence of scalar values, not object padding or pointers.
    FSHA1 Hash;
    auto Put = [&Hash](const auto& V){ Hash.Update(reinterpret_cast<const uint8*>(&V), sizeof(V)); };
    Put(ThrowCm.X); Put(ThrowCm.Y);
    for (const FFarmLane& L : Lanes) { Put(L.CenterY); Put(L.First); Put(L.Count); }
    for (const FFarmStrip& Row : Strips)
    {
        Put(Row.Y); Put(Row.Z); Put(Row.HalfSpan); Put(Row.Height);
        Put(Row.Lip); Put(Row.Face); Put(Row.Side); Put(Row.Depth); Put(Row.Bays.Num());
        for (const auto& B : Row.Bays) { Put(B.X); Put(B.Width); }
    }
    Hash.Final();
    FSHAHash Signature;
    Hash.GetHash(Signature.Hash);
    return TEXT("FarmTransfer-v4-mesh2-512-1536-12/") + Signature.ToString();
}

// Sparse cells contain only contributing circuits. Keep the same half
// precision and angular weights as the fixed layout, with no rank cutoff.
static bool ReadSparse(FFarmTransfer& Grid, const TArray<uint8>& Data)
{
    if (Data.Num() <= 4) return false;
    int32 Words;
    FMemory::Memcpy(&Words, Data.GetData(), 4);
    if (Words <= 0 || Words > FFarmTransfer::MaxSparseWords) return false;
    auto& W = Grid.Weights;
    W.SetNumUninitialized(Words);
    if (!FCompression::UncompressMemory(NAME_Zlib, W.GetData(), 4 * Words, Data.GetData() + 4, Data.Num() - 4))
        return false;
    uint32 Start = 0;
    for (int L = 0; L < (Grid.bDirectField ? 2 : 1); ++L)
    {
        const uint32 N = L ? Grid.SurfaceWords() / Grid.Inputs : Grid.Size.X * Grid.Size.Y * Grid.Size.Z;
        const uint32 Stride = L ? 1 : 3;
        if (Start + N >= uint32(Words) || W[Start] != Start + N + 1) return false;
        for (uint32 I = Start; I < Start + N; ++I)
        {
            const uint32 End = W[I + 1];
            if (End > uint32(Words) || End < W[I] || (End - W[I]) % Stride) return false;
            int32 Previous = -1;
            for (uint32 K = W[I]; K < End; K += Stride)
            {
                const uint32 Pair = W[K];
                const int32 Circuit = Pair & 65535u;
                if (Circuit <= Previous || Circuit >= Grid.Strips.Num() ||
                    (Pair >> 16) == 0 || (Pair >> 16) >= 0x7c00u) return false;
                Previous = Circuit;
            }
        }
        Start = W[Start + N];
        if (!L) Grid.SparseVolume = Start;
    }
    return Start == uint32(Words);
}

static bool WriteSparse(const TArray<uint32>& W, TArray<uint8>& Data)
{
    const int32 Words = W.Num();
    if (!Words || Words > FFarmTransfer::MaxSparseWords) return false;
    int32 Capacity = FCompression::CompressMemoryBound(NAME_Zlib, Words * 4);
    Data.SetNumUninitialized(Capacity + 4);
    FMemory::Memcpy(Data.GetData(), &Words, 4);
    if (!FCompression::CompressMemory(NAME_Zlib, Data.GetData() + 4, Capacity, W.GetData(), Words * 4, COMPRESS_BiasSpeed))
        return false;
    Data.SetNum(Capacity + 4, EAllowShrinking::No);
    return true;
}

bool FFarmTransfer::Solve(FFarmLightCache& Cache, const FString& Root, const FFarmMap* Map,
                          TFunctionRef<bool()> Cancelled,
                          TFunctionRef<void(float)> Progress, FString& Error)
{
    if (Strips.IsEmpty() || Strips.Num() > 65535 || Lanes.IsEmpty()) return false;
    const double Start = FPlatformTime::Seconds();
    FBox3f Bounds(ForceInit);
    for (const auto& S : Strips)
    {
        Bounds += FVector3f(S.MinX, S.Y, 0);
        Bounds += FVector3f(S.MaxX, S.Y, S.Z);
    }
    Bounds.Min -= FVector3f(220, 128, 0);
    Bounds.Max += FVector3f(220, 128, 55);
    Origin = Bounds.Min;
    const FVector3f Range = Bounds.GetSize();
    if (Range.ContainsNaN() || Range.GetMin() <= 0.f) return false;
    // Densest vertically and across rows. Limit temporary storage for large custom maps.
    float Factor = 1;
    for (;;)
    {
        const FVector3f Cells(Range.X / (42 * Factor), Range.Y / (7.5f * Factor), Range.Z / (6 * Factor));
        if (Cells.GetMax() <= 1023.f)
        {
            Size = FIntVector(1 + FMath::CeilToInt(Cells.X), 1 + FMath::CeilToInt(Cells.Y),
                              1 + FMath::CeilToInt(Cells.Z));
            if (Size.GetMin() < 2) return false;
            if (int64(Size.X) * Size.Y * Size.Z <= 1750000) break;
        }
        Factor *= 1.2f;
    }
    Step = Range / FVector3f(Size.X - 1, Size.Y - 1, Size.Z - 1);
    if (Step.ContainsNaN() || Step.GetMin() <= 0.f) return false;
    if (bFlux && Size.Z > 2048 / 6) return false;
    if (bDirectField)
    {
        if (!Map) return false;
        Room = FVector4f(Map->West * 100., -Map->North * 100., Map->East * 100., -Map->South * 100.);
        Height = float(Map->Height * 100.);
        const FVector3f Extent(Room.Z - Room.X, Room.W - Room.Y, Height);
        if (Extent.ContainsNaN() || Extent.GetMin() <= 0.f || Extent.X < Extent.Y) return false;
        // Budget at most twelve MB for the boundary coefficients.
        const float Pitch = FMath::Max(6.5f, Extent.GetMax() / 2048.f);
        Surfaces = FIntVector(FMath::CeilToInt(Extent.X / Pitch), FMath::CeilToInt(Extent.Y / Pitch),
                              FMath::CeilToInt(Extent.Z / Pitch));
        if (SurfaceWords() > 3000000) return false;
    }
    const int32 Words = VolumeWords() + SurfaceWords();
    const int32 Length = Words * sizeof(uint32);
    Key = Cache.Key;
    TArray<uint8> Raw;
    bHit = Cache.Load(Raw, Cancelled, Error);
    if (bHit && bAllCircuits)
    {
        bHit = ReadSparse(*this, Raw);
        if (!bHit) { Weights.Reset(); SparseVolume = 0; }
    }
    else if (bHit && Raw.Num() != Length)
    {
        UE_LOG(LogFarm, Warning, TEXT("FarmTransfer length mismatch expected=%d actual=%d"), Length, Raw.Num());
        bHit = false;
    }
    if (Cancelled()) return false;
    if (bHit && !bAllCircuits)
    {
        Weights.SetNumUninitialized(Words);
        FMemory::Memcpy(Weights.GetData(), Raw.GetData(), Length);
        const int32 Primary = Size.X * Size.Y * Size.Z * Inputs;
        for (int32 I = 0; I < Primary + SurfaceWords(); ++I)
        {
            const uint32 Word = Weights[I < Primary ? I : VolumeWords() + I - Primary];
            // Even a matching file digest cannot guarantee safe shader indices.
            if ((Word & 65535u) >= uint32(Strips.Num()) || (Word >> 16) >= 0x7c00u)
            {
                UE_LOG(LogFarm, Warning, TEXT("FarmTransfer invalid entry %08x"), Word);
                Weights.Empty();
                bHit = false;
                break;
            }
        }
    }
    if (!bHit)
    {
        if (!Error.IsEmpty()) UE_LOG(LogFarm, Warning, TEXT("Rebuilding lighting: %s"), *Error);
        Error.Reset();
        if (!FFarmTransport::Build(*this, Root, Map, Cancelled, Progress, Error)) return false;
        if (bAllCircuits)
        {
            if (!WriteSparse(Weights, Raw)) return false;
        }
        else
        {
            if (Weights.Num() != Words) return false;
            Raw.SetNumUninitialized(Length);
            FMemory::Memcpy(Raw.GetData(), Weights.GetData(), Length);
        }
        if (!Cache.Save(Raw, Cancelled, Error)) return false;
    }
    Bytes = Cache.Bytes;
    UE_LOG(LogFarm, Display, TEXT("FarmTransfer %s %s lanes=%d groups=%d size=%dx%dx%d bytes=%lld time_ms=%.2f"),
           bHit ? TEXT("hit") : TEXT("bake"), *Key, Lanes.Num(), Strips.Num(), Size.X, Size.Y, Size.Z, Bytes,
           1000. * (FPlatformTime::Seconds() - Start));
    return true;
}

#if defined(_MSC_VER)
#pragma float_control(pop)
#endif
