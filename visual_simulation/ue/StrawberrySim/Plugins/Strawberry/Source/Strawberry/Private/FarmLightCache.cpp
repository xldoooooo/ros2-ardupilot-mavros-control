// One content-addressed file per lighting solution. No map or session files are written here.
#include "FarmLightCache.h"
#include "FarmMap.h"
#include "Dom/JsonObject.h"
#include "HAL/PlatformFileManager.h"
#include "HAL/PlatformMisc.h"
#include "HAL/PlatformProcess.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "Misc/ScopeExit.h"
#include "Serialization/JsonSerializer.h"

THIRD_PARTY_INCLUDES_START
#include <openssl/sha.h>
THIRD_PARTY_INCLUDES_END

#if PLATFORM_WINDOWS
#include "Windows/WindowsHWrapper.h"
#else
#include <cstdio>
#endif

DEFINE_LOG_CATEGORY_STATIC(LogFarmLightCache, Log, All);

namespace FarmLightStorage
{
constexpr int32 Chunk = 1024 * 1024;
constexpr int32 MaxPayload = 256 * Chunk;
constexpr int32 Version = 1;

struct FHeader
{
    uint8 Magic[4] = {'F','L','I','T'};
    int32 Format = Version;
    int32 Size = 0;
    FSHA256Signature Key{}, Payload{};
};
static_assert(sizeof(FHeader) == 76);

struct FHash
{
    SHA256_CTX Context;
    FHash() { SHA256_Init(&Context); }
    void Raw(const void* Data, int64 Count) { SHA256_Update(&Context, Data, Count); }
    FSHA256Signature Finish()
    {
        FSHA256Signature Result;
        SHA256_Final(Result.Signature, &Context);
        return Result;
    }

    void Add(int32 X) { Raw(&X, sizeof(X)); }
    void Add(double X) { if (X == 0.) X = 0.; Raw(&X, sizeof(X)); } // canonical +0
    void Add(FVector2D P) { Add(P.X); Add(P.Y); }
    void Add(FVector P) { Add(P.X); Add(P.Y); Add(P.Z); }
    void Add(const FString& S)
    {
        const FTCHARToUTF8 Bytes(*S, S.Len());
        Add(Bytes.Length());
        Raw(Bytes.Get(), Bytes.Length());
    }
    template <typename... T> void Fields(const T&... Values) { (Add(Values), ...); }
};

// Hash the resolved presentation, not Root (which can still be the pre-edit document).
// Order matters for circuit indices, overlapping markings and per-rack variation.
FSHA256Signature Layout(const FFarmMap& M)
{
    FHash H;
    H.Fields(M.Farm, M.Generator, M.Revision, M.Seed, M.Origin, M.West, M.East, M.South, M.North, M.Height,
             M.Pad, M.Radius, M.Rails, M.Lights, M.Display.Vigor, M.Display.Drip, M.Display.Cables,
             M.Display.Bees, M.Display.Petals, M.Racks.Num());
    for (const auto& R : M.Racks)
        H.Fields(R.Id, R.X, R.Y, R.Yaw, R.Bays, R.Levels, R.BayLength, R.Depth, R.FirstLip, R.Pitch,
                 R.Species.IsEmpty() ? M.Species : R.Species, R.CropHeight < 0 ? M.CropHeight : R.CropHeight,
                 R.PlantsPerM < 0 ? M.PlantsPerM : R.PlantsPerM, R.MinReach < 0 ? M.MinReach : R.MinReach,
                 R.MaxReach < 0 ? M.MaxReach : R.MaxReach);
    H.Add(M.Aisles.Num());
    for (const auto& A : M.Aisles)
        H.Fields(A.Id, A.SouthRack, A.NorthRack, A.WestOpen, A.EastOpen, A.West, A.East, A.Y, A.Width);

    auto Defects = [&](const TArray<FFarmMapDefect>& List)
    {
        H.Add(List.Num());
        for (const auto& D : List) H.Fields(D.Kind, D.Min, D.Max, D.Strength, D.Seed);
    };
    H.Add(M.Tags.Num());
    for (const auto& T : M.Tags)
    {
        H.Fields(T.Id, T.Aisle, T.Anchor, T.Surface, T.Centre, T.Size, T.Yaw);
        Defects(T.Defects);
    }
    H.Add(M.Lines.Num());
    for (const auto& L : M.Lines)
    {
        H.Fields(L.Id, L.Aisle, L.Anchor, L.Material, L.Start, L.End, L.Width, L.Offset, L.Bend,
                 L.Colour.R, L.Colour.G, L.Colour.B, L.Knots.Num());
        for (auto P : L.Knots) H.Add(P);
        Defects(L.Defects);
    }
    H.Add(M.Derived.Num());
    for (const auto& T : M.Derived) H.Fields(T.Id, T.Level, T.Aisle, T.Side, T.Centre, T.Size);
    return H.Finish();
}

// Follow FarmGeometry::MakeSurface. The sample carries its materials beside the sample directory.
bool SampleTextures(const TArray<uint8>& Bytes, TArray<FString>& Names)
{
    FString Json;
    FFileHelper::BufferToString(Json, Bytes.GetData(), Bytes.Num());
    TSharedPtr<FJsonObject> Scene;
    const TArray<TSharedPtr<FJsonValue>>* Parts = nullptr;
    if (!FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Json), Scene) ||
        !Scene || !Scene->TryGetArrayField(TEXT("parts"), Parts) || !Parts) return false;
    TSet<FString> Textures;
    for (const auto& Part : *Parts)
    {
        const TSharedPtr<FJsonObject>* Object = nullptr;
        bool Body = false;
        int32 Count = 0;
        FString Image;
        if (!Part || !Part->TryGetObject(Object) || !Object || !*Object ||
            !(*Object)->TryGetBoolField(TEXT("body"), Body) || !(*Object)->TryGetNumberField(TEXT("count"), Count))
            return false;
        if (Body || Count) continue;
        if (!(*Object)->TryGetStringField(TEXT("texture"), Image) || Image.IsEmpty() ||
            Image != FPaths::GetCleanFilename(Image) || Image.Contains(TEXT(":"))) return false;
        const FString Base = FPaths::GetBaseFilename(Image);
        if (Base == TEXT("hall") || Base == TEXT("slab"))
        {
            Textures.Add(TEXT("../") + Base + TEXT("-fine.png"));
            Textures.Add(TEXT("../") + Base + TEXT("-relief.png"));
        }
        else Textures.Add(TEXT("../") + Image);
    }
    auto Sorted = Textures.Array();
    Sorted.Sort();
    Names.Append(Sorted);
    return !Sorted.IsEmpty();
}

bool ReadHash(IFileHandle& Input, int64 Size, FSHA256Signature& Digest, TFunctionRef<bool()> Cancelled,
              TArray<uint8>* Out = nullptr)
{
    FHash H;
    TArray<uint8> Scratch;
    if (Out) Out->SetNumUninitialized(int32(Size));
    else Scratch.SetNumUninitialized(Chunk);
    for (int64 I = 0; I < Size; I += Chunk)
    {
        uint8* Dest = Out ? Out->GetData() + I : Scratch.GetData();
        const int64 Count = FMath::Min<int64>(Chunk, Size - I);
        if (Cancelled() || !Input.Read(Dest, Count)) return false;
        H.Raw(Dest, Count);
    }
    Digest = H.Finish();
    return !Cancelled();
}

// Size comes from the open handle. Reject an unbounded or mismatched header before allocating.
bool Verify(const FString& Path, const FSHA256Signature& Identity, TFunctionRef<bool()> Cancelled,
            TArray<uint8>* Out, const FHeader* Written = nullptr)
{
    // A simultaneous rename can momentarily deny the open on Windows (sharing violation).
    TUniquePtr<IFileHandle> Input;
    for (int32 Attempt = 0; !Input && !Cancelled() && Attempt < 4; ++Attempt)
    {
        if (Attempt) FPlatformProcess::SleepNoStats(.002f);
        Input.Reset(IPlatformFile::GetPlatformPhysical().OpenRead(*Path));
    }
    if (!Input || Cancelled()) return false;
    FHeader Actual, Expected;
    Expected.Key = Identity;
    const int64 Size = Input->Size() - int64(sizeof(Actual));
    if (Size <= 0 || Size > MaxPayload || !Input->Read(reinterpret_cast<uint8*>(&Actual), sizeof(Actual)))
        return false;
    Expected.Size = int32(Size);
    if (Written) Expected.Payload = Written->Payload;
    else Expected.Payload = Actual.Payload;
    if (FMemory::Memcmp(&Actual, &Expected, sizeof(Actual)) != 0) return false;
    FSHA256Signature Digest;
    return ReadHash(*Input, Size, Digest, Cancelled, Out) &&
           FMemory::Memcmp(&Actual.Payload, &Digest, sizeof(Digest)) == 0;
}

bool Publish(const FString& Temp, const FString& Target, const FHeader& Header, TFunctionRef<bool()> Cancelled)
{
    // IFileManager::Move(..., Replace=true) deletes the target before attempting the move.
#if PLATFORM_WINDOWS
    // An open reader can block replacement even with FILE_SHARE_DELETE. A racing producer
    // is a success only if its entire published file verifies against our staged result.
    for (int32 Attempt = 0; !Cancelled(); ++Attempt)
    {
        if (::MoveFileExW(*Temp, *Target, MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH)) return true;
        const uint32 Code = ::GetLastError();
        if ((Code != ERROR_ACCESS_DENIED && Code != ERROR_SHARING_VIOLATION) || Attempt >= 9) break;
        if (!Attempt && Verify(Target, Header.Key, Cancelled, nullptr, &Header)) return true;
        FPlatformProcess::SleepNoStats(.01f);
    }
    return false;
#else
    return !Cancelled() && std::rename(TCHAR_TO_UTF8(*Temp), TCHAR_TO_UTF8(*Target)) == 0;
#endif
}
}

bool FFarmLightCache::Open(const FFarmMap& Map, const FString& DataRoot, const FString& AlgorithmAndOptions,
                           TFunctionRef<bool()> Cancelled, FString& Error)
{
    return OpenFiles(&Map, DataRoot, AlgorithmAndOptions, Cancelled, Error);
}

bool FFarmLightCache::OpenSample(const FString& SampleRoot, const FString& AlgorithmAndOptions,
                                 TFunctionRef<bool()> Cancelled, FString& Error)
{
    return OpenFiles(nullptr, SampleRoot, AlgorithmAndOptions, Cancelled, Error);
}

bool FFarmLightCache::OpenFiles(const FFarmMap* Map, const FString& Root, const FString& Options,
                                TFunctionRef<bool()> Cancelled, FString& Error)
{
    using namespace FarmLightStorage;
    Error.Reset();
    File.Reset();
    Key.Reset();
    Bytes = 0;
    CheckCancelled = false;
    const double Start = FPlatformTime::Seconds();
    if (Cancelled()) { Error = TEXT("已取消照明生成"); return false; }
    if ((Map && !Map->Issues.IsEmpty()) || Options.IsEmpty())
    {
        Error = TEXT("布局未通过校验或缺少照明算法版本");
        return false;
    }
    auto& Files = FPlatformFileManager::Get().GetPlatformFile();
    const FString MapHash = Map ? Layout(*Map).ToString() : TEXT("sample");
    FHash Hash;
    Hash.Fields(Version, Options, MapHash);
    TArray<FString> Names;
    if (Map)
        Names = {TEXT("site/scene.json"), TEXT("site/geometry.bin"), TEXT("site/marks.bin"),
                 TEXT("site/slab-fine.png"), TEXT("site/slab-relief.png"),
                 TEXT("fuyang/hall-fine.png"), TEXT("fuyang/hall-relief.png")};
    else
    {
        Names = {TEXT("scene.json"), TEXT("geometry.bin")};
        if (Files.FileExists(*(Root / TEXT("bounce.json")))) Names.Add(TEXT("bounce.json"));
    }
    for (int32 I = 0; I < Names.Num(); ++I)
    {
        const FString Name = Names[I];
        TUniquePtr<IFileHandle> Input(Files.OpenRead(*(Root / Name)));
        const bool SampleScene = !Map && I == 0;
        TArray<uint8> Scene;
        FSHA256Signature Digest;
        if (!Input || Input->Size() <= 0 || (SampleScene && Input->Size() > 8 * Chunk) ||
            !ReadHash(*Input, Input->Size(), Digest, Cancelled, SampleScene ? &Scene : nullptr))
        {
            Error = Cancelled() ? TEXT("已取消照明生成") : FString::Printf(TEXT("无法校验静态资源 %s"), *Name);
            return false;
        }
        const FString Hex = Digest.ToString();
        Hash.Fields(Name, Hex);
        UE_LOG(LogFarmLightCache, Display, TEXT("resource=%s sha256=%s bytes=%lld"), *Name, *Hex, Input->Size());
        if (SampleScene && !SampleTextures(Scene, Names))
        {
            Error = TEXT("无法解析样板静态材质清单");
            return false;
        }
    }
    Identity = Hash.Finish();
    Key = Identity.ToString();
    File = Files.ConvertToAbsolutePathForExternalAppForWrite(
        *(FPaths::ProjectSavedDir() / TEXT("FarmLightCache") / (Key + TEXT(".bin"))));
    UE_LOG(LogFarmLightCache, Display, TEXT("key=%s layout=%s revision=%d format=%d algorithm=%s hash_ms=%.3f"),
           *Key, *MapHash, Map ? Map->Revision : 0, Version, *Options, 1000. * (FPlatformTime::Seconds() - Start));
    return true;
}

bool FFarmLightCache::Load(TArray<uint8>& Out, TFunctionRef<bool()> Cancelled, FString& Error)
{
    using namespace FarmLightStorage;
    Error.Reset();
    Out.Reset();
    Bytes = 0;
    const double Start = FPlatformTime::Seconds();
    if (Cancelled()) Error = TEXT("已取消照明读取");
    else if (File.IsEmpty()) Error = TEXT("照明缓存尚未初始化");
    else if (IPlatformFile::GetPlatformPhysical().FileExists(*File))
    {
        if (Verify(File, Identity, Cancelled, &Out)) Bytes = sizeof(FHeader) + Out.Num();
        else
        {
            Out.Empty();
            Error = Cancelled() ? TEXT("已取消照明读取") : TEXT("照明缓存读取或校验失败，需重新生成");
        }
    }
    UE_LOG(LogFarmLightCache, Display, TEXT("key=%s load=%s bytes=%lld reload_ms=%.3f"),
           *Key, Bytes ? TEXT("hit") : Error.IsEmpty() ? TEXT("miss") : TEXT("rejected"),
           Bytes, 1000. * (FPlatformTime::Seconds() - Start));
    return Bytes > 0;
}

bool FFarmLightCache::Save(const TArray<uint8>& Data, TFunctionRef<bool()> Cancelled, FString& Error)
{
    using namespace FarmLightStorage;
    Error.Reset();
    const double Start = FPlatformTime::Seconds();
    auto Fail = [&](const TCHAR* Reason)
    {
        Error = (CheckCancelled || Cancelled()) ? TEXT("已取消照明写入") : Reason;
        return false;
    };
    if (File.IsEmpty() || Data.IsEmpty() || Data.Num() > MaxPayload || Cancelled())
        return Fail(TEXT("照明缓存尚未初始化或数据大小无效"));

    auto& Disk = IPlatformFile::GetPlatformPhysical();
    const FString Stage = FPaths::GetPath(File) / FGuid::NewGuid().ToString(EGuidFormats::Digits);
    const FString Temp = Stage / TEXT("pending.bin");
    if (!Disk.CreateDirectoryTree(*Stage)) return Fail(TEXT("无法新建照明缓存目录，请检查磁盘空间及写入权限"));
    ON_SCOPE_EXIT
    {
        if (Disk.FileExists(*Temp)) Disk.DeleteFile(*Temp);
        Disk.DeleteDirectory(*Stage);
    };

    const TCHAR* Cmd = FCommandLine::Get();
    const bool Checking = FParse::Param(Cmd, TEXT("ExploreCheck")) && FParse::Param(Cmd, TEXT("SiteCheck")) &&
                          FParse::Param(Cmd, TEXT("LightingCheck"));
    FString CancelStage;
    const bool CancelWrite = Checking && FParse::Value(Cmd, TEXT("LightingCheckCancel="), CancelStage) &&
                             CancelStage.Equals(TEXT("publish"), ESearchCase::IgnoreCase);
    // The old file remains in place until publication. Still check every write and flush:
    // other writers and per-user quotas can change the available space after this query.
    const uint64 Required = sizeof(FHeader) + uint64(Data.Num());
    uint64 Total = 0, Available = 0;
    if (!FPlatformMisc::GetDiskTotalAndFreeSpace(Stage, Total, Available)) Available = MAX_uint64;
    if (Checking && FParse::Param(Cmd, TEXT("LightingCheckDiskFull")))
        Available = FMath::Min(Available, Required - 1);
    if (Available < Required)
    {
        UE_LOG(LogFarmLightCache, Warning, TEXT("Insufficient cache space required=%llu available=%llu"),
               Required, Available);
        return Fail(TEXT("磁盘空间不足，无法保存照明缓存"));
    }

    // Stream and hash once. Fill in the header, flush, close and independently reread before publishing.
    FHeader Header;
    Header.Key = Identity;
    Header.Size = Data.Num();
    FHash Hash;
    TUniquePtr<IFileHandle> Writer(Disk.OpenWrite(*Temp));
    const TCHAR* WriteError = TEXT("照明写入失败，请检查磁盘空间及写入权限");
    if (!Writer || !Writer->Write(reinterpret_cast<const uint8*>(&Header), sizeof(Header))) return Fail(WriteError);
    for (int32 I = 0; I < Data.Num(); I += Chunk)
    {
        const int32 Count = FMath::Min(Chunk, Data.Num() - I);
        if (Cancelled() || !Writer->Write(Data.GetData() + I, Count)) return Fail(WriteError);
        if (CancelWrite && I == 0)
        {
            CheckCancelled = true;
            UE_LOG(LogFarmLightCache, Display, TEXT("LightingCheck cancelled staged write after %d bytes"), Count);
            return Fail(WriteError);
        }
        Hash.Raw(Data.GetData() + I, Count);
    }
    Header.Payload = Hash.Finish();
    if (!Writer->Seek(0) || !Writer->Write(reinterpret_cast<const uint8*>(&Header), sizeof(Header)) ||
        !Writer->Flush(true)) return Fail(WriteError);
    Writer.Reset();
    if (!Verify(Temp, Identity, Cancelled, nullptr, &Header)) return Fail(TEXT("照明缓存落盘校验失败"));
    if (!Publish(Temp, File, Header, Cancelled)) return Fail(TEXT("照明缓存未发布，请检查磁盘空间及文件占用"));
    Bytes = sizeof(Header) + Data.Num();
    UE_LOG(LogFarmLightCache, Display, TEXT("key=%s saved bytes=%lld payload=%s save_ms=%.3f"),
           *Key, Bytes, *Header.Payload.ToString(), 1000. * (FPlatformTime::Seconds() - Start));
    return true;
}
