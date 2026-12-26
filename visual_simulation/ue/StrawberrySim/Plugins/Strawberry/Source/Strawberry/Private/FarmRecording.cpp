// A volume is separately indexed from zero. Keep offset_bytes local to its
// own file even when the global session spans more than two GiB.
#include "FarmRecording.h"
#include "FarmState.h"
#include "Async/ParallelFor.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Serialization/JsonSerializer.h"

// The planting layout can stay identical after a hall mesh revision.
// Legacy summaries lack these fields. Check each one when supplied.
static bool SameHall(const FJsonObject& Summary, const FJsonObject& Scene)
{
    if (Summary.HasField(TEXT("mesh_version")))
    {
        double Expected = 1, Actual = 0;
        if (Scene.HasField(TEXT("mesh_version")) &&
            (!Scene.HasTypedField<EJson::Number>(TEXT("mesh_version")) ||
             !Scene.TryGetNumberField(TEXT("mesh_version"), Expected))) return false;
        if (!Summary.HasTypedField<EJson::Number>(TEXT("mesh_version")) ||
            !Summary.TryGetNumberField(TEXT("mesh_version"), Actual) || Actual != Expected ||
            Actual < 1 || Actual > MAX_int32 || int32(Actual) != Actual) return false;
    }
    if (Summary.HasField(TEXT("hall_hash")))
    {
        FString Expected, Actual;
        if (!Scene.TryGetStringField(TEXT("hall_hash"), Expected) || Expected.Len() != 64 ||
            !Summary.TryGetStringField(TEXT("hall_hash"), Actual) ||
            !Actual.Equals(Expected, ESearchCase::CaseSensitive)) return false;
    }
    return true;
}

TSharedPtr<FFarmRecording> FFarmRecording::Open(const FString& Folder, const FString& Farm,
    const FJsonObject& Scene)
{
    const double Started = FPlatformTime::Seconds();
    FString Layout, Hash;
    int32 Revision = 0, Organs = 0;
    if (!Scene.TryGetStringField(TEXT("layout_id"), Layout) ||
        !Scene.TryGetStringField(TEXT("layout_hash"), Hash) ||
        !Scene.TryGetNumberField(TEXT("revision"), Revision) ||
        !Scene.TryGetNumberField(TEXT("organ_count"), Organs) || Organs < 0) return nullptr;
    auto Result = MakeShared<FFarmRecording>();
    auto& Index = Result->Frames;
    auto& Files = IFileManager::Get();
    const FString Summary = Folder / TEXT("summary.json");
    TSharedPtr<FJsonObject> Root;
    const TArray<TSharedPtr<FJsonValue>>* List = nullptr;
    int32 Total = 0;
    if (Files.FileExists(*Summary))
    {
        FString Text;
        if (!FFileHelper::LoadFileToString(Text, *Summary) ||
            !FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text), Root) || !Root ||
            !Root->TryGetArrayField(TEXT("volumes"), List) || List->IsEmpty() ||
            !Root->TryGetNumberField(TEXT("state_count"), Total) || Total <= 0) return nullptr;
        if (!SameHall(*Root, Scene))
        {
            UE_LOG(LogFarm, Error, TEXT("Incompatible hall or mesh in %s"), *Summary);
            return nullptr;
        }
    }
    struct FPart
    {
        FString Header;
        int32 Length = 0;
        double Start = 0, End = 0;
        TArray<FFarmFrame> Rows;
        bool bValid = false;
    };
    const int32 Count = List ? List->Num() : 1;
    if (!List && Files.FileExists(*(Folder / TEXT("replay-002.jsonl")))) return nullptr;
    TArray<FPart> Parts;
    Parts.SetNum(Count);
    int32 First = 0;
    for (int32 V = 0; V < Count; ++V)
    {
        // Derive file names locally. Never follow an arbitrary path in a manifest.
        auto& Part = Parts[V];
        const FString Stem = V ? FString::Printf(TEXT("replay-%03d"), V+1) : TEXT("replay");
        Part.Header = Folder / (Stem + TEXT(".jsonl"));
        const FString Binary = Folder / (Stem + TEXT(".bin"));
        const int64 Bytes = Files.FileSize(*Binary);
        if (Bytes < 0 || Bytes > MAX_int32 || Bytes % 20 || Files.FileSize(*Part.Header) <= 0) return nullptr;
        if (List)
        {
            const TSharedPtr<FJsonObject>* Spec;
            FString Name;
            int32 Origin;
            int64 Size;
            if (!(*List)[V] || !(*List)[V]->TryGetObject(Spec) || !*Spec ||
                !(*Spec)->TryGetStringField(TEXT("stem"), Name) || Name != Stem ||
                !(*Spec)->TryGetNumberField(TEXT("global_start"), Origin) || Origin != First ||
                !(*Spec)->TryGetNumberField(TEXT("bin_bytes"), Size) || Size != Bytes ||
                !(*Spec)->TryGetNumberField(TEXT("frames"), Part.Length) ||
                Part.Length <= 0 || Part.Length > Total - First ||
                !(*Spec)->TryGetNumberField(TEXT("start_t"), Part.Start) ||
                !(*Spec)->TryGetNumberField(TEXT("end_t"), Part.End) ||
                !FMath::IsFinite(Part.Start) || !FMath::IsFinite(Part.End)) return nullptr;
        }
        Result->Volumes.Add(FVolume{Binary, First, First+Part.Length-1, Bytes});
        First += Part.Length;
    }
    if (List && First != Total) return nullptr;

    // Workers only mutate their own index. Don't allocate from an unchecked
    // manifest total or concatenate a partial session on a failed read.
    auto SameSession = [](const FFarmFrame& A, const FFarmFrame& B)
    {
        return A.SessionId == B.SessionId && A.RigHash == B.RigHash && A.CameraIds == B.CameraIds;
    };
    auto Load = [&](int32 V)
    {
        auto& Part = Parts[V];
        const auto& Volume = Result->Volumes[V];
        auto& Rows = Part.Rows;
        Rows.Reserve(FMath::Min(Part.Length, 65536));
        bool Valid = true;
        int64 Covered = 0;
        auto Parse = [&](FStringView Line)
        {
            if (!Valid) return;
            const int32 I = Rows.Num();
            if (List && I >= Part.Length)
            {
                Valid = false;
                return;
            }
            auto& F = Rows.AddDefaulted_GetRef();
            if (!ReadHeader(FString(Line), Farm, F) || F.Index != I ||
                F.LayoutId != Layout || F.LayoutRevision != Revision || F.LayoutHash != Hash ||
                F.SessionId.IsEmpty() || (I && (!SameSession(F, Rows[0]) || F.Time < Rows[I-1].Time)) ||
                F.Count > Organs || int64(F.Offset) + 20*F.Count > Volume.Bytes)
            {
                UE_LOG(LogFarm, Error, TEXT("Invalid recorded state %s at global frame %d"),
                       *Part.Header, Volume.First+I);
                Valid = false;
                return;
            }
            F.Index = Volume.First + I;
            // Several poses may refer to the very same sparse snapshot.
            Covered = FMath::Max(Covered, int64(F.Offset) + 20*F.Count);
        };
        Part.bValid = FFileHelper::LoadFileToStringWithLineVisitor(*Part.Header, Parse) &&
            Valid && !Rows.IsEmpty() && Covered == Volume.Bytes &&
            (!List || (Rows.Num() == Part.Length && FMath::Abs(Rows[0].Time-Part.Start) <= 1.e-7 &&
                       FMath::Abs(Rows.Last().Time-Part.End) <= 1.e-7));
    };
    const int32 Lanes = FParse::Param(FCommandLine::Get(), TEXT("SerialReplayIndex")) ? 1 : FMath::Min(6, Count);
    ParallelFor(Lanes, [&](int32 Lane)
    {
        for (int32 V = Lane; V < Count; V += Lanes) Load(V);
    }, EParallelForFlags::BackgroundPriority);
    for (int32 V = 0; V < Count; ++V)
    {
        const auto& Rows = Parts[V].Rows;
        if (!Parts[V].bValid || (V && (!SameSession(Rows[0], Parts[0].Rows[0]) ||
                                      Rows[0].Time < Parts[V-1].Rows.Last().Time)))
        {
            UE_LOG(LogFarm, Error, TEXT("Invalid recording volume or seam %s"), *Parts[V].Header);
            return nullptr;
        }
    }
    Index = MoveTemp(Parts[0].Rows);
    if (!List) Result->Volumes[0].Last = Index.Num()-1;
    if (Count > 1) Index.Reserve(Total);
    for (int32 V = 1; V < Count; ++V) Index.Append(MoveTemp(Parts[V].Rows));
    UE_LOG(LogFarm, Display, TEXT("Indexed session %s states=%d volumes=%d seconds=%.3f lanes=%d"),
           *Index[0].SessionId, Index.Num(), Count, FPlatformTime::Seconds()-Started, Lanes);
    return Result;
}

// Opt-in read-through verification, including backward seeks across each seam.
// Each checksum can be compared directly with the original single-file export.
bool FFarmRecording::Audit(const FString& Folder)
{
    FString Csv(TEXT("frame,time,count,crc32\n"));
    auto Append = [&](int32 Index)
    {
        const FFarmFrame& F = Frames[Index];
        TConstArrayView<uint8> Data;
        if (!Payload(F, Data)) return false;
        Csv += FString::Printf(TEXT("%d,%.9f,%d,%08x\n"), F.Index, F.Time, F.Count,
                               FCrc::MemCrc32(Data.GetData(), Data.Num()));
        return true;
    };
    for (int32 I = 0; I < Frames.Num(); ++I) if (!Append(I)) return false;
    for (int32 V = Volumes.Num()-1; V > 0; --V)
    {
        const int32 End = Volumes[V-1].Last;
        if (!Append(End+1) || !Append(End) || !Append(End+1)) return false;
    }
    return FFileHelper::SaveStringToFile(Csv, *(Folder / TEXT("volumes.csv")),
                                         FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
}

bool FFarmRecording::Payload(const FFarmFrame& Frame, TConstArrayView<uint8>& Data)
{
    Data = {};
    if (!Frame.Count) return true;
    const auto Contains = [&](const FVolume& V) { return Frame.Index >= V.First && Frame.Index <= V.Last; };
    if (!Volumes.IsValidIndex(Current) || !Contains(Volumes[Current]))
    {
        const int32 Next = Volumes.IndexOfByPredicate(Contains);
        if (Next == INDEX_NONE) return false;
        const auto& Volume = Volumes[Next];
        File.Reset(IFileManager::Get().CreateFileReader(*Volume.Path));
        if (!File || File->TotalSize() != Volume.Bytes) return false;
        Current = Next;
        Window.Reset();
        UE_LOG(LogFarm, Display, TEXT("Replay volume %d first=%d last=%d frame=%d"),
               Next+1, Volume.First, Volume.Last, Frame.Index);
    }
    const int32 Size = 20*Frame.Count;
    const int64 At = Frame.Offset;
    if (At < Begin || At + Size > Begin + Window.Num())
    {
        const int64 Remaining = Volumes[Current].Bytes - At;
        if (Remaining < Size) return false;
        Begin = At;
        Window.SetNumUninitialized(int32(FMath::Min<int64>(Remaining, FMath::Max(Size, 4*1024*1024))),
                                   EAllowShrinking::No);
        File->Seek(Begin);
        File->Serialize(Window.GetData(), Window.Num());
        if (File->IsError()) return false;
    }
    Data = MakeArrayView(Window).Slice(int32(At-Begin), Size);
    return true;
}
