// A volume is separately indexed from zero. Keep offset_bytes local to its
// own file even when the global session spans more than two GiB.
#include "FarmRecording.h"
#include "FarmState.h"
#include "Misc/FileHelper.h"
#include "Serialization/JsonSerializer.h"

TSharedPtr<FFarmRecording> FFarmRecording::Open(const FString& Folder, const FString& Farm,
    const FString& Layout, int32 Revision, const FString& Hash, int32 Organs)
{
    const double Started = FPlatformTime::Seconds();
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
    }
    const int32 Count = List ? List->Num() : 1;
    for (int32 V = 0; V < Count; ++V)
    {
        // Derive file names locally. Never follow an arbitrary path in a manifest.
        const FString Stem = V ? FString::Printf(TEXT("replay-%03d"), V+1) : TEXT("replay");
        const FString Header = Folder / (Stem + TEXT(".jsonl"));
        const FString Binary = Folder / (Stem + TEXT(".bin"));
        const int64 Bytes = Files.FileSize(*Binary);
        if (Bytes < 0 || Bytes > MAX_int32 || Bytes % 20 || Files.FileSize(*Header) <= 0) return nullptr;
        const int32 First = Index.Num();
        int32 Length = 0;
        double Start = 0, End = 0;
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
                !(*Spec)->TryGetNumberField(TEXT("frames"), Length) || Length <= 0 || Length > Total - First ||
                !(*Spec)->TryGetNumberField(TEXT("start_t"), Start) ||
                !(*Spec)->TryGetNumberField(TEXT("end_t"), End)) return nullptr;
        }
        bool Valid = true;
        int64 Covered = 0;
        auto Parse = [&](FStringView Line)
        {
            if (!Valid) return;
            const int32 Global = Index.Num();
            auto& F = Index.AddDefaulted_GetRef();
            if (!ReadHeader(FString(Line), Farm, F) || F.Index != Global-First ||
                F.LayoutId != Layout || F.LayoutRevision != Revision || F.LayoutHash != Hash ||
                F.SessionId.IsEmpty() || F.SessionId != Index[0].SessionId || F.RigHash != Index[0].RigHash ||
                F.CameraIds != Index[0].CameraIds || (Global && F.Time < Index[Global-1].Time) ||
                F.Count > Organs || int64(F.Offset) + 20*F.Count > Bytes)
            {
                UE_LOG(LogFarm, Error, TEXT("Invalid recorded state %s at global frame %d"), *Header, Global);
                Valid = false;
                return;
            }
            F.Index = Global;
            // Several poses may refer to the very same sparse snapshot.
            Covered = FMath::Max(Covered, int64(F.Offset) + 20*F.Count);
        };
        if (!FFileHelper::LoadFileToStringWithLineVisitor(*Header, Parse) || !Valid ||
            Index.Num() <= First || Covered != Bytes ||
            (List && (Index.Num()-First != Length || FMath::Abs(Index[First].Time-Start) > 1.e-7 ||
                      FMath::Abs(Index.Last().Time-End) > 1.e-7))) return nullptr;
        Result->Volumes.Add(FVolume{Binary, First, Index.Num()-1, Bytes});
    }
    if ((List && Index.Num() != Total) || (!List && Files.FileExists(*(Folder / TEXT("replay-002.jsonl")))))
        return nullptr;
    UE_LOG(LogFarm, Display, TEXT("Indexed session %s states=%d volumes=%d seconds=%.3f"),
           *Index[0].SessionId, Index.Num(), Count, FPlatformTime::Seconds()-Started);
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
