// A volume is separately indexed from zero. Keep offset_bytes local to its
// own file even when the global session spans more than two GiB.
#include "FarmRecording.h"
#include "FarmState.h"
#include "Async/ParallelFor.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Serialization/JsonSerializer.h"

namespace
{
// Capture once per volume. Only the pose index is kept after Open returns.
struct FRecordedSession
{
    FString Session, Source, Rig, Run, Plan;
    TArray<FString> Cameras;

    const TCHAR* Check(const FJsonObject& Row, bool Summary, bool First)
    {
        using FarmViewer::BindText;
        const bool Flight = Row.HasField(TEXT("run_id"));
        // A flight needs a matching summary, including its source clock origin.
        if (!Summary && Flight != !Run.IsEmpty()) return TEXT("run_id");
        auto Bind = [&](const TCHAR* Key, FString& Expected, int32 Length = 0)
        {
            if (!Row.HasField(Key)) return !Flight && Expected.IsEmpty();
            // A legacy summary may omit a field supplied by every frame.
            if (!First && Expected.IsEmpty()) return false;
            return BindText(Row, Key, Expected, Length);
        };
        if ((!Summary && !Row.HasField(TEXT("session_id"))) || !Bind(TEXT("session_id"), Session)) return TEXT("session_id");
        if (!Bind(TEXT("source"), Source) ||
            (!Source.IsEmpty() && !Source.Equals(TEXT("replay"), ESearchCase::CaseSensitive))) return TEXT("source");
        if (!Bind(TEXT("rig_hash"), Rig, 64)) return TEXT("rig_hash");
        if (!Bind(TEXT("run_id"), Run)) return TEXT("run_id");
        if (!Bind(TEXT("plan_hash"), Plan, 64)) return TEXT("plan_hash");
        const TCHAR* Key = TEXT("camera_ids");
        if (!Row.HasField(Key)) return Flight || !Cameras.IsEmpty() ? Key : nullptr;
        const TArray<TSharedPtr<FJsonValue>>* Ids = nullptr;
        if (!Row.TryGetArrayField(Key, Ids) || Ids->IsEmpty()) return Key;
        const bool Capture = First && Cameras.IsEmpty();
        if (!Capture && Ids->Num() != Cameras.Num()) return Key;
        for (int32 I = 0; I < Ids->Num(); ++I)
        {
            const auto& Item = (*Ids)[I];
            FString Id;
            if (!Item || Item->Type != EJson::String || !Item->TryGetString(Id) || Id.IsEmpty()) return Key;
            if (Capture)
            {
                // A legacy recording may lack the list. If supplied, check
                // uniqueness once and preserve that order across volumes.
                for (const FString& Seen : Cameras)
                    if (Seen.Equals(Id, ESearchCase::CaseSensitive)) return Key;
                Cameras.Add(MoveTemp(Id));
            }
            else if (!Id.Equals(Cameras[I], ESearchCase::CaseSensitive)) return Key;
        }
        return nullptr;
    }

    const TCHAR* Mismatch(const FRecordedSession& Other) const
    {
        constexpr auto Exact = ESearchCase::CaseSensitive;
        if (!Session.Equals(Other.Session, Exact)) return TEXT("session_id");
        if (!Source.Equals(Other.Source, Exact)) return TEXT("source");
        if (!Rig.Equals(Other.Rig, Exact)) return TEXT("rig_hash");
        if (!Run.Equals(Other.Run, Exact)) return TEXT("run_id");
        if (!Plan.Equals(Other.Plan, Exact)) return TEXT("plan_hash");
        if (Cameras.Num() != Other.Cameras.Num()) return TEXT("camera_ids");
        for (int32 I = 0; I < Cameras.Num(); ++I)
            if (!Cameras[I].Equals(Other.Cameras[I], Exact)) return TEXT("camera_ids");
        return nullptr;
    }
};

// A legacy recording can omit individual stamps, even for a whole
// volume. Retain the first and last declared value of each clock.
template<typename T>
struct TRecordedRange
{
    T First = 0, Last = 0;
    bool Present = false;

    bool Advance(T Value)
    {
        if (Present && Value <= Last) return false;
        if (!Present) First = Value;
        Last = Value;
        Present = true;
        return true;
    }

    bool Append(const TRecordedRange& Next)
    {
        if (!Next.Present) return true;
        if (!Advance(Next.First)) return false;
        Last = Next.Last;
        return true;
    }
};

struct FRecordedClock
{
    TRecordedRange<double> Time, Seconds;
    TRecordedRange<int64> Ns, SourceFrame;
    int64 Origin = 0;
    bool HasOrigin = false;

    bool BindOrigin(int64 Value)
    {
        if (HasOrigin && Origin != Value) return false;
        Origin = Value;
        HasOrigin = true;
        return true;
    }

    const TCHAR* Advance(const FJsonObject& Row, const FFarmFrame& Frame, int32 Local, int32 Global, bool Flight)
    {
        using FarmViewer::Integer;
        int64 Value;
        if (!Integer(Row, TEXT("frame"), Value) || Value != Local) return TEXT("frame");
        if ((Flight || Row.HasField(TEXT("global_frame"))) &&
            (!Integer(Row, TEXT("global_frame"), Value) || Value != Global)) return TEXT("global_frame");
        if (!Row.HasTypedField<EJson::Number>(TEXT("t")) || !Time.Advance(Frame.Time)) return TEXT("t");

        const bool HasNs = Flight || Row.HasField(TEXT("source_ns"));
        if (HasNs && (!Integer(Row, TEXT("source_ns"), Value) || Value < 0 || !Ns.Advance(Value))) return TEXT("source_ns");
        if ((Flight || Row.HasField(TEXT("source_frame"))) &&
            (!Integer(Row, TEXT("source_frame"), Value) || Value < 0 || !SourceFrame.Advance(Value))) return TEXT("source_frame");
        if (!Flight && !Row.HasField(TEXT("source_s"))) return nullptr;

        double Stamp = 0;
        if (!Row.HasTypedField<EJson::Number>(TEXT("source_s")) || !Row.TryGetNumberField(TEXT("source_s"), Stamp) ||
            !FMath::IsFinite(Stamp) || !Seconds.Advance(Stamp)) return TEXT("source_s");
        // Only pair stamps declared on this same row. plant_source_s may
        // repeat for off-tick poses sharing a sparse state.
        if (!HasNs) return nullptr;
        // Match Python round(source_s * 1e9) exactly, including ties to even.
        const double Scaled = FMath::Abs(Stamp * 1.e9);
        if (!FMath::IsFinite(Scaled) || Scaled > 9007199254740991.) return TEXT("source_s");
        int64 Rounded = int64(Scaled);
        const double Fraction = Scaled - double(Rounded);
        if (Fraction > .5 || (Fraction == .5 && (Rounded & 1))) ++Rounded;
        if (!BindOrigin((Stamp < 0 ? -Rounded : Rounded) - Ns.Last)) return TEXT("source_s/source_ns/origin_source_ns");
        return nullptr;
    }

    const TCHAR* Append(const FRecordedClock& Next)
    {
        if (!Time.Append(Next.Time)) return TEXT("t");
        if (!Ns.Append(Next.Ns)) return TEXT("source_ns");
        if (!SourceFrame.Append(Next.SourceFrame)) return TEXT("source_frame");
        if (!Seconds.Append(Next.Seconds)) return TEXT("source_s");
        if (Next.HasOrigin && !BindOrigin(Next.Origin)) return TEXT("origin_source_ns");
        return nullptr;
    }
};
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
    FRecordedSession Declared;
    bool HasOrigin = false, Legacy = false;
    int64 OriginNs = 0;
    auto MatchSite = [&](const FJsonObject& Row, bool Manifest, bool& Old) -> const TCHAR*
    {
        const bool Flight = Row.HasField(TEXT("run_id"));
        auto Matches = [&](const TCHAR* Key, const FString& Expected)
        {
            if (!Row.HasField(Key)) return Manifest && !Flight;
            return Row.HasTypedField<EJson::String>(Key) &&
                Row.GetStringField(Key).Equals(Expected, ESearchCase::CaseSensitive);
        };
        if ((Flight || Row.HasField(TEXT("scene"))) && !Matches(TEXT("scene"), Farm)) return TEXT("scene");
        if (!Matches(TEXT("layout_id"), Layout)) return TEXT("layout_id");
        if (!Matches(TEXT("layout_hash"), Hash)) return TEXT("layout_hash");
        int64 Rev;
        if ((!Manifest || Flight || Row.HasField(TEXT("layout_revision"))) &&
            (!FarmViewer::Integer(Row, TEXT("layout_revision"), Rev) || Rev != Revision)) return TEXT("layout_revision");
        bool Missing;
        if (const TCHAR* Key = FarmViewer::GeometryMismatch(Row, Scene, Missing)) return Key;
        if (Flight && Missing)
        {
            if (!Row.HasField(TEXT("mesh_version"))) return TEXT("mesh_version");
            if (!Row.HasField(TEXT("hall_hash"))) return TEXT("hall_hash");
            return TEXT("binding_hash");
        }
        Old |= Missing || !Flight;
        return nullptr;
    };
    if (Files.FileExists(*Summary))
    {
        FString Text;
        if (!FFileHelper::LoadFileToString(Text, *Summary) ||
            !FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text), Root) || !Root ||
            !Root->TryGetArrayField(TEXT("volumes"), List) || List->IsEmpty() ||
            !Root->TryGetNumberField(TEXT("state_count"), Total) || Total <= 0) return nullptr;
        const TCHAR* Problem = MatchSite(*Root, true, Legacy);
        if (!Problem) Problem = Declared.Check(*Root, true, true);
        if (!Problem && Root->HasField(TEXT("layout_digests")))
        {
            const TSharedPtr<FJsonObject>* Digests = nullptr;
            if (!Root->TryGetObjectField(TEXT("layout_digests"), Digests) || !*Digests) Problem = TEXT("layout_digests");
            else if ((*Digests)->HasField(TEXT("layout_hash")) &&
                     (!(*Digests)->HasTypedField<EJson::String>(TEXT("layout_hash")) ||
                      !(*Digests)->GetStringField(TEXT("layout_hash")).Equals(Hash, ESearchCase::CaseSensitive)))
                Problem = TEXT("layout_digests.layout_hash");
            else
            {
                bool Ignored;
                Problem = FarmViewer::GeometryMismatch(**Digests, Scene, Ignored);
            }
        }
        HasOrigin = Root->HasField(TEXT("origin_source_ns"));
        if (!Problem && (HasOrigin || !Declared.Run.IsEmpty()) && !FarmViewer::Integer(*Root, TEXT("origin_source_ns"), OriginNs))
            Problem = TEXT("origin_source_ns");
        if (Problem)
        {
            UE_LOG(LogFarm, Error, TEXT("Invalid recording field %s in %s"), Problem, *Summary);
            return nullptr;
        }
    }
    struct FPart
    {
        FString Header;
        int32 Length = 0;
        double Start = 0, End = 0;
        TArray<FFarmFrame> Rows;
        FRecordedSession Session;
        FRecordedClock Clock;
        bool bValid = false, bLegacy = false;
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
    auto Load = [&](int32 V)
    {
        auto& Part = Parts[V];
        Part.Session = Declared;
        if (HasOrigin) Part.Clock.BindOrigin(OriginNs);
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
            TSharedPtr<FJsonObject> Row;
            const TCHAR* Problem = nullptr;
            if (!FarmViewer::ReadRecordedHeader(FString(Line), Farm, F, Row) ||
                F.Count > Organs || int64(F.Offset) + 20*F.Count > Volume.Bytes) Problem = TEXT("state");
            if (!Problem) Problem = MatchSite(*Row, false, Part.bLegacy);
            if (!Problem) Problem = Part.Session.Check(*Row, false, !I);
            if (!Problem) Problem = Part.Clock.Advance(*Row, F, I, Volume.First + I, !Part.Session.Run.IsEmpty());
            if (Problem)
            {
                UE_LOG(LogFarm, Error, TEXT("Invalid recorded field %s in %s at global frame %d"),
                       Problem, *Part.Header, Volume.First+I);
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
    FRecordedClock Combined;
    for (int32 V = 0; V < Count; ++V)
    {
        const auto& Part = Parts[V];
        const TCHAR* Problem = Part.bValid ? nullptr : TEXT("volume");
        if (!Problem && V) Problem = Part.Session.Mismatch(Parts[0].Session);
        if (!Problem) Problem = Combined.Append(Part.Clock);
        if (Problem)
        {
            UE_LOG(LogFarm, Error, TEXT("Invalid recording volume or seam %s in %s"), Problem, *Part.Header);
            return nullptr;
        }
        Legacy |= Part.bLegacy;
    }
    if (Legacy) UE_LOG(LogFarm, Warning, TEXT("Legacy recording %s lacks full flight, geometry or clock metadata. Validated supplied fields."), *Folder);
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
