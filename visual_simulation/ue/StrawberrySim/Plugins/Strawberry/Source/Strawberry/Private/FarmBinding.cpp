// A visual cluster can have fewer joints and different roots than the field
// generator. Keep the authoritative organ order and remap only the display.
#include "FarmBinding.h"

#include "FarmMap.h"
#include "FarmSitePlan.h"
#include "Algo/BinarySearch.h"
#include "Dom/JsonObject.h"
#include "HAL/FileManager.h"
#include "Misc/FileHelper.h"

THIRD_PARTY_INCLUDES_START
#include <openssl/sha.h>
THIRD_PARTY_INCLUDES_END

namespace FarmBinding
{
using FList = TArray<TSharedPtr<FJsonValue>>;

// Little-endian organs.bin, indexed by the zero-based solver record number.
struct FRecord
{
    uint32 Kind;
    float Root[3], Tip[3], Normal[3], Area;
};
static_assert(sizeof(FRecord) == 44 && PLATFORM_LITTLE_ENDIAN);

const TCHAR* const Kinds[] = {TEXT("leaf"), TEXT("small"), TEXT("flower"), TEXT("fruit")};

int32 KindOf(const FJsonObject& Object)
{
    FString Name;
    if (Object.TryGetStringField(TEXT("kind"), Name))
        for (int32 I = 0; I < UE_ARRAY_COUNT(Kinds); ++I)
            if (Name.Equals(Kinds[I])) return I;
    return INDEX_NONE;
}

bool Number(const FJsonObject& O, const TCHAR* Key, double& Value)
{
    return O.HasTypedField<EJson::Number>(Key) && O.TryGetNumberField(Key, Value) && FMath::IsFinite(Value);
}

bool Integer(const FJsonObject& O, const TCHAR* Key, int32& Value)
{
    double N;
    if (!Number(O, Key, N) || N < MIN_int32 || N > MAX_int32 || double(int32(N)) != N) return false;
    Value = int32(N);
    return true;
}

bool Vector(const FJsonObject& O, const TCHAR* Key, FVector& V)
{
    const FList* List;
    if (!O.TryGetArrayField(Key, List) || List->Num() != 3) return false;
    for (int32 I = 0; I < 3; ++I)
    {
        const auto& Item = (*List)[I];
        if (!Item || Item->Type != EJson::Number || !Item->TryGetNumber(V[I]) || !FMath::IsFinite(V[I]))
            return false;
    }
    return true;
}

FVector Centimetres(const FVector& ENU)
{
    return FVector(ENU.X, -ENU.Y, ENU.Z) * 100.;
}

bool Valid(const FRecord& Rec, const FFarmMapRack& Rack, int32 Level, int32 NormalY)
{
    if (Rec.Kind >= UE_ARRAY_COUNT(Kinds) || !FMath::IsFinite(Rec.Area) || Rec.Area <= 0)
        return false;
    double Norm = 0, SpanSquared = 0;
    for (int32 I = 0; I < 3; ++I)
    {
        if (!FMath::IsFinite(Rec.Root[I]) || !FMath::IsFinite(Rec.Tip[I]) || !FMath::IsFinite(Rec.Normal[I]))
            return false;
        Norm += FMath::Square(double(Rec.Normal[I]));
        SpanSquared += FMath::Square(double(Rec.Tip[I]) - Rec.Root[I]);
    }
    // The fruit spring can start on a raised runner instead of the soil.
    // Check the declared face and level even when the byte hash is correct.
    const double IntoFace = (Rec.Root[1] - Rack.Y) * NormalY;
    const double Height = Rec.Root[2] - (Rack.FirstLip + Rack.Pitch * Level);
    return SpanSquared > 0. && FMath::Abs(Norm - 1.) < .001 && Rec.Root[0] >= Rack.X - .001 &&
           Rec.Root[0] <= Rack.X + Rack.Length() + .001 && IntoFace >= -.001 &&
           IntoFace <= .5 * Rack.Depth + .001 && Height > -.1 && Height < Rack.Pitch - .1;
}
} // namespace FarmBinding

int32 FFarmBinding::FRow::Nearest(int32 Kind, const FVector& Root, const FVector& Tip) const
{
    const auto& List = ByKind[Kind];
    const int32 Split = Algo::LowerBoundBy(List, Root.X, [](const FOrgan& O) { return O.Root.X; });
    double Best = TNumericLimits<double>::Max();
    int32 Id = INDEX_NONE;
    // Prefer the same crown, then distinguish shoots by their tips. Root X
    // alone gives a lower bound, so each outward walk stops at a proven cut.
    for (int32 Step : {-1, 1})
    {
        for (int32 I = Step < 0 ? Split - 1 : Split; List.IsValidIndex(I); I += Step)
        {
            const FOrgan& O = List[I];
            if (2. * FMath::Square(O.Root.X - Root.X) > Best) break;
            const double Score = 2. * FVector::DistSquared(O.Root, Root) + FVector::DistSquared(O.Tip, Tip);
            if (Score < Best || (Score == Best && O.Id < Id))
            {
                Best = Score;
                Id = O.Id;
            }
        }
    }
    return Id;
}

bool FFarmBinding::Open(const FFarmMap& Map, const FJsonObject* Scene, const FString& FieldFolder, FString& Error)
{
    using namespace FarmBinding;
    Organs = 0;
    Rows.Reset();
    Indices.Reset();
    Flowers.Reset();
    Error.Reset();
    auto Fail = [&](const FString& Detail)
    {
        Error = FString::Printf(TEXT("%s / organs.bin: %s"), *FieldFolder, *Detail);
        Rows.Reset();
        return false;
    };

    TMap<FString, int32> Racks, Aisles;
    for (int32 I = 0; I < Map.Racks.Num(); ++I) Racks.Add(Map.Racks[I].Id, I);
    for (int32 A = 0; A < Map.Aisles.Num(); ++A)
    {
        const auto& Aisle = Map.Aisles[A];
        Aisles.Add(Aisle.Id, A);
        for (bool bNorth : {false, true})
        {
            const int32* RackIndex = Racks.Find(bNorth ? Aisle.NorthRack : Aisle.SouthRack);
            if (!RackIndex) return Fail(TEXT("unresolved rack in ") + Aisle.Id);
            const auto& Rack = Map.Racks[*RackIndex];
            for (int32 L = 0; L < Rack.Levels; ++L)
            {
                auto& Row = Rows.Add(FIntVector(A, *RackIndex, L));
                Row.AisleY = -100. * Aisle.Y;
                Row.bNorth = bNorth;
                Row.Crop = Rack.Species.IsEmpty() ? Map.Species : Rack.Species;
            }
        }
    }
    if (!Scene)
    {
        Organs = 1;
        return true;
    }

    int32 Count, Stride;
    FString Hash;
    TArray<FString> Names;
    const FList* Parts;
    if (!Integer(*Scene, TEXT("organ_count"), Count) || Count <= 0 || Count > 1000000 ||
        !Integer(*Scene, TEXT("organ_stride"), Stride) || Stride != sizeof(FRecord) ||
        !Scene->TryGetStringField(TEXT("organ_hash"), Hash) || Hash.Len() != SHA256_DIGEST_LENGTH * 2 ||
        !Scene->TryGetStringArrayField(TEXT("organ_kinds"), Names) || Names.Num() != UE_ARRAY_COUNT(Kinds) ||
        !Scene->TryGetArrayField(TEXT("parts"), Parts))
        return Fail(TEXT("invalid organ table header"));
    for (int32 I = 0; I < Names.Num(); ++I)
        if (!Names[I].Equals(Kinds[I])) return Fail(TEXT("unexpected organ kind order"));

    const FString Path = FieldFolder / TEXT("organs.bin");
    TArray<uint8> Bytes;
    if (IFileManager::Get().FileSize(*Path) != Count * Stride ||
        !FFileHelper::LoadFileToArray(Bytes, *Path) || Bytes.Num() != Count * Stride)
        return Fail(TEXT("missing file or count/stride mismatch"));
    uint8 Digest[SHA256_DIGEST_LENGTH];
    if (!SHA256(Bytes.GetData(), Bytes.Num(), Digest) ||
        !Hash.Equals(BytesToHex(Digest, UE_ARRAY_COUNT(Digest)), ESearchCase::IgnoreCase))
        return Fail(TEXT("organ_hash does not match SHA-256 of the field data"));

    TBitArray<> Seen(false, Count);
    int32 Assigned = 0;
    for (int32 P = 0; P < Parts->Num(); ++P)
    {
        const auto& Entry = (*Parts)[P];
        const TSharedPtr<FJsonObject>* Obj;
        int32 Begin, Size;
        if (!Entry || !Entry->TryGetObject(Obj) || !*Obj ||
            !Integer(**Obj, TEXT("begin"), Begin) || !Integer(**Obj, TEXT("count"), Size) ||
            Begin < 0 || Size < 0 || Begin > Count - Size)
            return Fail(FString::Printf(TEXT("invalid range at parts[%d]"), P));
        if (Size == 0) continue;
        FString RackId, AisleId, Species;
        int32 Level, Normal;
        if (!(*Obj)->TryGetStringField(TEXT("rack_id"), RackId) ||
            !(*Obj)->TryGetStringField(TEXT("aisle_id"), AisleId) ||
            !(*Obj)->TryGetStringField(TEXT("species"), Species) ||
            !Integer(**Obj, TEXT("level"), Level) || Level < 1 || !Integer(**Obj, TEXT("normal_y"), Normal) ||
            !Racks.Contains(RackId) || !Aisles.Contains(AisleId))
            return Fail(FString::Printf(TEXT("invalid crop assignment at parts[%d]"), P));
        const int32 Rack = Racks[RackId];
        auto* Row = Rows.Find(FIntVector(Aisles[AisleId], Rack, Level - 1));
        if (!Row || Normal != (Row->bNorth ? -1 : 1) || !Row->Crop.Equals(Species))
            return Fail(FString::Printf(TEXT("mismatched face, level or crop at parts[%d]"), P));

        for (int32 Id = Begin; Id < Begin + Size; ++Id)
        {
            FRecord Rec;
            FMemory::Memcpy(&Rec, Bytes.GetData() + Id * Stride, sizeof(Rec));
            if (Seen[Id] || !Valid(Rec, Map.Racks[Rack], Level - 1, Normal))
                return Fail(FString::Printf(TEXT("invalid or duplicate organ %d in parts[%d]"), Id, P));
            Seen[Id] = true;
            const FVector Root(Rec.Root[0], Rec.Root[1], Rec.Root[2]);
            const FVector Tip(Rec.Tip[0], Rec.Tip[1], Rec.Tip[2]);
            Row->ByKind[Rec.Kind].Add(FOrgan{Centimetres(Root), Centimetres(Tip), Id});
        }
        Assigned += Size;
    }
    if (Assigned != Count) return Fail(TEXT("unassigned organs in scene.json"));
    for (auto& Item : Rows)
    {
        int32 Total = 0;
        for (auto& List : Item.Value.ByKind)
        {
            List.Sort([](const FOrgan& A, const FOrgan& B) { return A.Root.X < B.Root.X; });
            Total += List.Num();
        }
        if (!Total) return Fail(TEXT("missing rack face or level ") + Item.Key.ToString());
    }
    Organs = Count;
    return true;
}

bool FFarmBinding::Place(const FFarmSiteInstance& Instance, const FJsonObject& Part, float& Base, FString& Error)
{
    using namespace FarmBinding;
    Base = 0;
    const int32 First = Indices.Num();
    const int32 FirstFlower = Flowers.Num();
    auto Fail = [&](const TCHAR* Detail)
    {
        Error = FString::Printf(TEXT("%s at aisle %d rack %d level %d: %s"), *Instance.Name, Instance.Aisle,
                                Instance.Rack, Instance.Level + 1, Detail);
        Indices.SetNum(First, EAllowShrinking::No);
        Flowers.SetNum(FirstFlower, EAllowShrinking::No);
        return false;
    };
    const FRow* Row = Rows.Find(FIntVector(Instance.Aisle, Instance.Rack, Instance.Level));
    const FTransform& T = Instance.Placement;
    const FVector Scale = T.GetScale3D();
    if (!Organs || !Row || Row->bNorth != Instance.bNorth || !T.IsValid() || Scale.GetMin() <= 0.)
        return Fail(TEXT("invalid placement or rack face"));

    const FList *Joints, *Blooms, *Plants;
    FString Crop, Name;
    int32 Count;
    if (!Part.TryGetStringField(TEXT("name"), Name) || !Name.Equals(Instance.Name) ||
        !Part.TryGetStringField(TEXT("crop"), Crop) || !Crop.Equals(Row->Crop) ||
        !Part.TryGetArrayField(TEXT("plants"), Plants) || Plants->Num() != Instance.PlantCount ||
        !Part.TryGetArrayField(TEXT("joints"), Joints) || !Part.TryGetArrayField(TEXT("flowers"), Blooms) ||
        !Integer(Part, TEXT("count"), Count) || Count <= 0 || Joints->Num() != Count)
        return Fail(TEXT("inconsistent crop metadata"));
    // The lookup texture is 256 texels wide, with one float per local joint.
    if (Count > 256 * 16384 - First) return Fail(TEXT("organ lookup texture capacity exceeded"));

    for (const auto& Value : *Joints)
    {
        const TSharedPtr<FJsonObject>* Joint;
        FVector Root, Tip;
        if (!Value || !Value->TryGetObject(Joint) || !*Joint ||
            !Vector(**Joint, TEXT("root"), Root) || !Vector(**Joint, TEXT("tip"), Tip))
            return Fail(TEXT("invalid joint coordinates"));
        const int32 Kind = KindOf(**Joint);
        if (Kind == INDEX_NONE || Root.Equals(Tip, 1.e-7)) return Fail(TEXT("invalid joint kind or length"));
        const int32 Id = Row->Nearest(Kind, T.TransformPosition(Centimetres(Root)),
                                           T.TransformPosition(Centimetres(Tip)));
        Indices.Add(float(Id)); // INDEX_NONE also makes static layouts skip WPO.
    }
    for (const auto& Value : *Blooms)
    {
        const TSharedPtr<FJsonObject>* Bloom;
        FVector Center, Normal, Lever;
        double Weight;
        int32 J;
        if (!Value || !Value->TryGetObject(Bloom) || !*Bloom ||
            !Vector(**Bloom, TEXT("center"), Center) || !Vector(**Bloom, TEXT("normal"), Normal) ||
            !Vector(**Bloom, TEXT("lever"), Lever) || !Number(**Bloom, TEXT("weight"), Weight) ||
            Weight < 0. || Weight > 1. || !Integer(**Bloom, TEXT("joint"), J) || !Joints->IsValidIndex(J) ||
            KindOf(*(*Joints)[J]->AsObject()) != 2)
            return Fail(TEXT("invalid flower anchor or joint"));
        // Reflect ENU into UE once, then apply the instance. Normal uses
        // inverse scale, and only the centre receives the translation.
        FFarmBloom& F = Flowers.AddDefaulted_GetRef();
        F.Center = T.TransformPosition(Centimetres(Center));
        F.Normal = T.TransformVectorNoScale(Centimetres(Normal) / Scale).GetSafeNormal();
        F.Lever = T.TransformVector(Centimetres(Lever));
        F.Weight = float(Weight);
        F.Joint = int32(Indices[First + J]);
        F.FloorZ = -.03;
        F.ToAisle = Instance.bNorth ? FVector::RightVector : -FVector::RightVector;
        F.AisleDistance = (Row->AisleY - F.Center.Y) * F.ToAisle.Y;
        if (F.Normal.IsNearlyZero() || !(F.AisleDistance > 0.)) return Fail(TEXT("unreachable flower"));
    }
    // Canopy.ush uses a one-based signed base. Zero is reserved for legacy meshes.
    Base = float(First + 1) * (Instance.bNorth ? 1.f : -1.f);
    return true;
}
