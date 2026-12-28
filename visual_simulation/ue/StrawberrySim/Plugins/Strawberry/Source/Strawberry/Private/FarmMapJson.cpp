// Strict L1 IO. All geometry remains in ENU metres. Unknown source metadata
// survives a round trip and derived hashes never survive an edit.
#include "FarmMap.h"
#include "HAL/FileManager.h"
#include "Misc/FileHelper.h"
#include "Serialization/JsonSerializer.h"

namespace FarmMapJson
{
using Obj = TSharedPtr<FJsonObject>;
using Values = TArray<TSharedPtr<FJsonValue>>;

struct Reader
{
    FString Error;
    FString Path = TEXT("layout");

    void Bad(const TCHAR* Key)
    {
        if (Error.IsEmpty()) Error = Path + TEXT(".") + Key + TEXT(" 缺失或格式无效");
    }

    FString Text(const Obj& O, const TCHAR* Key, const TCHAR* Default = nullptr)
    {
        if (Default && !O->HasField(Key)) return Default;
        FString S;
        if (!O->HasTypedField<EJson::String>(Key) || !O->TryGetStringField(Key, S) || S.Len() > 128) Bad(Key);
        return S;
    }

    double Number(const Obj& O, const TCHAR* Key)
    {
        double V = 0;
        if (!O->HasTypedField<EJson::Number>(Key) || !O->TryGetNumberField(Key, V) || !FMath::IsFinite(V)) Bad(Key);
        return V;
    }

    int32 Integer(const Obj& O, const TCHAR* Key)
    {
        const double V = Number(O, Key);
        if (V < MIN_int32 || V > MAX_int32 || FMath::TruncToDouble(V) != V) { Bad(Key); return 0; }
        return int32(V);
    }

    bool Bool(const Obj& O, const TCHAR* Key)
    {
        bool V = false;
        if (!O->HasTypedField<EJson::Boolean>(Key) || !O->TryGetBoolField(Key, V)) Bad(Key);
        return V;
    }

    Obj Child(const Obj& O, const TCHAR* Key, bool Optional = false)
    {
        const Obj* ChildObject;
        if (O->TryGetObjectField(Key, ChildObject) && *ChildObject) return *ChildObject;
        if (!Optional || O->HasField(Key)) Bad(Key);
        return MakeShared<FJsonObject>();
    }

    FVector4d Tuple(const Obj& O, const TCHAR* Key, int32 N)
    {
        FVector4d V(0, 0, 0, 0);
        const Values* List;
        if (!O->TryGetArrayField(Key, List) || List->Num() != N) { Bad(Key); return V; }
        for (int32 I = 0; I < N; ++I)
        {
            const auto& Item = (*List)[I];
            if (!Item || Item->Type != EJson::Number || !Item->TryGetNumber(V[I]) || !FMath::IsFinite(V[I])) Bad(Key);
        }
        return V;
    }

    FVector2D Pair(const Obj& O, const TCHAR* Key)
    {
        const auto V = Tuple(O, Key, 2);
        return {V.X, V.Y};
    }

    template <typename F>
    void Each(const Obj& O, const TCHAR* Key, int32 MaxCount, F Func, bool Optional = false)
    {
        if (Optional && !O->HasField(Key)) return;
        const Values* List;
        if (!O->TryGetArrayField(Key, List) || List->Num() > MaxCount) { Bad(Key); return; }
        const FString Before = Path;
        for (int32 I = 0; I < List->Num() && Error.IsEmpty(); ++I)
        {
            const auto& Item = (*List)[I];
            if (!Item || Item->Type != EJson::Object || !Item->AsObject()) { Bad(Key); break; }
            Path = FString::Printf(TEXT("%s.%s[%d]"), *Before, Key, I);
            Func(Item->AsObject());
        }
        Path = Before;
    }

    void Defects(const Obj& O, TArray<FFarmMapDefect>& Out)
    {
        Each(O, TEXT("defects"), 64, [&](const Obj& D)
        {
            auto& V = Out.AddDefaulted_GetRef();
            V.Kind = Text(D, TEXT("kind"));
            if (D->Values.Num() != 1 + int32(D->HasField(TEXT("rect"))) + int32(D->HasField(TEXT("strength"))) +
                                   int32(D->HasField(TEXT("seed"))))
                return Bad(TEXT("仅支持 kind、rect、strength、seed"));
            if (D->HasField(TEXT("rect")))
            {
                const auto UV = Tuple(D, TEXT("rect"), 4);
                V.Min = {UV.X, UV.Y};
                V.Max = {UV.Z, UV.W};
            }
            if (D->HasField(TEXT("strength"))) V.Strength = Number(D, TEXT("strength"));
            if (D->HasField(TEXT("seed"))) V.Seed = Integer(D, TEXT("seed"));
        }, true);
    }

    void CheckPrint(const Obj& Object)
    {
        for (const TCHAR* Key : {TEXT("texture"), TEXT("editable_texture"), TEXT("segment")})
            if (Object->HasField(Key)) Bad(Key);
    }

    void Markers(const Obj& O, const TCHAR* Key, TArray<FFarmMapTag>& Out)
    {
        Each(O, Key, 587, [&](const Obj& T)
        {
            auto& M = Out.AddDefaulted_GetRef();
            CheckPrint(T);
            if (T->HasField(TEXT("z")) && Number(T, TEXT("z")) != 0) Bad(TEXT("z"));
            if (T->HasField(TEXT("border_cells")) && Number(T, TEXT("border_cells")) < 0) Bad(TEXT("border_cells"));
            if (T->HasField(TEXT("occlusion")) && !FMath::IsWithinInclusive(Number(T, TEXT("occlusion")), 0., 1.))
                Bad(TEXT("occlusion"));
            M.Source = T;
            M.Id = Integer(T, TEXT("id"));
            M.Aisle = Text(T, TEXT("aisle_id"));
            M.Anchor = Text(T, TEXT("anchor"), TEXT("world"));
            M.Centre = {Number(T, TEXT("x")), Number(T, TEXT("y"))};
            M.Size = Number(T, TEXT("size"));
            M.Yaw = T->HasField(TEXT("yaw_deg")) ? Number(T, TEXT("yaw_deg")) : 0;
            M.Surface = Text(T, TEXT("surface"), TEXT("floor"));
            if (!Text(T, TEXT("family"), TEXT("tag36h11")).Equals(TEXT("tag36h11"))) Bad(TEXT("family"));
            if (FCString::Strcmp(Key, TEXT("tags")) == 0) Defects(T, M.Defects);
        });
    }

    void Read(FFarmMap& M)
    {
        const Obj& O = M.Root;
        M.LoadedDraft = O->HasField(TEXT("draft")) && Bool(O, TEXT("draft"));
        M.Farm = Text(O, TEXT("farm"));
        M.LayoutId = Text(O, TEXT("layout_id"));
        M.Revision = Integer(O, TEXT("revision"));
        M.Generator = Text(O, TEXT("generator_version"));
        M.Seed = Integer(O, TEXT("seed"));
        if (Integer(O, TEXT("schema_version")) != 1 || !M.Generator.Equals(TEXT("farm-layout-v1")) ||
            !Text(O, TEXT("units")).Equals(TEXT("m")))
        {
            Error = TEXT("需要 schema_version 1、farm-layout-v1 和米制坐标");
            return;
        }
        if (!M.Farm.Equals(TEXT("fuyang")) && !M.Farm.Equals(TEXT("jiande"))) { Bad(TEXT("farm")); return; }
        if (M.LayoutId.TrimStartAndEnd().IsEmpty()) Bad(TEXT("layout_id"));
        if (M.Revision <= 0) Bad(TEXT("revision"));
        if (M.Seed < 0) Bad(TEXT("seed"));
        const FVector4d Origin = Tuple(O, TEXT("origin"), 3);
        M.Origin = FVector(Origin.X, Origin.Y, Origin.Z);
        if (!M.Origin.IsZero()) Bad(TEXT("origin"));
        const Obj H = Child(O, TEXT("hall")), C = Child(O, TEXT("crop")), P = Child(O, TEXT("pad"));
        Path = TEXT("hall");
        M.West = Number(H, TEXT("west_x_m"));
        M.East = Number(H, TEXT("east_x_m"));
        M.South = Number(H, TEXT("south_y_m"));
        M.North = Number(H, TEXT("north_y_m"));
        M.Height = Number(H, TEXT("height_m"));
        // At 2^17 cm a float spacing exceeds our .01 cm fixture check.
        // Even an invalid draft reaches Fit and the lamp preview, before
        // the assembly budget is checked. Keep the previous document intact.
        if (!M.WithinLampPrecision())
        {
            Error = TEXT("厂房边界或净高超出本机灯位精度范围，请检查米制坐标");
            return;
        }
        Path = TEXT("pad");
        M.Pad = {Number(P, TEXT("x")), Number(P, TEXT("y"))};
        M.Radius = Number(P, TEXT("radius_m"));
        Path = TEXT("crop");
        M.Species = Text(C, TEXT("species"));
        M.CropHeight = Number(C, TEXT("height_m"));
        M.PlantsPerM = Number(C, TEXT("plants_per_m"));
        const auto Reach = Pair(C, TEXT("encroachment_m"));
        M.MinReach = Reach.X;
        M.MaxReach = Reach.Y;
        Path = TEXT("layout");
        M.Rails = Bool(O, TEXT("rails"));
        M.Lights = Bool(O, TEXT("lights"));
        Each(O, TEXT("racks"), 128, [&](const Obj& R)
        {
            auto& B = M.Racks.AddDefaulted_GetRef();
            B.Source = R;
            B.Id = Text(R, TEXT("id"));
            B.X = Number(R, TEXT("x"));
            B.Y = Number(R, TEXT("y"));
            B.Yaw = Number(R, TEXT("yaw_deg"));
            B.Bays = Integer(R, TEXT("bays"));
            B.BayLength = Number(R, TEXT("bay_length_m"));
            B.Depth = Number(R, TEXT("depth_m"));
            B.Levels = Integer(R, TEXT("levels"));
            B.FirstLip = Number(R, TEXT("first_lip_m"));
            B.Pitch = Number(R, TEXT("pitch_m"));
            if (B.Bays > 2048 || B.Levels > 128 || B.Bays < 0 || B.Levels < 0) Bad(TEXT("bays / levels"));
            if (R->HasField(TEXT("crop")))
            {
                const auto Crop = Child(R, TEXT("crop"));
                B.Species = Text(Crop, TEXT("species"), TEXT(""));
                if (Crop->HasField(TEXT("species")) && B.Species.IsEmpty()) Bad(TEXT("crop.species"));
                if (Crop->HasField(TEXT("height_m"))) B.CropHeight = Number(Crop, TEXT("height_m"));
                if (Crop->HasField(TEXT("plants_per_m"))) B.PlantsPerM = Number(Crop, TEXT("plants_per_m"));
                if (Crop->HasField(TEXT("height_m")) && B.CropHeight < 0) Bad(TEXT("crop.height_m"));
                if (Crop->HasField(TEXT("plants_per_m")) && B.PlantsPerM < 0) Bad(TEXT("crop.plants_per_m"));
                if (Crop->HasField(TEXT("encroachment_m")))
                {
                    const auto Span = Pair(Crop, TEXT("encroachment_m"));
                    B.MinReach = Span.X;
                    B.MaxReach = Span.Y;
                    if (B.MinReach < 0 || B.MaxReach < 0) Bad(TEXT("crop.encroachment_m"));
                }
            }
        });
        Each(O, TEXT("aisles"), 128, [&](const Obj& A)
        {
            auto& B = M.Aisles.AddDefaulted_GetRef();
            B.Source = A;
            B.Id = Text(A, TEXT("id"));
            B.SouthRack = Text(A, TEXT("south_rack"));
            B.NorthRack = Text(A, TEXT("north_rack"));
            B.WestOpen = Bool(A, TEXT("west_open"));
            B.EastOpen = Bool(A, TEXT("east_open"));
        });
        Markers(O, TEXT("tags"), M.Tags);
        M.FollowTags = !O->HasField(TEXT("configured_tags"));
        if (!M.FollowTags) Markers(O, TEXT("configured_tags"), M.ConfiguredTags);
        Each(O, TEXT("lines"), 4096, [&](const Obj& L)
        {
            CheckPrint(L);
            auto& B = M.Lines.AddDefaulted_GetRef();
            B.Source = L;
            B.Id = Text(L, TEXT("id"));
            B.Aisle = Text(L, TEXT("aisle_id"));
            B.Anchor = Text(L, TEXT("anchor"), TEXT("world"));
            if (L->HasField(TEXT("points")))
            {
                const Values* Points;
                if (L->HasField(TEXT("start")) || L->HasField(TEXT("end")) ||
                    !L->TryGetArrayField(TEXT("points"), Points) || Points->Num() < 2 || Points->Num() > 2048)
                    return Bad(TEXT("points"));
                for (int32 I = 0; I < Points->Num(); ++I)
                {
                    const Values* XY;
                    FVector2D V;
                    if (!(*Points)[I] || !(*Points)[I]->TryGetArray(XY) || XY->Num() != 2 ||
                        (*XY)[0]->Type != EJson::Number || (*XY)[1]->Type != EJson::Number ||
                        !(*XY)[0]->TryGetNumber(V.X) || !(*XY)[1]->TryGetNumber(V.Y) || V.ContainsNaN())
                        return Bad(TEXT("points"));
                    if (I == 0) B.Start = V;
                    else if (I == Points->Num() - 1) B.End = V;
                    else B.Knots.Add(V);
                }
            }
            else
            {
                B.Start = Pair(L, TEXT("start"));
                B.End = Pair(L, TEXT("end"));
            }
            if (L->HasField(TEXT("width"))) B.Width = Number(L, TEXT("width"));
            if (L->HasField(TEXT("offset"))) B.Offset = Number(L, TEXT("offset"));
            if (L->HasField(TEXT("bend"))) B.Bend = Number(L, TEXT("bend"));
            B.Material = Text(L, TEXT("material"), TEXT("tape"));
            if (L->HasField(TEXT("color")))
            {
                const auto Bgr = Tuple(L, TEXT("color"), 3);
                for (int32 J = 0; J < 3; ++J)
                    if (Bgr[J] < 0 || Bgr[J] > 255 || FMath::TruncToDouble(Bgr[J]) != Bgr[J]) return Bad(TEXT("color"));
                B.Colour = FColor(uint8(Bgr.Z), uint8(Bgr.Y), uint8(Bgr.X));
            }
            Defects(L, B.Defects);
        });
        Each(O, TEXT("targets"), 4096, [&](const Obj& T)
        {
            auto& B = M.Targets.AddDefaulted_GetRef();
            B.Source = T;
            B.Id = Integer(T, TEXT("id"));
            B.bCentre = T->HasField(TEXT("center"));
            B.bSize = T->HasField(TEXT("size"));
            if (T->Values.Num() != 1 + int32(B.bCentre) + int32(B.bSize)) return Bad(TEXT("仅支持 id、center、size"));
            if (B.bCentre) B.Centre = FVector(Tuple(T, TEXT("center"), 3));
            if (B.bSize) B.Size = FVector(Tuple(T, TEXT("size"), 3));
        }, true);
        const Obj R = Child(O, TEXT("route"));
        Path = TEXT("route");
        M.RouteVersion = Integer(R, TEXT("version"));
        if (!R->TryGetStringArrayField(TEXT("aisle_ids"), M.Route) || M.Route.Num() > 128) Bad(TEXT("aisle_ids"));
        M.Direction = Text(R, TEXT("direction"));
        M.Calibration = Text(R, TEXT("calibration"));
        if (R->HasField(TEXT("levels")))
        {
            const Values* Levels;
            if (!R->TryGetArrayField(TEXT("levels"), Levels) || Levels->IsEmpty() || Levels->Num() > 128)
                return Bad(TEXT("levels"));
            for (const auto& Item : *Levels)
            {
                double N = 0;
                if (!Item || Item->Type != EJson::Number || !Item->TryGetNumber(N) || !FMath::IsFinite(N) ||
                    N < 1 || N > MAX_int32 || FMath::TruncToDouble(N) != N) return Bad(TEXT("levels"));
                M.RouteLevels.Add(int32(N));
            }
        }
        M.HasWaypoints = R->HasField(TEXT("waypoints"));
        Each(R, TEXT("waypoints"), 32768, [&](const Obj& W)
        {
            auto& Point = M.Waypoints.AddDefaulted_GetRef();
            Point.XY = {Number(W, TEXT("x")), Number(W, TEXT("y"))};
            Point.Aisle = Text(W, TEXT("aisle_id"), TEXT(""));
            Point.Kind = Text(W, TEXT("kind"), TEXT(""));
            Number(W, TEXT("z"));
            if (W->HasField(TEXT("yaw_deg"))) Number(W, TEXT("yaw_deg"));
            for (const auto* Key : {TEXT("inspection"), TEXT("inserted"), TEXT("continue_window")})
                if (W->HasField(Key)) Bool(W, Key);
            int32 Id = INDEX_NONE;
            if (W->HasField(TEXT("tag_id")) && !W->HasTypedField<EJson::Null>(TEXT("tag_id")))
            {
                Id = Integer(W, TEXT("tag_id"));
                if (Id < 0) Bad(TEXT("tag_id"));
            }
            Point.TagId = Id;
        }, true);
        Path = TEXT("presentation");
        const auto D = Child(O, TEXT("presentation"), true);
        auto& V = M.Display;
        if (D->HasField(TEXT("density"))) V.Vigor = Number(D, TEXT("density"));
        if (D->HasField(TEXT("fruit_set"))) V.FruitSet = Number(D, TEXT("fruit_set"));
        if (D->HasField(TEXT("bloom_rate"))) V.BloomRate = Number(D, TEXT("bloom_rate"));
        if (D->HasField(TEXT("ripeness"))) V.Ripeness = Number(D, TEXT("ripeness"));
        if (D->HasField(TEXT("leaf_age"))) V.LeafAge = Number(D, TEXT("leaf_age"));
        if (D->HasField(TEXT("irrigation"))) V.Drip = Bool(D, TEXT("irrigation"));
        if (D->HasField(TEXT("power"))) V.Cables = Bool(D, TEXT("power"));
        if (D->HasField(TEXT("bees"))) V.Bees = Bool(D, TEXT("bees"));
        if (D->HasField(TEXT("petals"))) V.Petals = Bool(D, TEXT("petals"));
    }
};

Obj Copy(const Obj& Source)
{
    Obj Result = MakeShared<FJsonObject>();
    if (Source) FJsonObject::Duplicate(Source, Result);
    return Result;
}

Obj Sub(const Obj& Parent, const TCHAR* Key)
{
    const Obj* Child;
    if (Parent->TryGetObjectField(Key, Child) && *Child) return *Child;
    Obj Result = MakeShared<FJsonObject>();
    Parent->SetObjectField(Key, Result);
    return Result;
}

Values Numbers(std::initializer_list<double> Input)
{
    Values Out;
    for (const auto N : Input) Out.Add(MakeShared<FJsonValueNumber>(N));
    return Out;
}

template <typename T, typename F>
void Array(const Obj& Parent, const TCHAR* Key, const TArray<T>& Items, F Write)
{
    Values V;
    for (const auto& Item : Items)
    {
        Obj O = Copy(Item.Source);
        Write(Item, O);
        V.Add(MakeShared<FJsonValueObject>(O));
    }
    Parent->SetArrayField(Key, MoveTemp(V));
}

void Defects(const Obj& Parent, const TArray<FFarmMapDefect>& Items)
{
    if (Items.IsEmpty()) return Parent->RemoveField(TEXT("defects"));
    Values V;
    for (const auto& Item : Items)
    {
        auto D = MakeShared<FJsonObject>();
        D->SetStringField(TEXT("kind"), Item.Kind);
        D->SetArrayField(TEXT("rect"), Numbers({Item.Min.X, Item.Min.Y, Item.Max.X, Item.Max.Y}));
        D->SetNumberField(TEXT("strength"), Item.Strength);
        D->SetNumberField(TEXT("seed"), Item.Seed);
        V.Add(MakeShared<FJsonValueObject>(D));
    }
    Parent->SetArrayField(TEXT("defects"), MoveTemp(V));
}

void WriteTag(const FFarmMapTag& T, const Obj& O)
{
    O->SetNumberField(TEXT("id"), T.Id);
    O->SetNumberField(TEXT("x"), T.Centre.X);
    O->SetNumberField(TEXT("y"), T.Centre.Y);
    O->SetNumberField(TEXT("size"), T.Size);
    O->SetNumberField(TEXT("yaw_deg"), T.Yaw);
    O->SetStringField(TEXT("aisle_id"), T.Aisle);
    O->SetStringField(TEXT("anchor"), T.Anchor);
    if (T.Surface != TEXT("floor") || O->HasField(TEXT("surface"))) O->SetStringField(TEXT("surface"), T.Surface);
    Defects(O, T.Defects);
}

// L1 excludes sources from its digests. Preserve the incoming survey and
// estimation labels, then distinguish user-designed dimensions from them.
void RecordSources(const FFarmMap& M, const Obj& O)
{
    const Obj& Before = M.Root;
    const Obj Sources = Sub(O, TEXT("sources"));
    if (!Sources->HasField(TEXT("base")))
    {
        Obj Base = MakeShared<FJsonObject>();
        Base->SetStringField(TEXT("layout_id"), Before->GetStringField(TEXT("layout_id")));
        Base->SetNumberField(TEXT("revision"), Before->GetNumberField(TEXT("revision")));
        for (const auto* Key : {TEXT("length"),TEXT("aisles"),TEXT("width"),TEXT("pitch"),TEXT("hall")})
            if (auto Value = Sources->TryGetField(Key)) Base->SetField(Key, Value);
        Sources->SetObjectField(TEXT("base"),Base);
    }
    auto Different = [&](const TCHAR* Key)
    {
        const auto A = Before->TryGetField(Key), B = O->TryGetField(Key);
        return A && B ? !FJsonValue::CompareEqual(*A,*B) : A != B;
    };
    FFarmMap Previous;
    Previous.Root = Before;
    Reader Parser;
    Parser.Read(Previous);
    Previous.Validate();
    bool Length = false, Pitch = false, Width = false;
    for (const auto& Rack : M.Racks)
    {
        const int32 Index = Previous.RackIndex(Rack.Id);
        if (!Previous.Racks.IsValidIndex(Index)) continue;
        const auto& Old = Previous.Racks[Index];
        Length |= Rack.Length() != Old.Length();
        Pitch |= Rack.Pitch != Old.Pitch;
    }
    for (const auto& A : M.Aisles)
    {
        const int32 I = Previous.AisleIndex(A.Id);
        if (Previous.Aisles.IsValidIndex(I)) Width |= A.Width != Previous.Aisles[I].Width;
    }
    if (Length) Sources->SetStringField(TEXT("length"),TEXT("synthetic"));
    if (Pitch) Sources->SetStringField(TEXT("pitch"),TEXT("synthetic"));
    if (Width) Sources->SetStringField(TEXT("width"),TEXT("synthetic"));
    if (M.Aisles.Num() != Previous.Aisles.Num()) Sources->SetStringField(TEXT("aisles"),TEXT("synthetic"));
    if (Different(TEXT("hall"))) Sources->SetStringField(TEXT("hall"),TEXT("synthetic"));

    Obj Edit = MakeShared<FJsonObject>();
    Edit->SetStringField(TEXT("editor"),TEXT("StrawberrySim"));
    Edit->SetStringField(TEXT("layout_id"),Previous.LayoutId);
    Edit->SetNumberField(TEXT("revision"),Previous.Revision);
    Values Changed;
    for (const auto* Key : {TEXT("seed"),TEXT("rails"),TEXT("lights"),TEXT("hall"),TEXT("pad"),TEXT("crop"),
                            TEXT("racks"),TEXT("aisles"),TEXT("lines"),TEXT("tags"),TEXT("configured_tags"),
                            TEXT("targets"),TEXT("route")})
        if (Different(Key)) Changed.Add(MakeShared<FJsonValueString>(Key));
    Edit->SetArrayField(TEXT("changed"),MoveTemp(Changed));
    Sources->SetObjectField(TEXT("last_edit"),Edit);
}

Obj Encode(const FFarmMap& M, bool bDraft, bool bPresentationOnly)
{
    const Obj O = Copy(M.Root);
    if (bDraft) O->SetBoolField(TEXT("draft"), true);
    else if (M.LoadedDraft) O->RemoveField(TEXT("draft"));
    const Obj D = Sub(O, TEXT("presentation"));
    D->SetNumberField(TEXT("density"), M.Display.Vigor);
    D->SetNumberField(TEXT("fruit_set"), M.Display.FruitSet);
    D->SetNumberField(TEXT("bloom_rate"), M.Display.BloomRate);
    D->SetNumberField(TEXT("ripeness"), M.Display.Ripeness);
    D->SetNumberField(TEXT("leaf_age"), M.Display.LeafAge);
    D->SetBoolField(TEXT("irrigation"), M.Display.Drip);
    D->SetBoolField(TEXT("power"), M.Display.Cables);
    D->SetBoolField(TEXT("bees"), M.Display.Bees);
    D->SetBoolField(TEXT("petals"), M.Display.Petals);
    // Preserve omitted optional fields verbatim. Their presence is part of
    // the L1 digest even when the decoded geometry has identical defaults.
    if (bPresentationOnly) return O;
    for (const TCHAR* Key : {TEXT("layout_hash"), TEXT("organ_hash"), TEXT("hall_hash"), TEXT("geometry_sha256"),
                             TEXT("route_hash"), TEXT("appearance_hash"), TEXT("sensor_hash"), TEXT("binding_hash")})
        O->RemoveField(Key);
    O->SetStringField(TEXT("layout_id"), M.LayoutId);
    O->SetNumberField(TEXT("revision"), M.Revision);
    O->SetNumberField(TEXT("seed"), M.Seed);
    O->SetBoolField(TEXT("rails"), M.Rails);
    O->SetBoolField(TEXT("lights"), M.Lights);
    const Obj H = Sub(O, TEXT("hall")), C = Sub(O, TEXT("crop")), P = Sub(O, TEXT("pad"));
    H->SetNumberField(TEXT("west_x_m"), M.West);
    H->SetNumberField(TEXT("east_x_m"), M.East);
    H->SetNumberField(TEXT("south_y_m"), M.South);
    H->SetNumberField(TEXT("north_y_m"), M.North);
    H->SetNumberField(TEXT("height_m"), M.Height);
    P->SetNumberField(TEXT("x"), M.Pad.X);
    P->SetNumberField(TEXT("y"), M.Pad.Y);
    P->SetNumberField(TEXT("radius_m"), M.Radius);
    C->SetStringField(TEXT("species"), M.Species);
    C->SetNumberField(TEXT("height_m"), M.CropHeight);
    C->SetNumberField(TEXT("plants_per_m"), M.PlantsPerM);
    C->SetArrayField(TEXT("encroachment_m"), Numbers({M.MinReach, M.MaxReach}));
    Array(O, TEXT("racks"), M.Racks, [](const FFarmMapRack& B, const Obj& R)
    {
        R->SetStringField(TEXT("id"), B.Id);
        R->SetNumberField(TEXT("x"), B.X);
        R->SetNumberField(TEXT("y"), B.Y);
        R->SetNumberField(TEXT("yaw_deg"), B.Yaw);
        R->SetNumberField(TEXT("bays"), B.Bays);
        R->SetNumberField(TEXT("bay_length_m"), B.BayLength);
        R->SetNumberField(TEXT("depth_m"), B.Depth);
        R->SetNumberField(TEXT("levels"), B.Levels);
        R->SetNumberField(TEXT("first_lip_m"), B.FirstLip);
        R->SetNumberField(TEXT("pitch_m"), B.Pitch);
        const Obj Crop = Sub(R, TEXT("crop"));
        if (!B.Species.IsEmpty()) Crop->SetStringField(TEXT("species"), B.Species);
        else Crop->RemoveField(TEXT("species"));
        if (B.CropHeight >= 0) Crop->SetNumberField(TEXT("height_m"), B.CropHeight);
        else Crop->RemoveField(TEXT("height_m"));
        if (B.PlantsPerM >= 0) Crop->SetNumberField(TEXT("plants_per_m"), B.PlantsPerM);
        else Crop->RemoveField(TEXT("plants_per_m"));
        if (B.MaxReach >= 0) Crop->SetArrayField(TEXT("encroachment_m"), Numbers({B.MinReach, B.MaxReach}));
        else Crop->RemoveField(TEXT("encroachment_m"));
        if (Crop->Values.IsEmpty()) R->RemoveField(TEXT("crop"));
    });
    Array(O, TEXT("aisles"), M.Aisles, [](const FFarmMapAisle& A, const Obj& U)
    {
        U->SetStringField(TEXT("id"), A.Id);
        U->SetStringField(TEXT("south_rack"), A.SouthRack);
        U->SetStringField(TEXT("north_rack"), A.NorthRack);
        U->SetBoolField(TEXT("west_open"), A.WestOpen);
        U->SetBoolField(TEXT("east_open"), A.EastOpen);
    });
    Array(O, TEXT("tags"), M.Tags, WriteTag);
    if (M.FollowTags) O->RemoveField(TEXT("configured_tags"));
    else Array(O, TEXT("configured_tags"), M.ConfiguredTags, WriteTag);
    Array(O, TEXT("lines"), M.Lines, [](const FFarmMapLine& L, const Obj& Q)
    {
        Q->SetStringField(TEXT("id"), L.Id);
        Q->SetStringField(TEXT("aisle_id"), L.Aisle);
        Q->SetStringField(TEXT("anchor"), L.Anchor);
        if (L.Knots.IsEmpty())
        {
            Q->RemoveField(TEXT("points"));
            Q->SetArrayField(TEXT("start"), Numbers({L.Start.X, L.Start.Y}));
            Q->SetArrayField(TEXT("end"), Numbers({L.End.X, L.End.Y}));
        }
        else
        {
            Q->RemoveField(TEXT("start"));
            Q->RemoveField(TEXT("end"));
            Values Points;
            auto Append = [&](FVector2D V) { Points.Add(MakeShared<FJsonValueArray>(Numbers({V.X, V.Y}))); };
            Append(L.Start);
            for (auto V : L.Knots) Append(V);
            Append(L.End);
            Q->SetArrayField(TEXT("points"), MoveTemp(Points));
        }
        Q->SetNumberField(TEXT("width"), L.Width);
        if (L.Offset != 0 || Q->HasField(TEXT("offset"))) Q->SetNumberField(TEXT("offset"), L.Offset);
        if (L.Bend != 0 || Q->HasField(TEXT("bend"))) Q->SetNumberField(TEXT("bend"), L.Bend);
        if (L.Material != TEXT("tape") || Q->HasField(TEXT("material"))) Q->SetStringField(TEXT("material"), L.Material);
        if (L.Colour != FColor(12,12,12) || Q->HasField(TEXT("color")))
            Q->SetArrayField(TEXT("color"), Numbers({double(L.Colour.B), double(L.Colour.G), double(L.Colour.R)}));
        Defects(Q, L.Defects);
    });
    if (!M.Targets.IsEmpty() || O->HasField(TEXT("targets")))
        Array(O, TEXT("targets"), M.Targets, [](const FFarmMapTarget& T, const Obj& U)
        {
            U->SetNumberField(TEXT("id"), T.Id);
            if (T.bCentre) U->SetArrayField(TEXT("center"), Numbers({T.Centre.X, T.Centre.Y, T.Centre.Z}));
            else U->RemoveField(TEXT("center"));
            if (T.bSize) U->SetArrayField(TEXT("size"), Numbers({T.Size.X, T.Size.Y, T.Size.Z}));
            else U->RemoveField(TEXT("size"));
        });
    const Obj R = Sub(O, TEXT("route"));
    R->SetNumberField(TEXT("version"), M.RouteVersion);
    R->SetStringField(TEXT("direction"), M.Direction);
    R->SetStringField(TEXT("calibration"), M.Calibration);
    if (M.RouteLevels.IsEmpty()) R->RemoveField(TEXT("levels"));
    else
    {
        Values Levels;
        for (int32 Level : M.RouteLevels) Levels.Add(MakeShared<FJsonValueNumber>(Level));
        R->SetArrayField(TEXT("levels"), MoveTemp(Levels));
    }
    if (!M.HasWaypoints) R->RemoveField(TEXT("waypoints"));
    Values Walk;
    for (const FString& Id : M.Route) Walk.Add(MakeShared<FJsonValueString>(Id));
    R->SetArrayField(TEXT("aisle_ids"), MoveTemp(Walk));
    RecordSources(M,O);
    return O;
}
}

bool FFarmMap::Read(const FString& File, FString& Error, bool bAllowDraft)
{
    Error.Reset();
    FString Json;
    TSharedPtr<FJsonObject> Document;
    const int64 Size = IFileManager::Get().FileSize(*File);
    if (Size <= 0 || Size > 8 * 1024 * 1024 || !FFileHelper::LoadFileToString(Json, *File) ||
        !FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Json), Document))
    {
        Error = TEXT("无法读取布局，请检查 JSON 文件和大小（上限 8 MiB）");
        return false;
    }
    return ReadDocument(MoveTemp(Document), Error, bAllowDraft);
}

bool FFarmMap::ReadDocument(TSharedPtr<FJsonObject> Document, FString& Error, bool bAllowDraft)
{
    Error.Reset();
    if (!Document) { Error = TEXT("布局需要一个 JSON 对象"); return false; }
    FFarmMap Candidate;
    Candidate.Root = MoveTemp(Document);
    FarmMapJson::Reader Parser;
    Parser.Read(Candidate);
    if (!Parser.Error.IsEmpty()) { Error = Parser.Error; return false; }
    if (Candidate.LoadedDraft && !bAllowDraft) { Error = TEXT("草稿仅供编辑，请先检查并另存正式布局"); return false; }
    Candidate.Validate();
    if (!bAllowDraft && !Candidate.Issues.IsEmpty())
    {
        const auto& First = Candidate.Issues[0];
        Error = Candidate.Name(First.Object) + TEXT("  ") + First.Message;
        return false;
    }
    *this = MoveTemp(Candidate);
    return true;
}

bool FFarmMap::Save(const FString& File, FString& Error, bool bDraft, bool bPresentationOnly,
                    TSharedPtr<FJsonObject>* Published) const
{
    Error.Reset();
    if (!Root || (!bDraft && !Issues.IsEmpty())) { Error = TEXT("布局尚未通过检查，只能保存草稿"); return false; }
    auto& Files = IFileManager::Get();
    if (Files.FileExists(*File)) { Error = TEXT("文件已存在，请另取名称"); return false; }
    const FString Temp = File + TEXT(".") + FGuid::NewGuid().ToString(EGuidFormats::Digits) + TEXT(".tmp");
    FString Json;
    if (!Files.MakeDirectory(*FPaths::GetPath(File), true) ||
        !FJsonSerializer::Serialize(FarmMapJson::Encode(*this, bDraft, bPresentationOnly).ToSharedRef(),
                                    TJsonWriterFactory<>::Create(&Json)) ||
        !FFileHelper::SaveStringToFile(Json, *Temp, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM))
    {
        Error = TEXT("无法写入布局，请检查保存目录");
        return false;
    }
    FFarmMap Check;
    if (!Check.Read(Temp, Error, bDraft) || !Files.Move(*File, *Temp, false, false, false, true))
    {
        if (Error.IsEmpty()) Error = TEXT("文件未发布，请检查文件名与写入权限");
        Files.Delete(*Temp);
        return false;
    }
    if (Published) *Published = MoveTemp(Check.Root);
    return true;
}
