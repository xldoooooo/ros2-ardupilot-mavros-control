#include "FarmMapEdit.h"

namespace FarmMapEdit
{
using K = EFarmMapKind;
using Change = EFarmMapChange;
constexpr int32 HistoryLimit = 32;

int32 PartnerId(const FFarmMap& Map, int32 Index)
{
    // Unequal rack heights can leave a single plate on upper levels.
    // Subsequent pairs need not start on an odd ID.
    const auto& P = Map.Derived[Index];
    const int32 Other = Index + (P.Side == TEXT("north") ? 1 : -1);
    if (!Map.Derived.IsValidIndex(Other)) return INDEX_NONE;
    const auto& Opposite = Map.Derived[Other];
    return Opposite.Aisle == P.Aisle && Opposite.Level == P.Level && Opposite.Side != P.Side ?
           Opposite.Id : INDEX_NONE;
}
}

bool FFarmMapDraft::Open(const FString& File, FString& Error)
{
    if (!Map.Read(File, Error, true)) return false;
    Pick = {};
    Past.Reset();
    Future.Reset();
    // Publishing even a valid imported draft must assign a separate identity.
    Changes = Map.LoadedDraft ? EFarmMapChange::Structure : EFarmMapChange::None;
    PendingPhysical = Map.LoadedDraft;
    return true;
}

void FFarmMapDraft::Begin(EFarmMapChange Kind)
{
    Past.Add({Map, Pick, Changes, PendingPhysical});
    Changes |= Kind;
    PendingPhysical |= EnumHasAnyFlags(Kind, EFarmMapChange::Structure | EFarmMapChange::Navigation |
                                             EFarmMapChange::Imaging);
}

void FFarmMapDraft::Commit()
{
    // Until mouse-up, Esc or loss of capture can restore the entire history.
    if (Past.Num() > FarmMapEdit::HistoryLimit) Past.RemoveAt(0, 1, EAllowShrinking::No);
    Future.Reset();
    if (!Map.Has(Pick)) Pick = {};
    Map.Validate();
}

void FFarmMapDraft::Restore(FStep&& Step)
{
    Map = MoveTemp(Step.Layout);
    Pick = Step.Item;
    Changes = Step.Flags;
    PendingPhysical = Step.PendingPhysical;
}

void FFarmMapDraft::CancelDrag()
{
    if (!Past.IsEmpty()) Restore(Past.Pop(EAllowShrinking::No));
}

bool FFarmMapDraft::Undo(bool bRedo)
{
    auto& From = bRedo ? Future : Past;
    auto& To = bRedo ? Past : Future;
    if (From.IsEmpty()) return false;
    To.Add({MoveTemp(Map), Pick, Changes, PendingPhysical});
    Restore(From.Pop(EAllowShrinking::No));
    return true;
}

EFarmMapChange FFarmMapDraft::Scope() const
{
    using namespace FarmMapEdit;
    return Pick.Kind == K::Rack || Pick.Kind == K::Aisle ? Change::Structure : Change::Navigation;
}

void FFarmMapDraft::Follow(bool bEnable)
{
    if (!bEnable && Map.FollowTags) CopyCalibration();
    Map.FollowTags = bEnable;
    if (bEnable) Map.ConfiguredTags.Reset();
}

void FFarmMapDraft::CopyCalibration()
{
    // Freeze current physical coordinates, not references to moving racks.
    Map.ConfiguredTags = Map.Tags;
    for (auto& T : Map.ConfiguredTags)
    {
        T.Centre = Map.World(T);
        T.Anchor = TEXT("world");
        T.Defects.Reset();
    }
}

int32 FFarmMapDraft::NewTagId() const
{
    for (int32 Id = 0; Id < 587; ++Id)
        if (!Map.Tags.ContainsByPredicate([&](const auto& T) { return T.Id == Id; })) return Id;
    return INDEX_NONE;
}

FString FFarmMapDraft::NewId(EFarmMapKind Kind) const
{
    using K = EFarmMapKind;
    const TCHAR* Prefix = Kind == K::Rack ? TEXT("R") : Kind == K::Aisle ? TEXT("A") :
                          Kind == K::Line ? TEXT("L") : TEXT("T");
    for (int32 I = 1; ; ++I)
    {
        FString Id = FString::Printf(TEXT("%s%02d"), Prefix, I);
        const auto Match = [&](const auto& Item) { return Item.Id == Id; };
        if (!Map.Racks.ContainsByPredicate(Match) && !Map.Aisles.ContainsByPredicate(Match) &&
            !Map.Lines.ContainsByPredicate(Match)) return Id;
    }
}

double FFarmMapDraft::Span() const
{
    if (Map.Racks.IsEmpty()) return 0;
    double Low = Map.Racks[0].X, High = Low;
    for (const auto& R : Map.Racks)
    {
        Low = FMath::Min(Low, R.X);
        High = FMath::Max(High, R.X + R.Length());
    }
    return High - Low;
}

double FFarmMapDraft::MeanWidth() const
{
    if (Map.Aisles.IsEmpty()) return 1.;
    double Sum = 0;
    for (const auto& A : Map.Aisles) Sum += A.Width;
    return Sum / Map.Aisles.Num();
}

void FFarmMapDraft::Length(double Metres)
{
    if (Map.Racks.IsEmpty()) return;
    const double Old = Span();
    for (auto& R : Map.Racks)
    {
        R.Bays = FMath::Max(1, FMath::RoundToInt(Metres / 2.));
        R.BayLength = Metres / R.Bays;
    }
    Map.East += Span() - Old;
}

void FFarmMapDraft::Reflow(double Width)
{
    if (Map.Racks.Num() < 2) return;
    auto& Rows = Map.Racks;
    const auto& A = Rows[0];
    const double Centre = Map.Aisles.IsEmpty() ? A.Y + A.Depth / 2 + Width / 2 : Map.Aisles[0].Y;
    const double SouthMargin = A.Y - A.Depth / 2 - Map.South;
    const double NorthMargin = Map.North - Rows.Last().Y - Rows.Last().Depth / 2;
    Rows[0].Y = Centre - (A.Depth + Width) / 2;
    for (int32 I = 1; I < Rows.Num(); ++I)
        Rows[I].Y = Rows[I-1].Y + (Rows[I-1].Depth + Rows[I].Depth) / 2 + Width;
    Map.South = A.Y - A.Depth / 2 - SouthMargin;
    Map.North = Rows.Last().Y + Rows.Last().Depth / 2 + NorthMargin;
}

void FFarmMapDraft::Crop(const FString& Species, bool bWholeSite)
{
    const bool Inherit = Species.IsEmpty(), Strawberry = Species == TEXT("strawberry");
    const double H = Inherit ? -1 : Strawberry ? .287 : .22;
    const double P = Inherit ? -1 : Strawberry ? 5 : 4;
    if (bWholeSite)
    {
        Map.Species = Species;
        Map.CropHeight = H;
        Map.PlantsPerM = P;
        for (auto& R : Map.Racks)
        {
            R.Species.Reset();
            R.CropHeight = R.PlantsPerM = -1;
        }
    }
    else if (Pick.Kind == EFarmMapKind::Rack && Map.Has(Pick))
    {
        auto& R = Map.Racks[Pick.Index];
        R.Species = Species;
        R.CropHeight = H;
        R.PlantsPerM = P;
    }
}

void FFarmMapDraft::RebuildRoute()
{
    Map.RouteVersion = 1;
    Map.Route.Reset();
    for (const auto& A : Map.Aisles) Map.Route.Add(A.Id);
}

void FFarmMapDraft::MarkAisle(const FFarmMapAisle& A)
{
    const int32 Free = NewTagId();
    if (Free == INDEX_NONE) return;
    auto& T = Map.Tags.AddDefaulted_GetRef();
    T.Id = Free;
    T.Aisle = T.Anchor = A.Id;
    T.Centre = {-1, 0};
    if (!Map.FollowTags) Map.ConfiguredTags.Add(T);
    for (int32 I = 0; I < 2; ++I)
    {
        auto& L = Map.Lines.AddDefaulted_GetRef();
        L.Id = A.Id + (I == 0 ? TEXT("-L1") : TEXT("-L2"));
        L.Aisle = L.Anchor = A.Id;
        L.Start = {I == 0 ? -2.25 : -.85, 0};
        L.End = {I == 0 ? -1.15 : A.East - A.West + .6, 0};
    }
}

void FFarmMapDraft::InsertRack(int32 After)
{
    if (!Map.Racks.IsValidIndex(After) || Map.Racks.Num() >= 128) return;
    const double Width = FMath::Max(MeanWidth(), .9);
    auto Added = Map.Racks[After];
    Added.Id = NewId(EFarmMapKind::Rack);
    const double Step = Width + Added.Depth;
    Added.Y += Step;
    for (int32 I = After + 1; I < Map.Racks.Num(); ++I) Map.Racks[I].Y += Step;
    Map.North += Step;
    Map.Racks.Insert(Added, After + 1);
    if (Map.Aisles.IsValidIndex(After)) Map.Aisles[After].SouthRack = Added.Id;
    FFarmMapAisle A;
    A.Id = NewId(EFarmMapKind::Aisle);
    A.SouthRack = Map.Racks[After].Id;
    A.NorthRack = Added.Id;
    const int32 Index = FMath::Min(After, Map.Aisles.Num());
    Map.Aisles.Insert(A, Index);
    RebuildRoute();
    Map.Validate();
    MarkAisle(Map.Aisles[Index]);
    Pick = {EFarmMapKind::Rack, After + 1};
}

void FFarmMapDraft::RemoveRack(int32 Index)
{
    if (!Map.Racks.IsValidIndex(Index) || Map.Racks.Num() <= 2) return;
    const int32 A = FMath::Max(0, Index - 1);
    if (!Map.Aisles.IsValidIndex(A)) return;
    const FString Id = Map.Aisles[A].Id;
    const double Delta = Map.Racks[A+1].Y - Map.Racks[A].Y;
    if (Index > 0 && Map.Aisles.IsValidIndex(Index)) Map.Aisles[Index].SouthRack = Map.Racks[Index-1].Id;
    Map.Aisles.RemoveAt(A);
    Map.Racks.RemoveAt(Index);
    if (Index == 0) Map.South += Delta;
    else
    {
        for (int32 I = Index; I < Map.Racks.Num(); ++I) Map.Racks[I].Y -= Delta;
        Map.North -= Delta;
    }
    // A topology change removes only that aisle's objects. World anchors on
    // surviving aisles move only via the explicit align-markers command.
    const auto Owned = [&](const auto& It) { return It.Aisle == Id; };
    Map.Tags.RemoveAll(Owned);
    Map.ConfiguredTags.RemoveAll(Owned);
    Map.Lines.RemoveAll(Owned);
    Map.Targets.RemoveAll([&](const auto& T)
    {
        return Map.Derived.ContainsByPredicate([&](const auto& D) { return T.Id == D.Id && D.Aisle == Id; });
    });
    RebuildRoute();
    Pick = {EFarmMapKind::Rack, FMath::Min(Index, Map.Racks.Num() - 1)};
}

void FFarmMapDraft::Resize(int32 Count)
{
    if (Map.Racks.Num() < 2 || Map.Aisles.Num() + 1 != Map.Racks.Num()) return;
    Count = FMath::Clamp(Count, 2, 128);
    while (Map.Racks.Num() < Count) InsertRack(Map.Racks.Num() - 1);
    while (Map.Racks.Num() > Count) RemoveRack(Map.Racks.Num() - 1);
}

void FFarmMapDraft::AlignMarkers()
{
    Map.Validate();
    for (auto& L : Map.Lines)
    {
        const int32 I = Map.AisleIndex(L.Aisle);
        if (I == INDEX_NONE) continue;
        const auto& A = Map.Aisles[I];
        if (L.Anchor == TEXT("world")) L.Translate({0, A.Y - (L.Start.Y + L.End.Y) / 2});
        if (L.Id == L.Aisle + TEXT("-L2")) L.End.X = A.East + .6 - Map.Anchor(L.Anchor).X;
    }
    for (auto& T : Map.Tags)
    {
        const int32 I = Map.AisleIndex(T.Aisle);
        if (I != INDEX_NONE && T.Anchor == TEXT("world")) T.Centre.Y = Map.Aisles[I].Y;
    }
}

FString FFarmMapDraft::Nearest(FVector2D Where) const
{
    if (Map.Aisles.IsEmpty()) return FString();
    int32 Best = 0;
    for (int32 I = 1; I < Map.Aisles.Num(); ++I)
        if (FMath::Abs(Map.Aisles[I].Y - Where.Y) < FMath::Abs(Map.Aisles[Best].Y - Where.Y)) Best = I;
    return Map.Aisles[Best].Id;
}

void FFarmMapDraft::Place(EFarmMapKind Kind, FVector2D Where)
{
    using K = EFarmMapKind;
    const FString Aisle = Nearest(Where);
    if (Kind == K::Pad)
    {
        Map.Pad = Where;
        if (Map.Radius <= 0) Map.Radius = .6;
        Pick = {K::Pad, 0};
    }
    if (Kind == K::Rack)
    {
        int32 I = 0;
        while (I + 1 < Map.Racks.Num() && Map.Racks[I+1].Y < Where.Y) ++I;
        InsertRack(I);
        if (Pick.Kind == K::Rack && Map.Has(Pick)) MoveTo(Where);
    }
    if (Kind == K::Tag)
    {
        const int32 Id = NewTagId();
        if (Id < 0) return;
        auto& T = Map.Tags.AddDefaulted_GetRef();
        T.Id = Id;
        T.Aisle = Aisle;
        T.Centre = Where;
        Pick = {K::Tag, Map.Tags.Num() - 1};
    }
    if (Kind == K::Line)
    {
        auto& L = Map.Lines.AddDefaulted_GetRef();
        L.Id = NewId(K::Line);
        L.Aisle = Aisle;
        L.Start = Where;
        L.End = Where + FVector2D(1, 0);
        Pick = {K::Line, Map.Lines.Num() - 1};
    }
    if (Kind == K::Target)
    {
        // L1 retains the existing station and the two physical IDs. A click
        // relocates the closest pair along its rack, it never invents a stop.
        double Best = MAX_dbl;
        FFarmMapRef Candidate;
        for (int32 I = 0; I < Map.Derived.Num(); ++I)
        {
            const auto& P = Map.Derived[I];
            const double D = FVector2D::Distance(Where, Map.World(P));
            if (P.Aisle == Aisle && D < Best) { Best = D; Candidate = {K::Target, I}; }
        }
        Pick = Candidate;
        if (Map.Has(Pick))
        {
            FVector V = Map.Derived[Pick.Index].Centre;
            V.X = Where.X;
            MovePlates(V);
        }
    }
}

bool FFarmMapDraft::DragRack(FVector2D Offset, bool bFree)
{
    // L1 requires exact alignment of west ends. Snapping an absolute centre
    // moves an odd-length rack sideways, and incremental moves can accumulate
    // a residual even when the cursor has returned to its original X.
    if (!bFree && Snap > 0) Offset = {FMath::GridSnap(Offset.X,Snap), FMath::GridSnap(Offset.Y,Snap)};
    if (Offset.IsNearlyZero(1.e-10)) return false;
    const auto& Start = Past.Last().Layout.Racks[Pick.Index];
    auto& R = Map.Racks[Pick.Index];
    R.X = Start.X + Offset.X;
    R.Y = Start.Y + Offset.Y;
    return true;
}

void FFarmMapDraft::MoveTo(FVector2D Where, int32 Handle)
{
    using K = EFarmMapKind;
    if (!Map.Has(Pick)) return;
    const int32 I = Pick.Index;
    const FVector2D Delta = Where - Map.Centre(Pick);
    switch (Pick.Kind)
    {
    case K::Rack: Map.Racks[I].X += Delta.X; Map.Racks[I].Y += Delta.Y; break;
    case K::Tag: Map.Tags[I].Centre += Delta; break;
    case K::Target:
    {
        FVector V = Map.Derived[I].Centre;
        V.X = Where.X;
        MovePlates(V);
        break;
    }
    case K::Pad: Map.Pad = Where; break;
    case K::Line:
    {
        auto& L = Map.Lines[I];
        const FVector2D Point = Where - Map.Anchor(L.Anchor);
        if (Handle == 0) L.Start = Point;
        else if (Handle == 1) L.End = Point;
        else if (L.Knots.IsValidIndex(Handle - 2)) L.Knots[Handle - 2] = Point;
        else L.Translate(Delta);
        break;
    }
    default: break;
    }
}

void FFarmMapDraft::Rotate(double Degrees)
{
    using K = EFarmMapKind;
    if (!Map.Has(Pick)) return;
    const int32 I = Pick.Index;
    switch (Pick.Kind)
    {
    case K::Rack:
    {
        const auto Centre = Map.Racks[I].Centre();
        Map.Racks[I].Yaw = FRotator::NormalizeAxis(Map.Racks[I].Yaw + Degrees);
        MoveTo(Centre);
        break;
    }
    case K::Tag: Map.Tags[I].Yaw = FRotator::NormalizeAxis(Map.Tags[I].Yaw + Degrees); break;
    case K::Line: Map.Lines[I].Rotate(Degrees); break;
    default: break;
    }
}

void FFarmMapDraft::Duplicate()
{
    using K = EFarmMapKind;
    if (!Map.Has(Pick)) return;
    const int32 I = Pick.Index;
    if (Pick.Kind == K::Rack) return InsertRack(I);
    if (Pick.Kind == K::Tag)
    {
        auto T = Map.Tags[I];
        T.Id = NewTagId();
        if (T.Id < 0) return;
        T.Centre.X += 1.5 * T.Size;
        Pick.Index = Map.Tags.Add(MoveTemp(T));
    }
    if (Pick.Kind == K::Line)
    {
        auto L = Map.Lines[I];
        L.Id = NewId(K::Line);
        L.Translate({0, FMath::Max(.05, 2 * L.Width)});
        Pick.Index = Map.Lines.Add(MoveTemp(L));
    }
}

void FFarmMapDraft::Remove()
{
    using K = EFarmMapKind;
    if (!Map.Has(Pick)) return;
    const int32 I = Pick.Index;
    switch (Pick.Kind)
    {
    case K::Rack: return RemoveRack(I);
    case K::Tag: Map.Tags.RemoveAt(I); break;
    case K::Line: Map.Lines.RemoveAt(I); break;
    case K::Target: ResetPlates(); break;
    case K::Pad: Map.Radius = 0; break;
    default: return;
    }
    Pick = {};
}

void FFarmMapDraft::Reanchor(const FString& Name)
{
    using K = EFarmMapKind;
    if (!Map.Has(Pick)) return;
    const auto Before = Map.Centre(Pick);
    if (Pick.Kind == K::Line) Map.Lines[Pick.Index].Anchor = Name;
    if (Pick.Kind == K::Tag) Map.Tags[Pick.Index].Anchor = Name;
    MoveTo(Before);
}

void FFarmMapDraft::AppendKnot(int32 Before)
{
    if (Pick.Kind != EFarmMapKind::Line || !Map.Has(Pick)) return;
    auto& L = Map.Lines[Pick.Index];
    Before = FMath::Clamp(Before, 0, L.Knots.Num());
    const auto A = Before == 0 ? L.Start : L.Knots[Before-1];
    const auto B = Before == L.Knots.Num() ? L.End : L.Knots[Before];
    L.Knots.Insert((A + B) / 2, Before);
}

TArray<FFarmMapDefect>* FFarmMapDraft::Defects()
{
    if (!Map.Has(Pick)) return nullptr;
    if (Pick.Kind == EFarmMapKind::Tag) return &Map.Tags[Pick.Index].Defects;
    if (Pick.Kind == EFarmMapKind::Line) return &Map.Lines[Pick.Index].Defects;
    return nullptr;
}

void FFarmMapDraft::MovePlates(FVector Centre)
{
    if (Pick.Kind != EFarmMapKind::Target || !Map.Has(Pick)) return;
    const int32 Id = Map.Derived[Pick.Index].Id;
    const int32 Pair = FarmMapEdit::PartnerId(Map, Pick.Index);
    for (const auto& P : Map.Derived)
    {
        if (P.Id != Id && P.Id != Pair) continue;
        auto* V = Map.Targets.FindByPredicate([&](const auto& T) { return T.Id == P.Id; });
        if (!V) V = &Map.Targets.Add_GetRef(P);
        V->bCentre = true;
        V->Centre = FVector(Centre.X, P.Id == Id ? Centre.Y : P.Centre.Y, Centre.Z);
    }
}

void FFarmMapDraft::ResizePlate(FVector Size)
{
    if (Pick.Kind != EFarmMapKind::Target || !Map.Has(Pick)) return;
    const auto& P = Map.Derived[Pick.Index];
    auto* V = Map.Targets.FindByPredicate([&](const auto& T) { return T.Id == P.Id; });
    if (!V) V = &Map.Targets.Add_GetRef(P);
    V->bSize = true;
    V->Size = Size;
}

void FFarmMapDraft::ResetPlates()
{
    if (Pick.Kind != EFarmMapKind::Target || !Map.Has(Pick)) return;
    const int32 Id = Map.Derived[Pick.Index].Id;
    const int32 Pair = FarmMapEdit::PartnerId(Map, Pick.Index);
    Map.Targets.RemoveAll([&](const auto& T) { return T.Id == Id || T.Id == Pair; });
}
