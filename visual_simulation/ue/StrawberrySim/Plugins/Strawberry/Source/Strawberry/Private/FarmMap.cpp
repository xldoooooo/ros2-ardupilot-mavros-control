// Geometry checks here protect the local editor. The simulator still rebuilds
// its own route, collision envelope and physical bindings from the saved file.
#include "FarmMap.h"
#include <cmath>

namespace FarmMapGeometry
{
using K = EFarmMapKind;
// L1 corridor check. The full flight still requires simulator clearance tests.
constexpr double AirframeWidth = 2 * (UE_DOUBLE_SQRT_2 * .16 + .14);
constexpr double Eps = 1.e-6;
// The editor and the Windows game must reconstruct the same decimal grid.
// /fp:fast can turn division into a rounded reciprocal and change the last
// bit of the effective layout, which is also used as a lighting cache key.
#if defined(_MSC_VER)
#pragma float_control(precise, on, push)
#endif
double Metres(double Value) { return std::nearbyint(Value * 1.e9) / 1.e9; }
double Survey(double Value) { return std::nearbyint(Value * 1.e8) / 1.e8; }
#if defined(_MSC_VER)
#pragma float_control(pop)
#endif

bool Overlap(const FFarmMapRack& A, const FFarmMapRack& B)
{
    const FVector2D Delta = A.Centre() - B.Centre();
    const FVector2D AX = FVector2D(1, 0).GetRotated(A.Yaw), AY(-AX.Y, AX.X);
    const FVector2D BX = FVector2D(1, 0).GetRotated(B.Yaw), BY(-BX.Y, BX.X);
    for (const FVector2D N : {AX, AY, BX, BY})
    {
        const double Width = A.Length() * FMath::Abs(N | AX) + A.Depth * FMath::Abs(N | AY)
                           + B.Length() * FMath::Abs(N | BX) + B.Depth * FMath::Abs(N | BY);
        if (2 * FMath::Abs(N | Delta) >= Width - Eps) return false;
    }
    return true;
}

bool InRack(const FFarmMapRack& R, FVector2D P, double Margin)
{
    const FVector2D Local = (P - FVector2D(R.X, R.Y)).GetRotated(-R.Yaw);
    const double DX = FMath::Max(0., FMath::Abs(Local.X - R.Length() / 2) - R.Length() / 2);
    const double DY = FMath::Max(0., FMath::Abs(Local.Y) - R.Depth / 2);
    return DX * DX + DY * DY < FMath::Square(Margin);
}

// Mirror only the structural decisions of inspection_plan.build_plan. A
// level changes direction at a rack end. Lateral transfers need an open
// entrance and a configured print there, otherwise the aircraft returns west.
void PreviewRoute(FFarmMap& M)
{
    M.Visits.Reset();
    M.PointCount = 0;
    const auto& Calibration = M.FollowTags ? M.Tags : M.ConfiguredTags;
    auto StagingTag = [&](const FFarmMapAisle& A, bool East)
    {
        int32 Tag = INDEX_NONE;
        double Best = MAX_dbl;
        for (const auto& T : Calibration)
        {
            if (!T.Aisle.Equals(A.Id)) continue;
            const double Depth = East ? M.World(T).X - A.East : A.West - M.World(T).X;
            const double Dist = FMath::Abs(Depth - .75);
            if (Depth > 0 && Dist < Best) { Best = Dist; Tag = T.Id; }
        }
        return Tag;
    };
    bool Stale = false;
    auto Point = [&](const TCHAR* Kind, int32 Lane = INDEX_NONE, int32 TagId = INDEX_NONE)
    {
        if (!Stale && M.Waypoints.IsValidIndex(M.PointCount))
        {
            const auto& W = M.Waypoints[M.PointCount];
            const FString Expected = M.Aisles.IsValidIndex(Lane) ? M.Aisles[Lane].Id : FString();
            if (!W.Kind.Equals(Kind) || !W.Aisle.Equals(Expected) || W.TagId != TagId)
            {
                M.Issues.Add({{K::Aisle,Lane},FString::Printf(TEXT("航点 %d 引用已失效，请移除或重建外部航点"),
                                                               M.PointCount+1)});
                Stale = true;
            }
        }
        ++M.PointCount;
    };
    Point(TEXT("takeoff"));
    bool FromEast = false;
    for (int32 I=0; I<M.Route.Num(); ++I)
    {
        const int32 J = M.AisleIndex(M.Route[I]);
        if (J == INDEX_NONE) continue;
        const auto& A = M.Aisles[J];
        const int32 R = M.RackIndex(A.SouthRack);
        if (R == INDEX_NONE) continue;
        const int32 Levels = M.RouteLevels.IsEmpty() ? M.Racks[R].Levels : M.RouteLevels.Num();
        const int32 Next = M.Route.IsValidIndex(I+1) ? M.AisleIndex(M.Route[I+1]) : INDEX_NONE;
        const bool EndEast = FromEast != bool(Levels%2);
        const bool ToEast = EndEast && Next != INDEX_NONE && A.EastOpen && M.Aisles[Next].EastOpen &&
                            StagingTag(M.Aisles[Next],true) >= 0;
        M.Visits.Add({J,Levels,FromEast,ToEast,EndEast && !ToEast});
        if (I || M.Pad.Y != A.Y) Point(TEXT("entry"),J);
        Point(TEXT("calibration"),J,StagingTag(A,FromEast));
        for (int32 Level=0; Level<Levels; ++Level)
        {
            Point(Level == 0 ? TEXT("enter") : TEXT("change_level"), J);
            Point(TEXT("checkpoint"),J);
            if (M.Racks[R].Bays > 1) Point(TEXT("checkpoint"),J);
            Point(TEXT("exit"),J);
        }
        if (EndEast && !ToEast)
        {
            Point(TEXT("turn_back"),J);
            Point(TEXT("return_pass"),J);
        }
        Point(Next == INDEX_NONE ? TEXT("return") : TEXT("crossing"),J);
        FromEast = ToEast;
    }
    if (!M.Visits.IsEmpty() && M.Aisles[M.Visits.Last().Lane].Y != M.Pad.Y) Point(TEXT("home"));
    if (M.PointCount > 256)
        M.Issues.Add({{},FString::Printf(TEXT("预计 %d 个航点，单次上限 256，请减少巡检层位"),M.PointCount)});
    if (M.HasWaypoints && M.Waypoints.Num() != M.PointCount)
        M.Issues.Add({{},TEXT("外部航点数量不匹配，请在巡检布设中移除或重新生成")});
}
}

// Match scene.line_paths. Keep control vertices editable, sample only the drawn path.
TArray<FVector2D> FFarmMapLine::Path(FVector2D Origin) const
{
    TArray<FVector2D> Control{Origin + Start};
    for (FVector2D P : Knots) Control.Add(Origin + P);
    Control.Add(Origin + End);
    if (Offset == 0 && Bend == 0) return Control;
    TArray<double> U{0};
    for (int32 I = 1; I < Control.Num(); ++I)
    {
        const double Segment = FVector2D::Distance(Control[I], Control[I-1]);
        if (Segment <= 0) return Control;
        U.Add(U.Last() + Segment);
    }
    const double Length = U.Last();
    for (double& V : U) V /= Length;
    TArray<double> Samples = U;
    if (Bend != 0)
    {
        for (int32 I = 1; I < 32; ++I) Samples.Add(I / 32.);
        Samples.Sort();
    }
    TArray<FVector2D> Points;
    TArray<double> Offsets;
    int32 Segment = 1;
    double Previous = -1;
    for (double T : Samples)
    {
        if (T - Previous < 1.e-12) continue;
        Previous = T;
        while (Segment < U.Num() - 1 && T > U[Segment]) ++Segment;
        const double Fraction = (T - U[Segment-1]) / (U[Segment] - U[Segment-1]);
        Points.Add(FMath::Lerp(Control[Segment-1], Control[Segment], Fraction));
        Offsets.Add(Offset + 4 * Bend * T * (1 - T));
    }
    FVector2D Normal = FVector2D::ZeroVector;
    for (int32 I = 0; I < Points.Num(); ++I)
    {
        FVector2D Join = Normal;
        if (I + 1 < Points.Num())
        {
            const FVector2D E = (Points[I+1] - Points[I]).GetSafeNormal();
            Normal = FVector2D(-E.Y, E.X);
            Join = I == 0 ? Normal : .5 * (Join + Normal);
        }
        Points[I] += Join * (Offsets[I] / FMath::Max(.25, Join.SizeSquared()));
    }
    return Points;
}

void FFarmMapLine::Translate(FVector2D Delta)
{
    Start += Delta;
    End += Delta;
    for (auto& P : Knots) P += Delta;
}

void FFarmMapLine::Rotate(double Degrees)
{
    const FVector2D C = (Start + End) / 2;
    Start = C + (Start - C).GetRotated(Degrees);
    End = C + (End - C).GetRotated(Degrees);
    for (auto& P : Knots) P = C + (P - C).GetRotated(Degrees);
}

int32 FFarmMap::RackIndex(const FString& Id) const
{
    return Racks.IndexOfByPredicate([&](const auto& Rack) { return Rack.Id.Equals(Id); });
}

int32 FFarmMap::AisleIndex(const FString& Id) const
{
    return Aisles.IndexOfByPredicate([&](const auto& A) { return A.Id.Equals(Id); });
}

int32 FFarmMap::Count(EFarmMapKind Kind) const
{
    using K = EFarmMapKind;
    switch (Kind)
    {
    case K::Rack: return Racks.Num();
    case K::Aisle: return Aisles.Num();
    case K::Tag: return Tags.Num();
    case K::Line: return Lines.Num();
    case K::Target: return Derived.Num();
    case K::Pad: return Radius > 0 ? 1 : 0;
    default: return 0;
    }
}

FVector2D FFarmMap::Anchor(const FString& Id) const
{
    if (Id.Equals(TEXT("world"))) return FVector2D::ZeroVector;
    const int32 I = AisleIndex(Id), J = RackIndex(Id);
    if (I != INDEX_NONE) return {Aisles[I].West, Aisles[I].Y};
    if (J != INDEX_NONE) return {Racks[J].X, Racks[J].Y};
    return FVector2D::ZeroVector; // Missing referenced objects are flagged on the draft.
}

FVector2D FFarmMap::Centre(FFarmMapRef Ref) const
{
    using K = EFarmMapKind;
    const int32 I = Ref.Index;
    if (Has(Ref)) switch (Ref.Kind)
    {
    case K::Rack: return Racks[I].Centre();
    case K::Aisle: return {(Aisles[I].West + Aisles[I].East) / 2, Aisles[I].Y};
    case K::Line: return Anchor(Lines[I].Anchor) + (Lines[I].Start + Lines[I].End) / 2;
    case K::Tag: return World(Tags[I]);
    case K::Target: return World(Derived[I]);
    case K::Pad: return Pad;
    default: break;
    }
    return {(West + East) / 2, (North + South) / 2};
}

FString FFarmMap::Name(FFarmMapRef Ref) const
{
    using K = EFarmMapKind;
    const int32 I = Ref.Index;
    if (Has(Ref)) switch (Ref.Kind)
    {
    case K::Rack: return TEXT("架排 ") + Racks[I].Id;
    case K::Aisle: return TEXT("通道 ") + Aisles[I].Id;
    case K::Line: return TEXT("标线 ") + Lines[I].Id;
    case K::Tag: return FString::Printf(TEXT("Tag %d"), Tags[I].Id);
    case K::Target: return FString::Printf(TEXT("目标 %d   %s   L%d"), Derived[I].Id, *Derived[I].Aisle, Derived[I].Level);
    case K::Pad: return TEXT("起降区");
    default: break;
    }
    return TEXT("全场");
}

double FFarmMap::Reach(const FString& RackId) const
{
    const int32 I = RackIndex(RackId);
    return I != INDEX_NONE && Racks[I].MaxReach >= 0 ? Racks[I].MaxReach : MaxReach;
}

double FFarmMap::FreeWidth(const FFarmMapAisle& Aisle) const
{
    return Aisle.Width - 2 * FMath::Max(Reach(Aisle.SouthRack), Reach(Aisle.NorthRack)) - FarmMapGeometry::AirframeWidth;
}

bool FFarmMap::WithinLampPrecision() const
{
    // At 2^17 cm float positions no longer resolve a tenth of a millimetre.
    for (double Meters : {West, East, South, North, Height})
        if (!(FMath::Abs(Meters) < 131072. / 100.)) return false;
    return true;
}

void FFarmMap::Validate()
{
    using namespace FarmMapGeometry;
    Issues.Reset();
    auto Flag = [&](FFarmMapRef Ref, const FString& Message) { Issues.Add({Ref, Message}); };
    auto Inside = [&](FVector2D P, double M = 0.)
    {
        return P.X >= West + M - Eps && P.X <= East - M + Eps &&
               P.Y >= South + M - Eps && P.Y <= North - M + Eps;
    };
    auto CropOK = [](const FString& Name)
    {
        return Name.Equals(TEXT("strawberry")) || Name.Equals(TEXT("lettuce")) ||
               Name.Equals(TEXT("tomato")) || Name.Equals(TEXT("basil"));
    };
    auto DensityOK = [](double V) { return V >= 1 && V <= 20 && FMath::TruncToDouble(V) == V; };
    if (East <= West || North <= South || Height <= 0)
        Flag({}, TEXT("厂房尺寸无效，请检查四面边界和净高"));
    else if (!WithinLampPrecision())
        Flag({}, TEXT("厂房边界或净高超出本机灯位精度范围，请检查米制坐标"));
    if (Racks.Num() < 2 || Aisles.Num() + 1 != Racks.Num())
        Flag({}, TEXT("相邻两排应共用一条通道，请检查排数和通道引用"));
    if (!CropOK(Species) || MinReach < 0 || MinReach > MaxReach || !DensityOK(PlantsPerM) || CropHeight <= 0)
        Flag({}, TEXT("作物参数无效，请检查品种、株距和外伸范围"));
    if (Species.Equals(TEXT("basil")))
        Flag({}, TEXT("本机没有罗勒模型，请选择草莓、生菜或番茄幼苗"));
    auto CheckRate = [&](double Value, const TCHAR* Label)
    {
        if (!(Value >= 0. && Value <= 1.)) Flag({}, FString(Label) + TEXT("须在 0 至 100% 之间"));
    };
    CheckRate(Display.Vigor, TEXT("茂盛度"));
    CheckRate(Display.FruitSet, TEXT("结果率"));
    CheckRate(Display.BloomRate, TEXT("开花率"));
    CheckRate(Display.Ripeness, TEXT("成熟度"));
    CheckRate(Display.LeafAge, TEXT("老枯叶比例"));
    constexpr double Tip = AirframeWidth / 2, Fan = .28;
    TArray<int32> Order;
    for (int32 I = 0; I < Racks.Num(); ++I) Order.Add(I);
    Order.StableSort([&](int32 A, int32 B) { return Racks[A].Y < Racks[B].Y; });
    if (Pad.Size() + Tip > Radius || Pad.X - West < Radius || Pad.Y - South < Radius || North - Pad.Y < Radius ||
        (!Order.IsEmpty() && Racks[Order[0]].X - Fan - Pad.X < Radius))
        Flag({K::Pad, 0}, TEXT("起降区须在西侧空地内，并完整容纳原点机体及桨尖"));

    TSet<FString> Names;
    auto CheckName = [&](FFarmMapRef Ref, const FString& Id)
    {
        if (Id.TrimStartAndEnd().IsEmpty() || Id.Equals(TEXT("world")) || Names.Contains(Id))
            Flag(Ref, TEXT("对象 ID 为空、保留或重复，请重新编号"));
        Names.Add(Id);
    };
    for (int32 I = 0; I < Racks.Num(); ++I)
    {
        const auto& R = Racks[I];
        const FFarmMapRef Ref{K::Rack, I};
        CheckName(Ref, R.Id);
        if (R.Bays < 1 || R.Levels < 1 || R.BayLength <= .6 || R.Depth < .45)
            Flag(Ref, TEXT("跨数和层数须为正，跨长须大于 0.60 m，架深至少 0.45 m"));
        if (R.FirstLip < .16 || R.Pitch < .46)
            Flag(Ref, TEXT("首层槽口至少 0.16 m，层间距至少 0.46 m"));
        if (!R.Species.IsEmpty() && !CropOK(R.Species)) Flag(Ref, TEXT("请选择受支持的作物"));
        if (R.Species.Equals(TEXT("basil"))) Flag(Ref, TEXT("本机没有罗勒模型，请改选本排作物"));
        if (R.PlantsPerM != -1 && !DensityOK(R.PlantsPerM)) Flag(Ref, TEXT("每米株数须为 1 到 20 的整数"));
        if (!(R.MinReach == -1 && R.MaxReach == -1) && (R.MinReach < 0 || R.MinReach > R.MaxReach))
            Flag(Ref, TEXT("外伸量请按从小到大输入非负数"));
        if (R.Yaw != 0)
            Flag(Ref, TEXT("当前巡检仅支持东西向正排，请恢复为 0° 后再应用"));
        const double H = R.CropHeight == -1 ? CropHeight : R.CropHeight;
        if (H <= 0 || H > Metres(R.Pitch - .16))
            Flag(Ref, TEXT("株高须为正，与上一层至少留出 0.16 m"));
        if (Metres(R.FirstLip + R.Levels * R.Pitch - .035) > Height)
            Flag(Ref, TEXT("架顶超出厂房净高，请调整层数、层距或屋顶高度"));
        if (!Inside(R.At(0, -R.Depth / 2)) || !Inside(R.At(0, R.Depth / 2)) ||
            !Inside(R.At(R.Length(), -R.Depth / 2)) || !Inside(R.At(R.Length(), R.Depth / 2)))
            Flag(Ref, TEXT("架排越界，请移动或缩短架排"));
        if (InRack(R, Pad, Radius)) Flag({K::Pad, 0}, TEXT("起降区与架排重叠，请移开"));
        for (int32 J = 0; J < I; ++J)
            if (Overlap(R, Racks[J]))
            {
                Flag(Ref, TEXT("与 ") + Racks[J].Id + TEXT(" 重叠，请移开"));
                Flag({K::Rack, J}, TEXT("与 ") + R.Id + TEXT(" 重叠，请移开"));
            }
    }

    TSet<FString> SouthSides, NorthSides;
    for (int32 I = 0; I < Aisles.Num(); ++I)
    {
        auto& A = Aisles[I];
        const FFarmMapRef Ref{K::Aisle, I};
        CheckName(Ref, A.Id);
        const int32 J = RackIndex(A.SouthRack), L = RackIndex(A.NorthRack);
        A.West = A.East = A.Y = A.Width = 0;
        if (J == INDEX_NONE || L == INDEX_NONE || J == L)
        {
            Flag(Ref, TEXT("未找到相邻两排，请检查南北架排引用"));
            continue;
        }
        if (SouthSides.Contains(A.SouthRack) || NorthSides.Contains(A.NorthRack))
            Flag(Ref, TEXT("栽培面被多条通道重复占用"));
        SouthSides.Add(A.SouthRack);
        NorthSides.Add(A.NorthRack);
        const auto& S = Racks[J];
        const auto& N = Racks[L];
        if (Order.IndexOfByKey(J) + 1 != Order.IndexOfByKey(L))
            Flag(Ref, TEXT("须按南北顺序引用紧邻的两排架体"));
        if (S.X != N.X || FMath::Abs(S.Length() - N.Length()) > 1.e-9 * FMath::Max(S.Length(), N.Length()))
            Flag(Ref, TEXT("两侧架端未对齐，请核对西端 X、跨长和跨数"));
        if (RouteLevels.IsEmpty() && S.Levels != N.Levels)
            Flag(Ref, TEXT("两侧层数不同，请在巡检布设中选择共有层位"));
        const double Low = S.Y + S.Depth / 2, High = N.Y - N.Depth / 2;
        A.Width = Metres(High - Low);
        A.Y = Metres((Low + High) / 2);
        A.West = S.X;
        A.East = Metres(S.X + S.Length());
        if (A.East <= A.West) Flag(Ref, TEXT("两侧没有共用长度，请对齐架端"));
        if (FreeWidth(A) <= 0)
            Flag(Ref, FString::Printf(TEXT("单侧余量 %.0f mm，请增宽净廊或减小外伸"), 500 * FreeWidth(A)));
        if (!A.WestOpen) Flag(Ref, TEXT("西端须连通起降区，请开放西端"));
        if (A.West - Fan <= Tip)
            Flag(Ref, TEXT("西端风机距原点过近，请向东移动架排"));
        if (East - A.East <= (A.EastOpen ? 2 + Tip : 1.54))
            Flag(Ref, A.EastOpen ? TEXT("东端换廊道过窄，请保留至少 2.367 m")
                                 : TEXT("东端封板空间不足，须大于 1.54 m"));
    }
    if (RouteVersion != 1) Flag({}, TEXT("仅支持 route.version 1，请重建路线"));
    if (Direction != TEXT("forward") && Direction != TEXT("reverse") && Direction != TEXT("fixed_east"))
        Flag({}, TEXT("巡检方向无效，请选择正向、反向或机头朝东"));
    if (!Calibration.Equals(TEXT("first")) && !Calibration.Equals(TEXT("continue")))
        Flag({}, TEXT("校准方式无效，请重新选择首点或连续"));
    TSet<int32> CheckedLevels;
    for (int32 Level : RouteLevels)
    {
        const int32 Invalid = Racks.IndexOfByPredicate([&](const auto& R) { return R.Levels < Level; });
        if (Level < 1 || Invalid != INDEX_NONE || CheckedLevels.Contains(Level))
            Flag({K::Rack,Invalid}, FString::Printf(TEXT("巡检层号 %d 无效或重复，请检查架排层数或恢复全层"), Level));
        CheckedLevels.Add(Level);
    }
    TSet<FString> Walked;
    const FFarmMapAisle* Previous = nullptr;
    for (const FString& Id : Route)
    {
        const int32 I = AisleIndex(Id);
        if (I == INDEX_NONE || Walked.Contains(Id))
        {
            Flag({}, TEXT("失效或重复的路线引用 ") + Id + TEXT("，请重建顺序"));
            continue;
        }
        Walked.Add(Id);
        const auto& A = Aisles[I];
        if (Previous && !(Previous->WestOpen && A.WestOpen) && !(Previous->EastOpen && A.EastOpen))
            Flag({K::Aisle, I}, TEXT("与上一廊没有共用开放端，请检查换廊路线"));
        Previous = &A;
    }
    for (int32 I = 0; I < Aisles.Num(); ++I)
        if (!Walked.Contains(Aisles[I].Id)) Flag({K::Aisle, I}, TEXT("通道不在巡检路线内，请重建顺序"));

    auto CheckAnchor = [&](FFarmMapRef Ref, const FString& A, const FString& RelativeTo)
    {
        if (AisleIndex(A) == INDEX_NONE) Flag(Ref, TEXT("通道引用失效，请重新选择通道"));
        if (!RelativeTo.Equals(TEXT("world")) && RackIndex(RelativeTo) == INDEX_NONE && AisleIndex(RelativeTo) == INDEX_NONE)
            Flag(Ref, TEXT("锚点已失效，请改为世界坐标或重新挂接"));
    };
    auto FitsAisle = [&](const FString& Id, FVector2D P, double HalfWidth)
    {
        const int32 I = AisleIndex(Id);
        if (I == INDEX_NONE) return true; // Already reported by CheckAnchor.
        const auto& A = Aisles[I];
        return FMath::Abs(P.Y - A.Y) + HalfWidth <= A.Width / 2 &&
               P.X - HalfWidth >= West && P.X + HalfWidth <= East;
    };
    auto CheckDefects = [&](FFarmMapRef Ref, const TArray<FFarmMapDefect>& Defects)
    {
        for (const auto& D : Defects)
            if ((!D.Kind.Equals(TEXT("dust")) && !D.Kind.Equals(TEXT("occlusion")) && !D.Kind.Equals(TEXT("wear"))) ||
                D.Min.X < 0 || D.Min.Y < 0 || D.Max.X > 1 || D.Max.Y > 1 ||
                D.Min.X >= D.Max.X || D.Min.Y >= D.Max.Y || D.Strength < 0 || D.Strength > 1 || D.Seed < 0)
                Flag(Ref, TEXT("缺陷区域或强度无效，请检查起止范围或清洁复位"));
    };
    TSet<int32> TagIds, CalibrationIds;
    for (int32 I = 0; I < Tags.Num(); ++I)
    {
        const auto& T = Tags[I];
        const FFarmMapRef Ref{K::Tag, I};
        CheckAnchor(Ref, T.Aisle, T.Anchor);
        CheckDefects(Ref, T.Defects);
        if (T.Id < 0 || T.Id >= 587 || TagIds.Contains(T.Id))
            Flag(Ref, TEXT("Tag ID 冲突或越界，请指定未使用的 0 至 586"));
        TagIds.Add(T.Id);
        if (T.Size <= 0) Flag(Ref, TEXT("黑框边长须大于零"));
        if (T.Surface != TEXT("floor")) Flag(Ref, TEXT("L1 只接收地面 Tag，请改成地面后应用"));
        for (int32 C = 0; C < 4; ++C)
            if (!FitsAisle(T.Aisle, Anchor(T.Anchor) + T.Corner(C), 0))
            {
                Flag(Ref, TEXT("Tag 黑框超出 ") + T.Aisle + TEXT("，请检查位置、边长和方向"));
                break;
            }
    }
    for (const auto& T : ConfiguredTags)
    {
        CheckAnchor({}, T.Aisle, T.Anchor);
        if (CalibrationIds.Contains(T.Id) || T.Id < 0 || T.Id >= 587 || T.Size <= 0)
            Flag({}, TEXT("独立校准表中存在重复或无效的 Tag，请复核 ID 和边长"));
        CalibrationIds.Add(T.Id);
    }
    const auto& CalibrationTable = FollowTags ? Tags : ConfiguredTags;
    const auto& ConfiguredIds = FollowTags ? TagIds : CalibrationIds;
    for (int32 I = 0; I < Waypoints.Num(); ++I)
    {
        const auto& P = Waypoints[I];
        const int32 Id = P.TagId;
        if (!P.Aisle.IsEmpty())
        {
            const int32 J = AisleIndex(P.Aisle);
            if (J == INDEX_NONE || FMath::Abs(P.XY.Y - Aisles[J].Y) >= Aisles[J].Width / 2)
                Flag({K::Aisle,J}, FString::Printf(TEXT("航点 %d 已偏离通道，请复核外部航点"),I+1));
        }
        if (Id == INDEX_NONE || ConfiguredIds.Contains(Id)) continue;
        const int32 Match = Tags.IndexOfByPredicate([&](const auto& T) { return T.Id == Id; });
        Flag({K::Tag, Match}, FString::Printf(TEXT("航点 %d 的 Tag %d 未配置，请核对校准表"), I+1, Id));
    }
    for (int32 I = 0; I < Aisles.Num(); ++I)
    {
        const auto& A = Aisles[I];
        if (!CalibrationTable.ContainsByPredicate([&](const auto& T)
            { return T.Aisle.Equals(A.Id) && World(T).X < A.West; }))
            Flag({K::Aisle,I}, FollowTags ? TEXT("西端缺少校准码，请在架排西端以西放置 Tag")
                                          : TEXT("西端缺少校准码，请检查独立校准表或同步实物"));
    }
    PreviewRoute(*this);
    Names.Reset(); // Line IDs form their own namespace in L1.
    for (int32 I = 0; I < Lines.Num(); ++I)
    {
        const auto& L = Lines[I];
        const FFarmMapRef Ref{K::Line, I};
        CheckName(Ref, L.Id);
        CheckAnchor(Ref, L.Aisle, L.Anchor);
        CheckDefects(Ref, L.Defects);
        const auto Path = L.Path(Anchor(L.Anchor));
        for (int32 J = 0; J < Path.Num(); ++J)
        {
            if (L.Width <= 0 || (J && Path[J].Equals(Path[J-1], Eps)))
            {
                Flag(Ref, TEXT("标线各段的长度和宽度须大于零"));
                break;
            }
            if (!FitsAisle(L.Aisle, Path[J], L.Width / 2))
            {
                Flag(Ref, TEXT("标线超出 ") + L.Aisle + TEXT("，请检查端点、宽度、偏移和折点"));
                break;
            }
        }
    }
    Derived = Plates();
    TSet<int32> Overrides;
    for (const auto& O : Targets)
    {
        const int32 Idx = Derived.IndexOfByPredicate([&](const auto& P) { return P.Id == O.Id; });
        if (Idx == INDEX_NONE || Overrides.Contains(O.Id) || (!O.bCentre && !O.bSize))
            Flag({K::Target, Idx}, FString::Printf(TEXT("目标 %d 不存在或重复，请复位目标覆盖"), O.Id));
        Overrides.Add(O.Id);
    }
    for (int32 I = 0; I < Derived.Num(); ++I)
    {
        const auto& T = Derived[I];
        const FFarmMapRef Ref{K::Target, I};
        const int32 J = AisleIndex(T.Aisle);
        if (J == INDEX_NONE) continue;
        const auto& A = Aisles[J];
        const int32 L = RackIndex(T.Side == TEXT("north") ? A.NorthRack : A.SouthRack);
        if (L == INDEX_NONE || T.Level < 1 || T.Level > Racks[L].Levels)
        {
            Flag(Ref, TEXT("巡检目标没有对应的架排层位"));
            continue;
        }
        // Match inspection_plan._plate. Camera projection and obstruction
        // checks remain the simulator's job for the specific active rig.
        const auto& R = Racks[L];
        const double Normal = T.Side == TEXT("north") ? -1. : 1.;
        const double Y = Survey(R.Y + Normal * (R.Depth * .5 + Reach(R.Id) + .012));
        const double Lip = R.FirstLip + (T.Level - 1) * R.Pitch;
        const double Top = Lip + (R.CropHeight > 0 ? R.CropHeight : CropHeight);
        if (T.Size.GetMin() <= 0 || T.Centre.X - T.Size.X/2 < A.West || T.Centre.X + T.Size.X/2 > A.East ||
            T.Centre.Z < Survey(Lip) || T.Centre.Z > Survey(Top) ||
            (T.Centre.Y - Y) * Normal + .012 < T.Size.Y/2 || (A.Y - T.Centre.Y) * Normal <= T.Size.Y/2)
            Flag(Ref, TEXT("标牌超出架面可见范围，请检查架端、层高和冠层"));
    }
}
