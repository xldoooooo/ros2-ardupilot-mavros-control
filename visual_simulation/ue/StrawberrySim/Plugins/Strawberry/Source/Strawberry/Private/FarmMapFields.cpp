// Regenerate the inspector after each transaction. The map owns all numbers;
// the rows hold only the current value and the edit that it represents.
#include "SFarmMapEditor.h"

void SFarmMapEditor::BuildFields()
{
    using K = EFarmMapKind;
    using C = EFarmMapChange;
    using Setter = TFunction<void(double)>;
    auto& M = Draft.Map;
    const int32 I = Draft.Pick.Index;
    Fields.Reset();
    UpdateLamps();
    if (!M.Root) return;
    auto Number = [&](const TCHAR* Label, double Value, const TCHAR* Unit, double Step, double Min,
                      double Max, C Change, Setter Set)
    {
        Fields.Add({Label, {}, Unit, Value, Min, Max, Step, Change, MoveTemp(Set)});
    };
    auto Metres = [&](const TCHAR* Label, double& V, C Change, double Min = -500., double Max = 500., double Step = .01)
    {
        Number(Label, V, TEXT("m"), Step, Min, Max, Change, [&V](double N) { V = N; });
    };
    auto Button = [&](const TCHAR* Label, const FString& Text, C Change, TFunction<void()> Invoke)
    {
        Fields.Add({Label, Text, {}, 0, 0, 0, 0, Change, [Invoke](double) { Invoke(); }});
    };
    auto Option = [&](const TCHAR* Label, int32 Selected, const TArray<FString>& Items, C Change, Setter Set)
    {
        const int32 N = Items.Num();
        if (!N) return;
        Fields.Add({Label, Items.IsValidIndex(Selected) ? Items[Selected] : FString(TEXT("请选择")), {},
                   double(Selected), -1, double(N), 1, Change, [N, Set](double V) { Set((int32(V) + N) % N); }});
    };
    auto Toggle = [&](const TCHAR* Label, bool& B, C Change)
    {
        Option(Label, B ? 1 : 0, {TEXT("关闭"), TEXT("开启")}, Change, [&B](double V) { B = V != 0; });
    };
    auto Species = [&](FString Current, bool Global)
    {
        TArray<FString> Labels{TEXT("草莓"), TEXT("绿叶生菜"), TEXT("番茄幼苗")};
        TArray<FString> Keys{TEXT("strawberry"), TEXT("lettuce"), TEXT("tomato")};
        if (!Global) { Labels.Insert(TEXT("继承全场"), 0); Keys.Insert(TEXT(""), 0); }
        Option(Global ? TEXT("整场作物") : TEXT("本排作物"), Keys.IndexOfByKey(Current), Labels, C::Structure,
               [this, Keys, Global](double V) { Draft.Crop(Keys[int32(V)], Global); });
    };
    auto Vertical = [&](int32 Row)
    {
        if (!M.Racks.IsValidIndex(FMath::Max(Row, 0))) return;
        const auto& Sample = M.Racks[FMath::Max(Row, 0)];
        auto Update = [this, Row](auto Operation)
        {
            for (int32 J = 0; J < Draft.Map.Racks.Num(); ++J)
            {
                if (Row >= 0 && J != Row) continue;
                auto& R = Draft.Map.Racks[J];
                const double H = R.TopLip();
                Operation(R);
                if (Draft.bLockHeight && R.Levels > 1) R.Pitch = (H - R.FirstLip) / (R.Levels - 1);
            }
        };
        Number(TEXT("层数"), Sample.Levels, TEXT("层"), 1, 1, 16, C::Structure,
               [Update](double V) { Update([&](auto& R) { R.Levels = int32(V); }); });
        Number(TEXT("首层槽口"), Sample.FirstLip, TEXT("m"), .005, .04, 4, C::Structure,
               [Update](double V) { Update([&](auto& R) { R.FirstLip = V; }); });
        Option(TEXT("层高联动"), Draft.bLockHeight, {TEXT("固定层距"), TEXT("固定顶层")}, C::None,
               [this](double V) { Draft.bLockHeight = V > 0; });
        if (!Draft.bLockHeight)
        {
            Number(TEXT("层间距"), Sample.Pitch, TEXT("m"), .01, .1, 3, C::Structure,
                   [Update](double V) { Update([&](auto& R) { R.Pitch = V; }); });
            Fields.Add({TEXT("顶层槽口"), FString::Printf(TEXT("%.3f m"), Sample.TopLip()), TEXT("推导")});
        }
        else
        {
            Number(TEXT("顶层槽口"), Sample.TopLip(), TEXT("m"), .05, .1, 20, C::Structure,
                   [this, Row](double V)
                   {
                       for (int32 J = 0; J < Draft.Map.Racks.Num(); ++J)
                       {
                           if (Row >= 0 && J != Row) continue;
                           auto& R = Draft.Map.Racks[J];
                           if (R.Levels > 1) R.Pitch = (V - R.FirstLip) / (R.Levels - 1);
                           else R.FirstLip = V;
                       }
                   });
            Fields.Add({TEXT("层间距"), FString::Printf(TEXT("%.3f m"), Sample.Pitch), TEXT("推导")});
        }
    };
    auto Locate = [&](const FString& Anchor, FString& Aisle)
    {
        TArray<FString> Lanes, Names{TEXT("world")}, Labels{TEXT("固定在世界")};
        for (const auto& A : M.Aisles) { Lanes.Add(A.Id); Names.Add(A.Id); Labels.Add(A.Id); }
        for (const auto& R : M.Racks) { Names.Add(R.Id); Labels.Add(R.Id); }
        Option(TEXT("所在通道"), Lanes.IndexOfByKey(Aisle), Lanes, C::Navigation,
               [&Aisle, Lanes](double V) { Aisle = Lanes[int32(V)]; });
        Option(TEXT("相对锚点"), Names.IndexOfByKey(Anchor), Labels, C::Navigation,
               [this, Names](double V) { Draft.Reanchor(Names[int32(V)]); });
    };
    auto Calibration = [&]()
    {
        Option(TEXT("校准表"), M.FollowTags ? 0 : 1, {TEXT("跟随实物"), TEXT("独立配置")}, C::Navigation,
               [this](double V) { Draft.Follow(V == 0); });
    };
    auto EditDefect = [&]()
    {
        Button(TEXT("局部退化"), TEXT("查看与编辑"), C::None, [this]() { OpenPanel(Panel::Defects); });
    };
    if (Page == Panel::Layout && M.Racks.Num() >= 2)
    {
        const auto& R = M.Racks[0];
        Number(TEXT("架排数"), M.Racks.Num(), TEXT("排"), 1, 2, 32, C::Structure,
               [this](double V) { Draft.Resize(int32(V)); Fit(); });
        Number(TEXT("架长"), R.Length(), TEXT("m"), 2, 1, 160, C::Structure,
               [this](double V) { Draft.Length(V); Fit(); });
        Number(TEXT("实际净廊宽"), Draft.MeanWidth(), TEXT("m"), .05, .1, 10, C::Structure,
               [this](double V) { Draft.Reflow(V); Fit(); });
        Number(TEXT("架深"), R.Depth, TEXT("m"), .05, .15, 4, C::Structure, [this, &M](double V)
        {
            const double Width = Draft.MeanWidth();
            for (auto& Row : M.Racks) Row.Depth = V;
            Draft.Reflow(Width);
            Fit();
        });
        Vertical(-1);
        Metres(TEXT("厂房净高"), M.Height, C::Structure, .5, 20, .1);
        Number(TEXT("西端横道"), R.X - M.West, TEXT("m"), .1, 0, 80, C::Structure,
               [this, &M](double V) { M.West = M.Racks[0].X - V; Fit(); });
        Number(TEXT("东端横道"), M.East - R.X - R.Length(), TEXT("m"), .1, 0, 80, C::Structure,
               [this, &M](double V) { M.East = M.Racks[0].X + M.Racks[0].Length() + V; Fit(); });
        Metres(TEXT("南墙 Y"), M.South, C::Structure);
        Metres(TEXT("北墙 Y"), M.North, C::Structure);
        Button(TEXT("横道与开口"), TEXT("逐廊设置"), C::None, [this]() { Do(Command::SelectKind, int32(K::Aisle)); });
        Button(TEXT("全场预设"), TEXT("新建与示例"), C::None, [this]() { Show(Dialog::Templates); });
    }
    else if (Page == Panel::Crop)
    {
        Species(M.Species, true);
        auto& Traits = M.Display;
        const auto Growth = C::Appearance | C::Lighting;
        Number(TEXT("茂盛度"), 100 * Traits.Vigor, TEXT("%"), 5, 0, 100, Growth,
               [&Traits](double N) { Traits.Vigor = N * .01; });
        Button(TEXT("稀疏"), TEXT("设为 0%"), Growth, [&Traits]() { Traits.Vigor = 0; });
        Button(TEXT("标准"), TEXT("设为 50%"), Growth, [&Traits]() { Traits.Vigor = .5; });
        Button(TEXT("繁茂"), TEXT("设为 100%"), Growth, [&Traits]() { Traits.Vigor = 1; });
        // The static light transfer excludes all crop meshes.
        auto Rate = [&](const TCHAR* Label, double& Value)
        {
            Number(Label, 100 * Value, TEXT("%"), 5, 0, 100, C::Appearance,
                   [&Value](double N) { Value = N * .01; });
        };
        Rate(TEXT("结果率"), Traits.FruitSet);
        Rate(TEXT("开花率"), Traits.BloomRate);
        Rate(TEXT("成熟度"), Traits.Ripeness);
        Rate(TEXT("老枯叶比例"), Traits.LeafAge);
        Button(TEXT("花果与老叶"), TEXT("恢复默认"), C::Appearance, [&Traits]()
        {
            const FFarmMapDisplay Defaults;
            Traits.FruitSet = Defaults.FruitSet;
            Traits.BloomRate = Defaults.BloomRate;
            Traits.Ripeness = Defaults.Ripeness;
            Traits.LeafAge = Defaults.LeafAge;
        });
        Number(TEXT("每米株数"), M.PlantsPerM, TEXT("株"), 1, 1, 20, C::Structure,
               [&M](double V) { M.PlantsPerM = V; });
        Number(TEXT("株距"), 1. / FMath::Max(1., M.PlantsPerM), TEXT("m"), .01, .05, 1, C::Structure,
               [this, &M](double V)
               {
                   M.PlantsPerM = FMath::RoundToDouble(1 / V);
                   Notify(FString::Printf(TEXT("每米整株种植，已折算为 %.0f 株 / m，实际株距 %.4f m"),
                                           M.PlantsPerM, 1 / M.PlantsPerM));
               });
        Metres(TEXT("植株高度"), M.CropHeight, C::Structure, .01, 3);
        Metres(TEXT("最小外伸"), M.MinReach, C::Structure, 0, .5, .001);
        Metres(TEXT("最大外伸"), M.MaxReach, C::Structure, 0, .5, .001);
        Number(TEXT("随机种子"), M.Seed, TEXT(""), 1, 0, MAX_int32, C::Structure,
               [&M](double V) { M.Seed = int32(V); });
        Button(TEXT("局部替换"), TEXT("选择架排"), C::None, [this]() { Do(Command::SelectKind, int32(K::Rack)); });
    }
    else if (Page == Panel::Environment)
    {
        auto& V = M.Display;
        const bool All = V.Drip && V.Cables && V.Bees && V.Petals;
        const bool Any = V.Drip || V.Cables || V.Bees || V.Petals;
        Fields.Add({TEXT("细节方案"), All ? TEXT("增强") : Any ? TEXT("自定义") : TEXT("简洁")});
        const auto Hardware = C::Appearance | C::Lighting;
        Button(TEXT("简洁"), TEXT("关闭四项"), Hardware, [&V]() { V.Drip = V.Cables = V.Bees = V.Petals = false; });
        Button(TEXT("增强"), TEXT("开启四项"), Hardware, [&V]() { V.Drip = V.Cables = V.Bees = V.Petals = true; });
        Toggle(TEXT("滴灌与供水"), V.Drip, Hardware);
        Toggle(TEXT("LED 供电附件"), V.Cables, Hardware);
        Toggle(TEXT("传粉蜂"), V.Bees, C::Appearance);
        Toggle(TEXT("落花与气流"), V.Petals, C::Appearance);
        Toggle(TEXT("地面导轨"), M.Rails, C::Structure);
        Toggle(TEXT("栽培照明"), M.Lights, C::Imaging | C::Lighting);
    }
    else if (Page == Panel::Inspection)
    {
        Calibration();
        const int32 Facing = M.Direction == TEXT("fixed_east") ? 2 : M.Direction == TEXT("reverse") ? 1 : 0;
        Option(TEXT("巡检方向"), Facing, {TEXT("正向"), TEXT("反向"), TEXT("机头朝东")}, C::Navigation,
               [&M](double V)
               {
                   M.Direction = V == 2 ? TEXT("fixed_east") : V == 1 ? TEXT("reverse") : TEXT("forward");
               });
        Option(TEXT("校准方式"), M.Calibration == TEXT("continue"), {TEXT("首点"), TEXT("连续")}, C::Navigation,
               [&M](double V) { M.Calibration = V == 0 ? TEXT("first") : TEXT("continue"); });
        for (const auto Kind : {K::Aisle, K::Line, K::Tag, K::Pad, K::Target})
        {
            const TCHAR* Label = Kind == K::Aisle ? TEXT("通道与端部") : Kind == K::Line ? TEXT("巡检标线") :
                                 Kind == K::Tag ? TEXT("地面 Tag") : Kind == K::Pad ? TEXT("起降区") : TEXT("巡检目标");
            Button(Label, FString::Printf(TEXT("选择  /  %d"), M.Count(Kind)), C::None,
                   [this, Kind]() { Do(Command::SelectKind, int32(Kind)); });
        }
        Button(TEXT("巡检顺序"), TEXT("按排重建顺序"), C::Navigation, [this]() { Draft.RebuildRoute(); });
        Button(TEXT("成组标线与码"), TEXT("沿通道对齐"), C::Navigation, [this]() { Draft.AlignMarkers(); });
        Button(TEXT("目标位置"), TEXT("恢复原计划"), C::Navigation, [&M]() { M.Targets.Reset(); });
        int32 Common = M.Racks.IsEmpty() ? 0 : M.Racks[0].Levels;
        for (const auto& R : M.Racks) Common = FMath::Min(Common, R.Levels);
        if (Common > 0)
            Button(TEXT("双侧巡检"), FString::Printf(TEXT("选取全部 %d 个共有层"), Common), C::Navigation, [&M,Common]()
            {
                M.RouteLevels.Reset();
                for (int32 L = 1; L <= Common; ++L) M.RouteLevels.Add(L);
            });
        if (!M.RouteLevels.IsEmpty())
            Button(TEXT("指定巡检层"), TEXT("恢复全层"), C::Navigation, [&M]() { M.RouteLevels.Reset(); });
        if (M.HasWaypoints)
            Button(TEXT("外部航点"), TEXT("移除自定义航点"), C::Navigation, [&M]()
            {
                M.Waypoints.Reset();
                M.HasWaypoints = false;
            });
        for (int32 L = 1; L <= Common; ++L)
        {
            const bool Enabled = M.RouteLevels.IsEmpty() || M.RouteLevels.Contains(L);
            Option(*FString::Printf(TEXT("第 %d 层"),L), Enabled, {TEXT("跳过"),TEXT("巡检")}, C::Navigation,
                   [this,&M,L,Common](double V)
            {
                if (M.RouteLevels.IsEmpty())
                    for (int32 J=1; J<=Common; ++J) M.RouteLevels.Add(J);
                if (V > 0) M.RouteLevels.AddUnique(L);
                else if (M.RouteLevels.Num() > 1) M.RouteLevels.Remove(L);
                else Notify(TEXT("至少保留一个巡检层位"),true);
            });
        }
    }
    else if (Page == Panel::Object && M.Has(Draft.Pick))
    {
        switch (Draft.Pick.Kind)
        {
        case K::Rack:
        {
            auto& R = M.Racks[I];
            Species(R.Species, false);
            Vertical(I);
            Metres(TEXT("西端 X"), R.X, C::Structure);
            Metres(TEXT("中心 Y"), R.Y, C::Structure);
            Metres(TEXT("架深"), R.Depth, C::Structure, .15, 4);
            Number(TEXT("朝向"), R.Yaw, TEXT("°"), 5, -360, 360, C::Structure,
                   [this, &R](double V) { Draft.Rotate(V - R.Yaw); });
            Number(TEXT("跨数"), R.Bays, TEXT("跨"), 1, 1, 80, C::Structure, [&R](double V) { R.Bays = int32(V); });
            Metres(TEXT("每跨长度"), R.BayLength, C::Structure, .1, 10);
            Button(TEXT("插入架排"), TEXT("北侧插入"), C::Structure, [this, I]() { Draft.InsertRack(I); Fit(); });
            for (int32 Level = 0; Level < LampHeights.Num(); ++Level)
                Fields.Add({FString::Printf(TEXT("第 %d 层灯高"),Level+1),
                            FString::Printf(TEXT("%.3f m"),LampHeights[Level]),TEXT("推导")});
            break;
        }
        case K::Aisle:
        {
            auto& A = M.Aisles[I];
            Fields.Add({TEXT("南侧 / 北侧"), A.SouthRack + TEXT(" / ") + A.NorthRack});
            Fields.Add({TEXT("净通道"), FString::Printf(TEXT("%.3f m"), A.Width)});
            Fields.Add({TEXT("单侧桨尖余量"), FString::Printf(TEXT("%+.1f mm"), 500 * M.FreeWidth(A))});
            Toggle(TEXT("西端可通行"), A.WestOpen, C::Structure);
            Toggle(TEXT("东端可通行"), A.EastOpen, C::Structure);
            const int32 Pos = M.Route.IndexOfByKey(A.Id);
            if (Pos != INDEX_NONE) Number(TEXT("巡检次序"), Pos + 1, TEXT(""), 1, 1, M.Route.Num(), C::Navigation,
                                         [&M, Pos](double V) { M.Route.Swap(Pos, int32(V) - 1); });
            break;
        }
        case K::Line:
        {
            auto& L = M.Lines[I];
            EditDefect();
            Metres(TEXT("起点 X"), L.Start.X, C::Navigation);
            Metres(TEXT("起点 Y"), L.Start.Y, C::Navigation);
            Metres(TEXT("终点 X"), L.End.X, C::Navigation);
            Metres(TEXT("终点 Y"), L.End.Y, C::Navigation);
            Metres(TEXT("线宽"), L.Width, C::Imaging, .001, 1, .001);
            Metres(TEXT("左侧偏移"), L.Offset, C::Navigation, -5, 5, .005);
            Metres(TEXT("中点弓高"), L.Bend, C::Navigation, -5, 5, .005);
            Button(TEXT("折线"), TEXT("插入折点"), C::Navigation, [this]() { Draft.AppendKnot(KnotIndex); });
            if (!L.Knots.IsEmpty())
            {
                KnotIndex = FMath::Clamp(KnotIndex, 0, L.Knots.Num()-1);
                Number(TEXT("当前折点"), KnotIndex + 1, TEXT(""), 1, 1, L.Knots.Num(), C::None,
                       [this](double V) { KnotIndex = int32(V) - 1; });
                Metres(TEXT("折点 X"), L.Knots[KnotIndex].X, C::Navigation);
                Metres(TEXT("折点 Y"), L.Knots[KnotIndex].Y, C::Navigation);
                Button(TEXT("折线"), TEXT("删除折点"), C::Navigation, [this, &L]() { L.Knots.RemoveAt(KnotIndex); });
            }
            Number(TEXT("红"), L.Colour.R, TEXT(""), 1, 0, 255, C::Imaging, [&L](double V) { L.Colour.R = uint8(V); });
            Number(TEXT("绿"), L.Colour.G, TEXT(""), 1, 0, 255, C::Imaging, [&L](double V) { L.Colour.G = uint8(V); });
            Number(TEXT("蓝"), L.Colour.B, TEXT(""), 1, 0, 255, C::Imaging, [&L](double V) { L.Colour.B = uint8(V); });
            Option(TEXT("表面材质"), L.Material == TEXT("paint"), {TEXT("胶带"), TEXT("涂料")}, C::Imaging,
                   [&L](double V) { L.Material = V == 0 ? TEXT("tape") : TEXT("paint"); });
            Locate(L.Anchor, L.Aisle);
            break;
        }
        case K::Tag:
        {
            auto& T = M.Tags[I];
            Calibration();
            EditDefect();
            Number(TEXT("36h11 ID"), T.Id, TEXT(""), 1, 0, 586, C::Navigation, [&T](double V) { T.Id = int32(V); });
            Metres(TEXT("中心 X"), T.Centre.X, C::Navigation);
            Metres(TEXT("中心 Y"), T.Centre.Y, C::Navigation);
            Metres(TEXT("黑框边长"), T.Size, C::Imaging, .005, 5, .005);
            Number(TEXT("上沿朝向"), T.Yaw, TEXT("°"), 5, -360, 360, C::Navigation, [&T](double V) { T.Yaw = V; });
            Option(TEXT("安装面"), T.Surface == TEXT("floor") ? 0 : 1, {TEXT("地面"), TEXT("架面草稿")}, C::Navigation,
                   [&T](double V) { T.Surface = V == 0 ? TEXT("floor") : TEXT("rack"); });
            Locate(T.Anchor, T.Aisle);
            if (!M.FollowTags)
            {
                auto* Config = M.ConfiguredTags.FindByPredicate([&](const auto& Other) { return Other.Id == T.Id; });
                if (Config)
                {
                    Metres(TEXT("校准 X"), Config->Centre.X, C::Navigation);
                    Metres(TEXT("校准 Y"), Config->Centre.Y, C::Navigation);
                    Metres(TEXT("校准边长"), Config->Size, C::Navigation, .005, 5, .005);
                    Number(TEXT("校准朝向"), Config->Yaw, TEXT("°"), 5, -360, 360, C::Navigation,
                           [Config](double V) { Config->Yaw = V; });
                }
                Button(TEXT("整张校准表"), TEXT("从实物复制"), C::Navigation, [this]() { Draft.CopyCalibration(); });
            }
            break;
        }
        case K::Pad:
            Metres(TEXT("起降点 X"), M.Pad.X, C::Navigation);
            Metres(TEXT("起降点 Y"), M.Pad.Y, C::Navigation);
            Metres(TEXT("半径"), M.Radius, C::Navigation, .1, 5);
            break;
        case K::Target:
        {
            const auto T = M.Derived[I];
            Fields.Add({TEXT("目标位置"), T.Side == TEXT("north") ? TEXT("北侧") : TEXT("南侧")});
            Number(TEXT("成对位置 X"), T.Centre.X, TEXT("m"), .01, -500, 500, C::Navigation,
                   [this, T](double V) { Draft.MovePlates({V, T.Centre.Y, T.Centre.Z}); });
            Number(TEXT("牌面位置 Y"), T.Centre.Y, TEXT("m"), .001, -500, 500, C::Navigation,
                   [this, T](double V) { Draft.MovePlates({T.Centre.X, V, T.Centre.Z}); });
            Number(TEXT("成对高度 Z"), T.Centre.Z, TEXT("m"), .005, .01, 20, C::Navigation,
                   [this, T](double V) { Draft.MovePlates({T.Centre.X, T.Centre.Y, V}); });
            Number(TEXT("牌面宽度"), T.Size.X, TEXT("m"), .001, .001, 1, C::Imaging,
                   [this, T](double V) { Draft.ResizePlate({V, T.Size.Y, T.Size.Z}); });
            Number(TEXT("牌面高度"), T.Size.Z, TEXT("m"), .001, .001, 1, C::Imaging,
                   [this, T](double V) { Draft.ResizePlate({T.Size.X, T.Size.Y, V}); });
            Number(TEXT("牌面厚度"), T.Size.Y, TEXT("m"), .001, .001, 1, C::Imaging,
                   [this, T](double V) { Draft.ResizePlate({T.Size.X, V, T.Size.Z}); });
            Button(TEXT("目标覆盖"), TEXT("恢复本对"), C::Navigation, [this]() { Draft.ResetPlates(); });
            break;
        }
        default: break;
        }
    }
    else if (Page == Panel::Defects)
    {
        if (auto* List = Draft.Defects())
        {
            const TArray<FString> Kinds{TEXT("dust"), TEXT("occlusion"), TEXT("wear")};
            const TArray<FString> Names{TEXT("灰尘"), TEXT("局部遮挡"), TEXT("磨损")};
            for (int32 J = 0; J < Kinds.Num(); ++J)
            {
                Button(*Names[J], TEXT("添加区域"), C::Imaging, [this, List, Kind = Kinds[J]]()
                {
                    if (List->Num() >= 64) return;
                    DefectIndex = List->Add({Kind, {.2,.2}, {.5,.6}, .75, 42});
                    bCompare = false;
                });
            }
            if (!List->IsEmpty())
            {
                DefectIndex = FMath::Clamp(DefectIndex, 0, List->Num()-1);
                auto& V = (*List)[DefectIndex];
                const int32 NameIndex = Kinds.IndexOfByKey(V.Kind);
                const FString Label = Names.IsValidIndex(NameIndex) ? Names[NameIndex] : V.Kind;
                Button(TEXT("当前区域"), FString::Printf(TEXT("%d / %d  %s"), DefectIndex+1, List->Num(), *Label),
                       C::None, [this, List]() { DefectIndex = (DefectIndex + 1) % List->Num(); });
                auto Fraction = [&](const TCHAR* Title, double& X)
                {
                    Number(Title, X * 100, TEXT("%"), 5, 0, 100, C::Imaging, [&X](double N) { X = N * .01; });
                };
                Fraction(TEXT("起点 U"), V.Min.X);
                Fraction(TEXT("起点 V"), V.Min.Y);
                Fraction(TEXT("终点 U"), V.Max.X);
                Fraction(TEXT("终点 V"), V.Max.Y);
                Fraction(TEXT("强度"), V.Strength);
                Number(TEXT("随机种子"), V.Seed, TEXT(""), 1, 0, MAX_int32, C::Imaging,
                       [&V](double N) { V.Seed = int32(N); });
                Toggle(TEXT("对照清洁图"), bCompare, C::None);
                Button(TEXT("当前区域"), TEXT("删除"), C::Imaging, [this, List]() { List->RemoveAt(DefectIndex); });
                Button(TEXT("清洁复位"), TEXT("移除全部"), C::Imaging, [this, List]() { List->Reset(); bCompare = false; });
            }
        }
    }
    Scroll(0);
}
