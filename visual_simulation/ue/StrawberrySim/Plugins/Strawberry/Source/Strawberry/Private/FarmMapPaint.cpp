// The game and the editor share the same packaged Chinese fonts and scale.
#include "SFarmMapEditor.h"
#include "FarmMarkings.h"
#include "Brushes/SlateDynamicImageBrush.h"
#include "Fonts/FontMeasure.h"
#include "Framework/Application/SlateApplication.h"
#include "Rendering/DrawElements.h"
#include "Rendering/SlateRenderer.h"
#include "Styling/CoreStyle.h"

namespace FarmMapStyle
{
FLinearColor Colour(uint32 RGB, float Opacity = 1)
{
    FLinearColor C = FLinearColor::FromSRGBColor(FColor(RGB >> 16, (RGB >> 8) & 255, RGB & 255));
    C.A = Opacity;
    return C;
}

const auto Base = Colour(0x11171D), Surface = Colour(0x1C252C), Tile = Colour(0x303E48), Hot = Colour(0x42535E);
const auto White = Colour(0xF5F9FA), Grey = Colour(0xA6B8C1), Berry = Colour(0xDE1E43), Bright = Colour(0xFF5270);
const auto Mint = Colour(0x8FE5BE), Blue = Colour(0x6ECBFF), Gold = Colour(0xFFCB75), Hair = Colour(0xB4D1DE, .17f);
TSharedPtr<FSlateDynamicImageBrush> PrintBrush(const TArray<FColor>& Image, int32 Width, int32 Height)
{
    // Slate owns its BGRA copy. Names use a number suffix so repeated edits
    // do not intern a new name string for each generated preview.
    static int32 Next = 0;
    TArray<uint8> Bytes;
    Bytes.Append(reinterpret_cast<const uint8*>(Image.GetData()), Image.Num() * sizeof(FColor));
    return FSlateDynamicImageBrush::CreateWithImageData(FName(TEXT("FarmMapPrint"), ++Next),
                                                        FVector2f(float(Width), float(Height)), Bytes);
}
struct Area
{
    float X, Y, W, H;
    FSlateRect Bounds() const { return FSlateRect(X, Y, X+W, Y+H); }
};
}

class FFarmMapPainter
{
    using Editor = SFarmMapEditor;
    using C = Editor::Command;
    using D = Editor::Dialog;
    using P = Editor::Panel;
    using K = EFarmMapKind;
    using A = FarmMapStyle::Area;
    const Editor& S;
    const FFarmMap& M;
    const FGeometry& Geo;
    FSlateWindowElementList& Out;
    int32 Layer;
    float Scale;
    FVector2f Origin;
    const FSlateBrush* Solid = FCoreStyle::Get().GetBrush(TEXT("WhiteBrush"));
    TSharedRef<FSlateFontMeasure> FontMeasure = FSlateApplication::Get().GetRenderer()->GetFontMeasureService();
    FPaintGeometry Rect(A R) const
    {
        return Geo.ToPaintGeometry(FVector2f(R.W, R.H),
            FSlateLayoutTransform(Scale, Origin + Scale * FVector2f(R.X, R.Y)));
    }
    void Box(A R, FLinearColor Ink, float Rotation = 0)
    {
        if (R.W <= 0 || R.H <= 0) return;
        if (!Rotation) FSlateDrawElement::MakeBox(Out, ++Layer, Rect(R), Solid, ESlateDrawEffect::None, Ink);
        else FSlateDrawElement::MakeRotatedBox(Out, ++Layer, Rect(R), Solid, ESlateDrawEffect::None,
            Rotation, TOptional<FVector2f>(), FSlateDrawElement::RelativeToElement, Ink);
    }
    void Label(float X, float Y, const FString& Text, float Size = 21, FLinearColor Ink = FarmMapStyle::White,
               bool Bold = false, float Align = 0, float Width = 0)
    {
        if (Text.IsEmpty()) return;
        FSlateFontInfo Font(S.Fonts, Size * .75f, Bold ? TEXT("Bold") : TEXT("Regular"));
        FVector2f Extent(FontMeasure->Measure(Text, Font));
        FString Shown = Text;
        if (Width > 0 && Extent.X > Width)
        {
            int32 A0 = 0, A1 = Text.Len();
            while (A1 - A0 > 1)
            {
                const int32 Mid = (A0 + A1) / 2;
                if (FontMeasure->Measure(Text.Left(Mid) + TEXT("…"), Font).X <= Width) A0 = Mid;
                else A1 = Mid;
            }
            Shown = Text.Left(A0) + TEXT("…");
            Extent = FVector2f(FontMeasure->Measure(Shown, Font));
        }
        A R{X - Extent.X * Align, Y - Extent.Y / 2, Extent.X + 3, Extent.Y + 2};
        FSlateDrawElement::MakeText(Out, ++Layer, Rect(R), Shown, Font, ESlateDrawEffect::None, Ink);
    }
    void Path(TArray<FVector2f> V, FLinearColor Ink, float Weight = 2)
    {
        if (V.Num() < 2) return;
        FSlateDrawElement::MakeLines(Out, ++Layer, Rect({0,0,1920,1080}), MoveTemp(V), ESlateDrawEffect::None, Ink, true, Weight);
    }
    void Line(FVector2f A0, FVector2f A1, FLinearColor Ink, float Weight = 2)
    {
        Path({A0, A1}, Ink, Weight);
    }
    void Circle(FVector2f P0, float Radius, FLinearColor Ink, float Weight = 2)
    {
        TArray<FVector2f> Points;
        for (int32 I = 0; I <= 48; ++I) Points.Add(P0 + FVector2f(Radius, 0).GetRotated(7.5f * I));
        Path(MoveTemp(Points), Ink, Weight);
    }
    bool Hit(A R, C Action, int32 Index)
    {
        return S.Zones.Add({R.Bounds(), Action, Index}) == S.Focus;
    }
    void Button(A R, const FString& Text, C Action, int32 Index = 0, bool On = false, bool Enabled = true,
                float FontSize = 21)
    {
        using namespace FarmMapStyle;
        const bool Hover = Enabled && Hit(R, Action, Index);
        Box(R, !Enabled ? Base : On ? (Hover ? Bright : Berry) : Hover ? Hot : Tile);
        Label(R.X + R.W / 2, R.Y + R.H / 2 - 1, Text, FontSize, Enabled ? White : Grey, true, .5f, R.W - 10);
    }
    bool Bad(FFarmMapRef Object) const
    {
        return M.Issues.ContainsByPredicate([&](const auto& V) { return V.Object == Object; });
    }
    FLinearColor Accent(FFarmMapRef Object, FLinearColor Default) const
    {
        using namespace FarmMapStyle;
        return Bad(Object) ? Bright : S.Draft.Pick == Object ? Gold : S.Hover == Object ? White : Default;
    }
    void Header();
    void Canvas();
    void Racks();
    void Marks();
    void PrintTag(int32 Index, FVector2f XY, float Side, FLinearColor Ink);
    bool PrintTape(int32 Index, const TArray<FVector2D>& Points, int32& Remaining, bool Highlight);
    void Inspect();
    void Footer();
    void Overlay();
    void PresetPage();
public:
    FFarmMapPainter(const Editor& Widget, const FGeometry& Geometry, FSlateWindowElementList& List, int32 BaseLayer)
        : S(Widget), M(Widget.Draft.Map), Geo(Geometry), Out(List), Layer(BaseLayer)
    {
        const FVector2f Size(Geo.GetLocalSize());
        Scale = FMath::Max(.01f, FMath::Min(Size.X/1920.f, Size.Y/1080.f));
        Origin = Size * .5f - Scale * FVector2f(960,540);
    }
    int32 Draw()
    {
        S.Zones.Reset();
        FSlateDrawElement::MakeBox(Out, ++Layer, Geo.ToPaintGeometry(), Solid, ESlateDrawEffect::None, FarmMapStyle::Base);
        Header();
        Canvas();
        Inspect();
        Footer();
        if (S.Modal != D::None)
        {
            S.Zones.Reset();
            Overlay();
        }
        return Layer;
    }
};

int32 SFarmMapEditor::OnPaint(const FPaintArgs& Args, const FGeometry& G, const FSlateRect& Clip,
                              FSlateWindowElementList& Out, int32 Layer, const FWidgetStyle& Style, bool Enabled) const
{
    FFarmMapPainter Paint(*this, G, Out, Layer);
    return SCompoundWidget::OnPaint(Args, G, Clip, Out, Paint.Draw(), Style, Enabled);
}

void FFarmMapPainter::Header()
{
    using namespace FarmMapStyle;
    Box({46,36,6,42}, Berry);
    Label(71,55,TEXT("场景设置"),34,White,true);
    const FString Farm = M.Farm == TEXT("fuyang") ? TEXT("富阳") : M.Farm == TEXT("jiande") ? TEXT("建德") : TEXT("未载入");
    if (S.CurrentPreset != INDEX_NONE)
    {
        const auto& Item = Editor::Presets[S.CurrentPreset];
        Label(247,41,FString(Item.Title) + (S.bDirty ? TEXT("    *") : TEXT("")),22,White,true,0,500);
        Label(247,71,S.Draft.PendingPhysical ? TEXT("本次编辑将在用户目录另存为独立方案") :
              FString::Printf(TEXT("%s    /    %s    ·    r%d"),*Farm,*M.LayoutId,M.Revision),18,Grey,false,0,500);
    }
    else Label(247,56,Farm + TEXT("    /    ") + M.LayoutId + (S.bDirty ? TEXT("    *") : TEXT("")),22,Grey,false,0,500);
    Button({772,28,172,56},TEXT("新建与示例"),C::New);
    Button({952,28,104,56},TEXT("打开"),C::Load);
    Button({1064,28,122,56},TEXT("另存为"),C::Save,0,false,!!M.Root);
    Button({1194,28,104,56},TEXT("导出"),C::Export,0,false,!!M.Root);
    Button({1322,28,100,56},TEXT("撤销"),C::Undo,0,false,S.Draft.CanUndo());
    Button({1430,28,100,56},TEXT("重做"),C::Redo,0,false,S.Draft.CanRedo());
    Button({1554,28,106,56},TEXT("返回"),C::Cancel);
    Button({1668,28,206,56},TEXT("应用与预览"),C::Apply,0,true,!!M.Root);
    Box({46,103,1828,1},Hair);
    const FString Tabs[] = {TEXT("场地布局"),TEXT("作物"),TEXT("环境细节"),TEXT("巡检布设"),TEXT("对象属性"),
                            TEXT("标志退化"),FString::Printf(TEXT("检查  %d"),M.Issues.Num())};
    for (int32 I = 0; I < UE_ARRAY_COUNT(Tabs); ++I)
    {
        A R{46 + I*181.f,114,175,59};
        const bool On = S.Page == P(I);
        const bool Hover = Hit(R,C::Tab,I);
        if (Hover || On) Box(R,Hover ? Tile : Surface);
        if (On) Box({R.X,R.Y+R.H-4,R.W,4},Berry);
        Label(R.X + R.W/2,R.Y+27,Tabs[I],23,I==6 && !M.Issues.IsEmpty() ? Bright : On || Hover ? White : Grey,true,.5f);
    }
    if (!M.Issues.IsEmpty())
        Label(1872,142,TEXT("检查未通过    /    仅可另存草稿"),21,Bright,true,1);
    else if (S.Draft.LightingPending())
        Label(1872,142,TEXT("整图照明待重建    /    应用时检查缓存"),21,Gold,true,1);
    else Label(1872,142,TEXT("单击数值精确输入    /    滚轮浏览参数"),21,Grey,false,1);
}

void FFarmMapPainter::Canvas()
{
    using namespace FarmMapStyle;
    Box({46,189,1264,763}, Surface);
    Label(68,224,TEXT("放置"),20,Grey,true);
    const K Tools[] = {K::Rack, K::Line, K::Tag, K::Pad, K::Target};
    const TCHAR* Titles[] = {TEXT("架排"),TEXT("标线"),TEXT("Tag"),TEXT("起降区"),TEXT("目标对")};
    for (int32 I = 0; I < 5; ++I)
        Button({126.f+102*I,202,95,45},Titles[I],C::Place,int32(Tools[I]),S.Tool==Tools[I],!!M.Root,20);
    Box({648,206,1,36},Hair);
    const bool Movable = M.Has(S.Draft.Pick) && S.Draft.Pick.Kind != K::Aisle;
    const bool CanCopy = Movable && S.Draft.Pick.Kind != K::Pad && S.Draft.Pick.Kind != K::Target;
    Button({666,202,88,45},TEXT("复制"),C::Copy,0,false,CanCopy,20);
    Button({761,202,108,45},TEXT("旋转 90°"),C::Rotate,0,false,CanCopy,20);
    Button({876,202,88,45},S.Draft.Pick.Kind==K::Target ? TEXT("复位") : TEXT("删除"),C::Remove,0,false,Movable,20);
    Button({979,202,103,45},TEXT("路线"),C::ToggleRoute,0,S.bShowRoute,true,20);
    Button({1089,202,52,45},TEXT("−"),C::Zoom,-1,false,true,26);
    Button({1148,202,52,45},TEXT("+"),C::Zoom,1,false,true,26);
    Button({1207,202,87,45},TEXT("全图"),C::Fit,0,false,true,20);

    Box({46,260,1264,622},Colour(0x0C151A));
    Out.PushClip(FSlateClippingZone(Rect({46,260,1264,622})));
    const double Step = S.Pixels < 12 ? 5 : S.Pixels < 75 ? 1 : S.Pixels < 280 ? .5 : S.Pixels < 800 ? .1 : .05;
    const auto Min = S.World({46,882}), Max = S.World({1310,260});
    // Focusing a validation issue may centre the view on a draft object
    // far outside the hall. Keep both endpoints and the last increment in
    // range. The object remains selectable for correction without the grid.
    const auto GridRange = [Step](double Low, double High)
    {
        const double Limit = (MAX_int32 - 1.) * Step;
        if (!(Low >= -Limit && High <= Limit)) return FIntPoint(0, -1);
        return FIntPoint(FMath::CeilToInt32(Low / Step), FMath::FloorToInt32(High / Step));
    };
    const FIntPoint Columns = GridRange(Min.X, Max.X), Rows = GridRange(Min.Y, Max.Y);
    for (int32 I = Columns.X; I <= Columns.Y; ++I)
    {
        const float X = S.Screen({I * Step, 0}).X;
        Box({X,260,1,622},Colour(0xA4C1C9,I % 5 ? .07f : .16f));
        if (I % 5 == 0) Label(X,280,FString::SanitizeFloat(I * Step,0),16,Grey,false,.5f);
    }
    for (int32 I = Rows.X; I <= Rows.Y; ++I)
    {
        const float Y = S.Screen({0,I * Step}).Y;
        Box({46,Y,1264,1},Colour(0xA4C1C9,I % 5 ? .07f : .16f));
        if (I % 5 == 0) Label(61,Y,FString::SanitizeFloat(I * Step,0),16,Grey);
    }
    if (M.Root) { Racks(); Marks(); }
    else Label(678,552,TEXT("请从模板新建，或打开一份布局文件"),30,White,true,.5f);
    if (S.Tool != K::None)
    {
        Line({46,S.Pointer.Y},{1310,S.Pointer.Y},Gold,1);
        Line({S.Pointer.X,260},{S.Pointer.X,882},Gold,1);
    }
    Out.PopClip();
    Label(77,302,TEXT("N"),18,Grey,true,.5f);
    Path({{69,336},{77,314},{85,336}},Grey,2);
    Line({77,316},{77,353},Grey,2);
    const double ScaleWidth = S.Pixels < 15 ? 10 : S.Pixels < 40 ? 5 : S.Pixels < 170 ? 1 : S.Pixels < 600 ? .25 : .05;
    const float W = float(S.Pixels * ScaleWidth);
    Line({1270-W,848},{1270,848},White,2);
    Line({1270-W,843},{1270-W,853},White,2);
    Line({1270,843},{1270,853},White,2);
    Label(1270-W/2,826,FString::SanitizeFloat(ScaleWidth,0)+TEXT(" m"),17,White,true,.5f);
    const auto XY = S.World(S.Pointer);
    Label(67,917,FString::Printf(TEXT("X   %+.3f     Y   %+.3f m"), XY.X, XY.Y),20,Grey,false,0,320);
    const FString Snap = S.Draft.Snap > 0 ? FString::Printf(TEXT("吸附   %.0f cm"),100*S.Draft.Snap) : TEXT("自由移动");
    Button({398,894,164,45},Snap,C::Snap,0,false,true,20);
    if (!S.LampInfo.IsEmpty())
    {
        Label(588,916,S.LampInfo,19,White,true,0,690);
        return;
    }
    auto Key = [&](float X, const TCHAR* Text, FLinearColor Ink)
    {
        Box({X,910,14,14},Ink);
        Label(X+24,916,Text,19,Grey);
    };
    Key(610,TEXT("架排"),Mint); Key(737,TEXT("巡检路线"),Blue); Key(889,TEXT("标记"),Gold);
    Key(1020,TEXT("待修复"),Bright);
    Label(1289,916,TEXT("ENU   /   m"),19,White,true,1);
}

void FFarmMapPainter::Racks()
{
    using namespace FarmMapStyle;
    const auto NW = S.Screen({M.West,M.North}), SE = S.Screen({M.East,M.South});
    Box({NW.X,NW.Y,SE.X-NW.X,SE.Y-NW.Y},Colour(0x182932,.78f));
    const bool Pending = S.Draft.LightingPending();
    Path({NW,{SE.X,NW.Y},SE,{NW.X,SE.Y},NW},Pending ? Gold : Grey,Pending ? 3.f : 2.f);
    if (SE.X-NW.X > 280 && !M.Racks.IsEmpty())
    {
        const auto& Rack = M.Racks[0];
        const float L = S.Screen({Rack.X,0}).X, R = S.Screen({Rack.X + Rack.Length(),0}).X;
        const float Y = NW.Y - 29;
        Path({{L,Y+9},{L,Y},{R,Y},{R,Y+9}},Grey,1.4f);
        Box({(L+R)/2-70,Y-16,140,32},Colour(0x0C151A));
        Label((L+R)/2,Y,FString::Printf(TEXT("%.2f m"),Rack.Length()),20,White,true,.5f);
    }
    for (int32 I = 0; I < M.Aisles.Num(); ++I)
    {
        const auto& Aisle = M.Aisles[I];
        const FFarmMapRef Obj{K::Aisle,I};
        const auto West = S.Screen({Aisle.West,Aisle.Y}), East = S.Screen({Aisle.East,Aisle.Y});
        const float H = float(Aisle.Width * S.Pixels);
        const auto Ink = Accent(Obj,Blue);
        if (S.Draft.Pick == Obj || Bad(Obj) || S.Hover == Obj)
            Box({West.X,West.Y-H/2,East.X-West.X,H},Ink.CopyWithNewOpacity(.16f));
        Label(NW.X+14,West.Y,Aisle.Id,FMath::Clamp(H*.62f,15.f,21.f),Ink,true);
        if (!Aisle.WestOpen) Box({West.X-4,West.Y-H/2,8,H},Bright);
        if (!Aisle.EastOpen) Box({East.X-4,East.Y-H/2,8,H},Bright);
    }
    for (int32 I = 0; I < M.Racks.Num(); ++I)
    {
        const auto& R = M.Racks[I];
        const FFarmMapRef Obj{K::Rack,I};
        const auto Mid = S.Screen(R.Centre());
        const float W = float(R.Length()*S.Pixels), H = float(R.Depth*S.Pixels);
        const FString Species = R.Species.IsEmpty() ? M.Species : R.Species;
        const auto Ink = Accent(Obj,Species == TEXT("tomato") ? Gold : Species == TEXT("lettuce") ? Colour(0xB2DB75) : Mint);
        Box({Mid.X-W/2,Mid.Y-H/2,W,H},Ink.CopyWithNewOpacity(S.Draft.Pick==Obj ? .55f : .24f),
            -float(FMath::DegreesToRadians(R.Yaw)));
        auto At = [&](double U, double V) { return S.Screen(R.At(U, V)); };
        Path({At(0,-R.Depth/2),At(R.Length(),-R.Depth/2),At(R.Length(),R.Depth/2),At(0,R.Depth/2),At(0,-R.Depth/2)},
             Ink,S.Draft.Pick == Obj ? 3.f : 1.5f);
        const int32 Every = FMath::Clamp(FMath::CeilToInt(5. / FMath::Max(.001,S.Pixels * R.BayLength)),1,2048);
        for (int32 J = Every; J < R.Bays; J += Every)
            Line(At(J*R.BayLength,-R.Depth/2),At(J*R.BayLength,R.Depth/2),Ink.CopyWithNewOpacity(.55f),1);
        if (S.Draft.Pick == Obj && S.bDragging)
        {
            const auto Delta = S.Screen(S.StartCentre) - Mid;
            const double D = R.Depth / 2;
            Path({At(0,-D)+Delta,At(R.Length(),-D)+Delta,At(R.Length(),D)+Delta,At(0,D)+Delta,At(0,-D)+Delta},
                 Grey.CopyWithNewOpacity(.8f),1.5f);
        }
        if (H >= 13 && W > 120 && FMath::IsNearlyZero(R.Yaw))
        {
            const float X = S.Draft.Pick == Obj && !S.LampLines.IsEmpty() ? Mid.X - W/2 - 43 : Mid.X;
            Box({X-38,Mid.Y-H/2,76,H},Colour(0x173136,.95f));
            Label(X,Mid.Y,R.Id,FMath::Clamp(H*.84f,14.f,21.f),Ink,true,.5f);
        }
    }
    for (const auto& Lamp : S.LampLines)
    {
        const auto A0 = S.Screen(Lamp.Start), A1 = S.Screen(Lamp.End);
        if (FMath::Max(A0.X,A1.X) < Editor::Left || FMath::Min(A0.X,A1.X) > Editor::Right ||
            FMath::Max(A0.Y,A1.Y) < Editor::Top || FMath::Min(A0.Y,A1.Y) > Editor::Bottom) continue;
        Line(A0,A1,Lamp.Ceiling ? Gold : White,Lamp.Ceiling ? 3.f : 1.6f);
    }
    if (S.bShowRoute && M.HasWaypoints)
    {
        TArray<FVector2f> Flight;
        for (const auto& W : M.Waypoints) Flight.Add(S.Screen(W.XY));
        Path(Flight,Blue,4);
        for (const auto& XY : Flight) Circle(XY,5,Blue,1.5f);
    }
    else if (S.bShowRoute)
    {
        auto Previous = S.Screen(M.Pad);
        for (const auto& Visit : M.Visits)
        {
            const auto& Aisle = M.Aisles[Visit.Lane];
            // Collapse passes on different levels into two readable arrows.
            // The route's reverse option changes camera facing, not travel.
            // Keep the schematic arrows clear of the actual ceiling fixtures.
            const float Gap = FMath::Clamp(float((S.LampLines.IsEmpty() ? .18 : .075)*S.Pixels), 3.f, 9.f);
            const auto Stage = [&](bool East) { return S.Screen({East ? Aisle.East+2 : M.Pad.X,Aisle.Y}); };
            const auto Turn = [&](bool East) { return S.Screen({East ? Aisle.East+.75 : Aisle.West-.75,Aisle.Y}); };
            const auto Arrow = [&](bool FromEast, float Offset)
            {
                const auto Delta = FVector2f(0,Offset);
                const auto Begin = Turn(FromEast)+Delta, End = Turn(!FromEast)+Delta;
                Line(Begin,End,Blue,2.2f);
                const float X = (Begin.X+End.X)/2, Y = Begin.Y, Sign = FromEast ? -1.f : 1.f;
                Path({{X-Sign*9,Y-4},{X,Y},{X-Sign*9,Y+4}},Blue,2);
            };
            const auto Entry = Stage(Visit.FromEast), Exit = Stage(Visit.ToEast);
            const auto Up = FVector2f(0,-Gap);
            Path({Previous,Entry,Entry+Up,Turn(Visit.FromEast)+Up},Blue,2);
            Arrow(Visit.FromEast,-Gap);
            const bool Both = Visit.Levels > 1 || Visit.ReturnPass;
            if (Both)
            {
                const auto Far = Turn(!Visit.FromEast);
                Line(Far+Up,Far-Up,Blue,2);
                Arrow(!Visit.FromEast,Gap);
            }
            const auto Offset = Visit.FromEast == Visit.ToEast ? -Up : Up;
            Path({Turn(Visit.ToEast)+Offset,Exit+Offset,Exit},Blue,2);
            Previous = Exit;
        }
        const auto Pad = S.Screen(M.Pad);
        if (!Previous.Equals(Pad)) Line(Previous,Pad,Blue,2);
    }
}

void FFarmMapPainter::PrintTag(int32 Index, FVector2f XY, float Side, FLinearColor Ink)
{
    using namespace FarmMapStyle;
    const auto& T = M.Tags[Index];
    auto& Cached = S.TagPreviews.FindOrAdd(Index);
    Cached.bUsed = true;
    const TArray<FFarmMapDefect> Clean;
    const auto& Defects = S.bCompare ? Clean : T.Defects;
    if (Cached.Id != T.Id || Cached.Defects != Defects)
    {
        // Identical to the floor texture. Position, yaw and zoom change only
        // the quad, so dragging a tag never regenerates its printed pattern.
        Cached.Id = T.Id;
        Cached.Defects = Defects;
        auto Print = T;
        Print.Defects = Defects;
        TArray<FColor> Pixels;
        Cached.Image = FFarmMarkings::TagPixels(Print, S.TagCells, Pixels) ? PrintBrush(Pixels,320,320) : nullptr;
    }
    const auto Up = FVector2f(1,0).GetRotated(-float(T.Yaw));
    if (Cached.Image)
    {
        // ENU zero is east. Turn the top of the paper from north to east
        // before applying its positive, counterclockwise world-space yaw.
        const float Angle = float(FMath::DegreesToRadians(90. - T.Yaw));
        const float W = Side * 1.25f;
        FSlateDrawElement::MakeRotatedBox(Out, ++Layer, Rect({XY.X-W/2,XY.Y-W/2,W,W}), Cached.Image.Get(),
            ESlateDrawEffect::NoPixelSnapping, Angle, TOptional<FVector2f>(), FSlateDrawElement::RelativeToElement,
            FLinearColor::White);
    }
    else
    {
        Box({XY.X-Side/2,XY.Y-Side/2,Side,Side},Base);
        Label(XY.X,XY.Y,TEXT("?"),20,Bright,true,.5f);
    }
    // Keep the quiet zone and the encoded square entirely free of UI ink.
    const auto Tip = XY + Up * (.625f * Side + 12);
    const auto Normal = FVector2f(-Up.Y, Up.X) * 4;
    Path({Tip - Up*7 - Normal,Tip,Tip - Up*7 + Normal},Ink,2);
    if (Side > 38)
    {
        const bool Damage = !S.bCompare && !T.Defects.IsEmpty();
        const FString Text = FString::Printf(TEXT("Tag %d"),T.Id);
        const float Y = XY.Y - Side * .92f - 24;
        Box({XY.X-49,Y-16,98,32},Base);
        Label(XY.X,Y,Text,18,Damage ? Gold : Ink,true,.5f);
    }
}

bool FFarmMapPainter::PrintTape(int32 Index, const TArray<FVector2D>& Points, int32& Remaining, bool Highlight)
{
    using namespace FarmMapStyle;
    const auto& L = M.Lines[Index];
    if (Remaining <= 0 || S.bCompare || L.Defects.IsEmpty() || L.Width*S.Pixels < 3 ||
        S.bDragging || Bad({K::Line,Index})) return false;
    const FBox2D View(S.World({Editor::Left,Editor::Bottom}),S.World({Editor::Right,Editor::Top}));
    if (!View.Intersect(FBox2D(Points).ExpandBy(L.Width))) return false;
    auto& Cache = S.TapePreviews.FindOrAdd(Index);
    Cache.bUsed = true;
    if (!Cache.Coverage.IsInside(View) || Cache.Width != L.Width || Cache.Colour != L.Colour ||
        Cache.Defects != L.Defects || Cache.Path != Points)
    {
        // The same physical UVs, directional spans, joins and damage seeds as
        // the ground mesh. Keep just the visible patches and a small pan margin.
        Cache.Coverage = View.ExpandBy(View.GetSize() * .2);
        Cache.Width = L.Width;
        Cache.Colour = L.Colour;
        Cache.Defects = L.Defects;
        Cache.Path = Points;
        Cache.Patches.Reset();
        Cache.Texels = 0;
        bool Valid = true;
        auto Visible = [&](const TArray<FVector2D>& Corners, int32 X, int32 Y)
        {
            if (!Valid || !Cache.Coverage.Intersect(FBox2D(Corners))) return false;
            Valid = Corners.Num() == 4 && X > 0 && Y > 0 && int64(X)*Y <= Remaining - Cache.Texels;
            return Valid;
        };
        auto Visit = [&](const TArray<FVector2D>& Corners, int32 X, int32 Y, const TArray<FColor>& Image)
        {
            auto Brush = PrintBrush(Image,X,Y);
            if (!Brush) { Valid = false; return; }
            Cache.Texels += X*Y;
            Cache.Patches.Add({Corners, MoveTemp(Brush)});
        };
        Cache.bReady = FFarmMarkings::TapePatches(L,M.Anchor(L.Anchor),Visible,Visit) && Valid;
        if (!Cache.bReady) { Cache.Patches.Reset(); Cache.Texels = 0; }
    }
    if (Cache.Texels > Remaining) { Cache.bUsed = false; return false; }
    Remaining -= Cache.Texels;
    if (!Cache.bReady) return false;
    const FVector2f UV[] = {{0,0},{1,0},{1,1},{0,1}};
    const TArray<SlateIndex> Indices{0,1,2,0,2,3};
    for (const auto& Patch : Cache.Patches)
    {
        if (!View.Intersect(FBox2D(Patch.Corners))) continue;
        TArray<FSlateVertex> Vertices;
        Vertices.Reserve(4);
        for (int32 I=0; I<4; ++I)
        {
            const FVector2f XY = Origin + Scale*S.Screen(Patch.Corners[I]);
            Vertices.Add(FSlateVertex::Make<ESlateVertexRounding::Disabled>(
                Geo.GetAccumulatedRenderTransform(), XY, UV[I], FColor::White));
        }
        if (Highlight)
        {
            const auto Ink = Accent({K::Line,Index},Gold);
            Line(S.Screen(Patch.Corners[0]),S.Screen(Patch.Corners[1]),Ink,3);
            Line(S.Screen(Patch.Corners[2]),S.Screen(Patch.Corners[3]),Ink,3);
        }
        const auto& Resource = Patch.Image->GetRenderingResource(Patch.Image->GetImageSize(),Scale);
        FSlateDrawElement::MakeCustomVerts(Out,++Layer,Resource,Vertices,Indices,nullptr,0,0);
    }
    return true;
}

void FFarmMapPainter::Marks()
{
    using namespace FarmMapStyle;
    const auto Pad = S.Screen(M.Pad);
    if (M.Radius > 0)
    {
        const auto Ink = Accent({K::Pad,0},White);
        const float Radius = FMath::Max(12.f,float(M.Radius*S.Pixels));
        Circle(Pad,Radius,Ink);
        Label(Pad.X,Pad.Y,TEXT("H"),FMath::Min(28.f,Radius*1.4f),Ink,true,.5f);
    }
    auto Handle = [&](FVector2f XY)
    {
        Box({XY.X-6,XY.Y-6,12,12},Gold);
        Box({XY.X-3,XY.Y-3,6,6},Base);
    };
    int32 TapeTexels = 8*1024*1024;
    for (auto& Item : S.TapePreviews) Item.Value.bUsed = false;
    for (int32 I = 0; I < M.Lines.Num(); ++I)
    {
        const auto& L = M.Lines[I];
        const FFarmMapRef Obj{K::Line,I};
        const auto O = M.Anchor(L.Anchor);
        const auto Points = L.Path(O);
        const bool Selected = S.Draft.Pick == Obj;
        const float Width = FMath::Max(2.f,float(S.Pixels * L.Width));
        const bool Highlight = Selected || Bad(Obj) || S.Hover == Obj;
        if (!PrintTape(I,Points,TapeTexels,Highlight))
        {
            TArray<FVector2f> List;
            for (auto XY : Points) List.Add(S.Screen(XY));
            if (Highlight) Path(List,Accent(Obj,Gold),Width + 4);
            Path(List,Width > 3 ? FLinearColor::FromSRGBColor(L.Colour) : Grey,Width);
        }
        if (Selected)
        {
            Handle(S.Screen(O+L.Start));
            Handle(S.Screen(O+L.End));
            for (auto XY : L.Knots) Handle(S.Screen(O+XY));
        }
    }
    for (auto It = S.TapePreviews.CreateIterator(); It; ++It)
        if (!It.Value().bUsed) It.RemoveCurrent();
    if (!M.FollowTags)
        for (const auto& T : M.ConfiguredTags)
        {
            const auto XY = S.Screen(M.World(T));
            const float R = FMath::Max(9.f,float(T.Size*S.Pixels*.9));
            Circle(XY,R,Blue.CopyWithNewOpacity(.7f),1);
        }
    for (auto& Item : S.TagPreviews) Item.Value.bUsed = false;
    int32 PrintCount = 0;
    for (int32 I = 0; I < M.Tags.Num(); ++I)
    {
        const auto& T = M.Tags[I];
        const FFarmMapRef Obj{K::Tag,I};
        const auto XY = S.Screen(M.World(T));
        const auto Ink = Accent(Obj,Gold);
        const float Side = FMath::Max(10.f,float(T.Size*S.Pixels));
        if (XY.X + Side < Editor::Left || XY.X - Side > Editor::Right ||
            XY.Y + Side < Editor::Top || XY.Y - Side - 40 > Editor::Bottom) continue;
        if (Side >= 22 && (PrintCount++ < 48 || Obj == S.Draft.Pick))
            PrintTag(I, XY, Side, Ink);
        else
        {
            const float Angle = -float(FMath::DegreesToRadians(T.Yaw));
            Box({XY.X-Side*.625f,XY.Y-Side*.625f,Side*1.25f,Side*1.25f},Ink,Angle);
            Box({XY.X-Side*.5f,XY.Y-Side*.5f,Side,Side},Base,Angle);
            Box({XY.X-2,XY.Y-2,4,4},Ink);
            Line(XY,XY + FVector2f(Side*.85f,0).GetRotated(-float(T.Yaw)),Ink,1.5f);
        }
        if (Obj == S.Draft.Pick || Bad(Obj)) Circle(XY,Side*.9f+4,Ink);
    }
    for (auto It = S.TagPreviews.CreateIterator(); It; ++It)
        if (!It.Value().bUsed) It.RemoveCurrent();
    for (int32 I = 0; I < M.Derived.Num(); ++I)
    {
        const auto& T = M.Derived[I];
        const FFarmMapRef Obj{K::Target,I};
        const int32 Level = M.RouteLevels.IsEmpty() ? 1 : M.RouteLevels[0];
        if (T.Level != Level && Obj != S.Draft.Pick && !Bad(Obj)) continue;
        const auto XY = S.Screen(M.World(T));
        Box({XY.X-3,XY.Y-3,6,6},Accent(Obj,Gold),.785398f);
        if (Obj == S.Draft.Pick || Bad(Obj)) Circle(XY,10,Accent(Obj,Gold));
    }
}

void FFarmMapPainter::Inspect()
{
    using namespace FarmMapStyle;
    const auto& Pick = S.Draft.Pick;
    const bool ItemPage = S.Page == P::Object || S.Page == P::Defects;
    Box({1330,189,544,763},Surface);
    const TCHAR* Names[] = {TEXT("整场尺寸"),TEXT("作物与冠层"),TEXT("设施与动态"),TEXT("校准与航线"),
                            TEXT("已选对象"),TEXT("标记成像"),TEXT("布局检查")};
    const auto Title = ItemPage && M.Has(Pick) ? M.Name(Pick) : FString(Names[int32(S.Page)]);
    Label(1354,224,Title,25,White,true,0,342);
    if (ItemPage && M.Has(Pick))
    {
        Button({1721,203,62,42},TEXT("‹"),C::Previous,0,false,true,28);
        Button({1791,203,62,42},TEXT("›"),C::Next,0,false,true,28);
    }
    else Label(1850,224,FString::Printf(TEXT("%d 排  /  %d 廊"),M.Racks.Num(),M.Aisles.Num()),19,Grey,false,1);
    Box({1352,257,500,1},Hair);
    const int32 Count = S.Page == P::Checks ? M.Issues.Num() : S.Fields.Num();
    for (int32 J = 0; J < Editor::Rows && J + S.First < Count; ++J)
    {
        const int32 I = J + S.First;
        const float Y = 264 + J * 56.f;
        if (S.Page == P::Checks)
        {
            const auto& Issue = M.Issues[I];
            if (Hit({1350,Y,504,52},C::Issue,I)) Box({1350,Y,504,52},Tile);
            Label(1360,Y+25,M.Name(Issue.Object),18,Bright,true,0,120);
            Label(1490,Y+25,Issue.Message,19,White,false,0,355);
            continue;
        }
        const auto& F = S.Fields[I];
        Label(1354,Y+25,F.Title,21,Grey,false,0,174);
        const bool Arrows = F.Step > 0;
        if (Arrows)
        {
            Button({1541,Y+3,43,44},TEXT("−"),C::Minus,I,false,true,23);
            Button({1809,Y+3,43,44},TEXT("+"),C::Plus,I,false,true,23);
        }
        const A Area{Arrows ? 1588.f : 1541.f,Y+3,Arrows ? 217.f : 311.f,44};
        const bool Hover = F.Set && Hit(Area,C::Field,I);
        if (F.Set) Box(Area,Hover ? Hot : Tile);
        const FString Val = F.IsNumber() ?
            (F.Unit == TEXT("%") ? FString::SanitizeFloat(F.Value, 0) :
             F.Step == 1 ? FString::Printf(TEXT("%.0f"),F.Value) : FString::Printf(TEXT("%.3f"),F.Value)) : F.Text;
        const FString Unit = F.Unit.IsEmpty() ? TEXT("") : TEXT("  ") + F.Unit;
        Label(Area.X + Area.W/2,Y+24,Val+Unit,20,F.Set ? White : Mint,true,.5f,Area.W-12);
    }
    if (!Count)
    {
        const bool Checks = S.Page == P::Checks;
        const FString Main = !M.Root ? TEXT("没有载入地图") : Checks ? TEXT("布局检查通过") :
            S.Page == P::Defects ? TEXT("请选择一条线或一枚 Tag") : TEXT("单击图面选择对象");
        Label(1602,497,Main,25,Checks && M.Root ? Mint : White,true,.5f);
        if (Checks && M.Root)
        {
            Label(1602,547,TEXT("静态估算仅用于编辑与预览。"),20,Grey,false,.5f);
            Label(1602,581,TEXT("正式巡检需重新校验净空与物理绑定。"),20,Grey,false,.5f);
        }
    }
    Box({1352,883,500,1},Hair);
    if (Count > Editor::Rows)
    {
        Button({1353,895,116,44},TEXT("上一页"),C::Page,-1,false,S.First>0,19);
        Button({1736,895,116,44},TEXT("下一页"),C::Page,1,false,S.First+Editor::Rows<Count,19);
        Label(1602,917,FString::Printf(TEXT("%d – %d  /  %d"),S.First+1,FMath::Min(S.First+Editor::Rows,Count),Count),
              19,Grey,false,.5f);
    }
    else Label(1602,917,TEXT("Ctrl + 滚轮    微调参数"),19,Grey,false,.5f);
}

void FFarmMapPainter::Footer()
{
    using namespace FarmMapStyle;
    Box({46,972,1828,1},Hair);
    FString Note;
    if (S.Page == P::Object && S.Draft.Pick.Kind == K::Rack && !S.LampLines.IsEmpty())
        Note = TEXT("白线为各层架灯，金线为相邻通道顶灯。金色外框表示整图照明待重建。");
    else if (S.Page == P::Crop) Note = TEXT("草莓花果与成熟度以 50% 为标准，老枯叶比例按下部内侧叶片计算。株距与作物变更需要重建。");
    else if (S.Page == P::Environment) Note = TEXT("四项细节仅供展示。导轨与照明会影响场景或成像。");
    else if (S.Page == P::Defects) Note = TEXT("U、V 均按 0 至 100% 输入。Tag 区域不含留白，标线从起点沿走向计算。");
    else if ((S.Page == P::Object && S.Draft.Pick.Kind == K::Tag) || S.Page == P::Inspection)
        Note = M.FollowTags ? TEXT("跟随实物，移动 Tag 会同步校准表。") : TEXT("独立配置，移动 Tag 不改变蓝圈所示的校准位置。");
    else if (S.Draft.Pick.Kind == K::Target) Note = TEXT("拖动目标对沿架面平移，同一检查点两侧保留原有编号和高度。");
    else if (S.Page == P::Layout) Note = TEXT("整场参数按第一排显示，修改将同步各排。顶层高度指最高槽口。");
    else Note = TEXT("世界坐标固定不动。相对锚点坐标以架排或通道的西端中点为原点。");
    const bool Status = !S.bDragging && FPlatformTime::Seconds() < S.MessageUntil;
    Label(46,1008,Status ? S.Message : Note,21,Status && S.bError ? Bright : White,true,0,1210);
    if (S.bDragging)
    {
        const auto Shift = M.Centre(S.Draft.Pick) - S.StartCentre;
        Label(46,1047,FString::Printf(TEXT("位移    X %+.1f cm    Y %+.1f cm        松开确认    /    Esc 取消"),
                                    100*Shift.X,100*Shift.Y),19,Gold);
    }
    else Label(46,1047,TEXT("滚轮  缩放      右键拖动  平移      Shift  临时关闭吸附      方向键  微移      Ctrl + Z  撤销"),19,Grey);
    if (M.Racks.Num() >= 2 && !M.Aisles.IsEmpty())
    {
        const auto* Tight = &M.Aisles[0];
        for (const auto& Aisle : M.Aisles)
            if (M.FreeWidth(Aisle) < M.FreeWidth(*Tight)) Tight = &Aisle;
        const double Free = M.FreeWidth(*Tight);
        if (Tight->Width <= 0 || M.Racks.ContainsByPredicate([](const auto& Rack){ return Rack.Yaw != 0; }))
            Label(1872,1008,TEXT("架排未对齐，无法估算净空"),21,Bright,true,1);
        else if (!M.Issues.IsEmpty() && Free > 0)
            Label(1872,1008,M.Issues[0].Message,21,Bright,true,1,598);
        else Label(1872,1008,FString::Printf(TEXT("%s 净宽 %.3f m     最小单侧桨尖余量 %+.1f mm"),
                   *Tight->Id,Tight->Width,Free*500),21,Free <= 0 ? Bright : Mint,true,1,598);
    }
    Label(1872,1047,M.Issues.IsEmpty() ? FString::Printf(TEXT("平面预览    /    预计 %d 个航点"),M.PointCount) :
          TEXT("平面预览    /    请先修复布局"),19,Grey,false,1);
}

void FFarmMapPainter::PresetPage()
{
    using namespace FarmMapStyle;
    using Group = Editor::Group;
    TArray<int32> Replay, Farms, Examples;
    for (int32 I=0; I<Editor::PresetCount; ++I)
    {
        if (!S.Available[I]) continue;
        const auto Kind = Editor::Presets[I].Section;
        if (Kind == Group::Replay) Replay.Add(I);
        else if (Kind == Group::Example) Examples.Add(I);
        else Farms.Add(I);
    }
    const int32 Groups = int32(!Replay.IsEmpty()) + int32(!Farms.IsEmpty()) + int32(!Examples.IsEmpty());
    const float H = 238.f + 182.f * FMath::Max(Groups,1);
    const float Top = (1080-H)/2, End = Top+H;
    Box({328,Top,1264,H},Surface);
    Box({328,Top,1264,5},Berry);
    Label(382,Top+54,TEXT("新建与示例"),32,White,true);
    Label(1538,Top+55,TEXT("内置布局只读    /    选择后可编辑副本"),20,Grey,false,1);
    float Y = Top+119;
    auto Section = [&](const TArray<int32>& List, const TCHAR* Name, const TCHAR* Hint, FLinearColor Tone)
    {
        if (List.IsEmpty()) return;
        Label(382,Y,Name,23,Tone,true);
        Label(1538,Y,Hint,19,Grey,false,1,870);
        const float W = (1156.f - 14*(List.Num()-1))/List.Num();
        for (int32 J=0; J<List.Num(); ++J)
        {
            const int32 Index = List[J];
            const auto& Item = Editor::Presets[Index];
            const A R{382+(W+14)*J,Y+30,W,114};
            const bool Hover = Hit(R,C::Template,Index);
            const bool Current = S.CurrentPreset == Index && !S.Draft.PendingPhysical;
            Box(R,Hover ? Hot : Tile);
            if (Hover || Current) Box({R.X,R.Y,5,R.H},Hover ? Bright : Tone);
            float X = R.X+22;
            if (Item.Section == Group::Replay)
            {
                // A schematic of the three passes, with a patch on the
                // comparison sample. The map itself loads from the L1 file.
                Box({X,R.Y+15,115,84},Base);
                for (int32 K0=0; K0<4; ++K0)
                {
                    const float V = R.Y+24+K0*19.f;
                    Box({X+29,V,75,8},Mint.CopyWithNewOpacity(.42f));
                    if (K0<3)
                    {
                        Line({X+15,V+13},{X+104,V+13},Blue,1.5f);
                        Box({X+11,V+9,8,8},White);
                    }
                }
                if (FCString::Strcmp(Item.File,TEXT("three-occluded.json")) == 0)
                    Box({X+10,R.Y+69,6,6},Gold);
                X += 135;
            }
            const float Space = R.X+R.W-X;
            Label(X,R.Y+36,Item.Title,24,White,true,0,Space-52);
            Label(X,R.Y+77,Item.Caption,19,Hover ? White : Grey,false,0,Space-21);
            if (Current) Label(R.X+R.W-22,R.Y+36,TEXT("✓"),24,Tone,true,1);
            else Label(R.X+R.W-22,R.Y+36,TEXT("›"),30,Hover ? White : Grey,true,1);
        }
        Y += 182;
    };
    Section(Replay,TEXT("三廊配套回放"),TEXT("载入后选择「应用与预览」，再进入「自动巡检」。"),Blue);
    Section(Farms,TEXT("场地模板与新建"),TEXT("新建单廊保留两排架体，可自行放置标线和校准码。"),Mint);
    Section(Examples,TEXT("布局与作物示例"),TEXT("可在俯视图中调整通道和种植参数。"),Gold);
    if (!Groups) Label(960,Top+198,TEXT("未找到内置布局，请打开用户方案或按路径导入。"),23,Grey,false,.5f);
    Box({382,End-109,1156,1},Hair);
    if (!S.DialogError.IsEmpty()) Label(382,End-56,S.DialogError,20,Bright,true,0,744);
    else Label(382,End-56,S.bDirty ? TEXT("当前草稿尚未保存，切换前将再次确认。") :
               TEXT("直接预览会保留原布局编号与版本。"),20,S.bDirty ? Gold : Grey);
    Button({1149,End-85,214,56},TEXT("打开用户方案"),C::Load);
    Button({1377,End-85,161,56},TEXT("取消"),C::Dismiss);
}

void FFarmMapPainter::Overlay()
{
    using namespace FarmMapStyle;
    const D Mode = S.Modal;
    Box({0,0,1920,1080},Colour(0x05090D,.83f));
    if (Mode == D::Templates) return PresetPage();
    const bool Library = Mode == D::Library;
    const float Y = Library ? 138 : 303;
    Box({414,Y,1092,1080-2*Y},Surface);
    Box({414,Y,1092,5},Berry);
    const TCHAR* Keys[] = {TEXT(""),TEXT("新建与示例"),TEXT("打开场景方案"),TEXT("精确输入"),TEXT("另存为"),
                           TEXT("导出交换文件"),TEXT("从本地导入"),TEXT("放弃未保存的修改？"),TEXT("确认应用范围"),
                           TEXT("确认移除"),TEXT("替换未保存的草稿？")};
    Label(468,Y+63,Keys[int32(Mode)],32,White,true);
    if (Mode == D::Replace)
    {
        const FString Target = S.NextPreset == INDEX_NONE ? FPaths::GetCleanFilename(S.NextFile) :
                               FString(Editor::Presets[S.NextPreset].Title);
        Label(468,454,TEXT("即将载入    /    ") + Target,24,White,true,0,970);
        Label(468,516,TEXT("当前未保存的修改会丢失。可取消并返回编辑器另存草稿。"),22,Gold);
    }
    else if (Library)
    {
        Label(468,255,FPaths::ConvertRelativePathToFull(S.Folder),18,Grey,false,0,983);
        if (S.Library.IsEmpty()) Label(960,474,TEXT("还没有用户方案，可以按路径导入本地 JSON。"),22,Grey,false,.5f);
        for (int32 I = S.FileFirst; I < FMath::Min(S.Library.Num(),S.FileFirst+Editor::FilesPerPage); ++I)
        {
            const float Top = 297.f + (I-S.FileFirst) * 65;
            const auto& PathName = S.Library[I];
            Box({468,Top,984,57},Hit({468,Top,984,57},C::OpenFile,I) ? Hot : Tile);
            Label(489,Top+28,FPaths::GetCleanFilename(PathName),21,White,true,0,720);
            Label(1428,Top+28,PathName.Contains(TEXT("/Export/")) ? TEXT("交换文件") : TEXT("已保存"),19,Grey,false,1);
        }
        Button({468,841,122,57},TEXT("上一页"),C::LibraryPage,-1,false,S.FileFirst>0);
        Button({601,841,122,57},TEXT("下一页"),C::LibraryPage,1,false,S.FileFirst+Editor::FilesPerPage<S.Library.Num());
        Button({737,841,242,57},TEXT("按路径导入"),C::Path);
    }
    else if (Mode == D::Apply)
    {
        const bool Replay = S.CurrentPreset != INDEX_NONE && !S.Draft.PendingPhysical &&
                            Editor::Presets[S.CurrentPreset].Section == Editor::Group::Replay;
        Label(468,439,S.bDirty ? TEXT("将保存独立方案并在新会话预览。原始模板、外部飞行与旧回放保持不变。") :
              FString::Printf(TEXT("直接载入    /    %s    ·    r%d"),*M.LayoutId,M.Revision),22,Grey,false,0,970);
        const auto F = S.Draft.Changes;
        using Change = EFarmMapChange;
        const bool Build = EnumHasAnyFlags(F,Change::Structure);
        const bool Nav = EnumHasAnyFlags(F,Change::Navigation);
        const bool Image = EnumHasAnyFlags(F,Change::Imaging);
        Label(468,509,Replay ? Editor::Presets[S.CurrentPreset].Caption :
              Build ? TEXT("结构或作物已变。请在 9B 更新几何、器官绑定、净空和航线。") :
              Nav ? TEXT("布设已改动，需要复核航线、目标和校准表。") :
              Image ? TEXT("成像已改动，需要重新生成对应标记与评测数据。") :
              S.CurrentPreset == INDEX_NONE ? TEXT("若结构有变，请在 9B 更新几何、器官绑定、净空和航线。") :
              TEXT("当前预览使用本方案的作物与显示选项。"),23,White,true);
        Label(468,568,Replay ? TEXT("下一步请选择「自动巡检」，再点「开始体验」。") :
              Build || Nav || Image ? TEXT("照明生成成功后，仍须生成配套回放。旧回放不可复用。") :
              S.CurrentPreset == INDEX_NONE ? TEXT("照明生成成功后，仍须核对配套回放。编辑器不会启动飞行。") :
              TEXT("纯展示选项不改变科研相机、物理步进或器官表。"),21,Mint);
    }
    else if (Mode == D::Cancel)
        Label(468,471,TEXT("离开编辑器将丢失未保存的修改。此前的存档保持不变。"),23,Grey);
    else if (Mode == D::Delete)
    {
        Label(468,457,M.Name(S.Draft.Pick),25,White,true);
        const auto K0 = S.Draft.Pick.Kind;
        Label(468,516,K0 == K::Rack ? TEXT("将同时移除相邻通道及其布设，可通过撤销恢复。") :
                      K0 == K::Target ? TEXT("将还原这一对目标的全部覆盖值，保留计划编号。") :
                      TEXT("当前对象将从草稿移除。该操作可以撤销。"),23,Grey);
    }
    else
    {
        FString Hint;
        if (Mode == D::Value && S.Fields.IsValidIndex(S.EditIndex))
        {
            const auto& F = S.Fields[S.EditIndex];
            Hint = FString::Printf(TEXT("%s     /     %g 至 %g  %s"),*F.Title,F.Min,F.Max,*F.Unit);
        }
        else if (Mode == D::Path) Hint = TEXT("输入完整 JSON 文件路径，或输入用户目录中的文件名");
        else Hint = Mode == D::Export ? TEXT("将在用户方案的 Export 目录中创建独立 JSON。") :
            M.Issues.IsEmpty() ? TEXT("新名称不会覆盖旧存档。支持汉字、数字、字母与短横线。") : TEXT("方案仍有问题，将保存为草稿。");
        Label(468,444,Hint,22,Grey);
    }
    if (!S.DialogError.IsEmpty()) Label(468,Library ? 785 : 621,S.DialogError,20,Bright,true,0,979);
    Button({1008,Library ? 841.f : 672.f,214,57},TEXT("取消"),C::Dismiss);
    if (!Library)
        Button({1234,672,218,57},Mode == D::Apply ? (S.bDirty ? TEXT("保存并预览") : TEXT("应用与预览")) :
               Mode == D::Replace ? TEXT("放弃并切换") : Mode == D::Cancel ? TEXT("放弃修改") : TEXT("确认"),C::Accept,0,true);
}
