// Full-screen Slate art direction for the sample. Content lives on a 1920x1080
// design grid. Photos crop to fill, while text and hit regions scale together.
#include "SFarmMenu.h"
#include "FarmSite.h"
#include "FarmProfile.h"
#include "Fonts/FontMeasure.h"
#include "Framework/Application/SlateApplication.h"
#include "Rendering/DrawElements.h"
#include "Rendering/SlateRenderer.h"
#include "Styling/CoreStyle.h"

namespace
{
struct FArea
{
    float X, Y, W, H;
    FSlateRect Bounds() const { return FSlateRect(X, Y, X + W, Y + H); }
};

FLinearColor Ink(uint32 RGB, float Alpha = 1)
{
    auto C = FLinearColor::FromSRGBColor(FColor(RGB >> 16, (RGB >> 8) & 255, RGB & 255));
    C.A = Alpha;
    return C;
}

const FLinearColor White = Ink(0xFAFBFC);
const FLinearColor Silver = Ink(0xC3CCD2);
const FLinearColor Dim = Ink(0x9FA9B0);
const FLinearColor Berry = Ink(0xE61E43);
const FLinearColor Panel = Ink(0x1D2329, .96f);
const FLinearColor Hover = Ink(0x3A444D);
const FLinearColor Hair = Ink(0xD7E3E9, .18f);
}

class FFarmPainter
{
    using A = EFarmAction;
    using P = EFarmPage;
    using G = FFarmSettings;
    const SFarmMenu& Menu;
    const FFarmExplore& S;
    const FGeometry& Geo;
    FSlateWindowElementList& Out;
    int32 Layer;
    float Scale;
    FVector2f Origin;
    FArea Full;
    float Ease;
    float Emphasis = 0; // Smooth hover for the last registered hit region.
    const FSlateBrush* Solid = FCoreStyle::Get().GetBrush(TEXT("WhiteBrush"));
    TSharedRef<FSlateFontMeasure> Measure = FSlateApplication::Get().GetRenderer()->GetFontMeasureService();

    FPaintGeometry Rect(FArea R) const
    {
        return Geo.ToPaintGeometry(FVector2f(R.W, R.H),
            FSlateLayoutTransform(Scale, Origin + Scale * FVector2f(R.X, R.Y)));
    }

    void Box(FArea R, FLinearColor C)
    {
        if (R.W > 0 && R.H > 0)
            FSlateDrawElement::MakeBox(Out, ++Layer, Rect(R), Solid, ESlateDrawEffect::None, C);
    }

    void Line(float X, float Y, std::initializer_list<FVector2f> Points, FLinearColor C, float Weight = 2)
    {
        TArray<FVector2f> Path;
        for (auto V : Points) Path.Add(V);
        FSlateDrawElement::MakeLines(Out, ++Layer, Rect({X,Y,48,48}), MoveTemp(Path), ESlateDrawEffect::None, C, true, Weight);
    }

    void Fade(FArea R, FLinearColor Top, FLinearColor Bottom)
    {
        TArray<FSlateGradientStop> Stops;
        Stops.Emplace(FVector2f(0, 0), Top);
        Stops.Emplace(FVector2f(0, R.H), Bottom);
        FSlateDrawElement::MakeGradient(Out, ++Layer, Rect(R), MoveTemp(Stops), Orient_Horizontal);
    }

    const TCHAR* LabPhoto(EFarmCamera View) const
    {
        const TCHAR* Shots[] = {TEXT("lab"),TEXT("lab-follow"),TEXT("lab-stroll"),TEXT("lab-orbit")};
        const TCHAR* Name = Shots[int32(View)];
        return Menu.Brushes.Contains(FName(Name)) ? Name : TEXT("lab");
    }

    // Use a clip instead of stretching or baking a crop for each aspect ratio.
    void Photo(FArea R, const TCHAR* Name, float Brightness = 1, float Zoom = 1)
    {
        FName Key(Name);
        // Wide shots with a visible aircraft must follow the selected model,
        // even before the room loads. Keep the original two stills for 01.
        if (Key == TEXT("inspect") || Key == TEXT("craft"))
        {
            const FName Shot(*(FString(TEXT("flight")) + S.Aircraft().Id));
            if (Menu.Brushes.Contains(Shot)) Key = Shot;
        }
        const FSlateBrush* Brush = Menu.Brushes.Find(Key);
        if (!Brush) return Box(R, Panel);
        const float W = FMath::Max(R.W, R.H * 16.f / 9) * Zoom;
        const float H = W * 9 / 16;
        FArea Frame{R.X + (R.W-W)/2, R.Y + (R.H-H)/2, W, H};
        Out.PushClip(FSlateClippingZone(Rect(R)));
        FSlateDrawElement::MakeBox(Out, ++Layer, Rect(Frame), Brush, ESlateDrawEffect::None,
                                    FLinearColor(Brightness, Brightness, Brightness, 1));
        Out.PopClip();
    }

    void Blur(float Strength)
    {
        const FVector2f Screen(Geo.GetAbsoluteSize());
        Out.PushClip(FSlateClippingZone(Geo));
        FSlateDrawElement::MakePostProcessBlur(Out, ++Layer, Geo.ToPaintGeometry(),
            FVector4f(19, Strength, FMath::CeilToFloat(Screen.X / 4), FMath::CeilToFloat(Screen.Y / 4)), 4);
        Out.PopClip();
    }

    // Y is the visual centre of a single line. Align is 0, 0.5 or 1.
    void Label(float X, float Y, const FString& Text, float Size, FLinearColor Color = White,
               bool Bold = false, float Align = 0, int32 Spacing = 0)
    {
        FSlateFontInfo Font(Menu.Fonts, Size * .75f, Bold ? TEXT("Bold") : TEXT("Regular"));
        Font.LetterSpacing = Spacing;
        const FVector2f Extent(Measure->Measure(Text, Font));
        FArea R{X - Extent.X * Align, Y - Extent.Y / 2, Extent.X + 3, Extent.Y + 2};
        FSlateDrawElement::MakeText(Out, ++Layer, Rect(R), Text, Font, ESlateDrawEffect::None, Color);
    }

    bool Hit(FArea R, A Action, int32 Index = 0, bool Default = false)
    {
        const int32 I = Menu.Zones.Add({R.Bounds(), Action, Index});
        if (Default && Menu.bNeedFocus) Menu.Focused = I;
        if (I >= Menu.Emphasis.Num()) Menu.Emphasis.Add(0);
        const float Step = (S.SincePage - Menu.LastPaint) / .16f;
        auto& Phase = Menu.Emphasis[I];
        Phase = FMath::Clamp(Phase + (Menu.Focused == I ? Step : -Step), 0.f, 1.f);
        Emphasis = FMath::SmoothStep(0.f, 1.f, Phase);
        return Menu.Focused == I;
    }

    void Arrow(float X, float Y, bool Left = false, FLinearColor C = White)
    {
        const float Dir = Left ? -7.f : 7.f;
        Line(X, Y, {{0,-8},{Dir,0},{0,8}}, C, 2.4f);
    }

    void Icon(float X, float Y, int32 Id, FLinearColor C = White)
    {
        switch (Id)
        {
        case 0:
            Line(X,Y,{{0,11},{12,1},{24,11}},C);
            Line(X,Y,{{3,9},{3,22},{10,22},{10,15},{14,15},{14,22},{21,22},{21,9}},C);
            break;
        case 1:
            Line(X,Y,{{1,18},{1,4},{8,1},{16,5},{23,2},{23,18},{16,22},{8,18},{1,21},{1,17}},C);
            Line(X,Y,{{8,1},{8,18}},C); Line(X,Y,{{16,5},{16,22}},C);
            break;
        case 2:
            Line(X,Y,{{3,3},{21,21}},C); Line(X,Y,{{3,21},{21,3}},C);
            for (float DX : {0.f,17.f}) for (float DY : {0.f,17.f})
                Line(X+DX,Y+DY,{{0,2},{2,0},{5,0},{7,2},{7,5},{5,7},{2,7},{0,5},{0,2}},C);
            Box({X+9,Y+9,6,6},C);
            break;
        case 3:
            Line(X,Y,{{3,4},{21,4},{23,18},{18,18},{15,15},{9,15},{6,18},{1,18},{3,4}},C);
            Line(X,Y,{{5,10},{11,10}},C); Line(X,Y,{{8,7},{8,13}},C);
            Box({X+15,Y+10,2,2},C); Box({X+18,Y+7,2,2},C);
            break;
        case 4:
            for (int32 I = 0; I < 3; ++I)
            {
                Line(X,Y+4+8*I,{{0,0},{24,0}},C);
                Box({X + (I == 1 ? 15.f : 5.f),Y+1+8*I,4,6},C);
            }
            break;
        case 5:
            Line(X,Y,{{12,2},{2,2},{2,22},{12,22}},C);
            Line(X,Y,{{8,12},{23,12},{17,6}},C); Line(X,Y,{{23,12},{17,18}},C);
            break;
        case 6:
            Line(X,Y,{{5,2},{21,12},{5,22},{5,2}},C,2.5f);
            break;
        case 7:
            Line(X,Y,{{4,12},{4,9},{1,9},{1,22},{23,22},{23,9},{4,9},{4,6},{8,2},{16,2},{20,6},{20,9}},C);
            Box({X+11,Y+13,2,5},C);
            break;
        case 8:
            Line(X,Y,{{2,13},{9,20},{22,4}},C,3);
            break;
        }
    }

    void Button(FArea R, const FString& Title, A Action, int32 Index = 0, bool Primary = false, bool Default = false)
    {
        const bool Hot = Hit(R, Action, Index, Default);
        Box(R, Primary ? FMath::Lerp(Berry,Ink(0xFF365A),Emphasis) : (Hot ? White : Hover));
        if (Menu.Pressed == Menu.Zones.Num()-1) Box(R,Ink(0x0A1017,.22f));
        const FLinearColor C = Hot && !Primary ? Panel : White;
        Label(R.X + R.W/2, R.Y + R.H/2 - 1, Title, 24, C, true, .5f);
    }

    void Header();
    void Footer();
    void Home();
    void Catalog();
    void Pause();
    void Settings();
    void Lights();
    void LabEditor();
    void Hud();
    void Loading();
    void Confirm();
    void Inspect();
    void Details();
    void Display();
public:
    FFarmPainter(const SFarmMenu& Widget, const FGeometry& InGeo, FSlateWindowElementList& Elements, int32 Z)
        : Menu(Widget), S(*Widget.App), Geo(InGeo), Out(Elements), Layer(Z)
    {
        const FVector2f Size(Geo.GetLocalSize());
        Scale = FMath::Max(.01f, FMath::Min(Size.X / 1920.f, Size.Y / 1080.f));
        Origin = Size * .5f - FVector2f(960, 540) * Scale;
        Full = {-Origin.X / Scale, -Origin.Y / Scale, Size.X / Scale, Size.Y / Scale};
        Ease = FMath::SmoothStep(0.f, .23f, S.SincePage);
    }
    int32 Draw();
};

int32 SFarmMenu::OnPaint(const FPaintArgs&, const FGeometry& G, const FSlateRect&, FSlateWindowElementList& Out,
                         int32 Z, const FWidgetStyle&, bool) const
{
    Zones.Reset();
    if (!App) return Z;
    const int32 Top = FFarmPainter(*this, G, Out, Z).Draw();
    LastPaint = App->SincePage;
    App->MenuPaintQPC = FPlatformTime::Cycles64();
    bNeedFocus = false;
    return Top;
}

void FFarmPainter::Header()
{
    // A split leaf doubles as the silhouette of a receding aisle.
    Box({100,52,49,49}, Berry);
    Line(108,59,{{3,4},{15,12},{15,32},{3,24},{3,4},{27,4},{27,24},{15,32}},White,2.5f);
    Line(108,59,{{15,12},{27,4}},White,2.5f);
    Label(168,75,TEXT("莓境"),34,White,true,0,100);
    Box({269,60,2,30},Hair);
    Label(295,75,S.LabSelected() ? TEXT("无人机实验室") : TEXT("植物工厂仿真"),22,Silver,false,0,88);
    Label(1820,75,G::HardwareUnavailable() ? TEXT("设备或驱动不支持硬件光追    /    已启用实时光栅") :
              FarmRaster() ? TEXT("当前模式    /    实时光栅") :
              FarmRendererIndex() == 2 ? TEXT("当前模式    /    高帧率光追") : TEXT("当前模式    /    硬件光追"),20,White,true,1);
    const TCHAR* Names[] = {TEXT("主页"),TEXT("场景"),TEXT("飞行器"),TEXT("仿真模式"),TEXT("设置"),TEXT("退出")};
    const bool Local = S.bPlaying && S.Page != P::Loading;
    if (Local)
    {
        Names[0] = TEXT("场景菜单");
        Names[1] = S.LabSelected() ? TEXT("场景设置") : TEXT("灯光控制");
        Names[2] = TEXT("图形设置");
    }
    Box({Full.X,135,Full.W,72}, Ink(0x161C23,.87f));
    const int32 Count = Local ? 3 : 6;
    for (int32 I = 0; I < Count; ++I)
    {
        const P Editor = S.LabSelected() ? P::LabEditor : P::Lights;
        const P Page = Local ? (I == 0 ? P::Pause : I == 1 ? Editor : P::Settings) : P(I);
        const float W = Local ? 300.f : 1720.f/6;
        FArea R{100+I*W,135,W,72};
        const bool Hot = Page == P::LabEditor ? Hit(R, A::Map) : Hit(R, A::Tab, int32(Page));
        const bool On = Page == S.Page || (Page == P::Aircraft && S.Page == P::Inspect);
        if (On || Hot || Emphasis > 0) Box(R, On ? Berry : Ink(0x3A444D,Emphasis));
        const float Left = R.X + (R.W - 42 - FCString::Strlen(Names[I])*25) * .5f;
        Icon(Left,159,Local ? (I == 2 ? 4 : I) : I);
        Label(Left+42,170,Names[I],25,White,true);
        if (On) Box({R.X,R.Y+R.H-4,R.W*Ease,4},Ink(0xFF6B81));
    }
}

void FFarmPainter::Footer()
{
    Box({100,976,1720,1},Hair);
    auto Hint = [&](float X, float Width, const TCHAR* Key, const TCHAR* Text)
    {
        Box({X,1006,Width,32},White);
        Label(X+Width/2,1021,Key,17,Ink(0x1F2429),true,.5f);
        Label(X+Width+14,1021,Text,20,Silver);
    };
    Hint(100,68,TEXT("Enter"),TEXT("选择"));
    Hint(270,52,TEXT("Tab"),TEXT("切换"));
    Hint(428,53,TEXT("Esc"),S.Page == P::Home ? (!S.CanContinue() ? TEXT("退出") : TEXT("继续体验")) : TEXT("返回"));
    if (S.MessageTime > 0) Label(1820,1021,S.Message,20,White,false,1);
    else if (S.bSettingsUnsaved) Label(1820,1021,TEXT("设置仅本次生效，请检查磁盘空间后重新保存"),20,White,true,1);
    else Label(1820,1021,S.SourceStatus(),20,Silver,false,1);
}

void FFarmPainter::Home()
{
    const bool Resume = S.CanContinue();
    Label(100,272,TEXT("巡检中心"),36,White,true);
    const FArea Hero{100,323,1112,609};
    const bool Hot = Hit(Hero,Resume ? A::Continue : A::Start,0,true);
    Photo(Hero,S.Selected[0] ? S.Cards(P::Scenes)[S.Selected[0]].Image : TEXT("inspect"),1,1+(1-Ease)*.024f+.012f*Emphasis);
    Fade({100,485,1112,447},Ink(0x060B0E,0),Ink(0x06090C,.98f));
    Box({132,353,174,40},Ink(0x10171D,.86f));
    Box({132,353,5,40},Berry);
    Label(219,372,FString::Printf(TEXT("场景    /    %02d"),S.Selected[0]+1),19,White,true,.5f);
    Label(149,705,S.SceneName(),S.SceneName().Len()>20 ? 40 : 53,White,true);
    Label(150,770,Resume ? FString::Printf(TEXT("%s     /     %.2f s"), S.CameraName(S.Camera), S.ViewTime()) :
          FString(S.MapPath.IsEmpty() ? S.Cards(P::Scenes)[S.Selected[0]].Subtitle : TEXT("自定义场景")) + TEXT("     /     ") + S.Aircraft().Label,24,Silver);
    Box({100,837,1112,95},Hot ? Berry : Ink(0x252D35));
    Icon(150,873,6);
    Label(201,883,Resume ? TEXT("继续体验") : TEXT("快速开始"),31,White,true);
    Label(1150,883,Resume ? S.CameraName(S.Camera) : S.Cards(P::Modes)[S.Selected[2]].Label,22,White,false,1);
    Arrow(1171,884);
    if (Resume && (!S.Site || !S.Site->bExternal)) Button({946,736,221,58},TEXT("重新开始"),A::Start);

    auto Tile = [&](float Y, const TCHAR* PhotoId, int32 IconId, const TCHAR* Text, const TCHAR* Value)
    {
        const bool Active = Hit({1232,Y,588,295}, A::Tab, IconId);
        Photo({1232,Y,588,217},PhotoId,.78f+.22f*Emphasis,1+.026f*Emphasis);
        Box({1232,Y+217,588,78},Active ? Berry : Panel);
        Icon(1262,Y+244,IconId);
        Label(1302,Y+255,Text,25,White,true);
        Label(1756,Y+255,Value,20,Active ? White : Silver,false,1);
        Arrow(1783,Y+256);
    };
    Tile(323,S.Aircraft().Image,2,TEXT("飞行器"),S.Aircraft().Label);
    Tile(637,S.LabSelected() ? LabPhoto(EFarmCamera::Stroll) : TEXT("truss"),3,TEXT("仿真模式"),S.Cards(P::Modes)[S.Selected[2]].Label);
}


void FFarmPainter::Catalog()
{
    const bool Scene = S.Page == P::Scenes;
    const bool Air = S.Page == P::Aircraft;
    const int32 Slot = int32(S.Page)-int32(P::Scenes);
    const auto& Cards = S.Cards(S.Page);
    const int32 Selected = S.Selected[Slot];
    // Keep the three actual models at the same scale. Their extension
    // entries use the strip below the photographs.
    auto Available = [&](const FFarmCard& Card)
    {
        return Card.Available && (S.Page != P::Modes || FCString::Strcmp(Card.Id,TEXT("observe")) || S.CanObserve());
    };
    int32 Units = 0, Count = 0;
    for (const auto& Card : Cards)
        if (!Air || Card.Available)
        {
            ++Count;
            Units += Available(Card) ? 2 : 1;
        }
    Label(100,272,Scene ? TEXT("选择场景") : Air ? TEXT("选择飞行器") : TEXT("选择仿真模式"),36,White,true);
    Label(1820,277,Scene ? TEXT("场景库") : Air ? TEXT("机库") : TEXT("仿真模式"),21,Silver,false,1);
    float X = 100;
    float Extra = 100;
    Box({100,822,1720,2},Hair);
    for (int32 I = 0; I < Cards.Num(); ++I)
    {
        const auto& Card = Cards[I];
        const bool On = I == Selected;
        const bool Can = Available(Card);
        if (Air && !Can)
        {
            const bool Rig = I == 4;
            const bool Hot = Hit({Extra,750,382,54},Rig ? A::Rig : A::Info,I);
            Box({Extra,750,382,54}, Hot ? Hover : Panel);
            Icon(Extra+20,764,Rig ? 2 : 7,Silver);
            Label(Extra+62,776,Card.Label,21,Hot ? White : Silver,true);
            Label(Extra+357,776,Hot && !Rig ? TEXT("查看说明") : Card.Subtitle,18,Hot ? White : Dim,false,1);
            Extra += 398;
            continue;
        }
        const float W = (1720.f - 16 * (Count-1)) * (Can ? 2 : 1) / Units;
        if (Air)
        {
            const bool Hot = Hit({X,323,W,411},A::Card,I,On);
            Photo({X,323,W,316},Card.Image,.86f+.14f*Emphasis,1+.032f*Emphasis);
            Fade({X,323,W,316},Ink(0x3A4C5E,.25f),Ink(0x111922,.04f));
            Box({X,639,W,95},On ? Berry : Hot ? Hover : Panel);
            Label(X+27,665,Card.Label,28,White,true);
            Label(X+27,705,Card.Subtitle,20,On ? White : Silver);
            if (On) Icon(X+W-56,673,8);
            else Arrow(X+W-45,687);
            X += W+16;
            continue;
        }
        const FArea R{X,323,W,480};
        const bool Hot = Hit(R,Can ? A::Card : A::Info,I,On);
        if (Scene && Can)
        {
            // Keep both sides of the room in frame in the four-column catalog.
            Photo({X,323,W,328},Card.Image,.90f+.10f*Emphasis,1+.025f*Emphasis);
            Box({X,651,W,152},On || Hot ? Berry : Panel);
            Label(X+24,699,Card.Label,28,White,true);
            Label(X+24,756,Card.Subtitle,21,On || Hot ? White : Silver);
            if (On || Hot) Icon(X+W-52,688,On ? 8 : 6);
            if (On) Box({X,822,W*Ease,3},Berry);
            X += W+16;
            continue;
        }
        const bool LabMode = S.Page == P::Modes && S.LabSelected() && Can;
        Photo({X,323,W,393},LabMode ? LabPhoto(Card.Camera) : Card.Image,Can ? 1.f : .24f+.2f*Emphasis,1 + .02f * (1-Ease)+.024f*Emphasis);
        if (On) Box({X,822,W*Ease,3},Berry);
        if (!Can)
        {
            Box({X,323,W,393},Ink(0x161E28,.46f));
            Box({X+20,343,152,43},Ink(0x11161C,.9f));
            Icon(X+34,352,7,Silver);
            Label(X+72,363,Card.Available ? TEXT("需选全场") : TEXT("即将开放"),19,Silver,true);
        }
        else
        {
            Fade({X,592,W,124},Ink(0x10141A,0),Ink(0x10141A,.82f));
            Label(X+27,676,LabMode && I == 1 ? TEXT("跟随室内演示航线") : Card.Subtitle,22,White);
        }
        Box({X,716,W,87},On || (Hot && Can) ? Berry : Hot ? Hover : (Can ? Panel : Ink(0x272F35,.9f)));
        if (Can) Icon(X+26,748,Slot+1);
        Label(X+(Can?68.f:25.f),758,Card.Label,Can ? 29 : 25,Can ? White : Dim,true);
        if (Can && (Hot || On)) Icon(X+W-54,746,On ? 8 : 6);
        if (!Can && Hot) Label(X+W-22,758,TEXT("说明"),18,Silver,false,1);
        X += W+16;
    }
    Label(100,870,Scene ? S.SceneName() : FString(Cards[Selected].Label),31,White,true);
    const TCHAR* Info = Scene ? S.LabSelected() ? TEXT("18 × 8 × 2.9 m      /      16 台动捕相机      /      可编辑布局") :
                        Selected == 0 ? TEXT("浙江 · 富阳      /      6 m 样板通道      /      双侧六层      /      13 路照明") :
                        Selected == 1 ? TEXT("每排 15 跨      /      六层      /      净宽 1.00 m      /      估计布局") :
                                        TEXT("每排 20 跨      /      六层      /      净宽 0.90 m      /      估计布局") :
                        Air ? TEXT("选择机型可旋转查看。继续体验时将保留当前回放进度。") :
                        S.LabSelected() ? TEXT("沿室内航线播放飞行演示。可在场景设置中移除或恢复设备。") :
                        Selected == 0 ? TEXT("用键鼠穿行于两侧种植架间。暂停回放后仍可自由移动。") :
                                        TEXT("跟随配套回放巡检。未配对回放时，仅观察相机沿通道巡游。");
    Label(100,920,Info,22,Silver);
    if (Scene || (!Air && S.LabSelected())) Button({1160,856,292,75},TEXT("场景设置"),A::Map);
    if (Air) Button({1160,856,292,75},TEXT("三维预览"),A::Inspect);
    Button({1470,856,350,75},Scene || Air ? TEXT("选择仿真模式") : TEXT("开始体验"),
           Scene || Air ? A::Tab : A::Start,int32(P::Modes),true);
}

void FFarmPainter::Pause()
{
    Label(100,272,TEXT("巡检控制"),36,White,true);
    auto Row = [&](int32 I, const TCHAR* Title, A Action, int32 Index, const TCHAR* Key)
    {
        const float Y = 324.f + 77*I;
        const FArea R{100,Y,494,70};
        const bool Hot = Hit(R,Action,Index,I == 0);
        Box(R,Hot ? Berry : Panel);
        Label(128,Y+34,Title,25,White,true);
        if (*Key) Label(563,Y+34,Key,20,Hot ? White : Silver,false,1);
        else Arrow(555,Y+35);
    };
    Row(0,TEXT("继续仿真"),A::Continue,0,TEXT("Esc"));
    const bool ReadOnly = S.Site && S.Site->bExternal;
    if (ReadOnly)
    {
        Row(1,TEXT("外部时钟"),A::Pause,0,TEXT("只读"));
        Row(2,TEXT("查看连接状态"),A::Continue,0,TEXT(""));
    }
    else
    {
        Row(1,S.bEnded ? TEXT("从头播放") : S.bPaused ? TEXT("继续播放") : TEXT("暂停播放"),A::Pause,0,TEXT("空格"));
        Row(2,TEXT("重新播放"),A::Replay,0,TEXT(""));
    }
    if (S.LabSelected()) Row(3,TEXT("场景设置"),A::Map,0,TEXT(""));
    else Row(3,TEXT("灯光控制"),A::Lights,0,TEXT(""));
    Row(4,TEXT("图形设置"),A::Tab,int32(P::Settings),TEXT(""));
    Row(5,TEXT("返回主菜单"),A::Home,0,TEXT(""));
    Row(6,TEXT("退出程序"),A::Tab,int32(P::Quit),TEXT(""));
    if (S.LabSelected()) Button({100,863,494,47},TEXT("传感器与载荷"),A::Rig);
    else
    {
        Button({100,863,240,47},TEXT("场景设置"),A::Map);
        Button({354,863,240,47},TEXT("传感器与载荷"),A::Rig);
    }
    Label(656,272,TEXT("观察视角"),28,White,true);
    Label(1820,274,S.LabSelected() ? TEXT("F3    实验室取景        F2    切换镜头") :
          S.CanFrameAisle() ? TEXT("F3    富阳参考机位        F2    切换镜头") :
          S.LocalPlayback() ? TEXT("R    切换回放速度        F2    切换镜头") :
          TEXT("F2    切换镜头"),20,Silver,false,1);
    const TCHAR* Views[] = {TEXT("aisle"),TEXT("reverse"),TEXT("inspect"),TEXT("craft")};
    for (int32 I = 0; I < int32(EFarmCamera::Count); ++I)
    {
        const float X = 656.f + 590 * (I % 2), Y = 324.f + 275 * (I/2);
        const bool Current = I == int32(S.Camera);
        const bool Hot = Hit({X,Y,574,257},A::Camera,I);
        Photo({X,Y,574,196},S.LabSelected() ? LabPhoto(EFarmCamera(I)) : Views[I],Hot || Current ? .95f : .55f);
        Box({X,Y+196,574,61},Hot || Current ? Berry : Panel);
        Label(X+25,Y+225,S.CameraName(EFarmCamera(I)),23,White,true);
        if (Current) Icon(X+522,Y+214,8);
        else if (Hot) Arrow(X+532,Y+226);
    }
    Label(100,931,S.bEnded ? TEXT("巡检结束") : TEXT("观察暂停"),20,White,true);
    Label(274,931,FString::Printf(TEXT("%05.2f s"),S.ViewTime()),21,Silver,true);
    Box({399,930,1305,4},Hair);
    Box({399,930,1305*S.Progress(),4},Berry);
    Box({398+1305*S.Progress(),924,4,16},White);
    Label(1820,931,FString::Printf(TEXT("%.2f s"),S.Duration()),21,Silver,true,1);
}

void FFarmPainter::Settings()
{
    Label(100,272,TEXT("设置"),36,White,true);
    const TCHAR* Groups[] = {TEXT("图形质量"),TEXT("显示与性能"),TEXT("镜头效果"),TEXT("操作说明"),TEXT("扩展功能")};
    for (int32 I = 0; I < UE_ARRAY_COUNT(Groups); ++I)
    {
        const float Y = 324.f + I * 77;
        const bool Hot = Hit({100,Y,338,70},A::Category,I);
        const bool On = I == S.Category;
        Box({100,Y,338,70},Hot ? Hover : Panel);
        if (On) Box({100,Y,6,70},Berry);
        Label(134,Y+34,Groups[I],24,On || Hot ? White : Silver,true);
        if (On) Arrow(397,Y+35);
    }
    if (S.Category == 4)
    {
        const auto& Tools = S.Cards(P::Settings);
        for (int32 I = 0; I < Tools.Num(); ++I)
        {
            const float X = 462.f + 458.f*I;
            const bool Hot = Hit({X,324,442,448},Tools[I].Available ? A::Map : A::Info,I,I==0);
            const bool Lab = I == 0 && S.LabSelected();
            Photo({X,324,442,366},Lab ? TEXT("lab") : Tools[I].Image,Tools[I].Available ? .92f : .2f+.24f*Emphasis,1+.024f*Emphasis);
            Box({X+22,346,158,43},Panel);
            Icon(X+35,355,Lab ? 1 : 7,Silver);
            Label(X+72,366,Lab ? TEXT("实验室设备") : Tools[I].Subtitle,19,Silver,true);
            Box({X,690,442,82},Hot ? Hover : Panel);
            Label(X+25,731,Tools[I].Label,25,White,true);
            Arrow(X+399,731);
        }
        Label(462,901,TEXT("选择卡片查看功能说明和目前可用的操作。"),22,Silver);
        Button({1560,866,260,68},TEXT("返回"),A::Back,0,true);
        return;
    }
    if (S.Category == 3)
    {
        const TCHAR* Keys[] = {TEXT("W A S D"),TEXT("鼠标"),TEXT("Q / E"),TEXT("Shift"),TEXT("滚轮"),
                               TEXT("空格"),TEXT("F1"),TEXT("F2"),TEXT("Esc"),TEXT("方向键"),TEXT("Enter"),TEXT("右键")};
        const TCHAR* Labels[] = {TEXT("前后左右移动"),TEXT("转动视角"),TEXT("下降 / 上升"),TEXT("按住加速"),
                                 TEXT("调整移动速度"),TEXT("暂停 / 继续 / 重播"),TEXT("显示或隐藏状态"),
                                 TEXT("切换摄影模式"),TEXT("场景菜单 / 返回"),TEXT("选择 / 调节"),TEXT("确认"),TEXT("返回上一级")};
        Box({462,324,1358,523},Panel);
        for (int32 I=0; I<12; ++I)
        {
            const float X = I<6 ? 504.f : 1170.f;
            const float Y = 379.f + (I%6)*82;
            Box({X,Y-24,138,48},Hover);
            Label(X+69,Y-1,Keys[I],21,White,true,.5f);
            Label(X+167,Y-1,Labels[I],24);
        }
        Label(462,901,TEXT("暂停后仍可自由移动。F3 富阳取景，R 切换回放速度，L 开关机载灯。"),22,Silver);
        Button({1560,866,260,68},TEXT("返回"),A::Back,0,true,true);
        return;
    }

    const int32 Renderer = S.Draft.Value[G::Renderer];
    const bool Raster = Renderer == 1;
    const bool Fast = Renderer == 2;
    const bool Switching = Renderer != FarmRendererIndex();
    const int32 First[] = {G::Preset,G::Display,G::Focus,G::Renderer};
    int32 Detail = First[S.Category];
    if (S.Category == 0)
    {
        const bool Hot = Hit({100,756,338,67},A::Setting,G::Renderer);
        if (Hot) Detail = G::Renderer;
        Label(100,729,TEXT("渲染模式"),20,Silver,true);
        Label(438,729,Switching ? TEXT("待重启") : TEXT("已生效"),19,Switching ? White : Dim,false,1);
        Box({100,756,338,67},Hot ? Berry : Panel);
        Arrow(132,789,true);
        Arrow(406,789);
        Label(269,788,G::Field(G::Renderer).Options[Renderer],23,White,true,.5f);
    }
    auto Option = [Raster](int32 Id, int32 Value) -> FString
    {
        if (Raster && Id == G::Reflections)
        {
            const TCHAR* Choices[] = {TEXT("关闭"),TEXT("屏幕空间"),TEXT("局部探针"),TEXT("精细探针")};
            return Choices[Value];
        }
        return G::Field(Id).Options[Value];
    };
    auto HardwareOnly = [Raster,Fast](int32 Id) { return (Raster || Fast) && (Id == G::GI || Id == G::Hardware || Id == G::Shadows); };
    for (int32 Id = First[S.Category]; Id < First[S.Category+1]; ++Id)
    {
        const float Y = 324.f + (Id-First[S.Category])*72;
        const auto& Field = G::Field(Id);
        const bool Hot = Hit({462,Y,766,67},A::Setting,Id,Id == First[S.Category]);
        if (Hot) Detail = Id;
        Box({462,Y,766,67},Hot ? Berry : Panel);
        Label(489,Y+32,Field.Title,23,White,Hot);
        if (HardwareOnly(Id)) Label(847,Y+32,Fast ? TEXT("常规光追档") : TEXT("仅光追档"),18,Hot ? White : Dim,false,1);
        Arrow(899,Y+34,true);
        Arrow(1192,Y+34);
        Label(1046,Y+32,Option(Id,S.Draft.Value[Id]),22,White,true,.5f);
    }

    const auto& Field = G::Field(Detail);
    Box({1252,324,568,499},Panel);
    Photo({1252,324,568,226},S.Category==2 ? TEXT("truss") : S.Category==1 ? TEXT("craft") : TEXT("inspect"));
    Label(1283,605,Field.Title,27,White,true);
    TArray<FString> Lines;
    const TCHAR* Hint = Field.Hint;
    if (HardwareOnly(Detail)) Hint = TEXT("仅保存硬件光追档的参数。\n实时光栅使用独立的灯光与阴影。");
    if (Fast && HardwareOnly(Detail)) Hint = TEXT("此项留给常规光追。富阳高帧率模式\n使用灯路缓存、动态投影和硬件光追反射。");
    if (Fast && Detail == G::Reflections) Hint = TEXT("富阳内置整厂始终使用硬件光追反射。\n精细使用原生分辨率，其他选择使用半分辨率。");
    if (Fast && Detail == G::Renderer) Hint = TEXT("富阳整厂缓存间接光，保留硬件光追反射。\n其他场景沿用常规光追。切换需重启。");
    if (Raster && Detail == G::Reflections) Hint = TEXT("局部探针保留画面外的灯光反射。\n精细档增加采样，减少反光闪烁。");
    if (Raster && Detail == G::Preset) Hint = TEXT("巡检原画使用原生比例与自动植被细节。\n最高画质启用精细植被与反射。");
    FString(Hint).ParseIntoArrayLines(Lines);
    for (int32 I=0; I<Lines.Num(); ++I) Label(1283,662+I*36,Lines[I],21,Silver);
    Box({1283,752,501,1},Hair);
    Label(1283,785,Detail == G::Renderer ? TEXT("当前模式") : TEXT("默认值"),19,Dim);
    Label(1789,785,Option(Detail,Detail == G::Renderer ? FarmRendererIndex() : Field.Default),21,White,true,1);
    Label(462,901,TEXT("左右方向键或滚轮调节"),20,Silver);
    Button({948,866,292,68},TEXT("恢复默认值"),A::Defaults);
    Button({1252,866,260,68},TEXT("取消"),A::Back);
    Button({1524,866,296,68},Switching ? TEXT("应用并重启…") : TEXT("应用并保存"),A::Apply,0,true);
}

void FFarmPainter::LabEditor()
{
    Label(100,272,TEXT("实验室    /    场景设置"),34,White,true);
    int32 Present = 0, Focus = INDEX_NONE;
    for (int32 I = 0; I < 12; ++I)
    {
        const float X = 100.f + 436*(I/6), Y = 324.f + 76*(I%6);
        const bool On = S.LabVisible(I);
        Present += On;
        const FArea R{X,Y,420,68};
        const bool Hot = Hit(R,A::LabPart,I,I == 0);
        if (Hot) Focus = I;
        Box(R,Hot ? Hover : Panel);
        if (Hot) Box({X,Y,5,68},Berry);
        Label(X+22,Y+33,S.LabLabel(I),23,On || Hot ? White : Dim,true);
        Label(X+320,Y+33,Hot ? (On ? TEXT("移除") : TEXT("恢复")) :
              (On ? TEXT("显示中") : TEXT("已移除")),19,Hot ? White : Silver,false,1);
        Box({X+342,Y+21,54,26},On ? Berry : Ink(0x59636C));
        Box({X+(On ? 372.f : 346.f),Y+25,20,18},White);
    }
    Label(956,274,FString::Printf(TEXT("显示    %02d / 12"),Present),20,Silver,false,1);
    const TCHAR* Hint = Focus == 6 && S.LabVisible(7) ? TEXT("移除电脑工作区时，水冷主机也会一起移除。") :
                        Focus == 7 && !S.LabVisible(6) ? TEXT("恢复水冷主机时，电脑工作区也会一起恢复。") :
                        TEXT("点击移除或恢复。水池与黑箱下方保留软垫。");
    Label(100,812,Hint,21,Silver);
    Label(956,812,TEXT("自动保存"),20,Silver,false,1);
    Button({100,866,420,68},TEXT("恢复默认布局"),A::LabPart,12);
    Button({536,866,420,68},S.bPlaying ? TEXT("返回场景") : TEXT("返回"),
           S.bPlaying ? A::Continue : A::Back,0,true);
    if (!S.bPlaying)
    {
        Label(1032,272,TEXT("默认布局"),26,White,true);
        Photo({1032,324,788,443},TEXT("lab"));
        Label(1032,812,TEXT("进入场景后可实时查看改动。"),21,Silver);
    }
}

void FFarmPainter::Lights()
{
    Label(100,272,TEXT("分层照明"),36,White,true);
    auto Dimmer = [&](int32 I, float X, float Y, const FString& Title)
    {
        const bool Hot = Hit({X,Y,420,63},A::Circuit,I,I==0);
        const float Level = S.Level(I);
        Box({X,Y,420,63},Hot ? Berry : Panel);
        Label(X+23,Y+30,Title,21,White,true);
        Box({X+115,Y+30,113,4},Hot ? Ink(0x740A20) : Hair);
        Box({X+115,Y+30,113*Level,4},Hot ? White : Berry);
        Box({X+112+113*Level,Y+23,6,18},White);
        Arrow(X+274,Y+32,true);
        Arrow(X+389,Y+32);
        Label(X+332,Y+30,FString::Printf(TEXT("%.0f%%"),100*Level),21,White,true,.5f);
    };
    const int32 Count = S.Site ? S.Site->Lights.Count(S.LightAisle) : 13;
    const int32 South = S.Site ? S.Site->Lights.SouthCount(S.LightAisle) : 6;
    const int32 North = FMath::Max(0, Count-South-1);
    const int32 Start = S.LightPage*6;
    if (S.Site)
    {
        const auto& Aisles = S.Site->Map.Aisles;
        Label(1020,272,TEXT("调整范围"),26,White,true);
        for (int32 I = INDEX_NONE; I < Aisles.Num(); ++I)
        {
            const int32 N = I+1;
            Button({1020.f+170*(N%4),324.f+76*(N/4),158,64},
                   I < 0 ? FString(TEXT("全场")) : Aisles[I].Id,A::Bank,I,I == S.LightAisle);
        }
        if (Start > 0) Button({540,240,142,54},TEXT("上一页"),A::BankPage,S.LightPage-1);
        if (Start+6 < FMath::Max(South,North))
            Button({696,240,142,54},TEXT("下一页"),A::BankPage,S.LightPage+1);
        Label(1020,782,Count ? TEXT("全场百分比显示各廊平均值") : TEXT("当前方案已关闭照明设备"),20,Silver);
    }
    for (int32 I=Start; I<Start+6; ++I)
    {
        const float Y = 324+70*(I-Start);
        if (I<South) Dimmer(I,100,Y,FString::Printf(TEXT("%s %d"),S.Site ? TEXT("南") : TEXT("左"),I+1));
        if (I<North) Dimmer(South+I,538,Y,FString::Printf(TEXT("%s %d"),S.Site ? TEXT("北") : TEXT("右"),I+1));
    }
    if (Count) Dimmer(Count-1,100,744,TEXT("顶灯"));
    Label(545,775,TEXT("拖动滑块或使用滚轮，立即生效"),21,Silver);
    Button({100,866,137,68},TEXT("全开"),A::LightAll,1);
    Button({248,866,137,68},TEXT("全关"),A::LightAll);
    Button({396,866,294,68},TEXT("恢复巡检照明"),A::ResetLights);
    Button({701,866,257,68},TEXT("返回场景"),A::Continue,0,true);
}

void FFarmPainter::Hud()
{
    if (S.bHUD)
    {
        Box({56,48,411,111},Ink(0x0E1419,.82f));
        Box({56,48,5,111},Berry);
        Label(84,81,S.Site && S.Site->bExternal ? TEXT("外部观察") : S.CameraName(S.Camera),24,White,true);
        Label(439,81,S.bEnded ? TEXT("巡检结束") : S.bPaused ? TEXT("已暂停") : TEXT("播放中"),20,White,false,1);
        const bool Live = S.Site && S.Site->bExternal;
        Label(84,126,Live ? FString::Printf(TEXT("#%d    %.3f s"), S.SourceIndex(), S.SourceTime()) :
            FString::Printf(TEXT("%.2f / %.2f s"),S.ViewTime(),S.Duration()),19,Silver);
        if (S.Camera == EFarmCamera::Free)
            Label(439,126,FString::Printf(TEXT("%.2f m/s"),S.Speed),19,Silver,false,1);
        if (!Live) Box({56,159,411*S.Progress(),4},Berry);
        if (S.Site)
        {
            Box({56,168,Live ? 670.f : 510.f,50},Ink(0x0E1419,.82f));
            Label(84,193,S.SourceStatus(),19,White);
            if (S.LocalPlayback())
                Label(541,193,S.bRealtimeReplay ? TEXT("R   原速") : TEXT("R   逐帧"),19,Silver,false,1);
        }
    }
    else if (S.Site && S.Site->bExternal)
    {
        Box({56,48,720,50},Ink(0x0E1419,.82f));
        Label(78,73,S.SourceStatus(),19,White);
    }
    const auto& T = S.Timings;
    if ((S.bHUD || S.Applied.Value[G::Stats]) && T.Size)
    {
        Box({1536,48,328,S.bHUD ? 111.f : 58.f},Ink(0x0E1419,.82f));
        Label(1700,76,FString::Printf(TEXT("%.1f FPS     /     %.1f ms"),1000/T.Smooth,T.Smooth),
              21,White,true,.5f);
        if (S.bHUD)
        {
            const float MaxMs = FMath::Max(33.33f, T.P95 * 1.35f);
            TArray<FVector2f> Curve;
            Curve.Reserve(T.Size);
            for (int32 I = 0; I < T.Size; ++I)
            {
                const float Ms = T.History[(T.Next + T.Capacity - T.Size + I) % T.Capacity];
                Curve.Emplace(180.f - 2 * (T.Size - I), 36 * (1 - FMath::Min(1.f, Ms/MaxMs)));
            }
            if (T.Size > 1)
                FSlateDrawElement::MakeLines(Out, ++Layer, Rect({1556,104,180,36}), MoveTemp(Curve),
                                             ESlateDrawEffect::None, Ink(0xFF546F), true, 2);
            Label(1844,109,TEXT("P95"),15,Silver,true,1);
            Label(1844,133,FString::Printf(TEXT("%.1f ms"), T.P95),18,White,true,1);
        }
    }
    if (S.MessageTime > 0)
    {
        const float W = FMath::Clamp(25.f*S.Message.Len()+52,244.f,900.f);
        Box({960-W/2,955,W,58},Ink(0x0D1218,.9f));
        Box({960-W/2,955,4,58},Berry);
        Label(960,983,S.Message,21,White,true,.5f);
    }
}

void FFarmPainter::Loading()
{
    Photo(Full,S.LabSelected() ? TEXT("lab") : TEXT("inspect"),.77f);
    Fade(Full,Ink(0x080F15,.24f),Ink(0x0A1017,.97f));
    Label(116,755,S.LabSelected() ? TEXT("室内    /    飞行演示") :
          S.Selected[0] == 2 ? TEXT("浙江    /    建德") : TEXT("浙江    /    富阳"),23,Silver,true);
    Label(113,830,S.SceneName(),52,White,true);
    if (S.bCanCancelLighting)
        Button({1514,797,290,68},TEXT("Esc    取消计算"),A::Back);
    Label(116,910,S.LightingStatus.IsEmpty() ? FString(TEXT("正在准备场景与光照，首次加载可能需要一至两分钟")) :
        S.LightingStatus,23);
    Label(1802,910,S.CameraName(S.Camera),23,White,true,1);
    if (!S.LightingStatus.IsEmpty() && S.LightingProgress >= 0)
    {
        const float Fraction = FMath::Clamp(S.LightingProgress,0.f,1.f);
        Label(1400,910,FString::Printf(TEXT("%d%%"),FMath::FloorToInt(Fraction*100)),23,White,true,1);
        Box({116,967,1284,4},Hair);
        Box({116,967,1284*Fraction,4},Berry);
        Box({1494,967,310,4},Berry);
        return;
    }
    Box({116,967,1688,4},Hair);
    Box({116+1378 * (.5f - .5f*FMath::Cos(S.SincePage*3)),967,310,4},Berry);
}

void FFarmPainter::Confirm()
{
    Box({554,364,812,352},Panel);
    Box({554,364,812,5},Berry);
    Label(611,444,TEXT("退出程序？"),35,White,true);
    Label(611,515,TEXT("当前体验将结束。已应用的图形设置会保留。"),23,Silver);
    Button({611,596,337,70},TEXT("取消"),A::Back,0,false,true);
    Button({970,596,337,70},TEXT("退出"),A::Quit,0,true);
}

int32 FFarmPainter::Draw()
{
    if (S.Page == P::World) { Hud(); return Layer; }
    if (S.Page == P::Loading) { Loading(); return Layer; }
    const bool LivePreview = S.Page == P::Lights || (S.Page == P::LabEditor && S.bPlaying);
    if (!LivePreview && !Menu.RestoreBackdrop(Out, Layer))
    {
        if (!S.bPlaying) Photo(Full,S.LabSelected() ? TEXT("lab") : TEXT("row"),.55f);
        Blur(S.bPlaying ? 2.f : 5.f);
        Menu.SaveBackdrop(Out, Layer);
    }
    if (LivePreview)
    {
        Box({Full.X,Full.Y,1000-Full.X,Full.H},Ink(0x0B1117,.72f));
        Box({1000,Full.Y,Full.W+Full.X-1000,218-Full.Y},Ink(0x0B1117,.72f));
        Box({1000,965,Full.W+Full.X-1000,Full.H+Full.Y-965},Ink(0x0B1117,.72f));
    }
    else Box(Full, Ink(0x0B1117,S.bPlaying ? .71f : .86f));
    if (S.Page == P::Quit) { Confirm(); return Layer; }
    if (S.Page == P::KeepDisplay || S.Page == P::KeepRenderer) { Display(); return Layer; }
    if (S.Page == P::Details) { Details(); return Layer; }
    Header();
    switch (S.Page)
    {
    case P::Home: Home(); break;
    case P::Scenes: case P::Aircraft: case P::Modes: Catalog(); break;
    case P::Settings: Settings(); break;
    case P::Pause: Pause(); break;
    case P::Inspect: Inspect(); break;
    case P::Lights: Lights(); break;
    case P::LabEditor: LabEditor(); break;
    default: break;
    }
    Footer();
    if (Ease < 1) Box(Full,Ink(0x0A1017,.45f*(1-Ease)));
    return Layer;
}

// Three distinct states: a live model, an unopened feature, and a reversible display change.
void FFarmPainter::Inspect()
{
    Label(100,270,TEXT("飞行器    /    三维预览"),32,White,true);
    Label(1820,273,TEXT("拖动旋转    /    滚轮缩放    /    方向键微调"),21,Silver,false,1);
    const FArea View{100,301,1120,660};
    const bool Hot = Hit(View,A::Spin);
    if (auto* Brush = S.Model.Image())
        FSlateDrawElement::MakeBox(Out,++Layer,Rect(View),Brush,ESlateDrawEffect::IgnoreTextureAlpha,White);
    Fade(View,Ink(0x263039,.28f),Ink(0x10161D,.05f));
    Box({100,301,1120,2},Hot ? Berry : Hair);
    Label(128,338,FString(TEXT("QUAD    /    ")) + S.Aircraft().Id,18,Silver,true,0,120);
    Label(1194,338,FString::Printf(TEXT("方位  %.0f°     俯仰  %.0f°"), S.Model.Azimuth, S.Model.Elevation),19,Silver,false,1);
    Button({126,878,216,57},S.Model.bAuto ? TEXT("停止旋转") : TEXT("自动旋转"),A::AutoSpin,0,false,true);
    Button({355,878,152,57},TEXT("复位"),A::ResetSpin);
    Label(1194,914,FString::Printf(TEXT("%.2f m"),S.Model.Distance/100),22,Silver,true,1);
    Box({1244,301,576,660},Panel);
    const FString Model = S.Aircraft().Id;
    Label(1282,373,S.Aircraft().Label,35,White,true);
    Label(1282,436,S.Aircraft().Subtitle,23,Silver);
    auto Spec = [&](float Y,const TCHAR* Name,const TCHAR* Value)
    {
        Box({1282,Y-37,500,1},Hair);
        Label(1282,Y,Name,21,Dim);
        Label(1782,Y,Value,22,White,true,1);
    };
    Spec(528,TEXT("模型外廓"),Model == TEXT("01") ? TEXT("595 × 595 × 215 mm") : TEXT("595 × 595 × 236 mm"));
    Spec(598,TEXT("电机轴距"),TEXT("453 mm"));
    Spec(668,TEXT("下视相机"),TEXT("1920 × 1200"));
    Spec(738,TEXT("云台相机"),TEXT("1920 × 1080"));
    Spec(808,TEXT("机体配置"),Model == TEXT("04") ? TEXT("双云台    /    无外露天线") :
         Model == TEXT("03") ? TEXT("单云台    /    外露双天线") : TEXT("单云台    /    独立数传"));
    Button({523,878,270,57},TEXT("传感器与载荷"),A::Rig);
    Button({1282,865,206,66},TEXT("返回机库"),A::Back);
    Button({1500,865,282,66},TEXT("选择仿真模式"),A::Tab,int32(P::Modes),true);
}

void FFarmPainter::Details()
{
    const auto& Card = S.Info();
    Box({348,297,1224,486},Panel);
    Photo({348,297,417,486},Card.Image,.62f);
    Box({348,297,417,486},Ink(0x161B21,.28f));
    Icon(820,357,7,Silver);
    Label(861,367,Card.Subtitle,21,Silver,true);
    Label(820,445,Card.Label,39,White,true);
    TArray<FString> Lines;
    FString(Card.Description).ParseIntoArrayLines(Lines);
    for (int32 I = 0; I < Lines.Num(); ++I) Label(820,531+I*43,Lines[I],23,Silver);
    Button({820,661,260,66},TEXT("返回"),A::Back,0,true,true);
}

void FFarmPainter::Display()
{
    Box({510,319,900,441},Panel);
    if (S.Page == P::KeepRenderer)
    {
        Box({510,319,900,5},Berry);
        Label(563,401,FString::Printf(TEXT("重启并切换到%s？"),*G::Field(G::Renderer).Options[S.Draft.Value[G::Renderer]]),35,White,true);
        Label(563,478,TEXT("请先保存地图和装配编辑。重启会保留画质、选定地图和灯路。"),23,Silver);
        Label(563,534,S.Site && S.Site->bExternal ? TEXT("外部观察将断开。重启后由你重新进入观察。") :
            TEXT("按 Esc 可取消切换，返回设置。"),23,Silver);
        Button({563,637,382,68},TEXT("取消"),A::Back,0,false,true);
        Button({967,637,390,68},TEXT("保存并重启"),A::Keep,0,true);
        return;
    }
    const int32 Seconds = S.ConfirmSeconds();
    Box({510,319,900*Seconds/15.f,5},Berry);
    Label(563,400,TEXT("保留新的显示设置？"),35,White,true);
    const auto Mode = S.Draft.Value[G::Display];
    const FString Size = Mode == 1 ? TEXT("桌面分辨率") :
        G::Field(G::Resolution).Options[S.Draft.Value[G::Resolution]];
    Label(563,484,G::Field(G::Display).Options[Mode] + TEXT("    /    ") + Size,26,White,true);
    Label(563,555,FString::Printf(TEXT("%d 秒内未确认将恢复原显示设置。"),Seconds),23,Silver);
    Button({563,637,382,68},TEXT("还原"),A::Back);
    Button({967,637,390,68},S.Draft.Value[G::Renderer] != S.Applied.Value[G::Renderer] ?
        TEXT("保留并继续") : TEXT("保留并保存"),A::Keep,0,true,true);
}
