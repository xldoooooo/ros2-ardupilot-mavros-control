// Native Slate drawing at the same design resolution as SFarmMenu.
// Sensor labels and guides never touch the underlying camera render targets.
#include "SFarmRigEditor.h"
#include "FarmTurntable.h"
#include "Dom/JsonObject.h"
#include "Fonts/FontMeasure.h"
#include "Framework/Application/SlateApplication.h"
#include "Rendering/DrawElements.h"
#include "Rendering/SlateRenderer.h"
#include "Styling/CoreStyle.h"

class FFarmRigPainter
{
    using S = SFarmRigEditor;
    using Cmd = S::ECommand;
    using View = S::EView;
    using Dialog = S::EPrompt;
    using Data = FFarmRigEdit;
    struct R
    {
        float X,Y,W,H;
        FSlateRect Rect() const { return FSlateRect(X,Y,X+W,Y+H); }
    };
    const S& UI;
    const Data& Draft;
    const FGeometry& G;
    FSlateWindowElementList& Out;
    int32 Z;
    float Scale;
    FVector2f Origin;
    R Full;
    TSharedRef<FSlateFontMeasure> Measure = FSlateApplication::Get().GetRenderer()->GetFontMeasureService();
    const FSlateBrush* Solid = FCoreStyle::Get().GetBrush(TEXT("WhiteBrush"));
    static FLinearColor Ink(uint32 RGB, float Alpha=1)
    {
        auto C = FLinearColor::FromSRGBColor(FColor(RGB>>16,(RGB>>8)&255,RGB&255));
        C.A = Alpha;
        return C;
    }
    const FLinearColor White = Ink(0xFAFBFC), Text = Ink(0xC5CFD7), Dim = Ink(0x9EABB4);
    const FLinearColor Panel = Ink(0x1F262D), Card = Ink(0x2C353F), Shade = Ink(0x10161C);
    const FLinearColor Berry = Ink(0xE61E43), Accent = Ink(0xFF6E87), Mint = Ink(0x6AE7BB);
    const FLinearColor Hair = Ink(0xB6CBDC,.17f), Sky = Ink(0x70C7FF), Gold = Ink(0xFFC670);

    FPaintGeometry Place(R B) const
    {
        return G.ToPaintGeometry(FVector2f(B.W,B.H),FSlateLayoutTransform(Scale,Origin+Scale*FVector2f(B.X,B.Y)));
    }
    void Box(R B, FLinearColor C, const FSlateBrush* Brush=nullptr)
    {
        FSlateDrawElement::MakeBox(Out,++Z,Place(B),Brush?Brush:Solid,ESlateDrawEffect::None,C);
    }
    void Label(float X, float Y, const FString& Value, float Size, FLinearColor Color,
               bool bBold=false, float Align=0, float Width=0)
    {
        if (Value.IsEmpty()) return;
        FSlateFontInfo Font(UI.Fonts, Size*.75f, bBold ? TEXT("Bold") : TEXT("Regular"));
        FVector2f Extent(Measure->Measure(Value,Font));
        if (Width > 0 && Extent.X > Width)
        {
            Font.Size = FMath::Max(10.5f,Font.Size*Width/Extent.X);
            Extent = FVector2f(Measure->Measure(Value,Font));
        }
        const bool bClip = Width > 0 && Extent.X > Width;
        if (bClip) Out.PushClip(FSlateClippingZone(Place({X-Width*Align,Y-Size,Width,2*Size})));
        FSlateDrawElement::MakeText(Out,++Z,Place({X-Extent.X*Align,Y-Extent.Y*.5f,Extent.X+3,Extent.Y+2}),
            Value,Font,ESlateDrawEffect::None,Color);
        if (bClip) Out.PopClip();
    }
    void Line(FVector2f A, FVector2f B, FLinearColor Color, float Thickness=1.4f)
    {
        FSlateDrawElement::MakeLines(Out,++Z,Place({0,0,1920,1080}),TArray<FVector2f>{A,B},
            ESlateDrawEffect::None,Color,true,Thickness);
    }
    void Ring(FVector2f Point,float Radius,FLinearColor Color,float Thickness=2)
    {
        TArray<FVector2f> Arc;
        for (int32 I=0; I<=32; ++I)
        {
            const float A = UE_TWO_PI*I/32;
            Arc.Emplace(Point+Radius*FVector2f(FMath::Cos(A),FMath::Sin(A)));
        }
        FSlateDrawElement::MakeLines(Out,++Z,Place({0,0,1920,1080}),MoveTemp(Arc),
                                    ESlateDrawEffect::None,Color,true,Thickness);
    }
    bool Hit(R B,Cmd Action,int32 Index=0)
    {
        const int32 Slot = UI.Zones.Add({B.Rect(),Action,Index});
        return Slot == UI.Focused;
    }
    void Button(R B,const FString& Name,Cmd Action,int32 Index=0,bool bSelected=false,bool bActive=true)
    {
        const bool Hot = bActive && Hit(B,Action,Index);
        const auto Fill = bSelected ? (Hot ? Ink(0xFF3557) : Berry) : Hot ? White : Card;
        Box(B,bActive ? Fill : Ink(0x252D35));
        if (bActive && UI.Pressed == UI.Zones.Num()-1) Box(B,Ink(0x080F13,.22f));
        Label(B.X+B.W*.5f,B.Y+B.H*.5f-1,Name,19,!bActive ? Dim : Hot && !bSelected ? Shade : White,
              true,.5f,B.W-13);
    }
    void Header();
    void List();
    void Properties();
    void Inspector();
    void Assembly();
    void Frustum(const S::FCamera& C,bool Selected);
    void Grid();
    void Tile(R B,int32 Index);
    void Footer();
    void Prompt();
public:
    FFarmRigPainter(const S& Widget, const FGeometry& Geo,FSlateWindowElementList& Elements,int32 Layer)
        : UI(Widget),Draft(Widget.Draft),G(Geo),Out(Elements),Z(Layer)
    {
        const FVector2f Size(G.GetLocalSize());
        Scale=FMath::Max(.01f,FMath::Min(Size.X/1920.f,Size.Y/1080.f));
        Origin=Size*.5f-FVector2f(960,540)*Scale;
        Full={-Origin.X/Scale,-Origin.Y/Scale,Size.X/Scale,Size.Y/Scale};
    }
    int32 Paint()
    {
        const bool Compact = UI.View == View::Overlay || UI.View == View::Solo || UI.View == View::Pair;
        if (UI.View != View::Overlay) Box(Full,Shade);
        Header();
        if (!Compact)
        {
            List();
            Properties();
            Box({390,108,962,846},Panel);
        }
        Inspector();
        if (UI.View == View::Assembly) Assembly();
        else Grid();
        Footer();
        if (UI.Prompt != Dialog::None) Prompt();
        return Z;
    }
};

int32 SFarmRigEditor::OnPaint(const FPaintArgs&,const FGeometry& G,const FSlateRect&,
        FSlateWindowElementList& Out,int32 Z,const FWidgetStyle&,bool) const
{
    Zones.Reset();
    return bDetached ? Z : FFarmRigPainter(*this,G,Out,Z).Paint();
}

void FFarmRigPainter::Header()
{
    Box({Full.X,0,Full.W,91},Ink(0x171E25,.97f));
    Box({44,25,42,42},Berry);
    Line({53,32},{66,40},White,2);
    Line({66,40},{78,32},White,2);
    Line({53,32},{53,51},White,2);
    Line({78,32},{78,51},White,2);
    Line({53,51},{66,60},White,2);
    Line({78,51},{66,60},White,2);
    Line({66,40},{66,60},White,2);
    Label(103,45,TEXT("传感器与载荷"),31,White,true);
    Box({318,29,1,34},Hair);
    Label(343,45,TEXT("机型  ") + UI.Host.Aircraft,21,Text,true);
    const bool Hot = Hit({449,22,303,47},Cmd::Rename);
    Label(457,45,Draft.RigId(),22,Hot ? White : Text,true,0,280);
    Box({457,67,281,1},Hot ? Berry : Hair);
    Label(774,45,Draft.Changed() ? TEXT("待应用") : TEXT("已加载"),18,Draft.Changed() ? Gold : Mint,true);
    Button({906,24,81,44},TEXT("撤销"),Cmd::Undo,0,false,Draft.CanUndo());
    Button({993,24,81,44},TEXT("重做"),Cmd::Redo,0,false,Draft.CanRedo());
    Button({1090,24,103,44},TEXT("机型预设"),Cmd::Preset);
    Button({1199,24,81,44},TEXT("重载"),Cmd::Reload);
    Button({1286,24,81,44},TEXT("导入"),Cmd::Import);
    Button({1373,24,96,44},TEXT("另存为"),Cmd::Save);
    Button({1493,24,213,44},TEXT("应用装配"),Cmd::Apply,0,true);
    Button({1713,24,163,44},UI.View==View::Overlay || UI.View==View::Solo ? TEXT("返回多格") :
        UI.IsPreviewing() ? TEXT("返回装配") : TEXT("返回"),Cmd::Close);
}

void FFarmRigPainter::List()
{
    Box({44,108,330,846},Panel);
    int32 Count=0;
    for (int32 I=0; I<Draft.Count(); ++I) Count += Draft.Enabled(I) ? 1 : 0;
    Label(64,143,TEXT("已安装"),24,White,true);
    Label(160,143,FString::Printf(TEXT("%d / %d 启用"),Count,Draft.Count()),18,Dim);
    if (Draft.Count()>S::ListRows)
    {
        Button({276,124,39,38},TEXT("<"),Cmd::ListScroll,-1);
        Button({320,124,39,38},TEXT(">"),Cmd::ListScroll,1);
    }
    Box({60,173,298,1},Hair);
    for (int32 Row=0; Row<S::ListRows && Row+UI.First<Draft.Count(); ++Row)
    {
        const int32 I=Row+UI.First;
        const bool Chosen=I==Draft.Selected, Enabled=Draft.Enabled(I);
        const float Y=186+87.f*Row;
        const R B{58,Y,302,78};
        const bool Hot=Hit(B,Cmd::Select,I);
        Box(B,Chosen ? Ink(0x394550) : Hot ? Card : Ink(0x242C34));
        if (Chosen) Box({58,Y,4,78},Berry);
        Label(76,Y+24,Draft.Id(I),21,Enabled?White:Dim,true,0,216);
        const FString Role=Draft.Role(I);
        const FString Caption=Role==TEXT("inspection")?TEXT("巡检"):Role==TEXT("navigation")?TEXT("导航"):
            Role==TEXT("monitor")?TEXT("观察"):Role;
        Label(76,Y+54,Caption+TEXT("   /   ")+Draft.Parent(I),17,Text,false,0,259);
        const bool Over=Hit({297,Y+6,57,38},Cmd::Enable,I);
        Box({306,Y+16,38,18},Enabled ? Ink(0x227760) : Ink(0x49545C));
        Box({308+(Enabled ? 20.f : 0),Y+18,14,14},Over ? White : Enabled ? Mint : Dim);
    }
    Button({58,631,91,43},TEXT("复制"),Cmd::Copy);
    Button({155,631,91,43},TEXT("删除"),Cmd::Delete,0,false,Draft.Count()>1);
    Button({252,631,108,43},TEXT("新支架"),Cmd::NewMount);
    Box({58,692,302,1},Hair);
    Label(62,720,TEXT("型号库"),22,White,true);
    if (UI.Models.Num()>S::ProfileRows)
    {
        Button({276,702,39,36},TEXT("<"),Cmd::LibraryScroll,-1);
        Button({320,702,39,36},TEXT(">"),Cmd::LibraryScroll,1);
    }
    for (int32 I=UI.FirstProfile; I<FMath::Min(UI.FirstProfile+S::ProfileRows,UI.Models.Num()); ++I)
    {
        const float Y=749+71.f*(I-UI.FirstProfile);
        const bool Hot=Hit({58,Y,302,62},Cmd::Add,I);
        Box({58,Y,302,62},Hot ? Ink(0x404F5D) : Card);
        Ring({89,Y+31},15,Text);
        Ring({89,Y+31},7,Sky,2.5f);
        Label(121,Y+30,UI.Models[I],20,White,true,0,178);
        Label(333,Y+28,TEXT("+"),28,Hot ? Accent : Dim,true,.5f);
    }
    Label(62,919,TEXT("拖至机体表面，或单击添加"),17,Dim);
}

void FFarmRigPainter::Properties()
{
    Box({1368,108,508,846},Panel);
    Label(1388,143,Draft.Id(Draft.Selected),23,White,true,0,327);
    const int32 N=UI.Properties.Num();
    if (N>S::FieldRows)
    {
        Label(1760,143,FString::Printf(TEXT("%d–%d / %d"),UI.FirstProperty+1,UI.FirstProperty+S::FieldRows,N),
              16,Dim,false,1);
        Button({1775,124,38,38},TEXT("<"),Cmd::PropertyScroll,-1);
        Button({1819,124,38,38},TEXT(">"),Cmd::PropertyScroll,1);
    }
    const TCHAR* Tabs[]={TEXT("安装"),TEXT("支架"),TEXT("物理标定"),TEXT("成像"),TEXT("输出"),TEXT("仿真误差"),TEXT("算法标定")};
    for (int32 I=0; I<Data::PageCount; ++I)
    {
        const float W=I<4 ? 118.f : 157.5f;
        Button({1388+(I%4)*W,174+44.f*(I/4),W-4,40},Tabs[I],Cmd::Tab,I,UI.Page==I);
    }
    for (int32 Row=0; Row<S::FieldRows && Row+UI.FirstProperty<N; ++Row)
    {
        const int32 I=Row+UI.FirstProperty;
        const auto& Field=UI.Properties[I];
        const float Y=274+S::RowHeight*Row;
        Label(1390,Y+21,Field.Label,18,Text,false,0,174);
        const R B{1571,Y,286,43};
        const bool Hot=Hit(B,Cmd::Field,I);
        Box(B,Hot ? Ink(0x425361) : Ink(0x2A353F));
        if (Field.bInherited) Box({1571,Y+11,3,21},Sky);
        const bool Arrows=Field.Step>0 || !Field.Choices.IsEmpty();
        if (Arrows)
        {
            Label(B.X+18,Y+20,TEXT("<"),19,Dim,true,.5f);
            Label(B.X+B.W-18,Y+20,TEXT(">"),19,Dim,true,.5f);
        }
        FString Display=Field.Value;
        if (Display.IsEmpty()) Display=TEXT("未填写");
        else if (Field.Step>0 && Display.Len()>11)
            Display=FString::Printf(TEXT("%.8g"),FCString::Atod(*Display));
        if (!Field.Unit.IsEmpty() && !Field.Value.IsEmpty()) Display+=TEXT("  ")+Field.Unit;
        if (Field.bToggle) Display=Field.Value==TEXT("开启")?TEXT("开启"):TEXT("关闭");
        Label(B.X+B.W*.5f,Y+20,Display,19,Field.bToggle && Field.Value==TEXT("开启")?Mint:White,
              false,.5f,B.W-(Arrows?70.f:20.f));
    }
    Box({1388,840,468,1},Hair);
    FString Hint;
    switch (UI.Page)
    {
    case Data::Install: Hint=TEXT("父系坐标  X 前、Y 左、Z 上，俯仰向上为正"); break;
    case Data::Joint: Hint=TEXT("同支架相机联动，关节遵循本地轴及限位"); break;
    case Data::Optics: Hint=Draft.LensConflict()?TEXT("焦距与内参冲突，当前使用 K"):TEXT("蓝线为型号值，单台覆盖不改其他相机"); break;
    case Data::Exposure: Hint=TEXT("应用后重建镜头，裁切坐标基于原生像素"); break;
    case Data::Output: Hint=TEXT("预览在本地生效，录像与传输交给仿真端"); break;
    case Data::Fault: Hint=TEXT("安装偏差用于预览，其余效果需仿真端支持"); break;
    case Data::Algorithm: Hint=TEXT("独立供算法读取，预览使用物理标定"); break;
    default: break;
    }
    Label(1389,866,Hint,17,UI.Page==Data::Optics && Draft.LensConflict() ? Gold : Dim,false,0,468);
    Button({1388,893,139,43},TEXT("重置本页"),Cmd::Reset);
    if (UI.Page==Data::Optics || UI.Page==Data::Algorithm)
        Button({1534,893,143,43},TEXT("导入标定"),Cmd::ImportLens);
    if (UI.Page==Data::Optics) Button({1684,893,173,43},TEXT("按焦距生成 K"),Cmd::FromFocal);
    else if (UI.Page==Data::Algorithm)
        Button({1684,893,173,43},TEXT("读取安装零位"),Cmd::AlgorithmPose,0,false,!Draft.IsExternal(Draft.Selected));
    else if (N>S::FieldRows)
        Label(1855,914,TEXT("滚轮翻页   Ctrl + 滚轮微调"),16,Dim,false,1,310);
}

void FFarmRigPainter::Inspector()
{
    const bool Compact=UI.View==View::Solo || UI.View==View::Pair || UI.View==View::Overlay;
    const float X=Compact?44:404;
    if (UI.View==View::Overlay) Box({X-8,106,720,61},Ink(0x161D24,.93f));
    Button({X,116,130,44},TEXT("三维装配"),Cmd::View,0,UI.View==View::Assembly);
    if (UI.Host.bInScene)
    {
        const TCHAR* Names[]={TEXT("多格预览"),TEXT("并排"),TEXT("单路"),TEXT("叠加主画面")};
        for (int32 I=0;I<4;++I)
            Button({X+136+137.f*I,116,131,44},Names[I],Cmd::View,I+1,int32(UI.View)==I+1);
    }
    else Button({X+136,116,196,44},TEXT("进入场景预览"),Cmd::View,1);
    if (!Compact)
    {
        Label(1335,138,UI.Host.bInScene ? TEXT("场景  /  本地") : TEXT("机库  /  离线"),
              17,Dim,true,1,218);
        Box({404,174,932,1},Hair);
    }
}

void FFarmRigPainter::Frustum(const S::FCamera& C,bool Selected)
{
    FVector2f Centre;
    if (!UI.Project(C.Pose.GetTranslation(),Centre)) return;
    const FLinearColor Color=Selected ? Gold : (Draft.Enabled(C.Index) ? Sky : Dim);
    const double Length=C.bExternal ? 180. : 18.;
    if (UI.bFrustum && !C.Contour.IsEmpty())
    {
        TArray<FVector2f,TInlineAllocator<24>> Corners;
        FVector2f End;
        for (const FVector& Ray : C.Contour)
            if (!UI.Project(C.Pose.TransformPosition(Length*Ray),Corners.AddDefaulted_GetRef())) return;
        FLinearColor Translucent=Color;
        Translucent.A=Selected ? .78f : .37f;
        for (int32 K=0; K<Corners.Num(); ++K)
        {
            if (K%(Corners.Num()/4)==0) Line(Centre,Corners[K],Translucent,1.3f);
            Line(Corners[K],Corners[(K+1)%Corners.Num()],Translucent,Selected?2.f:1.f);
        }
        if (UI.Project(C.Pose.TransformPosition(FVector(Length*1.18,0,0)),End))
        {
            Line(Centre,End,Color,Selected ? 2.f : 1.f);
            Ring(End,4,Color);
        }
    }
    if (!R{S::ImageX,S::ImageY,S::ImageW,S::ImageH}.Rect().ContainsPoint(Centre)) return;
    Ring(Centre,Selected?11:7,Shade,5);
    Ring(Centre,Selected?11:7,Color,2.f);
    Box({Centre.X-2,Centre.Y-2,4,4},Color);
    if (!Selected)
    {
        Hit({Centre.X-12,Centre.Y-12,24,24},Cmd::Select,C.Index);
        return;
    }
    const FLinearColor Axes[]={Accent,Mint,Sky};
    const TCHAR* Names[]={TEXT("X"),TEXT("Y"),TEXT("Z")};
    for (int32 Axis=0;Axis<3;++Axis)
    {
        const FVector LocalAxis=Axis==0 ? FVector::ForwardVector : Axis==1 ? -FVector::RightVector : FVector::UpVector;
        FVector2f Tip;
        if (!UI.Project(C.Pose.GetTranslation()+C.Parent.TransformVectorNoScale(LocalAxis)*Length,Tip)) continue;
        const FVector2f Delta=Tip-Centre;
        if (Delta.SizeSquared()<1) continue;
        Tip=Centre+FMath::Clamp(Delta.Size(),62.f,110.f)*Delta.GetSafeNormal();
        Line(Centre,Tip,Shade,4.2f);
        Line(Centre,Tip,Axes[Axis],2.6f);
        const bool Hot=Hit({Tip.X-17,Tip.Y-17,34,34},Cmd::MoveAxis,Axis);
        if (UI.bRotate) Ring(Tip,17,Axes[Axis],2);
        Box({Tip.X-12,Tip.Y-12,24,24},Hot?White:Axes[Axis]);
        Label(Tip.X,Tip.Y,Names[Axis],16,Shade,true,.5f);
    }
    Hit({Centre.X-14,Centre.Y-14,28,28},Cmd::Origin,C.Index);
}

void FFarmRigPainter::Assembly()
{
    const R Stage{S::ImageX,S::ImageY,S::ImageW,S::ImageH};
    const auto* Chosen=UI.Camera(Draft.Selected);
    const bool External=Chosen && Chosen->bExternal;
    const FFarmTurntable* Stand=UI.Host.Stand;
    Label(410,207,Draft.Id(Draft.Selected),24,White,true,0,370);
    Label(1331,207,External ? TEXT("场景支架  /  局部网格 0.5 m") :
        TEXT("机体坐标  /  X 前   Y 左   Z 上"),18,Text,false,1);
    Box(Stage,Ink(0x12181D));
    Hit(Stage,Cmd::Orbit);
    Out.PushClip(FSlateClippingZone(Place(Stage)));
    if (External)
    {
        auto GridLine=[&](FVector Start,FVector End)
        {
            FVector2f A,B;
            if (UI.Project(Chosen->Parent.TransformPosition(Start),A) &&
                UI.Project(Chosen->Parent.TransformPosition(End),B)) Line(A,B,Hair);
        };
        for (int32 I=-10;I<=10;++I)
        {
            GridLine({-500,50.*I,0},{500,50.*I,0});
            GridLine({50.*I,-500,0},{50.*I,500,0});
        }
        FVector2f Base,Lens;
        if (UI.Project(Chosen->Parent.GetTranslation(),Base) && UI.Project(Chosen->Pose.GetTranslation(),Lens))
        {
            Line(Base,Lens,Dim,4);
            Ring(Base,6,Dim);
        }
    }
    else if (Stand && Stand->Image()) Box(Stage,FLinearColor::White,Stand->Image());
    else Label(871,513,TEXT("机库模型暂不可用，可在右侧输入精确参数"),21,Dim,false,.5f);
    for (const auto& Camera : UI.Cameras)
        if (Camera.Index!=Draft.Selected && Camera.bExternal==External) Frustum(Camera,false);
    if (Chosen) Frustum(*Chosen,true);
    Out.PopClip();
    if (External && Chosen)
    {
        const FVector P=Chosen->Pose.GetTranslation()*.01;
        Label(411,829,FString::Printf(TEXT("世界位置   E %.3f m     N %.3f m     U %.3f m"),P.X,-P.Y,P.Z),19,Text);
    }
    else if (Draft.Parent(Draft.Selected)==TEXT("legacy_left"))
        Label(411,829,TEXT("沿用原左侧科研光心，独立于机体外观位置"),19,Gold);
    else
    {
        Label(411,829,UI.Proximity,18,UI.bContact?Gold:Mint,false,0,415);
        Label(1330,829,UI.Occlusion,18,UI.bBlocked?Gold:Text,false,1);
    }
    Button({406,859,162,43},UI.bRotate?TEXT("旋转  R"):TEXT("平移  R"),Cmd::Rotate,0,UI.bRotate);
    Button({574,859,182,43},UI.bSnap?TEXT("吸附  1 mm / 1°"):TEXT("自由移动"),Cmd::Snap,0,UI.bSnap);
    Button({762,859,146,43},UI.bFrustum?TEXT("隐藏视锥"):TEXT("显示视锥"),Cmd::ToggleFrustum);
    Button({914,859,146,43},TEXT("对准镜头  F"),Cmd::Focus);
    Button({1066,859,270,43},UI.Host.bInScene ? TEXT("切到此镜头") : TEXT("进入场景查看镜头"),
           Cmd::View,int32(View::Solo),0,Draft.HasPreview(Draft.Selected));
    Label(410,929,TEXT("拖动光心或轴柄调整安装，拖空白旋转模型，滚轮缩放，按住 Shift 暂停吸附"),17,Dim,false,0,916);
}

void FFarmRigPainter::Tile(R B,int32 Index)
{
    const FString Id=Draft.Id(Index);
    const auto Info=UI.Host.Tile ? UI.Host.Tile(Id) : FFarmRigTile{};
    const auto* C=UI.Camera(Index);
    const bool Hot=Hit(B,Cmd::Enlarge,Index);
    const bool Current=Index==Draft.Selected;
    const bool Small=B.W<420 || B.H<240;
    const float Title=Small?33.f:43.f, Caption=Small?26.f:36.f;
    Box(B,Hot ? Ink(0x3A4652) : Ink(0x20272F));
    Box({B.X,B.Y,B.W,3},Current?Berry:Hot?Sky:Hair);
    const R Screen={B.X+4,B.Y+Title,B.W-8,B.H-Title-Caption};
    Box(Screen,Ink(0x0B0F13));
    if (Info.Image)
    {
        const FVector2f Size(Info.Image->GetImageSize());
        if (Size.X>0 && Size.Y>0)
        {
            const float Sizing=FMath::Min(Screen.W/Size.X,Screen.H/Size.Y);
            const FVector2f Actual=Size*Sizing;
            Box({Screen.X+(Screen.W-Actual.X)*.5f,Screen.Y+(Screen.H-Actual.Y)*.5f,Actual.X,Actual.Y},
                FLinearColor::White,Info.Image);
        }
    }
    else Label(B.X+B.W*.5f,B.Y+B.H*.5f,TEXT("等待镜头画面"),18,Dim,false,.5f,B.W-24);
    Label(B.X+14,B.Y+Title*.5f,Id,Small?16:20,White,true,0,B.W-114);
    const float W=Small?64.f:85.f;
    Button({B.X+B.W-W-7,B.Y+6,W,Title-10},TEXT("抓拍"),Cmd::Snapshot,Index,false,Info.Image!=nullptr);
    const auto Size=C ? C->Size : FIntPoint::ZeroValue;
    const FString CaptionText=FString::Printf(TEXT("%d × %d     %.3f s     %.1f FPS"),Size.X,Size.Y,
        Info.SourceSeconds,Info.FPS);
    const float Span=Info.Status.IsEmpty() ? B.W-24 : (B.W-24)*.65f;
    Label(B.X+13,B.Y+B.H-Caption*.5f,CaptionText,Small?15:17,Text,false,0,Span);
    if (!Info.Status.IsEmpty())
        Label(B.X+B.W-13,B.Y+B.H-Caption*.5f,Info.Status,16,Gold,false,1,B.W-45-Span);
}

void FFarmRigPainter::Grid()
{
    const TArray<int32>& Feeds=UI.Streams;
    const int32 Count=FMath::Min(UI.StreamLimit(),Feeds.Num()-UI.FirstStream);
    if (!Count)
    {
        Label(870,555,TEXT("没有本地预览订阅"),22,Text,true,.5f);
        return;
    }
    if (UI.View==View::Solo)
    {
        Tile({44,181,1832,766},Draft.Selected);
        return;
    }
    const bool Overlay=UI.View==View::Overlay, Side=UI.View==View::Pair;
    if (Feeds.Num()>UI.StreamLimit())
    {
        const float X=Side || Overlay ? 850 : 1032;
        Button({X,116,48,44},TEXT("<"),Cmd::StreamScroll,-1);
        Button({X+55,116,48,44},TEXT(">"),Cmd::StreamScroll,1);
    }
    R B=Overlay?R{44,617,1832,336}:Side?R{44,181,1832,766}:R{404,185,934,734};
    const int32 Columns=Overlay || Side ? FMath::Min(4,Count) : FMath::CeilToInt(FMath::Sqrt(float(Count)));
    const int32 Rows=FMath::DivideAndRoundUp(Count,Columns);
    const float W=(B.W-10*(Columns-1))/Columns;
    const float H=(B.H-10*(Rows-1))/Rows;
    for (int32 I=0;I<Count;++I)
    {
        int32 Row=I/Columns, Col=I%Columns;
        if (Count==3 && !Overlay && !Side)
        {
            Row=I?1:0;
            Col=I?I-1:0;
        }
        const float Width=Count==3 && !Overlay && !Side && !I ? B.W : W;
        Tile({B.X+Col*(W+10),B.Y+Row*(H+10),Width,H},Feeds[UI.FirstStream+I]);
    }
    if (UI.View==View::Grid)
        Label(406,936,TEXT("单击任意画面放大，标注只在界面显示"),16,Dim);
}

void FFarmRigPainter::Footer()
{
    Box({Full.X,976,Full.W,Full.H-976+Full.Y},Ink(0x151C23,.96f));
    Box({44,976,1832,1},Hair);
    FString Message=TEXT("Tab 切换控件     Enter 选择     Ctrl + S 另存为     Ctrl + Z 撤销     Esc 返回");
    FLinearColor Color=Text;
    if (FPlatformTime::Seconds()<UI.MessageUntil)
    {
        Message=UI.Status;
        Color=UI.bMessageError ? Gold : Mint;
    }
    else if (!UI.Validation.IsEmpty())
    {
        Message=UI.Validation;
        Color=Gold;
    }
    Label(44,1025,Message,19,Color,false,0,1380);
    Label(1875,1025,UI.IsPreviewing()?TEXT("本地预览  /  P 返回装配"):TEXT("装配副本  /  P 切换预览"),18,Dim,true,1);
    if (UI.Drag==Cmd::Add && UI.bMoved && UI.Models.IsValidIndex(UI.DragId))
    {
        const auto P=UI.LastPoint;
        Box({P.X+14,P.Y+12,200,48},Berry);
        Label(P.X+28,P.Y+35,UI.Models[UI.DragId],19,White,true,0,174);
    }
}


void FFarmRigPainter::Prompt()
{
    UI.Zones.Reset();
    Box(Full,Ink(0x05090D,.77f));
    const bool Import=UI.Prompt==Dialog::Import || UI.Prompt==Dialog::Lens;
    const bool TextInput=Import || UI.Prompt==Dialog::Value || UI.Prompt==Dialog::Save;
    const bool Mount=UI.Prompt==Dialog::Mount;
    const bool HasList=Import || Mount;
    const float Height=HasList?644:407, Top=(1080-Height)*.5f;
    const float Left=558,Right=1362;
    Box({Left,Top,804,Height},Panel);
    Box({Left,Top,804,4},Berry);
    FString Title,Hint,Second,OK=TEXT("确定");
    switch (UI.Prompt)
    {
    case Dialog::Value:
        Title=UI.Editing.Label;
        Hint=UI.Editing.Step>0 ?
            FString::Printf(TEXT("范围  %.8g 至 %.8g  %s"),UI.Editing.Min,UI.Editing.Max,*UI.Editing.Unit) :
            UI.Editing.Key==TEXT("outputs.path") ? TEXT("相对路径支持 {camera_id}，不得指向上级目录") :
            TEXT("使用英文字母、数字、下划线或短横线");
        break;
    case Dialog::Save:
        Title=TEXT("另存装配方案");
        Hint=TEXT("输入文件名，另存 JSON 副本。要在下次启动时自动加载，请应用装配。");
        Second=FPaths::ConvertRelativePathToFull(UI.Host.UserFolder);
        OK=TEXT("保存副本");
        break;
    case Dialog::Import:
        Title=TEXT("导入装配方案");
        Hint=TEXT("选择已保存的方案，或粘贴 camera_rig.json 的完整本地路径");
        OK=TEXT("读取副本");
        break;
    case Dialog::Lens:
        Title=UI.Page==Data::Algorithm ? TEXT("导入算法标定") : TEXT("导入物理标定");
        Hint=TEXT("使用原生尺寸、3 × 3 内参 K 和五项畸变 D 的 JSON 文件");
        OK=TEXT("读取标定");
        break;
    case Dialog::Apply:
        Title=TEXT("应用这份装配方案？");
        Hint=UI.Host.bInScene ?
            FString::Printf(TEXT("重建 %d 路本地预览镜头并保存装配。下次打开此机型时自动加载。"),UI.Streams.Num()) :
            FString::Printf(TEXT("保存当前装配，已选 %d 路本地预览。下次打开此机型时自动加载。"),UI.Streams.Num());
        Second=TEXT("当前飞行记录保持不变。科研采集、媒体路由与标定变更须在新仿真会话中生效。");
        OK=TEXT("应用并保存");
        break;
    case Dialog::Delete:
        Title=TEXT("删除相机  ")+Draft.Id(Draft.Selected)+TEXT("？");
        Hint=TEXT("只从装配副本移除。所用型号、支架和已有文件均保留。");
        Second=TEXT("应用前可用 Ctrl + Z 撤销。");
        OK=TEXT("删除");
        break;
    case Dialog::Exit:
        Title=TEXT("放弃尚未应用的更改？");
        Hint=TEXT("已另存的 JSON 文件会保留，当前飞行与已应用装配保持不变。");
        OK=TEXT("放弃并返回");
        break;
    case Dialog::Focal:
        Title=TEXT("按传感器尺寸重算焦距？");
        Hint=TEXT("将覆盖此台物理标定中的 fx 和 fy，保留主点与畸变。");
        Second=TEXT("未填写传感器高度时使用方形像素。算法标定中的独立覆盖值不变。");
        OK=TEXT("重算内参");
        break;
    case Dialog::Mount:
        Title=TEXT("新增支架并挂接此相机");
        Hint=TEXT("选择父级后，可以调整支架位置、关节参数与镜头偏移。");
        break;
    default: return;
    }
    Label(Left+38,Top+55,Title,30,White,true,0,730);
    Label(Left+38,Top+112,Hint,19,Text,false,0,728);
    if (TextInput)
    {
        const R Field{Left+38,Top+148,728,62};
        Box(Field,Shade);
        Box({Field.X,Field.Y+Field.H-2,Field.W,2},Mint);
        Out.PushClip(FSlateClippingZone(Place(Field)));
        FSlateFontInfo Font(UI.Fonts,16.5f,TEXT("Regular"));
        const float Before=Measure->Measure(UI.Input.Left(UI.Caret),Font).X;
        const float Start=Field.X+13-FMath::Max(0.f,Before-Field.W+28);
        if (UI.bReplace && !UI.Input.IsEmpty())
            Box({Start,Field.Y+10,Measure->Measure(UI.Input,Font).X,39},Ink(0x354E65));
        Label(Start,Field.Y+29,UI.Input,22,White);
        Box({Start+Before,Field.Y+13,2,34},Mint);
        Out.PopClip();
    }
    if (UI.Prompt==Dialog::Save)
    {
        // Keep the destination folder visible, including a long per-run path.
        const FSlateFontInfo Font(UI.Fonts,13.5f,TEXT("Regular"));
        int32 Split=0;
        if (Measure->Measure(Second,Font).X>720)
        {
            const int32 Mid=Second.Len()/2;
            for (int32 I=1; I<Second.Len(); ++I)
                if (Second[I-1]==TEXT('/') && (!Split || FMath::Abs(I-Mid)<FMath::Abs(Split-Mid)))
                    Split=I;
        }
        if (Split) Label(Left+38,Top+237,Second.Left(Split),18,Text,false,0,728);
        const FString Tail=Second.Mid(Split);
        const bool RightAlign=Measure->Measure(Tail,Font).X>728;
        Label(RightAlign?Right-38:Left+38,Top+(Split?266:244),Tail,18,Text,false,RightAlign?1:0,728);
    }
    else if (!Second.IsEmpty()) Label(Left+38,Top+169,Second,18,Text,false,0,732);
    if (HasList)
    {
        const float Start=Top+(Mount?155:230);
        Label(Left+38,Start+18,Mount?TEXT("安装位置"):TEXT("个人目录"),19,White,true);
        if (UI.Files.Num()>S::FileRows)
        {
            Button({Right-132,Start,43,34},TEXT("<"),Cmd::FileScroll,-1);
            Button({Right-82,Start,43,34},TEXT(">"),Cmd::FileScroll,1);
        }
        if (UI.Files.IsEmpty()) Label(Left+38,Start+79,TEXT("未找到个人方案，可粘贴文件路径后按 Enter。"),18,Dim);
        for (int32 I=UI.FirstFile;I<FMath::Min(UI.Files.Num(),UI.FirstFile+S::FileRows);++I)
        {
            const FString& Name=UI.Files[I];
            const FString Display=Mount && Name==TEXT("body") ? TEXT("机体   /   body") :
                Mount && Name==TEXT("world") ? TEXT("场景固定点   /   world") : Name;
            Button({Left+38,Start+47+(I-UI.FirstFile)*46.f,728,40},Display,
                   Mount?Cmd::ChooseMount:Cmd::OpenFile,I);
        }
    }
    if (!UI.PromptError.IsEmpty()) Label(Left+38,Top+Height-103,UI.PromptError,18,Gold,false,0,730);
    const float Y=Top+Height-76;
    Button({Left+38,Y,171,49},TEXT("取消   Esc"),Cmd::Cancel);
    if (!Mount) Button({Right-287,Y,249,49},OK,Cmd::Confirm,0,true);
}
