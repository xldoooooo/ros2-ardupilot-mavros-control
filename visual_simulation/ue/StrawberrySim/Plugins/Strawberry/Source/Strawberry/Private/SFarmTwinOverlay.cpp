// Passive Slate overlay for the native observer. Project the current complete
// ENU sample through the displayed lens. Nothing is added to sensor captures.
#include "FarmTwin.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
#include "Fonts/CompositeFont.h"
#include "Rendering/DrawElements.h"
#include "Styling/CoreStyle.h"
#include "Widgets/SLeafWidget.h"

class SFarmTwinOverlay : public SLeafWidget
{
public:
    SLATE_BEGIN_ARGS(SFarmTwinOverlay) {}
    SLATE_END_ARGS()

    void Construct(const FArguments&, const TSharedPtr<FFarmTwin>& InApp)
    {
        App = InApp;
        SetCanTick(false);
        ForceVolatile(true);
        SetVisibility(EVisibility::HitTestInvisible);
        const FString Root = FPaths::ProjectContentDir() / TEXT("Explore");
        Fonts = MakeShared<FCompositeFont>(TEXT("Regular"), Root / TEXT("Regular.otf"),
                                           EFontHinting::Default, EFontLoadingPolicy::LazyLoad);
        Fonts->DefaultTypeface.AppendFont(TEXT("Bold"), Root / TEXT("Bold.otf"),
                                         EFontHinting::Default, EFontLoadingPolicy::LazyLoad);
    }
    virtual FVector2D ComputeDesiredSize(float) const override { return FVector2D(1, 1); }
    virtual int32 OnPaint(const FPaintArgs&, const FGeometry&, const FSlateRect&, FSlateWindowElementList&,
                          int32, const FWidgetStyle&, bool) const override;
private:
    TWeakPtr<FFarmTwin> App;
    TSharedPtr<FCompositeFont> Fonts;
};

void FFarmTwin::AttachOverlay()
{
    Overlay = SNew(SFarmTwinOverlay, Farm.Twin);
    Farm.GetWorld()->GetGameViewport()->AddViewportWidgetContent(Overlay.ToSharedRef(), 20);
}

int32 SFarmTwinOverlay::OnPaint(const FPaintArgs&, const FGeometry& Geo, const FSlateRect&,
    FSlateWindowElementList& Out, int32 Layer, const FWidgetStyle&, bool) const
{
    const auto State = App.Pin();
    if (!State) return Layer;
    const auto& S = State->Sample;
    const auto& F = S.Frame;
    const FVector2f Size(Geo.GetLocalSize());
    const float Scale = FMath::Min(Size.X / 1600.f, Size.Y / 900.f);
    if (Scale <= 0) return Layer;
    const FVector2f Screen = Size / Scale;
    const FVector2f Middle = Screen * .5f;
    const auto* Solid = FCoreStyle::Get().GetBrush(TEXT("WhiteBrush"));
    auto Rect = [&](float X, float Y, float W, float H)
    {
        return Geo.ToPaintGeometry(FVector2f(W,H), FSlateLayoutTransform(Scale, Scale * FVector2f(X,Y)));
    };
    auto Box = [&](float X, float Y, float W, float H, FLinearColor C)
    {
        FSlateDrawElement::MakeBox(Out, Layer, Rect(X,Y,W,H), Solid, ESlateDrawEffect::None, C);
    };
    auto Text = [&](float X, float Y, const FString& Label, float Pt, FLinearColor C, bool Bold = false)
    {
        FSlateFontInfo Font(Fonts, Pt * .75f, Bold ? TEXT("Bold") : TEXT("Regular"));
        FSlateDrawElement::MakeText(Out, Layer, Rect(X,Y,Screen.X,Pt * 2), Label, Font, ESlateDrawEffect::None, C);
    };
    const auto Panel = FLinearColor(.006f,.016f,.028f,.88f), White = FLinearColor(.90f,.95f,1.f);
    const auto Mint = FLinearColor(.10f,1.f,.59f), Blue = FLinearColor(.05f,.64f,1.f);
    const auto Gold = FLinearColor(1.f,.65f,.10f), Coral = FLinearColor(1.f,.16f,.21f);
    const auto Violet = FLinearColor(.73f,.38f,1.f), Pink = FLinearColor(1.f,.30f,.66f);
    const auto Cloud = FLinearColor(.49f,.95f,1.f,.78f);
    const bool Hud = State->bHud && S.Layers.Contains(TEXT("hud"));
    const bool Valid = State->Valid();
    const bool Preview = F.SourceKind == TEXT("edit");
    const FLinearColor Accent = Valid ? Mint : !State->bStale && Preview ? Gold : Coral;

    // Match the observer's horizontal field of view. Clip at the near plane
    // before division, including lines that cross behind a moving camera.
    const double Focus = Middle.X / FMath::Tan(FMath::DegreesToRadians(State->Fov * .5));
    const auto Inverse = State->Look.Quaternion().Inverse();
    auto Local = [&](FVector P) { return Inverse.RotateVector(P - State->Eye); };
    auto Project = [&](FVector P)
    {
        return Middle + FVector2f(float(Focus * P.Y / P.X), float(-Focus * P.Z / P.X));
    };
    // Stacked inspection levels can project to the same point. Keep every
    // marker but draw only readable labels, with the active waypoint first.
    struct FLabel
    {
        FVector2f XY;
        float Width;
        FString Name;
        FLinearColor Color;
    };
    TArray<FLabel, TInlineAllocator<64>> Labels;
    auto Marker = [&](FVector P, FLinearColor C, float Radius, const FString& Name = FString())
    {
        const FVector Camera = Local(P);
        if (Camera.X < 1) return;
        const FVector2f XY = Project(Camera);
        if (XY.X < 0 || XY.X > Screen.X || XY.Y < 0 || XY.Y > Screen.Y) return;
        Box(XY.X - Radius, XY.Y - Radius, Radius * 2, Radius * 2, C);
        if (!Name.IsEmpty() && Hud && XY.Y > (Valid ? 141 : 109) && XY.Y < Screen.Y - 85)
        {
            const float Width = 10 + Name.Len() * 10;
            if (XY.X + Width + 10 > Screen.X) return;
            for (const auto& Other : Labels)
                if (FMath::Abs(XY.Y - Other.XY.Y) < 26 && XY.X < Other.XY.X + Other.Width + 8 &&
                    Other.XY.X < XY.X + Width + 8) return;
            Labels.Add(FLabel{XY, Width, Name, C});
        }
    };
    auto Edge = [&](FVector From, FVector To, FLinearColor C, float Width)
    {
        FVector A = Local(From), B = Local(To);
        if (A.X < 1. && B.X < 1.) return;
        if (A.X < 1.) A = FMath::Lerp(A, B, (1. - A.X) / (B.X - A.X));
        if (B.X < 1.) B = FMath::Lerp(B, A, (1. - B.X) / (A.X - B.X));
        const auto P = Project(A), Q = Project(B);
        if (FMath::Max(P.X, Q.X) < 0 || FMath::Min(P.X, Q.X) > Screen.X ||
            FMath::Max(P.Y, Q.Y) < 0 || FMath::Min(P.Y, Q.Y) > Screen.Y) return;
        FSlateDrawElement::MakeLines(Out, Layer, Rect(0,0,Screen.X,Screen.Y), TArray<FVector2f>{P, Q},
                                     ESlateDrawEffect::None, C, true, Width);
    };
    auto Path = [&](const TArray<FVector>& Points, FLinearColor C, float Width)
    {
        for (int32 I = 1; I < Points.Num(); ++I) Edge(Points[I-1], Points[I], C, Width);
    };
    if (State->Visible())
    {
        if (S.Layers.Contains(TEXT("cloud")))
            for (const auto& Point : S.Cloud) Marker(Point, Cloud, 1.5f);
        if (S.Layers.Contains(TEXT("obstacles")))
        {
            // Time-dependent obstacles cannot be baked into the initial floor plan.
            for (const FBox& Bounds : S.Moving)
                for (int32 I = 0; I < 8; ++I)
                {
                    const FVector Corner((I & 1) ? Bounds.Max.X : Bounds.Min.X,
                                         (I & 2) ? Bounds.Max.Y : Bounds.Min.Y,
                                         (I & 4) ? Bounds.Max.Z : Bounds.Min.Z);
                    for (int32 Axis = 0; Axis < 3; ++Axis)
                    {
                        if (I & (1 << Axis)) continue;
                        FVector End = Corner;
                        End[Axis] = Bounds.Max[Axis];
                        Edge(Corner, End, Coral, 2);
                    }
                }
            for (const auto& Cylinder : S.Obstacles)
            {
                const FVector H(0,0,Cylinder.Height * .5);
                FVector A = Cylinder.Center + FVector(Cylinder.Radius,0,0);
                for (int I = 1; I <= 20; ++I)
                {
                    const double Angle = I * UE_DOUBLE_PI / 10.;
                    const FVector B = Cylinder.Center + Cylinder.Radius * FVector(FMath::Cos(Angle), FMath::Sin(Angle), 0);
                    Edge(A + H, B + H, Coral, 2);
                    Edge(A - H, B - H, Coral, 2);
                    if (I % 5 == 0) Edge(B + H, B - H, Coral, 2);
                    A = B;
                }
            }
        }
        ++Layer;
        if (S.Layers.Contains(TEXT("route"))) Path(S.Route, Blue, 3);
        if (S.Layers.Contains(TEXT("trace"))) Path(S.Trace, Mint, 3);
        if (S.Layers.Contains(TEXT("path"))) Path(S.Path, Violet, 3);
        if (S.Layers.Contains(TEXT("reference")) && !S.Reference.IsEmpty())
        {
            Path(S.Reference, Gold, 2);
            Marker(S.Reference.Last(), Gold, 5, TEXT("REF"));
        }
        ++Layer;
        const int32 Current = S.Progress.X - 1;
        if (S.Layers.Contains(TEXT("route")) && S.Route.IsValidIndex(Current))
            Marker(S.Route[Current], Gold, 6, FString::FromInt(Current+1));
        if (S.Layers.Contains(TEXT("tags")))
            for (const auto& P : S.Tags)
                Marker(FVector(P.X,P.Y,P.Z), Gold, 5, FString::Printf(TEXT("T%d"), int32(P.W)));
        if (S.Layers.Contains(TEXT("route")))
            for (int32 I = 0; I < S.Route.Num(); ++I)
                if (I != Current) Marker(S.Route[I], Blue, 4, FString::FromInt(I+1));
        if (S.Layers.Contains(TEXT("targets")))
            for (int32 I = 0; I < S.Targets.Num(); ++I)
                Marker(S.Targets[I], Pink, 4, FString::Printf(TEXT("P%d"), I+1));
        if (State->View == TEXT("top"))
        {
            const FVector Forward = F.Rotation.GetAxisX().GetSafeNormal2D();
            const FVector Right(-Forward.Y, Forward.X, 0.);
            Edge(F.Position + Forward * 48., F.Position - Forward * 22. + Right * 24., White, 3);
            Edge(F.Position + Forward * 48., F.Position - Forward * 22. - Right * 24., White, 3);
        }
        ++Layer;
        for (const auto& Label : Labels)
        {
            Box(Label.XY.X + 7, Label.XY.Y - 12, Label.Width, 23, Panel);
            Text(Label.XY.X + 12, Label.XY.Y - 12, Label.Name, 15, Label.Color, true);
        }
    }

    // Source, relative alignment and invalid-state warnings cannot be hidden.
    ++Layer;
    const TCHAR* Kind = Preview ? TEXT("预览") : F.SourceKind == TEXT("hardware") ? TEXT("实机估计") :
        F.SourceKind == TEXT("sitl") ? TEXT("SITL") : F.SourceKind == TEXT("replay") ? TEXT("离线回放") : TEXT("未连接");
    FString Status = S.Status;
    if (!State->Error.IsEmpty()) Status = TEXT("观察错误  ") + State->Error;
    else if (State->bStale) Status = State->Received ? TEXT("状态停更 · 已失联") : TEXT("未连接 · 等待首帧");
    else if (!Preview && !Valid) Status = TEXT("定位无效 · ") + Status;
    const FString Place = State->IsSketch() ? TEXT("简化场景") : State->SiteName() == TEXT("jiande") ? TEXT("建德") : TEXT("富阳");
    const float PanelWidth = FMath::Max(Hud && Valid ? 930.f : 375.f, 48.f + 19.f * FMath::Min(56, Status.Len()));
    Box(24,24,PanelWidth,Hud && Valid ? 102 : 70,Panel);
    Box(24,24,5,Hud && Valid ? 102 : 70,Accent);
    ++Layer;
    FString Flight = Valid ? S.Mode : FString();
    if (Hud && Valid && !S.Autopilot.IsEmpty() && S.Autopilot != S.Mode) Flight += TEXT("   ") + S.Autopilot;
    if (Hud && Valid && S.Armed.IsSet()) Flight += S.Armed.GetValue() ? TEXT("   已解锁") : TEXT("   未解锁");
    Text(45,30,FString::Printf(TEXT("%s   /   %s   /   %s     %s"), Kind, *Place,
        S.Aircraft.IsEmpty() ? TEXT("机型未知") : *S.Aircraft, *Flight),21,White,true);
    Text(45,59,Status.Left(56),19,Accent);
    if (Hud && Valid)
    {
        const FString Speed = S.Velocity.IsSet() ? FString::Printf(TEXT("%.2f m/s"), S.Velocity.GetValue().Size()) : TEXT("--");
        const double Elapsed = F.SourceKind == TEXT("replay") ? 0. :
            FMath::Max(0., State->Delay) + FMath::Max(0., FPlatformTime::Seconds() - State->LastArrival);
        const FString Age = S.Age >= 0 ? FString::Printf(TEXT("%.0f ms"), 1000. * (S.Age + Elapsed)) : TEXT("--");
        Text(45,89,FString::Printf(TEXT("ENU   %.2f   %.2f   %.2f m      航向 %.1f°      速度 %s      航点 %d / %d      状态年龄 %s"),
            F.Position.X * .01, -F.Position.Y * .01, F.Position.Z * .01, -F.Rotation.Rotator().Yaw,
            *Speed, S.Progress.X, S.Progress.Y, *Age),18,White);
    }
    if (Hud)
    {
        const FString& View = State->View;
        const FString Camera = View == TEXT("follow") ? TEXT("跟随") : View == TEXT("top") ? TEXT("全局俯视") :
            View == TEXT("nose") ? TEXT("机头") : View == TEXT("free") ? TEXT("自由漫游") : View.Left(21);
        Box(Screen.X-352,24,328,70,Panel);
        Box(24,Screen.Y-70,Screen.X-48,46,Panel);
        ++Layer;
        Text(Screen.X-334,30,Camera,21,White,true);
        const FString Rate = State->Fps > 0 ? FString::Printf(TEXT("%.1f"), State->Fps) : TEXT("--");
        Text(Screen.X-334,59,FString::Printf(TEXT("视口 %s FPS    F2 切换视角"), *Rate),18,White);
        float X = 42;
        auto Legend = [&](const TCHAR* Key, const TCHAR* Label, FLinearColor C)
        {
            if (!S.Layers.Contains(Key)) return;
            Box(X,Screen.Y-52,10,10,C);
            Text(X+17,Screen.Y-61,Label,18,White);
            X += 104;
        };
        Legend(TEXT("route"), TEXT("航线"), Blue);
        Legend(TEXT("trace"), TEXT("轨迹"), Mint);
        Legend(TEXT("reference"), TEXT("参考"), Gold);
        Legend(TEXT("path"), TEXT("执行路径"), Violet);
        Legend(TEXT("tags"), TEXT("Tag"), Gold);
        Legend(TEXT("targets"), TEXT("巡检点"), Pink);
        Legend(TEXT("obstacles"), TEXT("障碍物"), Coral);
        Legend(TEXT("cloud"), TEXT("点云"), Cloud);
        Text(Screen.X-635,Screen.Y-61,View == TEXT("free")
            ? TEXT("WASD 移动   QE 升降   按住右键转向   Shift 加速   滚轮调速")
            : TEXT("只读观察     F1 显示或隐藏信息     图层在地面站切换"),18,White);
    }
    // Diagnostic only. An external sampler reads these pixels from our own
    // XComposite window to distinguish presented content from render calls.
    if (State->bCounter)
    {
        ++Layer;
        const uint32 Code = 0x300005u | ((uint32(State->RenderCount) & 0xffffu) << 4);
        for (int32 I = 0; I < 24; ++I)
            Box(I * Screen.X / 320, 0, Screen.X / 320, Screen.Y / 180,
                (Code & (1u << I)) ? FLinearColor::White : FLinearColor::Black);
    }
    return Layer;
}
