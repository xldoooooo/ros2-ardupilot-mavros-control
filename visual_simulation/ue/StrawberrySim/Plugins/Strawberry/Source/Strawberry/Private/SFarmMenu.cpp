// Native Slate navigation and pointer handling. Each action has one hit region
// shared by the mouse, keyboard and offscreen acceptance run.
#include "SFarmMenu.h"
#include "Engine/Texture2D.h"
#include "Fonts/CompositeFont.h"
#include "ImageUtils.h"

namespace
{
FVector2f FarmPointer(const FGeometry& Geometry, const FPointerEvent& Event)
{
    const FVector2f Size(Geometry.GetLocalSize());
    const float S = FMath::Max(.01f, FMath::Min(Size.X / 1920.f, Size.Y / 1080.f));
    const FVector2f Local(Geometry.AbsoluteToLocal(Event.GetScreenSpacePosition()));
    return (Local - .5f * Size) / S + FVector2f(960, 540);
}
}

void SFarmMenu::Construct(const FArguments&, FFarmExplore* Session)
{
    App = Session;
    SetCanTick(false);
    ForceVolatile(true);
    SetCursor(EMouseCursor::Default);
    const FString Root = FPaths::ProjectContentDir() / TEXT("Explore");
    Fonts = MakeShared<FCompositeFont>(TEXT("Regular"), Root / TEXT("Regular.otf"),
                                          EFontHinting::Default, EFontLoadingPolicy::LazyLoad);
    Fonts->DefaultTypeface.AppendFont(TEXT("Bold"), Root / TEXT("Bold.otf"),
                                      EFontHinting::Default, EFontLoadingPolicy::LazyLoad);
    auto LoadPhoto = [&](const TCHAR* Name)
    {
        if (UTexture2D* Photo = FImageUtils::ImportFileAsTexture2D(Root / (FString(Name) + TEXT(".jpg"))))
        {
            Photos.Emplace(Photo);
            auto& Brush = Brushes.Add(FName(Name));
            Brush.DrawAs = ESlateBrushDrawType::Image;
            Brush.SetResourceObject(Photo);
            Brush.SetImageSize(FVector2f(Photo->GetSizeX(), Photo->GetSizeY()));
        }
        else UE_LOG(LogTemp, Warning, TEXT("Preview unavailable: %s"), Name);
    };
    for (const TCHAR* Name : {TEXT("inspect"), TEXT("aisle"), TEXT("truss"), TEXT("craft"), TEXT("row"), TEXT("fuyang"), TEXT("jiande"), TEXT("reverse"),
                              TEXT("lab"), TEXT("quad01"), TEXT("quad03"), TEXT("quad04"), TEXT("flight03"), TEXT("flight04")})
        LoadPhoto(Name);
    for (const TCHAR* Name : {TEXT("lab-follow"), TEXT("lab-stroll"), TEXT("lab-orbit")})
        if (FPaths::FileExists(Root / (FString(Name) + TEXT(".jpg")))) LoadPhoto(Name);
}

void SFarmMenu::Refresh()
{
    const int32 Previous = Focused;
    Focused = Pressed = INDEX_NONE;
    if (App->Page == EFarmPage::Details || App->Page == EFarmPage::Quit)
        ReturnFocus = Previous;
    else if (ReturnFocus != INDEX_NONE)
    {
        Focused = ReturnFocus;
        ReturnFocus = INDEX_NONE;
    }
    bDragging = false;
    bNeedFocus = Focused == INDEX_NONE;
    Emphasis.Reset();
    LastPaint = 0;
    Zones.Reset();
    Invalidate(EInvalidateWidgetReason::Paint);
}

int32 SFarmMenu::At(const FGeometry& G, const FPointerEvent& Event) const
{
    const FVector2f Point = FarmPointer(G, Event);
    for (int32 I = Zones.Num() - 1; I >= 0; --I)
        if (Zones[I].Rect.ContainsPoint(Point)) return I;
    return INDEX_NONE;
}

FReply SFarmMenu::OnMouseMove(const FGeometry& G, const FPointerEvent& E)
{
    if (bDragging)
    {
        Drag(FarmPointer(G, E));
        return FReply::Handled();
    }
    if (!E.GetCursorDelta().IsNearlyZero())
    {
        Focused = At(G, E);
        SetCursor(Focused == INDEX_NONE ? EMouseCursor::Default : EMouseCursor::Hand);
    }
    return FReply::Handled();
}

FReply SFarmMenu::OnMouseButtonDown(const FGeometry& G, const FPointerEvent& E)
{
    if (E.GetEffectingButton() == EKeys::LeftMouseButton)
    {
        Pressed = Focused = At(G, E);
        if (Zones.IsValidIndex(Pressed))
        {
            LastDrag = FarmPointer(G, E);
            const auto& Target = Zones[Pressed];
            const float Offset = LastDrag.X - Target.Rect.Left;
            if (Target.Action == EFarmAction::Spin ||
                (Target.Action == EFarmAction::Circuit && Offset >= 96 && Offset <= 244))
            {
                bDragging = true;
                Drag(LastDrag);
                return FReply::Handled().SetUserFocus(AsShared()).CaptureMouse(AsShared());
            }
        }
    }
    return FReply::Handled().SetUserFocus(AsShared());
}

void SFarmMenu::Drag(FVector2f Point)
{
    if (!App || !Zones.IsValidIndex(Pressed)) return;
    const auto& Target = Zones[Pressed];
    if (Target.Action == EFarmAction::Spin)
        // The turntable orbits the camera. Move the visible side of the
        // aircraft with the horizontal drag, not with the camera.
        App->Model.Rotate(LastDrag.X - Point.X, Point.Y - LastDrag.Y);
    else if (Target.Action == EFarmAction::Circuit)
        App->SetLevel(Target.Index, FMath::RoundToFloat((Point.X - Target.Rect.Left - 115) * 100 / 113) / 100);
    LastDrag = Point;
}

void SFarmMenu::OnMouseCaptureLost(const FCaptureLostEvent&)
{
    bDragging = false;
    Pressed = INDEX_NONE;
}

FReply SFarmMenu::OnMouseButtonUp(const FGeometry& G, const FPointerEvent& E)
{
    if (bDragging)
    {
        Drag(FarmPointer(G, E));
        bDragging = false;
        Pressed = INDEX_NONE;
        return FReply::Handled().ReleaseMouseCapture();
    }
    if (E.GetEffectingButton() == EKeys::RightMouseButton && App) App->Back();
    if (E.GetEffectingButton() == EKeys::LeftMouseButton && Pressed != INDEX_NONE && At(G, E) == Pressed)
        Choose(Pressed, 1, true, FarmPointer(G, E).X);
    Pressed = INDEX_NONE;
    return FReply::Handled();
}

FReply SFarmMenu::OnMouseWheel(const FGeometry& G, const FPointerEvent& E)
{
    const int32 Slot = At(G, E);
    if (App && Zones.IsValidIndex(Slot) && Zones[Slot].Action == EFarmAction::Spin)
        App->Model.Zoom(E.GetWheelDelta());
    if (Zones.IsValidIndex(Slot) && (Zones[Slot].Action == EFarmAction::Setting || Zones[Slot].Action == EFarmAction::Circuit))
        Choose(Slot, E.GetWheelDelta() > 0 ? 1 : -1);
    return FReply::Handled();
}

void SFarmMenu::Choose(int32 Slot, int32 Direction, bool CheckSide, float X)
{
    if (!App || !Zones.IsValidIndex(Slot)) return;
    const FZone Zone = Zones[Slot];
    if (CheckSide && (Zone.Action == EFarmAction::Setting || Zone.Action == EFarmAction::Circuit))
        Direction = X < Zone.Rect.Right - (Zone.Action == EFarmAction::Setting ? 208 : 134) ? -1 : 1;
    App->Act(Zone.Action, Zone.Index, Direction);
}

bool SFarmMenu::Activate(EFarmAction Action, int32 Index, int32 Direction)
{
    for (int32 I = 0; I < Zones.Num(); ++I)
        if (Zones[I].Action == Action && Zones[I].Index == Index)
        {
            // The acceptance run goes through DPI conversion, hit testing, press
            // and release. Never send synthetic clicks to another desktop window.
            const auto& G = GetCachedGeometry();
            const FVector2f Size(G.GetLocalSize());
            const float S = FMath::Min(Size.X/1920.f, Size.Y/1080.f);
            FVector2f Center(Zones[I].Rect.GetCenter());
            if (Action == EFarmAction::Circuit || Action == EFarmAction::Setting)
                Center.X = Zones[I].Rect.Right - (Direction > 0 ? 32.f : Action == EFarmAction::Setting ? 330.f : 148.f);
            if (Action == EFarmAction::Continue && App->Page == EFarmPage::Home) Center.Y = 885;
            const auto Pos = G.LocalToAbsolute(Size * .5f + S * (Center - FVector2f(960,540)));
            const TSet<FKey> Buttons = {EKeys::LeftMouseButton};
            const FPointerEvent E(0, Pos, Pos, Buttons, EKeys::LeftMouseButton, 0, FModifierKeysState());
            if (At(G,E) != I) return false;
            OnMouseButtonDown(G,E);
            OnMouseButtonUp(G,E);
            return true;
        }
    return false;
}

FReply SFarmMenu::OnKeyDown(const FGeometry&, const FKeyEvent& Event)
{
    const FKey Key = Event.GetKey();
    if (!App) return FReply::Unhandled();
    if (Key == EKeys::Escape || Key == EKeys::BackSpace)
    {
        if (!Event.IsRepeat()) App->Back();
    }
    else if (App->Page == EFarmPage::Inspect && (Key == EKeys::Left || Key == EKeys::Right ||
             Key == EKeys::Up || Key == EKeys::Down))
    {
        App->Model.Rotate(Key == EKeys::Left ? -25 : Key == EKeys::Right ? 25 : 0,
                          Key == EKeys::Up ? 20 : Key == EKeys::Down ? -20 : 0);
    }
    else if (Key == EKeys::SpaceBar && App->Page == EFarmPage::Pause)
    {
        if (!Event.IsRepeat()) App->Act(EFarmAction::Pause);
    }
    else if (Key == EKeys::Enter || Key == EKeys::SpaceBar)
    {
        if (!Event.IsRepeat()) Choose(Focused, 1);
    }
    else if (!Zones.IsEmpty())
    {
        const bool Left = Key == EKeys::Left;
        const bool Right = Key == EKeys::Right;
        const bool Up = Key == EKeys::Up;
        const bool Down = Key == EKeys::Down;
        if (!Zones.IsValidIndex(Focused)) Focused = 0;
        else if (Key == EKeys::Tab)
            Focused = (Focused + Zones.Num() + (Event.IsShiftDown() ? -1 : 1)) % Zones.Num();
        else if (Left || Right || Up || Down)
        {
            const FZone From = Zones[Focused];
            if ((Right || Left) && (From.Action == EFarmAction::Circuit || From.Action == EFarmAction::Setting))
                Choose(Focused, Left ? -1 : 1);
            else
            {
                float Best = MAX_flt;
                for (int32 I = 0; I < Zones.Num(); ++I)
                {
                    const auto D = Zones[I].Rect.GetCenter() - From.Rect.GetCenter();
                    const float Along = Left ? -D.X : Right ? D.X : Up ? -D.Y : D.Y;
                    const float Across = FMath::Abs((Left || Right) ? D.Y : D.X);
                    const float Score = Along + 2.5f * Across;
                    if (Along > 1 && Score < Best)
                    {
                        Focused = I;
                        Best = Score;
                    }
                }
            }
        }
        else return FReply::Unhandled();
    }
    return FReply::Handled();
}
