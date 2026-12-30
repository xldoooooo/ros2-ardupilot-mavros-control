// A single native Slate surface. Graphics, hit regions and keyboard focus use
// the same design coordinates, including when Windows changes the display DPI.
#pragma once

#include "FarmExplore.h"
#include "Widgets/SLeafWidget.h"
#include "UObject/StrongObjectPtr.h"

class UTexture2D;
class SFarmMenu : public SLeafWidget
{
public:
    SLATE_BEGIN_ARGS(SFarmMenu) {}
    SLATE_END_ARGS()
    void Construct(const FArguments&, FFarmExplore* Session);
    virtual FVector2D ComputeDesiredSize(float) const override { return FVector2D(1, 1); }
    virtual bool SupportsKeyboardFocus() const override { return true; }
    virtual int32 OnPaint(const FPaintArgs&, const FGeometry&, const FSlateRect&, FSlateWindowElementList&,
                          int32, const FWidgetStyle&, bool) const override;
    virtual FReply OnMouseMove(const FGeometry&, const FPointerEvent&) override;
    virtual FReply OnMouseButtonDown(const FGeometry&, const FPointerEvent&) override;
    virtual FReply OnMouseButtonUp(const FGeometry&, const FPointerEvent&) override;
    virtual void OnMouseCaptureLost(const FCaptureLostEvent&) override;
    virtual FReply OnMouseWheel(const FGeometry&, const FPointerEvent&) override;
    virtual FReply OnKeyDown(const FGeometry&, const FKeyEvent&) override;
    void Refresh();
    bool Activate(EFarmAction Action, int32 Index, int32 Direction = 1);
    void Detach() { ReleaseBackdrop(); App = nullptr; }
    bool UpdateBackdrop(bool Eligible, FIntPoint Size);
    void ReleaseBackdrop();

private:
    friend class FFarmPainter;
    TSharedPtr<struct FFarmMenuBackdrop> Backdrop;
    bool RestoreBackdrop(FSlateWindowElementList& Out, int32& Layer) const;
    void SaveBackdrop(FSlateWindowElementList& Out, int32& Layer) const;
    struct FZone
    {
        FSlateRect Rect;
        EFarmAction Action;
        int32 Index;
    };
    mutable TArray<FZone> Zones;
    TArray<TStrongObjectPtr<UTexture2D>> Photos;
    TMap<FName, FSlateBrush> Brushes;
    TSharedPtr<FCompositeFont> Fonts;
    FFarmExplore* App = nullptr;
    mutable int32 Focused = INDEX_NONE;
    int32 ReturnFocus = INDEX_NONE;
    mutable TArray<float> Emphasis;
    mutable float LastPaint = 0;
    mutable bool bNeedFocus = true;
    int32 Pressed = INDEX_NONE;
    bool bDragging = false;
    FVector2f LastDrag = FVector2f::ZeroVector;
    void Drag(FVector2f Point);
    int32 At(const FGeometry&, const FPointerEvent&) const;
    void Choose(int32 Slot, int32 Direction, bool CheckSide = false, float X = 0);
};
