// Slate assembly workbench. The host owns the world, capture targets and
// flight snapshot. Only an explicitly applied, detached rig crosses that boundary.
#pragma once

#include "FarmRigEdit.h"
#include "Widgets/SLeafWidget.h"

class FFarmTurntable;
struct FCompositeFont;

struct FFarmRigTile
{
    const FSlateBrush* Image = nullptr;
    double SourceSeconds = 0;
    double FPS = 0;
    FString Status;
};

struct FFarmRigEditorArgs
{
    FString Aircraft, PresetFolder, UserFolder;
    FFarmTurntable* Stand = nullptr;
    bool bInScene = false;
    TMap<FString,FTransform> Anchors;
    TFunction<void()> Close, EnterScene;
    TFunction<bool(const TSharedPtr<FJsonObject>& Root, FString& Error)> Apply;
    TFunction<void(bool)> Preview;
    TFunction<FFarmRigTile(const FString& Id)> Tile;
    TFunction<bool(const FString& Id, FString& Message)> Snapshot;
};

class SFarmRigEditor : public SLeafWidget
{
public:
    SLATE_BEGIN_ARGS(SFarmRigEditor) {}
    SLATE_END_ARGS()
    void Construct(const FArguments&, FFarmRigEditorArgs In);
    void Detach();
    bool IsPreviewing() const;
    void ShowPreview();
    static constexpr int32 CheckCount = 26;
    bool CheckStep(int32 Step, FString& Error);

    virtual FVector2D ComputeDesiredSize(float) const override { return FVector2D(1,1); }
    virtual bool SupportsKeyboardFocus() const override { return true; }
    virtual int32 OnPaint(const FPaintArgs&, const FGeometry&, const FSlateRect&,
                          FSlateWindowElementList&, int32, const FWidgetStyle&, bool) const override;
    virtual FReply OnMouseButtonDown(const FGeometry&, const FPointerEvent&) override;
    virtual FReply OnMouseButtonUp(const FGeometry&, const FPointerEvent&) override;
    virtual FReply OnMouseMove(const FGeometry&, const FPointerEvent&) override;
    virtual FReply OnMouseWheel(const FGeometry&, const FPointerEvent&) override;
    virtual void OnMouseCaptureLost(const FCaptureLostEvent&) override;
    virtual FReply OnKeyDown(const FGeometry&, const FKeyEvent&) override;
    virtual FReply OnKeyChar(const FGeometry&, const FCharacterEvent&) override;
    virtual FReply OnDragOver(const FGeometry&, const FDragDropEvent&) override;
    virtual FReply OnDrop(const FGeometry&, const FDragDropEvent&) override;

private:
    friend class FFarmRigPainter;
    friend class FFarmExplore; // Offscreen rig journey uses the same Slate hit regions as the editor.
    enum class EView { Assembly, Grid, Pair, Solo, Overlay };
    enum class ECommand
    {
        None, Close, Undo, Redo, Preset, Reload, Import, Save, Apply, Rename,
        Select, Enable, Copy, Delete, Add, NewMount, Field, Tab, Reset, ImportLens,
        FromFocal, ListScroll, PropertyScroll, LibraryScroll, Orbit, MoveAxis, Origin,
        Rotate, Snap, Focus, View, Snapshot, Enlarge, Confirm, Cancel, OpenFile,
        ChooseMount, FileScroll, ToggleFrustum, StreamScroll, AlgorithmPose
    };
    enum class EPrompt
    {
        None, Value, Save, Import, Lens, Apply, Exit, Delete, Focal, Mount
    };
    struct FZone
    {
        FSlateRect Rect;
        ECommand Cmd;
        int32 Index;
    };
    struct FCamera
    {
        int32 Index = 0;
        FTransform Pose, Parent;
        FIntPoint Size;
        TArray<FVector> Contour;
        FVector Probes[9];
        bool bExternal = false;
    };
    static constexpr int32 ListRows = 5, FieldRows = 11, ProfileRows = 2, FileRows = 5;
    static constexpr float ImageX = 399, ImageY = 240, ImageW = 944, ImageH = ImageW * 990.f / 1680;
    static constexpr float RowHeight = 51.f;
    FFarmRigEditorArgs Host;
    FFarmRigEdit Draft;
    TSharedPtr<FCompositeFont> Fonts;
    TArray<FCamera> Cameras;
    TMap<FString,FTransform> FactoryOffsets;
    TArray<FString> Objects, Files, Models;
    TArray<FFarmRigField> Properties;
    TArray<int32> Streams;
    FFarmRigEdit::EPage Page = FFarmRigEdit::Install;
    EView View = EView::Assembly, PendingView = EView::Assembly;
    EPrompt Prompt = EPrompt::None;
    mutable TArray<FZone> Zones;
    int32 Focused = INDEX_NONE, Pressed = INDEX_NONE;
    int32 First = 0, FirstProperty = 0, FirstProfile = 0, FirstFile = 0, FirstStream = 0;
    bool bRotate = false, bSnap = true, bFrustum = true, bInstalled = false;
    bool bDetached = false, bMessageError = false;
    FString PresetPath, ActivePath, Status, Validation, Proximity, Occlusion;
    bool bContact = false, bBlocked = false;
    double MessageUntil = 0;
    FFarmRigField Editing;
    FString Input, PromptError;
    int32 Caret = 0;
    bool bReplace = false;
    ECommand Drag = ECommand::None;
    int32 DragId = 0;
    FVector2f StartPoint = FVector2f::ZeroVector, LastPoint = FVector2f::ZeroVector;
    FTransform Original = FTransform::Identity;
    bool bMoved = false;
    FString CheckFile, CheckRightId;
    TMap<FString,FTransform> CheckPoses;
    int32 CheckBaseline = 0;

    int32 At(FVector2f Point) const;
    void Dispatch(ECommand Cmd, int32 Index = 0, int32 Direction = 0);
    void Notify(const FString& Text, bool bError = false);
    void Select(int32 Index);
    void Refresh(bool bEdited = false);
    void Resolve();
    void Inspect();
    bool Project(const FVector& P, FVector2f& Screen) const;
    bool Ray(FVector2f Screen, FVector& Eye, FVector& Direction) const;
    const FCamera* Camera(int32 Index) const;
    void DragTo(FVector2f Point, bool bFree);
    void Place(int32 ProfileIndex, FVector2f Point);
    void Adjust(int32 Index, int32 Direction);
    void SetView(EView Target);
    int32 StreamLimit() const { return View == EView::Grid ? 9 : 4; }
    bool Install(bool bPersist, FString& Error);
    void Import(const FString& Path, bool bLens);
    void Ask(EPrompt Kind, FString Initial = FString());
    void Confirm();
    void Cancel();
    void Insert(FString Value);
    bool Click(ECommand Cmd, int32 Index = 0);
};
