// Native scene editor. Separate from render settings and the running world.
#pragma once

#include "FarmMapEdit.h"
#include "Widgets/SCompoundWidget.h"

class SEditableTextBox;
class FFarmMapPainter;
struct FSlateDynamicImageBrush;

class SFarmMapEditor : public SCompoundWidget
{
    enum class Group : uint8 { Factory, Blank, Replay, Example };
    struct FPreset
    {
        Group Section;
        const TCHAR* File;
        const TCHAR* Title;
        const TCHAR* Caption;
    };
    // The shipped L1 documents are the source of the ID, revision and
    // navigation data. The catalogue contains no independent layout values.
    inline static constexpr FPreset Presets[] = {
        {Group::Factory, TEXT("fuyang.json"), TEXT("富阳 · 全厂"), TEXT("五廊草莓种植架")},
        {Group::Factory, TEXT("jiande.json"), TEXT("建德 · 全厂"), TEXT("五廊草莓种植架")},
        {Group::Blank, TEXT("fuyang.json"), TEXT("新建 · 富阳"), TEXT("单廊空白布设")},
        {Group::Blank, TEXT("jiande.json"), TEXT("新建 · 建德"), TEXT("单廊空白布设")},
        {Group::Replay, TEXT("three-clean.json"), TEXT("三廊 · 巡检回放"), TEXT("清洁标记   /   SITL 闭环记录")},
        {Group::Replay, TEXT("three-occluded.json"), TEXT("三廊 · 遮挡对照"), TEXT("局部遮挡   /   同姿态配对短记录")},
        {Group::Example, TEXT("two.json"), TEXT("两廊 · 换廊"), TEXT("查看相邻通道和共用架排")},
        {Group::Example, TEXT("lettuce.json"), TEXT("绿叶生菜"), TEXT("叶菜种植示例")},
        {Group::Example, TEXT("tomato.json"), TEXT("番茄幼苗"), TEXT("幼苗种植示例")}
    };
    static constexpr int32 PresetCount = UE_ARRAY_COUNT(Presets);
    static constexpr int32 BaseChecks = 45;
public:
    SLATE_BEGIN_ARGS(SFarmMapEditor) {}
    SLATE_END_ARGS()
    void Construct(const FArguments&, const FString& TemplateDir, const FString& UserDir, const FString& InitialFile);
    virtual bool SupportsKeyboardFocus() const override { return true; }
    virtual int32 OnPaint(const FPaintArgs&, const FGeometry&, const FSlateRect&, FSlateWindowElementList&,
                          int32, const FWidgetStyle&, bool) const override;
    virtual FReply OnMouseButtonDown(const FGeometry&, const FPointerEvent&) override;
    virtual FReply OnMouseButtonUp(const FGeometry&, const FPointerEvent&) override;
    virtual FReply OnMouseMove(const FGeometry&, const FPointerEvent&) override;
    virtual FReply OnMouseWheel(const FGeometry&, const FPointerEvent&) override;
    virtual FReply OnKeyDown(const FGeometry&, const FKeyEvent&) override;
    virtual void OnMouseCaptureLost(const FCaptureLostEvent&) override;

    // Poll from the owner. An empty result means the user cancelled.
    bool ConsumeResult(FString& AppliedPath);
    static constexpr int32 CheckSteps = BaseChecks + 1 + 5 * PresetCount;
    bool CheckStep(int32 Step, const FString& Output);
    static constexpr int32 RasterCheckSteps = 56;
    bool CheckRasterStep(int32 Step, const FString& Output);

private:
    friend class FFarmMapPainter;
    enum class Panel : uint8 { Layout, Crop, Environment, Inspection, Object, Defects, Checks };
    enum class Command : uint8
    {
        New, Load, Save, Export, Undo, Redo, Cancel, Apply, Tab, Field, Minus, Plus,
        Page, Place, SelectKind, Previous, Next, Fit, Zoom, ToggleRoute, Snap,
        Copy, Remove, Rotate, Issue, Template, OpenFile, Path, Accept, Dismiss, LibraryPage
    };
    enum class Dialog : uint8 { None, Templates, Library, Value, Save, Export, Path, Cancel, Apply, Delete, Replace };
    struct FHit
    {
        FSlateRect Bounds;
        Command Action;
        int32 Index = 0;
    };
    struct FProperty
    {
        FString Title, Text, Unit;
        double Value = 0, Min = 0, Max = 0, Step = 0;
        EFarmMapChange Change = EFarmMapChange::None;
        TFunction<void(double)> Set;
        bool IsNumber() const { return Step > 0 && Text.IsEmpty(); }
    };

    FFarmMapDraft Draft;
    struct FFixture
    {
        FVector Centre;
        double Width;
    };
    struct FLampLine
    {
        FVector2D Start, End;
        bool Ceiling;
    };
    TMap<FString,TArray<FFixture>> LampFixtures;
    TArray<FLampLine> LampLines;
    TArray<double> LampHeights;
    FString LampInfo;
    int32 LampCircuits = 0;
    void ReadLamps(const FString& SceneFile);
    void UpdateLamps();
    struct FPrintPreview
    {
        int32 Id = INDEX_NONE;
        TArray<FFarmMapDefect> Defects;
        TSharedPtr<FSlateDynamicImageBrush> Image;
        bool bUsed = false;
    };
    TArray<uint8> TagCells;
    mutable TMap<int32, FPrintPreview> TagPreviews;
    struct FTapePatch
    {
        TArray<FVector2D> Corners;
        TSharedPtr<FSlateDynamicImageBrush> Image;
    };
    struct FTapePreview
    {
        TArray<FVector2D> Path;
        TArray<FFarmMapDefect> Defects;
        FBox2D Coverage{ForceInit};
        double Width = 0;
        FColor Colour = FColor::Black;
        int32 Texels = 0;
        TArray<FTapePatch> Patches;
        bool bUsed = false, bReady = false;
    };
    mutable TMap<int32, FTapePreview> TapePreviews;
    TSharedPtr<FCompositeFont> Fonts;
    TSharedPtr<SEditableTextBox> Entry;
    FString Templates, Folder, CurrentFile, Result, CustomId, NextFile;
    bool Available[PresetCount]{};
    int32 CurrentPreset = INDEX_NONE, NextPreset = INDEX_NONE;
    TArray<uint8> CheckSource;
    int32 LastRevision = 0;
    bool bDone = false, bDirty = false;
    Panel Page = Panel::Layout;
    Dialog Modal = Dialog::None;
    TArray<FString> Library;
    TArray<FProperty> Fields;
    int32 First = 0, FileFirst = 0, EditIndex = INDEX_NONE, KnotIndex = 0, DefectIndex = 0;
    static constexpr int32 Rows = 11, FilesPerPage = 7;
    mutable TArray<FHit> Zones;
    int32 Focus = INDEX_NONE, Pressed = INDEX_NONE;
    FString Message, DialogError;
    double MessageUntil = 0;
    bool bError = false;
    static constexpr float Left = 46, Right = 1310, Top = 260, Bottom = 882;
    static constexpr float MidX = (Left + Right) / 2, MidY = (Top + Bottom) / 2;
    double Pixels = 30;
    FVector2D Centre = FVector2D::ZeroVector;
    FVector2f Pointer = FVector2f::ZeroVector, Down = FVector2f::ZeroVector;
    FVector2D StartCentre = FVector2D::ZeroVector;
    bool bPan = false, bDrag = false, bDragging = false, bShowRoute = true, bCompare = false;
    int32 Handle = INDEX_NONE;
    EFarmMapKind Tool = EFarmMapKind::None;
    FFarmMapRef Hover;

    bool Load(const FString& File, bool bBlank = false);
    bool OpenFile(const FString& File);
    void OpenPreset(int32 Index, bool Discard = false);
    bool CanWrite(const FString& File) const;
    bool Write(const FString& File, bool bExport, bool bApply = false);
    FString Suggested() const;
    void Show(Dialog Which, const FString& Initial = FString());
    void Accept();
    void Back();
    void Notify(const FString& Label, bool bFailed = false);
    void Select(FFarmMapRef Object, bool bShow = true);
    void Fit();
    void Zoom(double Factor, FVector2f Pivot);
    FVector2D World(FVector2f Point) const;
    FVector2f Screen(FVector2D Point) const;
    FFarmMapRef At(FVector2f Point, int32& OutHandle) const;
    int32 ButtonAt(FVector2f Point) const;
    void Drag(FVector2f Point, bool bFree);
    void CancelDrag();
    void Do(Command Action, int32 Index = 0);
    void BuildFields();
    void SetField(int32 Index, double Value);
    void Changed();
    void Scroll(int32 By);
    void OpenPanel(Panel Which);
    bool Click(Command Action, int32 Index = 0);
    bool CheckPreset(int32 Stage, const FString& Output);
    void Type(const FString& Value);
    FReply EntryKey(const FGeometry&, const FKeyEvent&);
    void TextCommitted(const FText&, ETextCommit::Type);
};
