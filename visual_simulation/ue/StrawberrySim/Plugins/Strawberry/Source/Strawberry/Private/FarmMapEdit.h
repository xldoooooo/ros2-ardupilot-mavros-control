// Local editing transactions. A drag is one undo step, regardless of frame rate.
#pragma once

#include "FarmMap.h"

enum class EFarmMapChange : uint8
{
    None = 0, Appearance = 1, Imaging = 2, Navigation = 4, Structure = 8, Lighting = 16
};
ENUM_CLASS_FLAGS(EFarmMapChange)

struct FFarmMapDraft
{
    FFarmMap Map;
    FFarmMapRef Pick;
    EFarmMapChange Changes = EFarmMapChange::None;
    bool PendingPhysical = false; // Relative to Map.Root, including across undo/redo.
    bool bLockHeight = false;
    double Snap = .05;

    bool Open(const FString& File, FString& Error);
    void Begin(EFarmMapChange Kind);
    void Commit();
    void CancelDrag();
    bool Undo(bool bRedo = false);
    bool CanUndo() const { return !Past.IsEmpty(); }
    bool CanRedo() const { return !Future.IsEmpty(); }
    bool LightingPending() const
    {
        return EnumHasAnyFlags(Changes, EFarmMapChange::Structure | EFarmMapChange::Lighting);
    }
    void Follow(bool bEnable);
    void CopyCalibration();
    void Resize(int32 Count);
    void Length(double Metres);
    void Reflow(double Width);
    void Crop(const FString& Species, bool bWholeSite);
    void InsertRack(int32 After);
    void RemoveRack(int32 Index);
    void AlignMarkers();
    void RebuildRoute();
    void Place(EFarmMapKind Kind, FVector2D Where);
    bool DragRack(FVector2D Offset, bool bFree);
    void MoveTo(FVector2D Where, int32 Handle = INDEX_NONE);
    void Rotate(double Degrees);
    void Duplicate();
    void Remove();
    void Reanchor(const FString& Name);
    void AppendKnot(int32 Before);
    void MovePlates(FVector Centre);
    void ResizePlate(FVector Size);
    void ResetPlates();
    TArray<FFarmMapDefect>* Defects();
    double Span() const;
    double MeanWidth() const;
    FString Nearest(FVector2D Where) const;
    EFarmMapChange Scope() const;

private:
    struct FStep
    {
        FFarmMap Layout;
        FFarmMapRef Item;
        EFarmMapChange Flags;
        bool PendingPhysical;
    };
    TArray<FStep> Past, Future;
    void Restore(FStep&& Step);
    int32 NewTagId() const;
    FString NewId(EFarmMapKind Kind) const;
    void MarkAisle(const FFarmMapAisle& A);
};
