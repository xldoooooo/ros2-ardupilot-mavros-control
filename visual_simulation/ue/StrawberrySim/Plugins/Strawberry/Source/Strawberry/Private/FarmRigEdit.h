// Editable schema-v1 draft. Never alias a running rig or write to a preset.
#pragma once

#include "CoreMinimal.h"

class FJsonObject;

struct FFarmRigField
{
    FString Key, Label, Value, Unit;
    TArray<FString> Choices;
    double Step = 0, Min = 0, Max = 0;
    bool bInteger = false, bInherited = false, bToggle = false;
};

class FFarmRigEdit
{
public:
    using FObject = TSharedPtr<FJsonObject>;
    enum EPage { Install, Joint, Optics, Exposure, Output, Fault, Algorithm, PageCount };

    bool Load(const FString& Path, const FString& Aircraft, FString& Error, bool bInitial = false);
    bool Save(const FString& Path, bool bReplace, FString& Error) const;
    bool ImportLens(const FString& Path, bool bAlgorithm, FString& Error);
    bool UseFocalLength(FString& Error);
    void SetAlgorithmPose(const FTransform& BodyFromCamera);
    bool LensConflict() const;
    bool Valid(FString& Error) const;
    FObject Snapshot() const;
    FString RigId() const;
    int32 Count() const;
    int32 Find(const FString& Id) const;
    FObject Instance(int32 Index) const;
    FObject Mount(int32 Index) const;
    FObject Profile(int32 Index) const;
    FString Id(int32 Index) const;
    FString Parent(int32 Index) const;
    FString Role(int32 Index) const;
    bool Enabled(int32 Index) const;
    bool HasPreview(int32 Index) const;
    bool IsExternal(int32 Index) const;
    TArray<FString> Profiles() const;

    int32 Selected = 0;
    void Copy(int32 Index);
    void Remove();
    void Toggle(int32 Index);
    void NewMount(const FString& ParentId);
    void NewCamera(const FString& ProfileId, const TOptional<FTransform>& BodyPose = {});
    FTransform Local(bool bMount = false) const;
    void SetLocal(const FTransform& Pose, bool bMount = false);
    void Begin();
    bool Undo(bool bForward);
    bool CanUndo() const { return !Past.IsEmpty(); }
    bool CanRedo() const { return !Future.IsEmpty(); }
    bool Changed() const { return Revision != Applied; }
    void MarkApplied() { Applied = Revision; }
    TArray<FFarmRigField> Fields(EPage Page, const TArray<FString>& SceneIds) const;
    bool Set(const FFarmRigField& Field, const FString& Text, FString& Error);
    void Reset(EPage Page);

private:
    FObject Root, Reference;
    struct FState
    {
        FObject Root, Reference;
        int32 Selected;
        int32 Revision;
    };
    TArray<FState> Past, Future;
    int32 Revision = 0, NextRevision = 0, Applied = 0;
};
