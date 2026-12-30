#pragma once
#include "CoreMinimal.h"

class AFarmMode;
class UProceduralMeshComponent;
struct FFarmFrame;

class FLabRoom
{
public:
    ~FLabRoom();
    bool Build(AFarmMode& Owner, TArray<FFarmFrame>& Route, int32 Hidden);
    void Apply(int32 Hidden);
    bool Visible(int32 Index) const;

private:
    int32 PreviousHistory = 0;
    TWeakObjectPtr<class UMaterialInstanceDynamic> Mats;
    TWeakObjectPtr<UProceduralMeshComponent> Parts[12];
};