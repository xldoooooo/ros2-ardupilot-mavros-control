#pragma once
#include "CoreMinimal.h"

class AFarmMode;
class UProceduralMeshComponent;
struct FFarmFrame;

class FLabRoom
{
public:
    bool Build(AFarmMode& Owner, TArray<FFarmFrame>& Route, int32 Hidden);
    void Apply(int32 Hidden);
    bool Visible(int32 Index) const;

private:
    TWeakObjectPtr<class UMaterialInstanceDynamic> Mats;
    TWeakObjectPtr<UProceduralMeshComponent> Parts[12];
};