// A transient, independently lit preview of the six real aircraft parts.
// No preview actor or capture remains registered once the page closes.
#pragma once

#include "CoreMinimal.h"
#include "Styling/SlateBrush.h"

class AActor;
class USceneCaptureComponent2D;

class FFarmTurntable
{
public:
    bool Open(UWorld& World, const FString& Folder);
    void Close();
    void Update(float Delta);
    void Rotate(float DX, float DY);
    void Zoom(float Ticks);
    void Reset();
    const FSlateBrush* Image() const { return Stand.IsValid() ? &Brush : nullptr; }

    float Azimuth = 0, Elevation = 0, Distance = 0;
    bool bAuto = false;

private:
    static bool LoadModel(AActor& Stand, const FString& Folder, const FVector& Center);
    TWeakObjectPtr<AActor> Stand;
    USceneCaptureComponent2D* Capture = nullptr;
    FSlateBrush Brush;
    int32 Dirty = 0;
};
