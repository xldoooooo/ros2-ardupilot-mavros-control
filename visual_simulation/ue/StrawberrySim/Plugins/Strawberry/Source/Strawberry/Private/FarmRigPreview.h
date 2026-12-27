// Local sensors for the assembly editor. This object never owns the flight clock.
#pragma once

#include "CoreMinimal.h"

class AFarmMode;
struct FFarmRigEditorArgs;

class FFarmRigPreview
{
public:
    explicit FFarmRigPreview(AFarmMode& Owner) : Farm(Owner) {}
    FFarmRigPreview(const FFarmRigPreview&) = delete;
    FFarmRigPreview& operator=(const FFarmRigPreview&) = delete;

    // Bind after filling the host fields. A new binding retires all old callbacks.
    void Bind(FFarmRigEditorArgs& Args);
    // The host supplies only connection state. No receiver or control path is shared.
    void SetObserver(bool bLinked, int32 Connections);
    void SetAnchors(const TMap<FString,FTransform>& Anchors);
    // Resolve all the cameras before selecting crops, lights and shadow
    // casters. CaptureScene queues its render immediately, including warmups.
    void Prepare();
    void Capture();
    // Active lens positions in UE world centimetres, valid through this tick.
    const TArray<FVector>& Eyes() const;
    void Close();

private:
    struct FSession;
    AFarmMode& Farm;
    TSharedPtr<FSession> Session;
};
