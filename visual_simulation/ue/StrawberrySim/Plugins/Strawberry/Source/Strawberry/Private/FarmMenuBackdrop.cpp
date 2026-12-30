// Keep the paused room in GPU memory. The saved layer is the Slate blur
// result, before panels, labels, animations or the mouse cursor are drawn.
#include "SFarmMenu.h"
#include "RenderGraphBuilder.h"
#include "RenderGraphUtils.h"
#include "Rendering/DrawElements.h"
#include "RenderingThread.h"

namespace
{
struct FFarmBackdropFrame
{
    TRefCountPtr<IPooledRenderTarget> Image; // Render thread only.
    TAtomic<bool> Ready{false};
};

class FFarmBackdropCopy final : public ICustomSlateElement
{
public:
    FFarmBackdropCopy(TSharedRef<FFarmBackdropFrame> InFrame, bool InSave)
        : Frame(InFrame), bSave(InSave) {}

    void Draw_RenderThread(FRDGBuilder& Graph, const FDrawPassInputs& Inputs) override
    {
        auto* Target = Inputs.OutputTexture;
        if (!Target || Inputs.bOutputIsHDRDisplay || Target->Desc.NumSamples != 1)
        {
            Frame->Ready.Store(false);
            return;
        }
        if (bSave)
        {
            if (Frame->Ready.Load()) return;
            const auto Desc = FRDGTextureDesc::Create2D(Target->Desc.Extent, Target->Desc.Format,
                FClearValueBinding::None, TexCreate_ShaderResource | TexCreate_RenderTargetable);
            auto* Saved = Graph.CreateTexture(Desc, TEXT("Farm.PausedBackdrop"));
            AddCopyTexturePass(Graph, Target, Saved);
            Frame->Image = Graph.ConvertToExternalTexture(Saved);
            Frame->Ready.Store(true);
            return;
        }
        if (!Frame->Image) return;
        auto* Saved = Graph.RegisterExternalTexture(Frame->Image);
        if (Saved->Desc.Extent == Target->Desc.Extent && Saved->Desc.Format == Target->Desc.Format)
            AddCopyTexturePass(Graph, Saved, Target);
        else
            Frame->Ready.Store(false);
    }

private:
    TSharedRef<FFarmBackdropFrame> Frame;
    const bool bSave;
};
}

struct FFarmMenuBackdrop
{
    explicit FFarmMenuBackdrop(FIntPoint InSize) : Size(InSize) {}
    const FIntPoint Size;
    const TSharedRef<FFarmBackdropFrame> Frame = MakeShared<FFarmBackdropFrame>();
    const TSharedRef<FFarmBackdropCopy> Save = MakeShared<FFarmBackdropCopy>(Frame, true);
    const TSharedRef<FFarmBackdropCopy> Restore = MakeShared<FFarmBackdropCopy>(Frame, false);
    bool bReuse = false;
};

void SFarmMenu::ReleaseBackdrop()
{
    if (!Backdrop) return;
    // Slate batches may still have raw pointers to either custom drawer.
    ENQUEUE_RENDER_COMMAND(FarmReleaseBackdrop)(
        [Old = MoveTemp(Backdrop)](FRHICommandListImmediate&) mutable { Old.Reset(); });
}

bool SFarmMenu::UpdateBackdrop(bool Eligible, FIntPoint Size)
{
    if (Backdrop && (!Eligible || Backdrop->Size != Size)) ReleaseBackdrop();
    if (!Eligible || Size.X <= 0 || Size.Y <= 0) return false;
    if (!Backdrop) Backdrop = MakeShared<FFarmMenuBackdrop>(Size);
    // Choose both the 3D render switch and the corresponding Slate draw on
    // the game thread. A late render thread can only delay reuse by one tick.
    Backdrop->bReuse = Backdrop->Frame->Ready.Load();
    return Backdrop->bReuse;
}

bool SFarmMenu::RestoreBackdrop(FSlateWindowElementList& Out, int32& Layer) const
{
    if (!Backdrop || !Backdrop->bReuse) return false;
    FSlateDrawElement::MakeCustom(Out, ++Layer, Backdrop->Restore);
    return true;
}

void SFarmMenu::SaveBackdrop(FSlateWindowElementList& Out, int32& Layer) const
{
    if (Backdrop && !Backdrop->bReuse) FSlateDrawElement::MakeCustom(Out, ++Layer, Backdrop->Save);
}
