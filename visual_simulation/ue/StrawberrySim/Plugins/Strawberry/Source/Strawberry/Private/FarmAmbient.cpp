// Optional pollinators and shed petals. Distances are centimetres, times are seconds.
#include "FarmAmbient.h"
#include "FarmMesh.h"
#include "FarmMode.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/Texture2D.h"
#include "Engine/World.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Math/RotationMatrix.h"
#include "ProceduralMeshComponent.h"
#include "UObject/StrongObjectPtr.h"

namespace FarmAmbient
{
constexpr double Tau = 2 * UE_DOUBLE_PI;
constexpr double CellWidth = 180; // Larger than the reach of a tilted wake plus one slide.
FIntPoint Cell(const FVector& P)
{
    return FIntPoint(FMath::FloorToInt(P.X / CellWidth), FMath::FloorToInt(P.Y / CellWidth));
}

// Reuse the cooked opaque and translucent materials. The eight swatches run
// from dark cuticle and amber pile through pollen to an ivory, curled edge.
UMaterialInterface* Pigment(AActor& Owner)
{
    auto* Base = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Farm/M_Farm.M_Farm"));
    if (!Base) return nullptr;
    const FColor Colour[] = {
        {46,30,21}, {219,152,57}, {171,108,47}, {21,17,16},
        {69,44,28}, {239,178,51}, {241,231,210}, {203,167,121}
    };
    FColor Relief[8];
    for (int32 I = 0; I < 8; ++I)
        Relief[I] = FColor(128, I == 3 ? 46 : I < 5 ? 149 : 184, 0);
    auto Map = [](const FColor* Values, bool bSRGB)
    {
        const TConstArrayView64<uint8> Bytes(reinterpret_cast<const uint8*>(Values), 8 * sizeof(FColor));
        auto* Texture = UTexture2D::CreateTransient(8, 1, PF_B8G8R8A8, NAME_None, Bytes);
        if (Texture)
        {
            Texture->SRGB = bSRGB;
            Texture->AddressX = Texture->AddressY = TA_Clamp;
            Texture->Filter = TF_Bilinear;
            Texture->UpdateResource();
        }
        return Texture;
    };
    auto* Atlas = Map(Colour, true);
    auto* Detail = Map(Relief, false);
    if (!Atlas || !Detail) return nullptr;
    auto* Material = UMaterialInstanceDynamic::Create(Base, &Owner);
    Material->SetTextureParameterValue(TEXT("Atlas"), Atlas);
    Material->SetTextureParameterValue(TEXT("Relief"), Detail);
    return Material;
}

struct FShape : FProcMeshSection
{
    void Point(const FVector& P, const FVector& N, double Tone, bool bFilm = false)
    {
        auto& V = ProcVertexBuffer.AddDefaulted_GetRef();
        V.Position = P;
        V.Normal = N.GetSafeNormal(1.e-24, FVector::UpVector);
        FVector Other;
        V.Normal.FindBestAxisVectors(V.Tangent.TangentX, Other);
        V.UV0 = FVector2D((Tone + .5) / 8, .5);
        V.UV3.Y = bFilm ? 7 : 0;
        SectionLocalBox += P;
    }

    void Face(uint32 A, uint32 B, uint32 C)
    {
        const auto& V = ProcVertexBuffer;
        const FVector Axis = (V[B].Position - V[A].Position) ^ (V[C].Position - V[A].Position);
        if (Axis.SizeSquared() < 1.e-20) return; // Collapsed pole.
        if ((Axis | (V[A].Normal + V[B].Normal + V[C].Normal)) > 0) Swap(B,C);
        ProcIndexBuffer.Append({A,B,C});
    }

    template<typename F>
    void Grid(int32 Rows, int32 Columns, F Vertex)
    {
        for (int32 I = 0; I <= Rows; ++I)
            for (int32 J = 0; J <= Columns; ++J)
            {
                Vertex(double(I) / Rows, double(J) / Columns);
                if (!I || !J) continue;
                const uint32 End = ProcVertexBuffer.Num() - 1;
                const uint32 Start = End - Columns - 2;
                Face(Start, Start + 1, End);
                Face(Start, End, End - 1);
            }
    }

    void Oval(FVector Center, FVector Size, double Tone)
    {
        const bool bBands = Tone < 0;
        Grid(bBands ? 16 : 8, 12, [&](double T, double U)
        {
            const double A = UE_DOUBLE_PI * (T - .5);
            FVector D(FMath::Sin(A), FMath::Cos(A) * FMath::Cos(Tau * U), FMath::Cos(A) * FMath::Sin(Tau * U));
            const double Stripe = FMath::Sin(4 * Tau * T - .35);
            Point(Center + Size * D, D / Size, bBands ? FMath::SmoothStep(-.35, .45, Stripe) : Tone);
        });
    }

    void Limb(FVector A, FVector B, double Width)
    {
        FVector X, Y;
        (B - A).GetSafeNormal().FindBestAxisVectors(X,Y);
        Grid(1, 5, [&](double T, double U)
        {
            const FVector N = X * FMath::Cos(Tau * U) + Y * FMath::Sin(Tau * U);
            Point(FMath::Lerp(A,B,T) + N * Width * (1 - .33 * T), N, 4);
        });
    }
};

// An illustrative pollinator, without a species or sex assignment. The middle
// feet reach around the curved receptacle and the outer feet rest lower.
FShape BeeShape()
{
    FShape M;
    M.Oval({-.416, 0, -.025}, {.43, .228, .211}, -1);
    M.Oval({.025, 0, .013}, {.31, .242, .238}, 2);
    M.Oval({.41, 0, .026}, {.216, .213, .202}, 0);
    for (double S : {-1.,1.})
    {
        M.Oval({.496, S * .157, .072}, {.108, .084, .139}, 3);
        M.Limb({.56,S*.07,.12}, {.68,S*.13,.253}, .017);
        M.Limb({.68,S*.13,.253}, {.82,S*.212,.186}, .012);
        for (int32 I = -1; I <= 1; ++I)
        {
            const FVector Hip(.025 + I*.165,S*.125,-.09);
            const FVector Knee(.04 + I*.283,S*.282,-.154);
            const FVector Foot(.025 + I*.354,S*.305,-.365-.092*FMath::Abs(I));
            M.Limb(Hip,Knee,.043);
            M.Limb(Knee,Foot,.025);
            M.Limb(Foot,Foot + FVector(.070,S*.047,-.041),.014);
            if (I == -1) M.Oval(FMath::Lerp(Knee,Foot,.53), {.066,.048,.063}, 5);
        }
    }
    return M;
}

FShape Wing(double S)
{
    FShape M;
    for (int32 Pair = 0; Pair < 2; ++Pair)
    {
        const FVector Span = Pair ? FVector(-.578, S*.49, -.014) : FVector(-.368, S*.914, .012);
        const FVector Across = FVector(Span.Y * S, -Span.X * S, 0).GetSafeNormal();
        auto Lobe = [&](double T, double U)
        {
            const double Width = (Pair ? .106 : .147) * FMath::Sqrt(FMath::Max(0.,4*T*(1-T))) * (.53 + .72*T);
            return T*Span + U*Width*Across + FVector(0,0,.026*FMath::Sin(T*UE_DOUBLE_PI) + .032*U*U*T*(1-T));
        };
        // Glass is single sided. Give each membrane both a dorsal and a ventral face.
        for (double Sign : {-1.,1.})
            M.Grid(12,4,[&](double T, double U)
            {
                M.Point(Lobe(T, U*2-1), FVector(0,0,Sign), 0, true);
            });
        for (int32 I = 0; I < 6; ++I)
            M.Limb(Lobe(I/6.,.8), Lobe((I+1)/6.,.8), .007);
        M.Limb(Lobe(.18,.8), Lobe(.64,-.28), .005);
        M.Limb(Lobe(.64,-.28), Lobe(.8,-.87), .004);
    }
    return M;
}

FShape PetalShape()
{
    FShape M;
    auto Surface = [](double T, double S)
    {
        const double W = .007 + .50 * FMath::Sqrt(FMath::Max(0.,4*T*(1-T))) * (.65 + .57*T);
        const double Y = W * S;
        // Curve with physical width so the narrowing tip cannot fold over itself.
        return FVector((T-.5)*1.32 - .15*Y*Y*T, Y + .037*T*T, .10*T*T + .36*Y*Y + Y*.041*FMath::Sin(8*T));
    };
    M.Grid(14,8,[&](double T, double U)
    {
        const double S = 2*U - 1;
        const FVector A = Surface(FMath::Min(T+.001,1.),S) - Surface(FMath::Max(T-.001,0.),S);
        const FVector B = Surface(T,S+.001) - Surface(T,S-.001);
        const double Rim = FMath::SmoothStep(.74, 1., FMath::Abs(S));
        M.Point(Surface(T,S), A^B, 6 + .47*Rim - .54*FMath::Exp(-T*8));
    });
    return M;
}

// Mesh instances are borrowed only within the viewing radius. A tiny component
// has no shadow, scene-capture, reflection, navigation or physics contribution.
struct FPool
{
    TStrongObjectPtr<UStaticMesh> Mesh;
    TArray<UStaticMeshComponent*> Idle;

    void PutBack(UStaticMeshComponent*& Part)
    {
        if (!Part) return;
        Part->SetVisibility(false);
        Idle.Add(Part);
        Part = nullptr;
    }

    void Place(AActor& Owner, UStaticMeshComponent*& Part, const FTransform& Pose)
    {
        if (!Part && Idle.IsEmpty())
        {
            Part = NewObject<UStaticMeshComponent>(&Owner, NAME_None, RF_Transient);
            Part->SetCollisionEnabled(ECollisionEnabled::NoCollision);
            Part->SetGenerateOverlapEvents(false);
            Part->SetCanEverAffectNavigation(false);
            Part->SetReceivesDecals(false);
            Part->SetCastShadow(false);
            Part->SetVisibleInRayTracing(false);
            Part->SetAffectDistanceFieldLighting(false);
            Part->SetAffectDynamicIndirectLighting(false);
            Part->SetHiddenInSceneCapture(true);
            Part->bVisibleInReflectionCaptures = false;
            Part->bVisibleInRealTimeSkyCaptures = false;
            Part->SetStaticMesh(Mesh.Get());
            Part->SetWorldTransform(Pose);
            Part->RegisterComponent();
            return;
        }
        if (!Part) Part = Idle.Pop(EAllowShrinking::No);
        if (!Part->GetComponentTransform().Equals(Pose, 1.e-5)) Part->SetWorldTransform(Pose);
        if (!Part->IsVisible()) Part->SetVisibility(true);
    }
};

FVector FlowerPoint(const FFarmBloom& F, TConstArrayView<FVector4f> Motion)
{
    if (!Motion.IsValidIndex(F.Joint)) return F.Center;
    const FVector4f& D = Motion[F.Joint];
    return F.Center + (100 * FVector(D.X, -D.Y, D.Z) + F.Lever * D.W) * F.Weight;
}

struct FBee
{
    FFarmBloom A, B;
    double Seconds, Phase, Scale;
    UStaticMeshComponent* Part[3] = {};

    FTransform Pose(double Time, TConstArrayView<FVector4f> Motion, double Size, double& Spread) const
    {
        // A visit consists of feeding, take-off, a short crossing, a hover and touchdown.
        // Only source time is used, so the turn at B survives a cut or a long pause.
        double T = FMath::Fmod(Time / Seconds + Phase, 2.);
        if (T < 0) T += 2;
        const auto& From = T < 1 ? A : B;
        const auto& To = T < 1 ? B : A;
        if (T >= 1) --T;
        const double U = FMath::SmoothStep(.51,.8,T);
        const double Air = FMath::SmoothStep(.35,.54,T) * (1 - FMath::SmoothStep(.86,1.,T));
        Spread = FMath::SmoothStep(.32,.44,T) * (1 - FMath::SmoothStep(.94,1.,T));
        const FVector Direction = FMath::Lerp(From.ToAisle,To.ToAisle,U).GetSafeNormal();
        const FVector Side = FVector::UpVector ^ Direction;
        const FVector Normal = FMath::Lerp(From.Normal, To.Normal, U).GetSafeNormal();
        const FVector P = FMath::Lerp(FlowerPoint(From, Motion), FlowerPoint(To, Motion), U);
        const double W = Time * 14.6 + Phase * 5;
        const FVector Hover = Direction * (17 + 3*FMath::Sin(9*T + Phase) + .43*FMath::Sin(W))
                            + Side * (7*FMath::Sin(10*T + Phase) + .62*FMath::Sin(W*1.34))
                            + FVector::UpVector * (6.6 + 2*FMath::Sin(15*T) + .58*FMath::Cos(W));
        const FVector Position = P + Normal * (.27*Size) + Air * Hover;
        const FVector Up = FMath::Lerp(Normal, FVector::UpVector + Side * (.13*FMath::Sin(11*T)), Air);
        // Keep a tangent on touchdown, even when the flower faces the aisle directly.
        const FVector Rest = Side * (.71 + .12*FMath::Sin(W*.19)) + FVector::UpVector * .63;
        const FVector Heading = FMath::Lerp(Rest,-Direction + Side * (.24 + .93*FMath::Sin(10*T)),Air);
        return FTransform(FRotationMatrix::MakeFromZX(Up, Heading).ToQuat(), Position, FVector(Size));
    }

    void Draw(AActor& Owner, FPool* Models, const FVector& Eye, double Time, TConstArrayView<FVector4f> Motion)
    {
        const double D2 = FMath::Min(FVector::DistSquared(Eye,A.Center), FVector::DistSquared(Eye,B.Center));
        const double Size = Scale * (1 - FMath::SmoothStep(280.*280.,380.*380.,D2));
        if (Size < .03)
        {
            for (int32 I = 0; I < 3; ++I) Models[I].PutBack(Part[I]);
            return;
        }
        double Spread;
        const FTransform Body = Pose(Time,Motion,Size,Spread);
        Models[0].Place(Owner,Part[0],Body);
        // Translucent mean sweep in flight. Avoid aliasing a fast wing beat at source frame rates.
        const double Lift = .12 + Spread * (.29 + .18*FMath::Sin(34*Time + Phase));
        for (int32 I = 1; I <= 2; ++I)
        {
            const double S = I == 1 ? -1 : 1;
            const auto Rotation = FQuat(FVector::UpVector,S*(.97-.88*Spread)) * FQuat(FVector::ForwardVector,S*Lift);
            const FTransform Hinge(Rotation, FVector(.028,S*.116,.17));
            Models[I].Place(Owner,Part[I],Hinge * Body);
        }
    }
};

// One bounded pulse per pass. A moving petal is sampled analytically rather
// than integrated at the display rate. Only the last pulse has to be retained.
struct FPulse
{
    FVector Base, Drift = FVector::ZeroVector;
    double Yaw, Turn = 0, Begin = -1.e6, Air = .4, Slide = .2, LastWind = -1.e6;

    FTransform Pose(double Time, double Scale, TConstArrayView<FVector> Vertices) const
    {
        const double Age = FMath::Max(0., Time - Begin);
        const double T = FMath::Min(Age,Air);
        const double U = T / Air;
        // Linear air drag, then constant friction from contact until slip stops.
        const double S = FMath::Clamp(Age - Air, 0., Slide);
        const double Exit = FMath::Exp(-2*Air);
        const double Travel = ((1 - FMath::Exp(-2*T))*.5 + Exit*S*(1 - .5*S/Slide)) /
                              ((1 - Exit)*.5 + Exit*Slide*.5);
        FVector P = Base + Drift*Travel;
        FQuat R(FVector::UpVector,Yaw + Turn*Travel);
        if (U > 0 && U < 1)
        {
            // Terminal speed of this illustrative flake is 125 cm/s.
            P.Z += 125 * (Air * (1-FMath::Exp(-7*T)) / (1-FMath::Exp(-7*Air)) - T);
            R = R * FQuat(FVector::ForwardVector, FMath::Sign(Turn)*Tau*FMath::SmoothStep(0.,1.,U))
                  * FQuat(FVector::RightVector,.45*FMath::Sin(3*Tau*U)*FMath::Sin(UE_DOUBLE_PI*U));
        }
        // Contact uses the curled outline itself, including during the last half-roll.
        const FVector LocalUp = R.UnrotateVector(FVector::UpVector);
        double Lowest = UE_DOUBLE_BIG_NUMBER;
        for (const FVector& V : Vertices) Lowest = FMath::Min(Lowest, V | LocalUp);
        P.Z += .008 - Scale*Lowest;
        return FTransform(R,P,FVector(Scale));
    }
};

struct FPetal
{
    FVector Origin, Out;
    double Across, EdgeLimit, Scale, Yaw, Trigger, Delay;
    FPulse Flight;
    UStaticMeshComponent* Part = nullptr;

    void Reset()
    {
        Flight = FPulse{Origin, FVector::ZeroVector, Yaw};
    }

    void Sample(const FFarmFrame& Frame, const FVector& Axis, double Power)
    {
        const double Height = Frame.Position.Z - Origin.Z;
        if (Height < 1 || Height > 330) return;
        const FVector Impact = Frame.Position - Axis * (Height / Axis.Z);
        const FVector Rest = Flight.Base + Flight.Drift;
        const FVector Delta = Rest - Impact;
        const double Radius = 43 + Height*.17;
        const double Edge = 1 - Delta.SizeSquared2D()/(Radius*Radius);
        if (Edge <= 0) return;
        const double Wind = Power * Edge*Edge / (1 + FMath::Square(Height/165.));
        if (Wind <= Trigger) return;
        const bool bArriving = Frame.Time - Flight.LastWind > .6;
        Flight.LastWind = Frame.Time;
        if (!bArriving || Frame.Time < Flight.Begin + Flight.Air + Flight.Slide) return;

        const FVector Along = FVector::UpVector ^ Out;
        const double Eddy = FMath::Sin(Yaw + Frame.Phase[0] - Frame.Phase[2]);
        const FVector Draft = Delta.GetSafeNormal2D() + Along * (.6*Eddy);
        const FVector End = Rest + Draft * (7 + Wind*18);
        // The two rails are centred 19 cm either side of the stripe. Keep the
        // shed material outside them and close to its original patch of floor.
        const double Side = FMath::Clamp(((End-Origin) | Out) + Across, 24., EdgeLimit);
        const double Shift = FMath::Clamp((End-Origin) | Along, -24., 24.);
        Flight.Base = Rest;
        Flight.Drift = Origin + Along*Shift + Out*(Side - Across) - Rest;
        Flight.Yaw += Flight.Turn;
        Flight.Turn = (Eddy < 0 ? -1 : 1) * (2.1 + Wind*5 + FMath::Abs(Eddy));
        Flight.Begin = Frame.Time + Delay;
        // Near take-off keep the crest below the aircraft. With drag 7/s,
        // the ballistic upper bound 875*T*T/8 is at most 37% of its height.
        Flight.Air = FMath::Min(.17 + .47 * FMath::Sqrt(Wind), FMath::Sqrt(Height/300.));
        Flight.Slide = .17 + .84 * Delay;
    }
};

struct FScatter
{
    TArray<FPetal> Petals;
    TMap<FIntPoint, TArray<int32>> Cells;
    int32 Last = INDEX_NONE;
    double Time = -1;
    FString Session;

    void Advance(TConstArrayView<FFarmFrame> Replay, int32 Step)
    {
        if (Petals.IsEmpty()) return;
        // Live observation replaces slot zero. Progressing timestamps preserve
        // the current arc and consume exactly the newly arrived pose.
        if (Step == 0 && Last == 0 && Replay.Num() == 1 && Replay[0].Time > Time &&
            Replay[0].SessionId == Session) Last = INDEX_NONE;
        if (Step < Last || (Last >= 0 && (!Replay.IsValidIndex(Last) || Replay[Last].Time != Time ||
                                          Replay[Last].SessionId != Session)))
        {
            for (auto& P : Petals) P.Reset();
            Session.Reset();
            Last = INDEX_NONE;
        }
        // A seek replays the same prefix. Each pose visits at most nine cells
        // under the rotor plane; there is no per-frame scan of the whole farm.
        while (Last < Step)
        {
            const auto& F = Replay[++Last];
            if (Session != F.SessionId)
            {
                if (Last > 0)
                    for (auto& P : Petals) P.Reset();
                Session = F.SessionId;
            }
            Time = F.Time;
            double Power = 0;
            for (int32 I = 0; I < 4; ++I) Power += FMath::Square(F.RPM[I] / 6000.);
            Power = FMath::Min(1., .25*Power);
            if (Power < .06) continue;
            const FVector Axis = F.Rotation.GetUpVector();
            if (Axis.Z < .76) continue;
            const FIntPoint Center = Cell(F.Position - Axis * (F.Position.Z / Axis.Z));
            for (int32 X = -1; X <= 1; ++X)
                for (int32 Y = -1; Y <= 1; ++Y)
                    if (const auto* Nearby = Cells.Find(Center+FIntPoint(X,Y)))
                        for (int32 Id : *Nearby) Petals[Id].Sample(F, Axis, Power);
        }
    }
};

// Seed neighbouring patches separately. Enabling a second option must not
// change the first option's perch, insect size, timing or floor distribution.
void Scatter(TConstArrayView<FFarmBloom> Flowers, int32 Seed, bool bBees, bool bPetals,
             TArray<FBee>& Bees, FScatter& Ground)
{
    TMap<FIntPoint, TArray<FFarmBloom>> Zones;
    for (auto F : Flowers)
    {
        if (F.Center.ContainsNaN() || F.Lever.ContainsNaN() || F.Normal.ContainsNaN() ||
            F.ToAisle.ContainsNaN() || !FMath::IsFinite(F.FloorZ) || !FMath::IsFinite(F.AisleDistance) ||
            !FMath::IsFinite(F.Weight) || F.Center.Z - F.FloorZ < 5) continue;
        F.ToAisle.Z = 0;
        if (!F.ToAisle.Normalize() || !F.Normal.Normalize()) continue;
        Zones.FindOrAdd(Cell(F.Center)).Add(F);
    }
    for (const auto& Pair : Zones)
    {
        const auto& Set = Pair.Value;
        const uint32 Key = HashCombine(Seed,HashCombine(Pair.Key.X,Pair.Key.Y));
        if (bPetals)
        {
            FRandomStream R(Key ^ 0x26015643u);
            const int32 Count = R.RandRange(1,3);
            for (int32 I = 0; I < Count; ++I)
            {
                const auto& F = Set[R.RandRange(0,Set.Num()-1)];
                if (F.AisleDistance < 28) continue;
                FPetal& P = Ground.Petals.AddDefaulted_GetRef();
                P.Out = -F.ToAisle;
                P.EdgeLimit = FMath::Min(37.,F.AisleDistance-2.);
                P.Across = R.FRandRange(24.5, FMath::Min(34.,P.EdgeLimit));
                P.Origin = F.Center + F.ToAisle * (F.AisleDistance - P.Across)
                         + (FVector::UpVector ^ P.Out) * R.FRandRange(-7.,7.);
                P.Origin.Z = F.FloorZ;
                P.Scale = R.FRandRange(.71,1.06);
                P.Yaw = R.FRandRange(0.,Tau);
                P.Trigger = R.FRandRange(.105,.26);
                P.Delay = R.FRandRange(.012,.143);
                P.Reset();
                Ground.Cells.FindOrAdd(Cell(P.Origin)).Add(Ground.Petals.Num()-1);
            }
        }
        if (!bBees) continue;
        FRandomStream R(Key ^ 0x7ee5baceu);
        const FFarmBloom* Pick = nullptr;
        double Best = -1;
        for (const auto& F : Set)
        {
            if (F.Normal.Z < -.23 || (F.Normal | F.ToAisle) < -.32) continue;
            const double Score = R.FRand() + .46*F.Normal.Z + .4*(F.Normal | F.ToAisle)
                                   - .003 * FMath::Abs(F.Center.Z - F.FloorZ - 155);
            if (Score > Best) { Pick = &F; Best = Score; }
        }
        if (!Pick || Bees.ContainsByPredicate([&](const FBee& Existing)
            { return FVector::DistSquaredXY(Existing.A.Center,Pick->Center) < 145.*145.; })) continue;
        auto& Bee = Bees.AddDefaulted_GetRef();
        Bee.A = Bee.B = *Pick;
        Bee.Seconds = R.FRandRange(3.3,5.4);
        Bee.Phase = R.FRandRange(0.,2.);
        Bee.Scale = R.FRandRange(.83,1.08);
        Best = 100;
        for (const auto& F : Set)
        {
            const FVector D = F.Center - Pick->Center;
            if ((F.ToAisle | Pick->ToAisle) < .9999 || F.Normal.Z < -.23 ||
                (F.Normal | F.ToAisle) < -.32 || FMath::Abs(D.Z) > 22 ||
                FMath::Abs(D | F.ToAisle) > 10 || D.Size() < 12 || D.Size() > 65) continue;
            const double Score = FMath::Abs(D.Size() - 42) + FMath::Abs(D.Z);
            if (Score < Best) { Bee.B = F; Best = Score; }
        }
    }
}

bool CheckMotion(TConstArrayView<FVector> Vertices)
{
    const FFarmBloom A{{0,45,160},FVector::UpVector,-FVector::RightVector,0,0,45};
    auto B = A;
    B.Center.X += 38;
    FBee Bee{A,B,4,0,1};
    double Spread;
    const FVector4f Shift(0,.02f,.01f,0);
    const FVector Perch = Bee.Pose(0,{&Shift,1},1,Spread).GetLocation();
    if (!Perch.Equals(FVector(0,43,161.27),.001) || Spread != 0) return false;
    const auto Hover = Bee.Pose(2.6,{},1,Spread);
    if (Spread != 1 || Hover.GetLocation().Y > 34 ||
        !Bee.Pose(4,{},1,Spread).GetLocation().Equals(B.Center + FVector(0,0,.27),.001)) return false;

    FScatter Ground;
    TArray<FBee> Unused;
    Scatter({&A,1},802,false,true,Unused,Ground);
    if (Ground.Petals.IsEmpty() || !Unused.IsEmpty() || Vertices.IsEmpty()) return false;
    auto& P = Ground.Petals[0];
    TArray<FFarmFrame> Rows;
    Rows.SetNum(4);
    for (int32 I = 0; I < Rows.Num(); ++I)
    {
        Rows[I].Time = I == 3 ? 2.125 : I;
        Rows[I].Position = FVector(I == 1 ? 300 : 0, 0, 88);
        if (I) Rows[I].RPM = FVector4d(6000,6000,6000,6000);
    }
    Ground.Advance(Rows,1);
    if (P.Flight.Begin > -1.e5) return false;
    Ground.Advance(Rows,3);
    if (P.Flight.Begin < 2 || P.Flight.Begin > 2.15) return false;
    const auto First = P.Flight.Pose(2.32,P.Scale,Vertices);
    const auto Rest = P.Flight.Pose(5,P.Scale,Vertices);
    if (First.GetLocation().Z < 1 || Rest.GetLocation().Z > .2 ||
        FVector::DistSquaredXY(Rest.GetLocation(),P.Origin) < .25) return false;
    for (int32 I = 0; I <= 180; ++I)
    {
        const auto Pose = P.Flight.Pose(2 + I / 120.,P.Scale,Vertices);
        for (const FVector& V : Vertices)
            if (Pose.TransformPosition(V).Z < 0) return false;
    }
    Ground.Advance(Rows,0);
    if (P.Flight.Begin > -1.e5) return false;
    Ground.Advance(Rows,3);
    if (!First.Equals(P.Flight.Pose(2.32,P.Scale,Vertices),1.e-9)) return false;
    Ground.Advance({},INDEX_NONE);
    for (const auto& Row : Rows) Ground.Advance({&Row,1},0);
    if (!First.Equals(P.Flight.Pose(2.32,P.Scale,Vertices),1.e-9) ||
        !Rest.Equals(P.Flight.Pose(5,P.Scale,Vertices),1.e-9)) return false;
    Rows[3].SessionId = TEXT("other");
    Rows[3].RPM = FVector4d(0,0,0,0);
    Ground.Advance({&Rows[3],1},0);
    if (P.Flight.Begin > -1.e5) return false;
    Ground.Advance({},INDEX_NONE);
    Rows[1].Position = FVector(0,15,10);
    Ground.Advance(Rows,1);
    if (P.Flight.Begin < 1) return false;
    for (int32 I = 0; I < 60; ++I)
        if (P.Flight.Pose(1 + I / 120.,P.Scale,Vertices).GetLocation().Z > 4.4) return false;
    return true;
}
} // namespace FarmAmbient

struct FFarmAmbient::FPopulation
{
    TWeakObjectPtr<AActor> Actor;
    FarmAmbient::FPool Models[3], PetalModel;
    TArray<FarmAmbient::FBee> Bees;
    FarmAmbient::FScatter Ground;
    TArray<FVector> Vertices;
    FVector PreviousEye = FVector::ZeroVector;
    double PreviousTime = -1.e6;
    int32 PreviousStep = INDEX_NONE;
    bool bLogLift = false;
};

FFarmAmbient::FFarmAmbient() = default;
FFarmAmbient::~FFarmAmbient() { Close(); }

void FFarmAmbient::Close()
{
    if (Population && Population->Actor.IsValid()) Population->Actor->Destroy();
    Population.Reset();
}

bool FFarmAmbient::Open(AActor& Owner, TConstArrayView<FFarmBloom> Flowers, int32 Seed, bool bBees, bool bPetals)
{
    using namespace FarmAmbient;
    Close();
    if (!bBees && !bPetals) return true;
    if (FParse::Param(FCommandLine::Get(),TEXT("Research"))) return false;
    auto State = MakeUnique<FPopulation>();
    Scatter(Flowers,Seed,bBees,bPetals,State->Bees,State->Ground);
    const bool bCheck = FParse::Param(FCommandLine::Get(), TEXT("AmbientCheck"));
    FShape Flake;
    if (bCheck || !State->Ground.Petals.IsEmpty())
    {
        Flake = PetalShape();
        for (const auto& V : Flake.ProcVertexBuffer) State->Vertices.Add(V.Position);
    }
    if (bCheck)
    {
        State->bLogLift = true;
        if (!CheckMotion(State->Vertices))
        {
            UE_LOG(LogFarm, Error, TEXT("AmbientCheck failed"));
            return false;
        }
        UE_LOG(LogFarm, Display, TEXT("AmbientCheck passed: landing, wind, floor clearance, seek, streaming"));
        if (!State->Bees.IsEmpty())
            UE_LOG(LogFarm, Display, TEXT("Ambient first flower cm=%s"), *State->Bees[0].A.Center.ToString());
    }
    UE_LOG(LogFarm,Display,TEXT("Ambient seed=%d flowers=%d bees=%d petals=%d"),
           Seed,Flowers.Num(),State->Bees.Num(),State->Ground.Petals.Num());
    if (State->Bees.IsEmpty() && State->Ground.Petals.IsEmpty()) return true;
    auto* Paint = Pigment(Owner);
    if (!Paint) return false;
    if (!State->Bees.IsEmpty())
    {
        auto* Glass = LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Farm/M_Glass.M_Glass"));
        if (!Glass) return false;
        const auto Insect = BeeShape();
        State->Models[0].Mesh.Reset(BuildFarmMesh({&Insect},Paint));
        for (int32 I = 1; I <= 2; ++I)
        {
            const auto Film = Wing(I == 1 ? -1. : 1.);
            State->Models[I].Mesh.Reset(BuildFarmMesh({&Film},Paint,7,Glass));
        }
        for (const auto& Model : State->Models) if (!Model.Mesh.IsValid()) return false;
    }
    if (!State->Ground.Petals.IsEmpty())
    {
        State->PetalModel.Mesh.Reset(BuildFarmMesh({&Flake},Paint));
        if (!State->PetalModel.Mesh.IsValid()) return false;
    }
    FActorSpawnParameters Params;
    Params.ObjectFlags = RF_Transient;
    State->Actor = Owner.GetWorld()->SpawnActor<AActor>(Params);
    if (!State->Actor.IsValid()) return false;
    Population = MoveTemp(State);
    return true;
}

void FFarmAmbient::Update(const FVector& Eye, TConstArrayView<FFarmFrame> Replay, int32 Step,
                          TConstArrayView<FVector4f> Motion, double WalkSeconds)
{
    if (!Population || !Population->Actor.IsValid()) return;
    auto& S = *Population;
    if (!Replay.IsValidIndex(Step)) Step = INDEX_NONE;
    const double Time = Step == INDEX_NONE ? WalkSeconds : Replay[Step].Time;
    if (S.PreviousTime == Time && S.PreviousEye.Equals(Eye,.001) && S.PreviousStep == Step &&
        (Step == INDEX_NONE || S.Ground.Petals.IsEmpty() || S.Ground.Session == Replay[Step].SessionId)) return;
    S.PreviousEye = Eye;
    S.PreviousTime = Time;
    S.PreviousStep = Step;
    auto& Actor = *S.Actor.Get();
    for (auto& Bee : S.Bees) Bee.Draw(Actor,S.Models,Eye,Time,Motion);
    S.Ground.Advance(Replay,Step);
    for (auto& P : S.Ground.Petals)
    {
        if (S.bLogLift && P.Flight.Begin > -1.e5)
        {
            UE_LOG(LogFarm,Display,TEXT("Ambient first lift t=%.4f air_s=%.3f slide_s=%.3f cm=%s drift_cm=%s"),
                   P.Flight.Begin,P.Flight.Air,P.Flight.Slide,*P.Flight.Base.ToString(),*P.Flight.Drift.ToString());
            S.bLogLift = false;
        }
        const double D2 = FVector::DistSquared(Eye,P.Origin);
        const double Size = P.Scale * (1 - FMath::SmoothStep(230.*230.,325.*325.,D2));
        if (Size < .03) S.PetalModel.PutBack(P.Part);
        else S.PetalModel.Place(Actor,P.Part,P.Flight.Pose(Time,Size,S.Vertices));
    }
}
