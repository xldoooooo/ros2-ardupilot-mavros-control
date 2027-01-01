// Observation only. This path never appends a vehicle state or advances a sensor.
#include "FarmWalk.h"
#include "FarmExplore.h"
#include "FarmMap.h"
#include "FarmMode.h"

namespace FarmWalkMath
{
constexpr double Guard = 5.;         // Lens clearance in centimetres.
constexpr double Pace = 155.;       // Metres / second x 100.
constexpr double TurnRate = .76;     // Radians / second.
constexpr double Tolerance = .001;

double Ease(double T)
{
    const double U = FMath::Clamp(T, 0., 1.);
    return U * U * (3. - 2. * U);
}

// C1 lower bound on min(Value, Limit). Outside the band it is exact.
// At equal arguments the maximum correction is Band/4. A zero band is safe.
double SoftLimit(double Value, double Limit, double Band)
{
    const double Gap = FMath::Abs(Value - Limit);
    const double Upper = FMath::Min(Value, Limit);
    return Gap < Band ? Upper - FMath::Square(Band - Gap) / (4. * Band) : Upper;
}

// Integral of smoothstep. Velocity and acceleration match at both ends.
double Ramp(double T)
{
    return T * T * T * (1. - .5 * T);
}

FVector2D LeftNormal(const FVector2D& D) { return FVector2D(-D.Y, D.X); }
FVector2D XY(const FVector& V) { return FVector2D(V.X, V.Y); }

bool Inside(const FBox2D& Box, const FVector2D& P)
{
    return P.X >= Box.Min.X && P.X <= Box.Max.X && P.Y >= Box.Min.Y && P.Y <= Box.Max.Y;
}
}

FVector FFarmWalk::FreeMove(FVector Eye, FRotator& Look, FVector& Velocity, float Speed, float Dt,
                            const FVector& Axis, const FVector2D& Mouse, bool Fast)
{
    Look.Yaw = FRotator::NormalizeAxis(Look.Yaw + Mouse.X * .17);
    Look.Pitch = FMath::Clamp(Look.Pitch + Mouse.Y * .17, -88., 88.);
    const FVector Right = FRotator(0, Look.Yaw, 0).RotateVector(FVector::RightVector);
    const FVector Direction = Look.Vector() * Axis.X + Right * Axis.Y + FVector::UpVector * Axis.Z;
    const FVector Goal = Direction.GetSafeNormal() * Speed * (Fast ? 260. : 100.);
    // Integrate the velocity filter exactly so stopping distance is independent of FPS.
    constexpr double Response = 16; // per second
    const double Weight = 1. - FMath::Exp(-Response * Dt);
    const FVector Dest = Eye + Goal * Dt + (Velocity - Goal) * (Weight / Response);
    Velocity += (Goal - Velocity) * Weight;
    return Dest;
}

double FFarmWalk::FSection::Fraction(double Elapsed) const
{
    using namespace FarmWalkMath;
    const double T = FMath::Clamp(Elapsed - Time, 0., Duration);
    if (Sweep != 0.) return Radius > 0 ? T / Duration : Ease(T / Duration);
    const double Remaining = Duration - T;
    if (T < Rise) return (In * T + (Peak - In) * Rise * Ramp(T / Rise)) / Length;
    if (Remaining < Fall)
        return 1. - (Out * Remaining + (Peak - Out) * Fall * Ramp(Remaining / Fall)) / Length;
    return (.5 * Rise * (In + Peak) + (T - Rise) * Peak) / Length;
}

FVector2D FFarmWalk::FSection::Tangent(double U) const
{
    const double A = U * Sweep;
    return Forward * FMath::Cos(A) + FarmWalkMath::LeftNormal(Forward) * FMath::Sin(A);
}

FVector2D FFarmWalk::FSection::At(double U) const
{
    if (Sweep == 0.) return Start + Forward * (Length * U);
    const double A = U * Sweep;
    const double R = Sweep > 0. ? Radius : -Radius;
    return Start + R * (Forward * FMath::Sin(A) + FarmWalkMath::LeftNormal(Forward) * (1. - FMath::Cos(A)));
}

bool FFarmWalk::Open(const FFarmMap& Map, FString& Error)
{
    using namespace FarmWalkMath;
    *this = FFarmWalk{};
    Error.Reset();
    Label = FPaths::MakeValidFileName(Map.LayoutId) + FString::Printf(TEXT("-r%d"), Map.Revision);
    auto Fail = [&](const FString& Reason)
    {
        *this = FFarmWalk{};
        Error = Reason;
        return false;
    };
    // Rail heads reach 35 mm, overhead fixtures hang 191 mm below the roof.
    Min = FVector(Map.West * 100 + Guard, -Map.North * 100 + Guard, Guard + (Map.Rails ? 3.5 : 0.));
    Max = FVector(Map.East * 100 - Guard, -Map.South * 100 - Guard, Map.Height * 100 - 19.1 - Guard);
    if (Min.X >= Max.X || Min.Y >= Max.Y || Max.Z <= Min.Z || Map.Route.IsEmpty() ||
        Map.Route.Num() != Map.Aisles.Num() || !Map.Issues.IsEmpty())
        return Fail(TEXT("请先修复场地或巡检路线"));
    for (const auto& Rack : Map.Racks)
    {
        if (!FMath::IsNearlyZero(FRotator::NormalizeAxis(Rack.Yaw), 1.e-6))
            return Fail(Rack.Id + TEXT(" 需与巡检通道平行"));
        // Include fan housings west, cleats east, fruit overhang and plate stand-offs.
        const double Half = (Rack.Depth * .5 + Map.Reach(Rack.Id)) * 100 + Guard + 2.;
        const double Y = -Rack.Y * 100;
        Limits.Emplace(FVector2D(Rack.X * 100 - 28. - Guard, Y - Half),
                       FVector2D((Rack.X + Rack.Length()) * 100 + 5.4 + Guard, Y + Half));
    }
    for (const auto& Id : Map.Route)
    {
        const int32 I = Map.AisleIndex(Id);
        if (I == INDEX_NONE) return Fail(TEXT("通道引用已失效 ") + Id);
        const auto& A = Map.Aisles[I];
        if (A.East <= A.West || (!A.EastOpen && !A.WestOpen))
            return Fail(Id + TEXT(" 没有可用通行端"));
        const FLane& L = Lanes.Add_GetRef({Id, A.West * 100, A.East * 100, -A.Y * 100, A.Width * 50,
                                           A.WestOpen, A.EastOpen});
        if (!L.WestOpen) Limits.Emplace(FVector2D(L.West - 6., L.Y - L.Half), FVector2D(L.West - 1., L.Y + L.Half));
        if (!L.EastOpen) Limits.Emplace(FVector2D(L.East + 1., L.Y - L.Half), FVector2D(L.East + 6., L.Y + L.Half));
    }
    // A turn must clear *every* intervening bank. Staggered racks can project past
    // either of the two nominal lane ends. Compute the usable transverse strip.
    auto End = [](const FLane& L, int Side) { return Side > 0 ? L.East : L.West; };
    auto Room = [&](const FLane& A, const FLane& B, int Side, double& Edge)
    {
        Edge = FMath::Max(Side * End(A, Side), Side * End(B, Side));
        for (const auto& Box : Limits)
            if (Box.Min.Y <= FMath::Max(A.Y, B.Y) && Box.Max.Y >= FMath::Min(A.Y, B.Y))
                Edge = FMath::Max(Edge, Side > 0 ? Box.Max.X : -Box.Min.X);
        return (Side > 0 ? Max.X : -Min.X) - Edge;
    };
    int Dir = Map.Direction == TEXT("reverse") ? -1 : 1;
    if (Dir > 0 ? !Lanes[0].WestOpen : !Lanes[0].EastOpen) Dir = -Dir;
    const double Entry = End(Lanes[0], -Dir);
    const double StartRoom = Dir > 0 ? Entry - Min.X : Max.X - Entry;
    if (StartRoom <= 0.) return Fail(TEXT("入口没有可用空间"));
    FVector2D P(Entry - Dir * FMath::Min(175., .68 * StartRoom), Lanes[0].Y);
    FVector2D Forward(Dir, 0);
    double Speed = 0;
    auto Add = [&](FSection& S)
    {
        S.Time = Seconds;
        Seconds += S.Duration;
        S.Start = P;
        S.Forward = Forward;
        P = S.At(1.);
        Forward = S.Tangent(1.);
        Speed = S.Out;
    };
    auto Line = [&](double Length, double Exit, int32 Lane)
    {
        if (Length <= Tolerance) return;
        auto& S = Sections.AddDefaulted_GetRef();
        S.Lane = Lane;
        S.Length = Length;
        S.In = Speed;
        S.Out = Exit;
        // Short connectors keep their turn speed. Long straights have eased run-in and braking.
        S.Peak = FMath::Max3(S.In, S.Out, FMath::Min(Pace, FMath::Sqrt(Length * 55.)));
        S.Rise = FMath::Min((S.Peak - S.In) / 77., Length / (S.Peak + S.In));
        S.Fall = FMath::Min((S.Peak - S.Out) / 77., Length / (S.Peak + S.Out));
        S.Duration = S.Rise + S.Fall +
            (Length - .5 * S.Rise * (S.Peak + S.In) - .5 * S.Fall * (S.Peak + S.Out)) / S.Peak;
        Add(S);
    };
    auto Turn = [&](double Angle, double Radius)
    {
        auto& S = Sections.AddDefaulted_GetRef();
        S.Sweep = Angle;
        S.Radius = Radius;
        S.Length = Radius * FMath::Abs(Angle);
        S.Duration = Radius > 0 ? FMath::Abs(Angle) / TurnRate : 4.5;
        S.Out = Radius * TurnRate;
        Add(S);
    };
    for (int32 I = 0; I < Lanes.Num(); ++I)
    {
        const auto& Here = Lanes[I];
        if (I + 1 == Lanes.Num())
        {
            const bool OpenEnd = Dir > 0 ? Here.EastOpen : Here.WestOpen;
            const double Wall = Dir > 0 ? Max.X : -Min.X;
            const double Extra = OpenEnd ? FMath::Min(130., .58 * (Wall - Dir * End(Here, Dir))) : 0.;
            Line(Dir * (End(Here, Dir) - P.X) + Extra, 0, I);
            Turn(UE_DOUBLE_PI, 0.);
            break;
        }
        const auto& Next = Lanes[I+1];
        auto SharedEnd = [&](int Side)
        {
            return Side > 0 ? Here.EastOpen && Next.EastOpen : Here.WestOpen && Next.WestOpen;
        };
        double Edge = 0, Header = Room(Here, Next, Dir, Edge);
        if (!SharedEnd(Dir) || Header <= 4.)
        {
            if (!SharedEnd(-Dir)) return Fail(Here.Id + TEXT(" 与 ") + Next.Id + TEXT(" 没有共用开放端"));
            // Reach the closed end, look back and retrace instead of teleporting.
            Line(Dir * (End(Here, Dir) - P.X), 0., I);
            Turn(UE_DOUBLE_PI, 0.);
            Dir = -Dir;
            Header = Room(Here, Next, Dir, Edge);
        }
        if (Header <= 4.) return Fail(Here.Id + TEXT(" 和 ") + Next.Id + TEXT(" 之间的横道被挡住"));
        const double DY = Next.Y - Here.Y;
        const double R = FMath::Min3(90., FMath::Abs(DY) * .5, Header * .62);
        const double X = Edge + FMath::Min(62., Header * .27);
        const double Quarter = (Dir * DY > 0 ? .5 : -.5) * UE_DOUBLE_PI;
        if (R <= 0 || X <= Dir * P.X) return Fail(Here.Id + TEXT(" 换廊空间不足"));
        Line(X - Dir * P.X, R * TurnRate, I);
        Turn(Quarter, R);
        Line(FMath::Abs(DY) - 2. * R, R * TurnRate, INDEX_NONE);
        Turn(Quarter, R);
        Dir = -Dir;
        P.Y = Next.Y;
        Forward = FVector2D(Dir, 0);
    }
    // Check every straight sweep, including non-neighbour jumps in a user route.
    // Quarter turns are inside the clear transverse strip computed above.
    for (const FSection& S : Sections)
    {
        int32 Axis = INDEX_NONE;
        const auto B = S.At(1.);
        if (!Clear(FVector(S.Start, Min.Z)) || !Clear(FVector(B, Min.Z)) ||
            (S.Sweep == 0 && Sweep(S.Start, B - S.Start, Axis) < 1.))
            return Fail(TEXT("巡游经过障碍物，请检查架端和连接顺序"));
    }
    return true;
}

const FFarmWalk::FSection& FFarmWalk::Section(double Time) const
{
    int32 Lo = 0, Hi = Sections.Num();
    while (Lo + 1 < Hi)
    {
        const int32 Mid = (Lo + Hi) / 2;
        if (Sections[Mid].Time <= Time) Lo = Mid;
        else Hi = Mid;
    }
    return Sections[Lo];
}

FString FFarmWalk::Aisle(const FVector& Eye) const
{
    for (const auto& L : Lanes)
        if (Eye.X >= L.West && Eye.X <= L.East && FMath::Abs(Eye.Y - L.Y) <= L.Half)
            return L.Id;
    return {};
}

FFarmWalkShot FFarmWalk::Tour(double Time) const
{
    if (Sections.IsEmpty()) return {};
    const double T = FMath::Clamp(Time, 0., Seconds);
    const auto& S = Section(T);
    const double U = S.Fraction(T);
    const auto P = S.At(U);
    // Ease yaw into the bend, while the eye remains exactly on the collision-tested path.
    FVector2D Heading = FVector2D::ZeroVector;
    for (int32 I = -4; I <= 4; ++I)
    {
        const double Sample = T + .115 * I;
        const auto& Nearby = Section(Sample);
        Heading += Nearby.Tangent(Nearby.Fraction(Sample)) * (5. - FMath::Abs(I));
    }
    double Z = 161., Pitch = -4., Pan = 0.;
    if (S.Lane != INDEX_NONE)
    {
        const auto& L = Lanes[S.Lane];
        const double X = FMath::Clamp((P.X - L.West) / (L.East - L.West), 0., 1.);
        const double Along = S.Forward.X > 0 ? X : 1. - X;
        const double Window = FMath::Square(FMath::Sin(UE_DOUBLE_PI * Along));
        // A slow glance at each side, with less pan on very short user-defined runs.
        const double Span = FMath::Min(1., (L.East - L.West) / 2100.);
        constexpr double Offsets[] = {0., -48., 39., -23., 8.};
        Z += Span * Window * Offsets[S.Lane % UE_ARRAY_COUNT(Offsets)];
        Pan = 24. * Span * Window * FMath::Sin(2. * UE_DOUBLE_PI * Along);
        Pitch += 10. * Span * Window * FMath::Sin(2. * UE_DOUBLE_PI * Along + .5);
    }
    FFarmWalkShot Shot;
    Shot.Eye = FVector(P, FMath::Clamp(Z, Min.Z, Max.Z));
    Shot.Look = FRotator(Pitch, FMath::RadiansToDegrees(FMath::Atan2(Heading.Y, Heading.X)) + Pan, 0.);
    Shot.Aisle = Aisle(Shot.Eye);
    Shot.Progress = float(T / Seconds);
    return Shot;
}

bool FFarmWalk::Clear(const FVector& Eye) const
{
    if (Eye.ContainsNaN() || Eye.X < Min.X || Eye.X > Max.X || Eye.Y < Min.Y || Eye.Y > Max.Y ||
        Eye.Z < Min.Z || Eye.Z > Max.Z) return false;
    for (const auto& Box : Limits)
        if (FarmWalkMath::Inside(Box, FarmWalkMath::XY(Eye))) return false;
    return true;
}

// Slab sweep, including very long mouse or keyboard steps. The path, not just
// the endpoint, must remain on the allowed side of each shelf and closed gate.
double FFarmWalk::Sweep(const FVector2D& Origin, const FVector2D& Delta, int32& HitAxis) const
{
    HitAxis = INDEX_NONE;
    double Hit = 1.;
    for (const auto& Box : Limits)
    {
        double Enter = 0., Exit = Hit;
        int32 Face = INDEX_NONE;
        for (int32 I = 0; I < 2; ++I)
        {
            if (FMath::Abs(Delta[I]) < 1.e-10)
            {
                if (Origin[I] < Box.Min[I] || Origin[I] > Box.Max[I]) { Exit = -1.; break; }
                continue;
            }
            const double A = (Box.Min[I] - Origin[I]) / Delta[I];
            const double B = (Box.Max[I] - Origin[I]) / Delta[I];
            const double First = FMath::Min(A, B);
            if (First >= Enter) { Enter = First; Face = I; }
            Exit = FMath::Min(Exit, FMath::Max(A, B));
        }
        if (Face != INDEX_NONE && Enter <= Exit)
        {
            Hit = FMath::Max(0., Enter - FarmWalkMath::Tolerance / FMath::Abs(Delta[Face]));
            HitAxis = Face;
        }
    }
    return Hit;
}

FVector FFarmWalk::Move(const FVector& From, const FVector& To) const
{
    using namespace FarmWalkMath;
    if (To.ContainsNaN() || !Clear(From)) return From;
    const FVector Goal = To.BoundToBox(Min, Max);
    FVector2D P = XY(From), D = XY(Goal) - P;
    int32 Face = INDEX_NONE;
    for (int32 Pass = 0; Pass < 2; ++Pass)
    {
        const double T = Sweep(P, D, Face);
        P += D * T;
        if (Face == INDEX_NONE) break;
        D *= 1. - T;
        D[Face] = 0.;
    }
    // The straight display interpolation across the two slides must also be clear.
    const FVector2D Travel = P - XY(From);
    return FVector(XY(From) + Travel * Sweep(XY(From), Travel, Face), Goal.Z);
}

FFarmWalkShot FFarmWalk::Blend(const FFarmWalkShot& From, const FFarmWalkShot& To, double Alpha) const
{
    using namespace FarmWalkMath;
    int32 Face;
    if (Alpha >= 1. || !Clear(From.Eye) || !Clear(To.Eye) ||
        FVector::DistSquared(From.Eye, To.Eye) > 300. * 300. ||
        Sweep(XY(From.Eye), XY(To.Eye - From.Eye), Face) < 1.) return To;
    const double W = Ease(Alpha);
    FFarmWalkShot Shot = To;
    Shot.Eye = FMath::Lerp(From.Eye, To.Eye, W);
    // Preserve a level horizon at the +/-180 degree boundary.
    Shot.Look = From.Look + (To.Look - From.Look).GetNormalized() * W;
    Shot.Focus = FMath::Lerp(From.Focus, To.Focus, float(W));
    Shot.Fov = FMath::Lerp(From.Fov, To.Fov, float(W));
    Shot.Aisle = Aisle(Shot.Eye);
    return Shot;
}

// Continuous ray attenuation near corners. A hard ray/box intersection jumps
// when the segment just grazes an edge. Retain at least one separating axis
// from every box, plus a curved margin for interpolation between display frames.
double FFarmWalk::Reach(const FVector2D& Origin, const FVector2D& Delta) const
{
    double Scale = 1.;
    auto Limit = [](double Gap, double Inward)
    {
        if (Gap <= 0.) return 0.;
        const double Distance = Gap * Gap / (Gap + 5.);
        const double Forward = FMath::Max(0., Inward);
        return Distance / FMath::Sqrt(FMath::Square(25.) + Forward * Forward);
    };
    for (const auto& Box : Limits)
    {
        double Available = 0.;
        for (int32 I = 0; I < 2; ++I)
        {
            Available = FMath::Max3(Available, Limit(Box.Min[I] - Origin[I], Delta[I]),
                                               Limit(Origin[I] - Box.Max[I], -Delta[I]));
        }
        // Smooth lower bound on min(Scale, Available), equal to the minimum
        // outside a small transition band. Avoids a speed kink at the stop.
        const double Band = FMath::Min(.38, FMath::Min(Scale, Available));
        const double D = FMath::Abs(Scale - Available);
        Scale = FMath::Min(Scale, Available);
        if (D < Band) Scale -= FMath::Square(Band - D) / (4. * Band);
    }
    for (int32 I = 0; I < 2; ++I)
    {
        const double Gap = Delta[I] > 0. ? Max[I] - Origin[I] : Origin[I] - Min[I];
        Scale = FMath::Min(Scale, Limit(Gap, FMath::Abs(Delta[I])));
    }
    return Scale;
}

FFarmWalkShot FFarmWalk::Track(TConstArrayView<FFarmFrame> Replay, int32 Step, EFarmCamera Mode,
                               double OrbitSeconds) const
{
    using namespace FarmWalkMath;
    if (!Replay.IsValidIndex(Step)) return Tour(0.);
    const auto& Frame = Replay[Step];
    const FVector Target = Frame.Position;
    const double T = Frame.Time;
    auto At = [&](double Time) -> const FFarmFrame&
    {
        int32 Lo = 0, Hi = Replay.Num();
        while (Lo + 1 < Hi)
        {
            const int32 Mid = (Lo + Hi) / 2;
            if (Replay[Mid].Time <= Time) Lo = Mid;
            else Hi = Mid;
        }
        if (Hi < Replay.Num() && Time - Replay[Lo].Time > Replay[Hi].Time - Time) Lo = Hi;
        return Replay[Lo].SessionId == Frame.SessionId ? Replay[Lo] : Frame;
    };
    FVector2D Offset;
    double Lift = 37.;
    const bool Follow = Mode == EFarmCamera::Follow;
    const bool Orbit = Mode == EFarmCamera::Orbit;
    const bool Side = Mode == EFarmCamera::Stroll;
    if (Orbit)
    {
        // Constant azimuth rather than constant ellipse parameter. The short axis
        // fits the 0.90 m lane; a crane arc keeps the rotor guard inside the shot.
        const double Clock = Replay.Num() == 1 && OrbitSeconds >= 0. ? OrbitSeconds : T;
        const double Rate = .38;
        const double Angle = Clock * Rate;
        const double C = FMath::Cos(Angle), S = FMath::Sin(Angle);
        constexpr double Rx = 125., Ry = 25.;
        const double D = 1. / FMath::Sqrt(FMath::Square(C / Rx) + FMath::Square(S / Ry));
        Offset = FVector2D(-C, S) * D;
        // Choose the vertical side once per cross-section. Its weight vanishes
        // when changing sides, so a high-level pass never flips the camera.
        const double Crossing = (FMath::FloorToDouble(Angle / UE_DOUBLE_PI) + .5) * UE_DOUBLE_PI / Rate;
        const double Sign = At(Crossing).Position.Z > Max.Z - 95. ? -1. : 1.;
        Lift = FMath::Lerp(37., Sign * 94., FMath::Square(Offset.Y / Ry));
    }
    else
    {
        // Filter the observer only. The source times are irregular, so snapping
        // nine lookups to the nearest frames causes visible yaw steps in turns.
        // Integrate headings over their actual time intervals, not frame count.
        constexpr double Window = .58, Preview = 1.45;
        const double PullBand = Follow ? .16 : 0.;
        const double Lateral = Side ? 23. * FMath::Sin(T * .31) : 7.;
        const double Arm = Side ? -131. : -157.;
        FVector2D Heading = FVector2D::ZeroVector;
        // The current sample already caps the arm at zero penalty. A narrow aisle
        // can limit this extension before the nominal full length is reached.
        double Extension = 1.;
        if (Follow)
        {
            const auto Now = XY(Frame.Rotation.GetForwardVector()).GetSafeNormal();
            Extension = Reach(XY(Target), Now * Arm + LeftNormal(Now) * Lateral);
        }
        double Dolly = Extension;
        int32 First = Step;
        while (First > 0 && Replay[First-1].Time >= T - Preview) --First;
        for (int32 I = First; I < Replay.Num() && Replay[I].Time <= T + Preview; ++I)
        {
            const auto& F = Replay[I];
            if (F.SessionId != Frame.SessionId) continue;
            const auto Forward = XY(F.Rotation.GetForwardVector()).GetSafeNormal();
            const double Dt = F.Time - T;
            if (FMath::Abs(Dt) < Window)
            {
                const double Left = I ? F.Time - Replay[I-1].Time : 0.;
                const double Right = I+1 < Replay.Num() ? Replay[I+1].Time - F.Time : 0.;
                Heading += Forward * ((Left + Right) * FMath::Square(1. - FMath::Square(Dt / Window)));
            }
            // Pull in before the body turns out of a row. The smooth parabolic
            // envelope spreads a short corner constraint across the approach
            // and release, instead of suddenly climbing over a rotor at the lip.
            const double Penalty = FMath::Square(Dt / Preview);
            // Leave room for the largest possible reduction before pruning this sample.
            if (Penalty >= Dolly + .25 * PullBand) continue;
            const double SideArm = Side ? 23. * FMath::Sin(F.Time * .31) : 7.;
            const auto Desired = Forward * Arm + LeftNormal(Forward) * SideArm;
            const double Available = Reach(XY(F.Position), Desired);
            if (Available >= Extension) continue;
            // Ease each candidate once. Band <= min(PullBand, Available, Extension - Available)
            // keeps the current sample and the preview endpoints exact, independent of sample density.
            const double Band = 4. * PullBand * Available * (Extension - Available);
            Dolly = FMath::Min(Dolly, SoftLimit(Available + Penalty, Extension, Band));
        }
        if (Heading.SizeSquared() < 1.e-8) Heading = XY(Frame.Rotation.GetForwardVector());
        Heading = Heading.GetSafeNormal();
        Offset = Heading * Arm + LeftNormal(Heading) * Lateral;
        // The exact current sightline always has the final say.
        Offset *= FMath::Min(Dolly, Reach(XY(Target), Offset));
        if (Side) Lift = 19. + 23. * FMath::Sin(T * .42);
    }
    if (Orbit) Offset *= Reach(XY(Target), Offset);
    const double Distance = Offset.Size();
    if (!Orbit) Lift = FMath::Lerp(87., Lift, Ease((Distance - 31.) / (Side ? 96. : 119.)));
    // Soften the ceiling contact without ever moving through the overhead clearance.
    const double Z = Follow ? FMath::Max(Min.Z, SoftLimit(Target.Z + Lift, Max.Z, 10.))
                            : FMath::Clamp(Target.Z + Lift, Min.Z, Max.Z);
    FFarmWalkShot Shot;
    Shot.Eye = FVector(XY(Target) + Offset, Z);
    const FVector Sight = Target - Shot.Eye;
    Shot.Look = Sight.Rotation();
    Shot.Focus = float(Sight.Size());
    const double Zoom = Ease((100. - Shot.Focus) / 40.);
    Shot.Fov = float(FMath::Lerp(Orbit ? 86. : (Side ? 79. : 73.), 108., Zoom));
    // Side inspection keeps a small lead on the gimbal being viewed.
    if (Side) Shot.Look.Yaw += 7. * FMath::Sin(T * .31) * (1. - Zoom);
    Shot.Aisle = Aisle(Target);
    Shot.Progress = Replay.Num() > 1 ? float(Step) / (Replay.Num() - 1) : 0.f;
    return Shot;
}

bool FFarmWalk::InterpolateTrack(FFarmWalkShot& Shot, const FFarmWalkShot& Next,
                                 const FVector& Target, double Fraction) const
{
    using namespace FarmWalkMath;
    int32 Face;
    if (!(Fraction > 0. && Fraction < 1.) || !Clear(Shot.Eye) || !Clear(Next.Eye) ||
        FVector::DistSquared(Shot.Eye, Next.Eye) > 120. * 120. ||
        Shot.Look.Quaternion().AngularDistance(Next.Look.Quaternion()) > FMath::DegreesToRadians(25.) ||
        Sweep(XY(Shot.Eye), XY(Next.Eye - Shot.Eye), Face) < 1.) return false;
    const auto Eye = FMath::Lerp(Shot.Eye, Next.Eye, Fraction);
    const auto Sight = Target - Eye;
    if (Sight.SizeSquared() <= 40. * 40. || Sweep(XY(Eye), XY(Sight), Face) < 1.) return false;
    // Keep the reference route, including the short arc at +/-180 degrees.
    Shot.Eye = Eye;
    Shot.Look += (Next.Look - Shot.Look).GetNormalized() * Fraction;
    Shot.Focus = FMath::Lerp(Shot.Focus, Next.Focus, float(Fraction));
    Shot.Fov = FMath::Lerp(Shot.Fov, Next.Fov, float(Fraction));
    return true;
}

bool FFarmWalk::Check(const FString& Output, FString& Error, TConstArrayView<FFarmFrame> Replay) const
{
    using namespace FarmWalkMath;
    Error.Reset();
    if (Sections.IsEmpty() || Output.IsEmpty())
    {
        Error = TEXT("没有验证路径或输出目录");
        return false;
    }
    FString Rows = TEXT("mode,frame,seconds,aisle,progress,x_cm,y_cm,z_cm,pitch,yaw,hfov,focus_cm,step_cm,step_deg,clear\n");
    FString Legs = TEXT("section,aisle,start_s,end_s,x0_m,y0_m,x1_m,y1_m,length_m,yaw_change_deg\n");
    int32 Changes = 0, Violations = 0, Blended = 0, Held = 0;
    TSet<int32> Covered;
    int32 Last = INDEX_NONE;
    for (const auto& S : Sections)
    {
        const auto B = S.At(1.);
        if (S.Lane != INDEX_NONE)
        {
            const auto& L = Lanes[S.Lane];
            if (FMath::Min(S.Start.X, B.X) <= L.West + Tolerance &&
                FMath::Max(S.Start.X, B.X) >= L.East - Tolerance &&
                FMath::Abs(S.Start.Y - L.Y) < Tolerance && FMath::Abs(B.Y - L.Y) < Tolerance)
                Covered.Add(S.Lane);
            if (Last != INDEX_NONE && Last != S.Lane) ++Changes;
            Last = S.Lane;
        }
        const TCHAR* Kind = S.Lane != INDEX_NONE ? TEXT("aisle") : S.Sweep == 0 ? TEXT("cross") :
                            S.Radius > 0 ? TEXT("turn") : TEXT("look_back");
        Legs += FString::Printf(TEXT("%s,%s,%.6f,%.6f,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f\n"),
            Kind, S.Lane != INDEX_NONE ? *Lanes[S.Lane].Id : TEXT(""), S.Time, S.Time + S.Duration,
            S.Start.X * .01, -S.Start.Y * .01, B.X * .01, -B.Y * .01, S.Length * .01,
            -FMath::RadiansToDegrees(S.Sweep));
    }
    auto CheckShot = [&](const TCHAR* Mode, const FFarmWalkShot& Shot, int32 Index, double Time,
                         const FFarmWalkShot* Prior, const FFarmFrame* Frame)
    {
        int32 Face;
        bool Valid = Clear(Shot.Eye) && !Shot.Look.ContainsNaN() && Shot.Fov > 0 && Shot.Fov < 180;
        double StepCm = 0., StepDeg = 0.;
        if (Prior)
        {
            StepCm = FVector::Distance(Prior->Eye, Shot.Eye);
            StepDeg = FMath::RadiansToDegrees(Prior->Look.Quaternion().AngularDistance(Shot.Look.Quaternion()));
            Valid &= Sweep(XY(Prior->Eye), XY(Shot.Eye - Prior->Eye), Face) >= 1.;
            if (!Frame) Valid &= StepCm <= 3. && StepDeg <= 2.;
        }
        if (Frame)
        {
            const FVector Relative = Frame->Position - Shot.Eye;
            Valid &= Shot.Focus > 40 && Sweep(XY(Shot.Eye), XY(Relative), Face) >= 1.;
            Valid &= FVector::DotProduct(Shot.Look.Vector(), Relative.GetSafeNormal()) > .98;
        }
        if (!Valid)
        {
            if (!Violations) Error = FString::Printf(TEXT("镜头 %s 在第 %d 帧可能受阻或跳变"), Mode, Index);
            ++Violations;
        }
        if (!Valid || !Prior || !(Index % 6) || Shot.Progress == 1.)
            Rows += FString::Printf(TEXT("%s,%d,%.6f,%s,%.6f,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%.2f,%.4f,%.4f,%d\n"),
                Mode, Index, Time, *Shot.Aisle, Shot.Progress, Shot.Eye.X, Shot.Eye.Y, Shot.Eye.Z,
                Shot.Look.Pitch, Shot.Look.Yaw, Shot.Fov, Shot.Focus, StepCm, StepDeg, int32(Valid));
    };
    FFarmWalkShot Prior;
    for (int32 I = 0, Count = FMath::CeilToInt(Seconds * 60); I <= Count; ++I)
    {
        const double T = FMath::Min(Seconds, I / 60.);
        const auto Shot = Tour(T);
        CheckShot(TEXT("tour"), Shot, I, T, I ? &Prior : nullptr, nullptr);
        Prior = Shot;
    }
    for (auto Mode : {EFarmCamera::Follow, EFarmCamera::Stroll, EFarmCamera::Orbit})
    {
        const TCHAR* Name = Mode == EFarmCamera::Follow ? TEXT("follow") :
                            Mode == EFarmCamera::Stroll ? TEXT("stroll") : TEXT("orbit");
        for (int32 I = 0; I < Replay.Num(); ++I)
        {
            const auto& F = Replay[I];
            const bool Related = I && F.SessionId == Replay[I-1].SessionId && F.Time >= Replay[I-1].Time &&
                                 F.Time - Replay[I-1].Time <= .1;
            const auto Shot = Track(Replay, I, Mode);
            if (Related && Mode != EFarmCamera::Stroll)
            {
                for (double Fraction : {.25, .5, .75})
                {
                    auto Between = Prior;
                    const FVector Target = FMath::Lerp(Replay[I-1].Position, F.Position, Fraction);
                    if (InterpolateTrack(Between, Shot, Target, Fraction))
                    {
                        ++Blended;
                        const auto Sight = Target - Between.Eye;
                        if (!Clear(Between.Eye) || FVector::DotProduct(Between.Look.Vector(), Sight.GetSafeNormal()) <= .98 ||
                            FMath::Abs(Between.Focus - Sight.Size()) > 1.)
                        {
                            if (!Violations) Error = FString::Printf(TEXT("镜头 %s 在第 %d 帧之间偏离机体"), Name, I);
                            ++Violations;
                        }
                    }
                    else ++Held;
                }
            }
            CheckShot(Name, Shot, F.Index, F.Time, Related ? &Prior : nullptr, &F);
            Prior = Shot;
        }
    }
    if (Covered.Num() != Lanes.Num() || Changes != Lanes.Num() - 1)
        Error = TEXT("未完整穿行所有通道");
    const FString Base = Output / (TEXT("walk-") + Label);
    const auto Encoding = FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM;
    if (!FFileHelper::SaveStringToFile(Legs, *(Base + TEXT("-legs.csv")), Encoding) ||
        !FFileHelper::SaveStringToFile(Rows, *(Base + TEXT("-shots.csv")), Encoding))
        Error = TEXT("无法写入巡游检查记录");
    UE_LOG(LogFarm, Display, TEXT("WalkCheck %s, %.3fs, full aisles %d/%d, changes %d, source states %d, violations %d, %s"),
        *Label, Seconds, Covered.Num(), Lanes.Num(), Changes, Replay.Num(), Violations, Error.IsEmpty() ? TEXT("passed") : *Error);
    UE_LOG(LogFarm, Display, TEXT("WalkCheck adjacent follow/orbit samples blended=%d held=%d"), Blended, Held);
    return Error.IsEmpty();
}
