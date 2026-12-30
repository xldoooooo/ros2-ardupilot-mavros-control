#include "LabBuilder.h"

namespace LabGeometry
{
struct FWriter
{
    FProcMeshSection& Part;
    const FTransform& Pose;
    FColor Color;
    FVector InvScale;
    bool Mirrored;

    FWriter(FLabBuilder& Builder, ELabMat Mat, uint32 RGB)
        : Part(Builder.Sections[int32(Mat)]), Pose(Builder.Transform),
          Color(uint8(RGB >> 16), uint8(RGB >> 8), uint8(RGB), 255),
          InvScale(FTransform::GetSafeScaleReciprocal(Pose.GetScale3D())),
          Mirrored(Pose.GetDeterminant() < 0)
    {}

    uint32 Next() const { return Part.ProcVertexBuffer.Num(); }

    void Point(FVector P, FVector N, FVector T, FVector2D UV)
    {
        auto& V = Part.ProcVertexBuffer.AddDefaulted_GetRef();
        V.Position = Pose.TransformPosition(P);
        V.Normal = Pose.TransformVectorNoScale(N * InvScale).GetSafeNormal();
        V.Tangent = FProcMeshTangent(Pose.TransformVector(T).GetSafeNormal(), Mirrored);
        V.UV0 = UV;
        V.Color = Color;
        Part.SectionLocalBox += V.Position;
    }

    // Local faces use outward cross products. UE uses clockwise triangle indices.
    void Face(uint32 A, uint32 B, uint32 C)
    {
        if (!Mirrored) Swap(B, C);
        Part.ProcIndexBuffer.Append({A, B, C});
    }

    void Plane(FVector A, FVector B, FVector C, const FVector* D = nullptr)
    {
        const FVector N = ((B - A) ^ (C - A)).GetSafeNormal(1.e-24);
        if (N.IsZero()) return;
        const FVector U = (B - A).GetSafeNormal(1.e-24);
        const FVector V = N ^ U;
        const uint32 Start = Next();
        Point(A, N, U, {0, 0});
        Point(B, N, U, {(B - A).Size(), 0});
        Point(C, N, U, {(C - A) | U, (C - A) | V});
        Face(Start, Start + 1, Start + 2);
        if (D)
        {
            Point(*D, N, U, {(*D - A) | U, (*D - A) | V});
            Face(Start, Start + 2, Start + 3);
        }
    }

    void Rectangle(FVector Origin, FVector U, FVector V)
    {
        const FVector D = Origin - U + V;
        Plane(Origin - U - V, Origin + U - V, Origin + U + V, &D);
    }
};
}

void FLabBuilder::Quad(FVector A, FVector C1, FVector C2, FVector D, uint32 RGB, ELabMat Mat)
{
    LabGeometry::FWriter(*this, Mat, RGB).Plane(A, C1, C2, &D);
}

void FLabBuilder::Box(FVector Center, FVector FullSize, uint32 RGB, ELabMat Mat, FRotator R, double Bevel)
{
    const FVector Half = FullSize * .5;
    if (Half.GetMin() <= 0) return;
    Bevel = FMath::Clamp(Bevel, 0., Half.GetMin() * .99);
    const FVector Inner = Half - FVector(Bevel);
    const FQuat Q = R.Quaternion();
    const FVector Axis[] = {Q.GetAxisX(), Q.GetAxisY(), Q.GetAxisZ()};
    LabGeometry::FWriter Out(*this, Mat, RGB);
    for (int32 I = 0; I < 3; ++I)
    {
        const int32 J = (I + 1) % 3, K = (I + 2) % 3;
        for (int32 S : {-1, 1})
        {
            Out.Rectangle(Center + Axis[I] * (S * Half[I]), Axis[J] * (S * Inner[J]), Axis[K] * Inner[K]);
            if (Bevel <= 0) continue;
            // Four strips parallel to axis I bridge the inset faces.
            for (int32 T : {-1, 1})
            {
                const FVector U = Axis[J] * S, V = Axis[K] * T;
                const FVector Edge = Center + U * (Inner[J] + .5 * Bevel) + V * (Inner[K] + .5 * Bevel);
                Out.Rectangle(Edge, Axis[I] * (-S * T * Inner[I]), (V - U) * (.5 * Bevel));
            }
        }
    }
    if (Bevel <= 0) return;
    for (int32 X : {-1, 1})
        for (int32 Y : {-1, 1})
            for (int32 Z : {-1, 1})
            {
                const FVector Corner = Center + Q.RotateVector(Inner * FVector(X, Y, Z));
                FVector A = Corner + Axis[0] * (X * Bevel), B = Corner + Axis[1] * (Y * Bevel);
                if (X * Y * Z < 0) Swap(A, B);
                Out.Plane(A, B, Corner + Axis[2] * (Z * Bevel));
            }
}

void FLabBuilder::Rod(FVector A, FVector End, double Radius, uint32 RGB, ELabMat Mat, int32 Sides)
{
    const FVector Axis = (End - A).GetSafeNormal();
    if (Radius <= 0 || Axis.IsZero() || Sides < 3) return;
    const double Length = (End - A).Size();
    FVector U, V;
    Axis.FindBestAxisVectors(U, V);
    V = Axis ^ U;
    LabGeometry::FWriter Out(*this, Mat, RGB);
    const uint32 Base = Out.Next();
    for (int32 I = 0; I <= Sides; ++I)
    {
        const double Angle = 2. * UE_DOUBLE_PI * I / Sides;
        const double C = FMath::Cos(Angle), S = FMath::Sin(Angle);
        const FVector N = U * C + V * S, T = Axis ^ N;
        const FVector P = A + N * Radius, Q = End + N * Radius;
        const uint32 Index = Out.Next();
        Out.Point(P, N, T, {Angle * Radius, 0});
        Out.Point(Q, N, T, {Angle * Radius, Length});
        if (I)
        {
            Out.Face(Index - 4, Index, Index + 1);
            Out.Face(Index - 4, Index + 1, Index - 3);
        }
        if (I == Sides) break;
        // Separate flat cap normals from the curved wall. The caps share their rim vertices.
        Out.Point(P, -Axis, U, {Radius * C, -Radius * S});
        Out.Point(Q, Axis, U, {Radius * C, Radius * S});
        if (I >= 2)
        {
            Out.Face(Base + 2, Index + 2, Index - 2);
            Out.Face(Base + 3, Index - 1, Index + 3);
        }
    }
}

void FLabBuilder::Ring(FVector Center, FVector Normal, double Radius, double TubeRadius,
                       uint32 RGB, ELabMat Mat, int32 Sides)
{
    if (Radius <= 0 || TubeRadius <= 0 || Sides < 3 || !Normal.Normalize()) return;
    FVector U, V;
    Normal.FindBestAxisVectors(U, V);
    V = Normal ^ U;
    LabGeometry::FWriter Out(*this, Mat, RGB);
    constexpr int32 TubeSides = 8;
    for (int32 I = 0; I <= Sides; ++I)
    {
        const double Angle = 2. * UE_DOUBLE_PI * I / Sides;
        const FVector Radial = U * FMath::Cos(Angle) + V * FMath::Sin(Angle);
        const FVector T = Normal ^ Radial;
        for (int32 J = 0; J <= TubeSides; ++J)
        {
            const double Arc = 2. * UE_DOUBLE_PI * J / TubeSides;
            const FVector N = Radial * FMath::Cos(Arc) + Normal * FMath::Sin(Arc);
            const uint32 Index = Out.Next();
            Out.Point(Center + Radial * Radius + N * TubeRadius, N, T, {Angle * Radius, Arc * TubeRadius});
            if (!I || !J) continue;
            const uint32 Start = Index - TubeSides - 2;
            Out.Face(Start, Index - 1, Index);
            Out.Face(Start, Index, Start + 1);
        }
    }
}
