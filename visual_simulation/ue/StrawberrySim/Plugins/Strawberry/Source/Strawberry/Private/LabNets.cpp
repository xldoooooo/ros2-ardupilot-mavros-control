#include "LabBuilder.h"

// Use a continuous cloth coordinate system over each drape. The knot pitch stays
// constant through patch boundaries and compresses in the gathered end curtain.
namespace LabCloth
{
template <class FSurface>
void Drape(FLabBuilder& B, int Columns, double Width, FSurface Eval)
{
    constexpr int Rows = 26;
    auto& Section = B.Sections[int32(ELabMat::Net)];
    for (int I=0; I<Columns; ++I)
    {
        const double U = double(I)/Columns, S = double(I+1)/Columns;
        for (int J=0; J<Rows; ++J)
        {
            const double V = double(J)/Rows, T = double(J+1)/Rows;
            const int Start = Section.ProcVertexBuffer.Num();
            B.Quad(Eval(U,V),Eval(S,V),Eval(S,T),Eval(U,T),0xF6F0E3,ELabMat::Net);
            auto& Vertices = Section.ProcVertexBuffer;
            Vertices[Start].UV0 = {U*Width,V*249};
            Vertices[Start+1].UV0 = {S*Width,V*249};
            Vertices[Start+2].UV0 = {S*Width,T*249};
            Vertices[Start+3].UV0 = {U*Width,T*249};
        }
    }
    for (double V : {0.,1.})
        for (int I=0; I<Columns; ++I)
            B.Rod(Eval(double(I)/Columns,V),Eval(double(I+1)/Columns,V),
                  V==0 ? .59 : .45,0xE9E3D5,ELabMat::Paint,6);
    for (double U : {0.,1.})
        for (int J=0; J<Rows; ++J)
            B.Rod(Eval(U,double(J)/Rows),Eval(U,double(J+1)/Rows),.45,0xE7DFCC,ELabMat::Paint,8);
}
}

void LabNets(FLabBuilder& B)
{
    for (double Y : {28.,772.})
    {
        auto Sheet = [Y](double U, double V)
        {
            const double X = U*1080., D = 1-V;
            const double A = X*.043+V*2.4+Y;
            const double Sag = FMath::Square(FMath::Sin(PI*U*54));
            const double Wave = FMath::Sin(A)+.38*FMath::Sin(A*2.7+V);
            const double Hem = FMath::Exp(-13*V);
            const double Sweep = D*(3.8*Wave+1.74*FMath::Sin(.15*X+4*V)) + Hem*3;
            return FVector(370+X+D*3.7*FMath::Sin(.021*X+V*4),
                           Y+(Y<400?1:-1)*Sweep,
                           2.7+247.8*V-1.9*Sag*FMath::Pow(V,12.)+5.1*Wave*V*D+Hem*(.8+.7*Wave));
        };
        LabCloth::Drape(B,216,1080,Sheet);
        for (int I=0;I<=54;++I)
            B.Ring({370.+I*20,Y,252},{1,0,0},3.55,.28,0xC7C5C0,ELabMat::Metal,8);
    }
    auto Fold = [](double U, double V)
    {
        const double D = 1-V;
        const double Phase = U*PI*14 + D*1.4*FMath::Sin(PI*U*3+4*V);
        return FVector(1450+(5+D*2)*FMath::Sin(Phase)+D*D*7,
                       30+U*(67+D*12)+D*3*FMath::Cos(Phase*.5),
                       2.9+247.6*V + D*D*1.4*FMath::Square(FMath::Sin(Phase)));
    };
    LabCloth::Drape(B,70,184,Fold);
    for (int I=0;I<14;++I)
        B.Ring({1450,32.5+I*4.8,252},{0,1,0},3.55,.29,0xC7C5C0,ELabMat::Metal,8);
}
