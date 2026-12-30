#include "LabBuilder.h"
#include "Math/RotationMatrix.h"

namespace LabWorkstation
{
using M = ELabMat;
constexpr uint32 Shell = 0xEEEFEF, Snow = 0xFAFAF8, Pearl = 0xDCE2EA, Alloy = 0xA0AEBD,
                 Steel = 0x536477, Ink = 0x141B25, Ice = 0x70BAFF, Frost = 0xBCEBFF;

// Coordinates in cm from the rear corner at the desk. Looking through the large
// side panel, U goes left to right and V points through the motherboard.
static FVector P(double U, double V, double H)
{
    return {333.0 - U, 720.5 + V, 76.0 + H};
}

struct FCase
{
    FLabBuilder& B;

    void Block(double U, double V, double H, double W, double D, double Tall, uint32 Tint,
               M Finish = M::Paint, double Edge = 0)
    {
        B.Box(P(U,V,H), {W,D,Tall}, Tint, Finish, FRotator::ZeroRotator, Edge);
    }

    // Each row of these compact faceplate stencils is a 3-bit octal digit.
    static int Glyph(char Ch)
    {
        switch (Ch)
        {
        case 'A': return 025755;
        case 'C': return 074447;
        case 'D': return 065556;
        case 'E': return 074747;
        case 'G': return 074557;
        case 'I': return 072227;
        case 'K': return 055655;
        case 'L': return 044447;
        case 'M': return 057755;
        case 'N': return 057775;
        case 'O': return 075557;
        case 'P': return 075744;
        case 'R': return 075765;
        case 'S': return 074717;
        case 'T': return 072222;
        case 'U': return 055557;
        case 'V': return 055552;
        case 'W': return 055775;
        case 'X': return 055255;
        case 'Z': return 071247;
        case 'Y': return 055222;
        case '0': return 075557;
        case '3': return 071717;
        case '5': return 074717;
        case '2': return 071747;
        case '6': return 074757;
        case '7': return 071111;
        case '9': return 075717;
        default: return 0;
        }
    }

    void Label(const char* Text, double U, double V, double H, double Pitch,
               uint32 Tint, M Finish = M::Paint)
    {
        for (; *Text; ++Text, U += 4*Pitch)
        {
            const int Bits = Glyph(*Text);
            for (int Row = 0; Row < 5; ++Row)
            {
                const int Mask = (Bits >> (12 - 3*Row)) & 7;
                for (int Col = 0; Col < 3; )
                {
                    if (!(Mask & (4 >> Col))) { ++Col; continue; }
                    const int Start = Col++;
                    while (Col < 3 && (Mask & (4 >> Col))) ++Col;
                    Block(U + (Start + Col - 1)*Pitch*.5, V, H - Row*Pitch,
                          (Col-Start)*Pitch, .012, Pitch, Tint, Finish);
                }
            }
        }
    }

    void Cable(FVector A, FVector B1, FVector B2, FVector D, double Radius, uint32 Tint, int Steps=16)
    {
        FVector Last = A;
        for (int I = 1; I <= Steps; ++I)
        {
            const double T = double(I)/Steps, S = 1-T;
            const FVector Next = A*(S*S*S) + B1*(3*S*S*T) + B2*(3*S*T*T) + D*(T*T*T);
            const FVector Lip = (Next-Last).GetSafeNormal()*(Radius*.13);
            B.Rod(Last-Lip, Next+Lip, Radius, Tint, M::Rubber, 10);
            Last = Next;
        }
    }

    // 120 mm fan cassette. Local axis N faces the open space in the case.
    void Fan(FVector C, FVector R, FVector Up, FVector N, bool Lit)
    {
        const auto Square = [&](FVector At, double W, double H, double D, uint32 Tint, M Finish)
        {
            B.Box(At, {W,H,D}, Tint, Finish, FRotationMatrix::MakeFromXY(R,Up).Rotator(), .09);
        };
        const auto Disk = [&](double Depth, double Radius, double Thick, uint32 Tint, M Finish)
        {
            B.Rod(C+N*Depth, C+N*(Depth+Thick), Radius, Tint, Finish, 36);
        };
        Square(C-N*1.17, 11.94,11.94,.26, Pearl, M::Paint);
        Disk(-1.06, 5.78, .1, Lit ? 0x588CD3 : 0x687886, M::Paint);
        B.Ring(C+N*.86, N, 5.58, .28, Shell, M::Paint, 40);
        B.Ring(C+N*.95, N, 5.29, .17, Lit ? Ice : Alloy, Lit ? M::Breathe : M::Metal, 40);
        for (int Side : {-1,1})
        {
            Square(C+R*(Side*5.79), .36,11.86,2.48, Shell, M::Paint);
            Square(C+Up*(Side*5.79), 11.28,.36,2.48, Shell, M::Paint);
            for (int Sign : {-1,1})
            {
                const FVector Corner = C + R*(Side*5.16) + Up*(Sign*5.16);
                Square(Corner, 1.42,1.42,2.42, Pearl, M::Paint);
                B.Rod(Corner+N*1.2, Corner+N*1.28, .24, Alloy, M::Metal);
                B.Rod(Corner+N*1.27, Corner+N*1.29, .1, Steel, M::Rubber, 6);
                if (Lit)
                    B.Rod(Corner-R*(Side*2.12)+N*1.26, Corner-Up*(Sign*2.12)+N*1.26,
                          .055, Frost, M::Breathe, 6);
            }
        }
        // Sweep and twist from the hub to the rim. Orient both disc directions
        // explicitly, as the intake and exhaust units use opposite mountings.
        const double Handedness = ((R ^ Up) | N) > 0 ? 1 : -1;
        for (int Blade = 0; Blade < 9; ++Blade)
        {
            const auto Vane = [&](double T, double Side)
            {
                const double Radius = 1.74 + T*3.49;
                const double Angle = Blade*(2.0*UE_DOUBLE_PI/9) - .36*T*T + Side*(.31-.071*T);
                return C + (R*FMath::Cos(Angle) + Up*FMath::Sin(Angle))*Radius +
                       N*(Side*(.42-.17*T) + .1*T*T);
            };
            FVector A = Vane(0,-Handedness), D = Vane(0,Handedness);
            for (int Strip = 1; Strip <= 6; ++Strip)
            {
                const FVector E = Vane(Strip/6.,-Handedness), F = Vane(Strip/6.,Handedness);
                B.Quad(A,E,F,D,Lit ? 0x4385D4 : 0xBDC6D1, Lit ? M::Breathe : M::Paint);
                B.Quad(D,F,E,A,Pearl);
                A = E;
                D = F;
            }
        }
        Disk(-.86, 1.89, 1.82, Pearl, M::Paint);
        Disk(.95, 1.66, .13, Lit ? 0x609AE1 : Alloy, M::Metal);
        B.Ring(C+N*1.05, N, 1.73, .21, Lit ? Frost : Shell, Lit ? M::Breathe : M::Paint);
        B.Ring(C+N*1.09, N, 1.44, .023, Lit ? Ice : Steel, M::Metal);
    }

    void Chassis()
    {
        for (int X : {3,43})
            for (int Y : {3,26})
                Block(X,Y,.65, 4.4,4.3,1.3, Pearl,M::Rubber,.32);
        Block(23,14.5,2.45, 46,29,2.58, Shell,M::Paint,.24);
        Block(23,14.5,48.2, 46,29,1.56, Shell,M::Paint,.23);
        Block(23,14.55,49.02, 44.7,27.8,.12, Steel,M::Metal);
        for (int Slat = 0; Slat < 84; ++Slat)
            Block(1.07+.528*Slat,14.55,49.10, .44,27.56,.09, Pearl,M::Metal);
        Block(.31,14.5,25.55, .56,29,43.74, Shell);
        Block(23,28.7,25.55, 46,.6,43.74, Shell);
        Block(23,23.55,25.55, 45.35,9.85,43.74, Pearl);
        Block(23,18.33,25.55, 44.5,.55,43.6, Snow);
        for (int Slat = 0; Slat < 34; ++Slat)
            Block(.61,8.5,4.5+Slat, .1,13,.235, Steel,M::Metal);
        for (int Port = 0; Port < 4; ++Port)
        {
            const double Y = 12+2.8*Port;
            Block(46.01,Y,2.46, .06,1.65,.67, Ink,M::Rubber);
            Block(46.05,Y,2.36, .04,1.2,.2, Port == 2 ? Ice : Alloy);
        }
        B.Rod(P(45.98,24,2.42),P(46.13,24,2.42),.77,Alloy,M::Metal,24);
        B.Ring(P(46.15,24,2.42),FVector::XAxisVector,.6,.052,Frost,M::Glow);
        for (double U : {11.,23.,35.})
        {
            Fan(P(U,8.6,5.11), -FVector::XAxisVector,FVector::YAxisVector,FVector::ZAxisVector,false);
            Fan(P(U,8.6,42.76), -FVector::XAxisVector,FVector::YAxisVector,-FVector::ZAxisVector,true);
        }
        for (double H : {10.9,22.9,34.9})
        {
            Fan(P(37.2,16.72,H), -FVector::XAxisVector,FVector::ZAxisVector,-FVector::YAxisVector,true);
            for (double V : {15.94,16.36,16.78})
                B.Rod(P(43.21,V,H-5.5),P(43.21,V,H+5.5),.069,Ice,M::Breathe,6);
        }
        for (double H : {26.6,38.6})
            Fan(P(2,8.61,H), FVector::YAxisVector,FVector::ZAxisVector,-FVector::XAxisVector,false);
        Block(23,8.6,45.72, 38.6,12.8,3.33, Snow,M::Paint,.22);
        Block(23,2.33,42.76, 36,.53,2.46, Pearl,M::Paint,.11);
        Block(23,2.04,42.81, 35.5,.088,.18, Ice,M::Breathe);
        Label("V36 AMG",5.52,2.168,46.14,.31,Steel,M::Metal);
        Label("VALKYRIE",34.04,1.99,42.46,.13,Steel,M::Metal);
        // Low-iron tempered glass, exposed cyan cut edges, opaque gasket on the posts.
        Block(23,.24,25.56, 45.88,.36,43.70,0xC1DDFF,M::Glass);
        Block(45.78,14.7,25.56, .36,28.5,43.70,0xC1DDFF,M::Glass);
        Block(45.84,.23,25.56, .15,.15,43.72,0x9EC1CB,M::Metal);
        for (double Z : {3.81,47.33})
        {
            Block(23,.22,Z, 45.92,.48,.14,Alloy,M::Metal);
            Block(45.78,14.72,Z, .45,28.52,.14,Alloy,M::Metal);
        }
        for (double Z : {5.,46.})
            B.Rod(P(1,.53,Z),P(1,.02,Z),.31,Alloy,M::Metal);
    }

    void Motherboard()
    {
        Block(16.2,17.60,26.1, 24.5,.53,29.9, Pearl,M::Paint,.08);
        for (int Slot = 0; Slot < 2; ++Slot)
        {
            const double U = 21.55 + Slot*1.63;
            Block(U,16.8,30.55, 1.2,1.21,14.8, Steel);
            Block(U,15.15,30.55, .88,3.3,14.2, Ink,M::Rubber,.16);
            for (int Notch = 0; Notch < 6; ++Notch)
                Block(U,13.48,32+Notch*.58, .63,.08,.17,0x3B4351);
            Block(U,13.47,28.81, .22,.07,1.75,Alloy,M::Metal);
        }
        for (int Chip = 0; Chip < 10; ++Chip)
        {
            Block(9+Chip*1.08,16.94,37.78, .9,.8,.88,Ink);
            const double H = 22.4+Chip*1.56;
            B.Rod(P(24.6,17.1,H),P(24.6,16.27,H),.43,Alloy,M::Metal);
            Block(26.02,16.5,H, 1.18,1.62,1.1, Steel);
        }
        for (int Slot = 0; Slot < 3; ++Slot)
            Block(14,16.89,12.61+Slot*2.21, 16,.85,.72, Steel);
        Block(13,15.99,39.63, 12.67,2.63,2.4, Alloy,M::Metal,.14);
        Block(6.94,15.26,30.95, 5.95,3.6,14.8, Pearl,M::Metal,.21);
        for (int Fin = 0; Fin < 7; ++Fin)
            B.Rod(P(4.54,13.41,31.29-Fin*.76),P(9.21,13.41,27.55-Fin*.76),.079,Steel,M::Metal,6);
        Label("ROG",5.01,13.42,35.22,.33,Frost,M::Glow);
        Block(29.01,17.98,29.68, 2.34,.27,14.92,Steel,M::Rubber,.09);
        for (int Wire = 0; Wire < 9; ++Wire)
        {
            const double Z = 28.22+.33*Wire;
            Cable(P(26.11,16.41,Z), P(26.22,9.53,Z), P(34.85,13.43,Z-.69),
                  P(29.46,18.35,Z-.84), .154, Shell);
        }
    }

    void Graphics()
    {
        Block(16.7,10.15,16.38, 31.45,13.62,4.6,Ink,M::Rubber,.24);
        Block(16.7,10.15,18.81, 31.42,13.62,.31,0x252D39,M::Metal,.095);
        for (int Fin = 0; Fin < 89; ++Fin)
            Block(2.02+Fin*.337,3.27,17.87, .069,.31,1.12, Steel,M::Metal);
        Block(15.5,3.134,15.88, 27.2,.51,2.06, 0x141821,M::Paint,.12);
        Block(31.46,10.41,16.7, 2.22,13.2,2.73,0x2B3545,M::Metal,.17);
        for (int Stripe = 0; Stripe < 12; ++Stripe)
            Block(25+Stripe*.45,10.96,19, .27,7,.091,Ink);
        for (int Stripe = 0; Stripe < 4; ++Stripe)
            Block(16+Stripe*.78,5.58,19, .52,3-Stripe*.4,.067,Alloy);
        Label("RADEON",21.04,2.851,16.54,.286,Shell,M::Screen);
        Label("VASTARMOR",3.25,2.851,16.4,.204,Pearl);
        for (int Plug = 0; Plug < 2; ++Plug)
        {
            const double Base = 12.44+Plug*2.18;
            Block(Base+.72,3.16,18.39, 1.96,1.52,1.16,Pearl,M::Paint,.08);
            for (int Wire = 0; Wire < 5; ++Wire)
            {
                const double U = Base+.34*Wire;
                Cable(P(U,2.66,18.41),P(U,.53,18.24),P(U,.76,11.37),P(U,4.71,11.37),.161,Snow);
                Cable(P(U,4.71,11.37),P(U,10,11.37),P(U+7,11,9.8),P(U+9,18.56,10.7),.161,Pearl);
            }
        }
        // Support from the fixed bridge between the lower fans.
        Block(29,8.6,10.24, .51,.63,7.74, Pearl,M::Metal);
        Block(29,8.6,6.48, .66,2.14,.22, Alloy,M::Metal);
    }

    // Recreate the VK Studio 480 x 480 dashboard with vector primitives.
    // These are illustrative values from the reference, not live telemetry.
    void Display()
    {
        constexpr uint32 Cyan = 0x42E8D0, Apricot = 0xFFAB66, White = 0xF1F7FF;
        constexpr double Scale = .015;
        Block(14.41,6.63,29.24, 7.83,.17,8.28, 0x141C2A,M::Rubber,.071);
        Block(14.41,6.52,29.45, 7.2,.064,7.2, 0x080E18,M::Screen);
        const auto Rect = [&](int X, int Y, int W, int H, uint32 Color, double Depth = 6.46)
        {
            Block(10.81+(X+W*.5)*Scale, Depth, 33.05-(Y+H*.5)*Scale, W*Scale,.015,H*Scale,Color,M::Screen);
        };
        const auto Words = [&](const char* Text, int X, int Y, int Step, uint32 Color)
        {
            Label(Text,10.81+X*Scale,6.42,33.05-Y*Scale,Step*Scale,Color,M::Screen);
        };
        Rect(239,30,2,262,0x324965);
        Rect(24,310,432,2,0x324965);
        for (int Side = 0; Side < 2; ++Side)
        {
            const int X = 24+237*Side;
            const uint32 Accent = Side ? Apricot : Cyan;
            Rect(X,36,8,8,Accent);
            Words(Side ? "GPU" : "CPU", X+21,30,4,Accent);
            Words(Side ? "RX 9070 XT" : "RYZEN 9950X", X+79,32,3,Pearl);
            Words(Side ? "36" : "52", X+6,72,13,White);
            Words("C", X+102,72,5,Pearl);
            Rect(X+90,70,6,6,Pearl);
            Words(Side ? "5W" : "57W", X+126,103,6,Accent);
            Words("LOAD", X+2,156,3,Pearl);
            Rect(X,185,195,109,0x0D1828);
            for (int I = 0; I < 7; ++I) Rect(X+32*I,185,2,109,0x29415A,6.44);
            for (int I = 0; I < 5; ++I) Rect(X,185+27*I,195,2,0x29415A,6.44);
            FVector Last = P(10.81+X*Scale,6.41,33.05-283*Scale);
            for (int I = 1; I <= 24; ++I)
            {
                const int Y = 285 - ((I*17+6)%11) - ((I == (Side?16:8))?24:0);
                const FVector Next = P(10.81+(X+8*I)*Scale,6.41,33.05-Y*Scale);
                B.Rod(Last,Next,.023,Accent,M::Screen,5);
                Last = Next;
            }
            const int Y = 73*Side;
            const uint32 Memory = Side ? Apricot : 0xA3B4FF;
            Words(Side ? "VRAM" : "RAM",26,331+Y,4,Memory);
            Words(Side ? "29" : "26",399,331+Y,5,White);
            Rect(24,363+Y,432,13,0x1E2D41);
            Rect(24,363+Y,Side ? 125 : 112,13,Memory,6.44);
        }
        Label("VALKYRIE",12.89,6.51,25.74,.099,Pearl,M::Screen);
    }

    void Cooler()
    {
        Block(14.41,12.05,29.24, 8.33,10.64,8.83, Pearl,M::Paint,.32);
        Block(14.41,10.96,29.24, 8.49,5.04,8.07, Alloy,M::Metal,.22);
        Block(14.41,12.14,29.24, 8.57,2.35,6.95,Steel,M::Rubber,.24);
        for (int Hose = 0; Hose < 2; ++Hose)
        {
            const double U = 14.97+Hose*2.39, V = 9.87+Hose*2.14;
            B.Rod(P(U,V,25),P(U,V,23.93),.83,Steel,M::Metal,20);
            const double Low = 21.63-Hose*1.78, Bend = 6.87-Hose*1.55;
            const double Port = 4.92-Hose*1.59;
            Cable(P(U,V,24.31),P(U,V,Low),P(U-1,5.43,Low),P(11,5.19,Low),.562,Snow);
            // Both hoses enter the end tank beside the first rotor.
            Cable(P(11,5.19,Low),P(Bend-2.2,4.32,Low),P(4.12,Port,33),P(4.12,Port,43.56),.562,Snow);
            B.Rod(P(4.12,Port,43.23),P(4.12,Port,44.13),.654,Alloy,M::Metal,16);
        }
        Display();
    }
};
} // namespace LabWorkstation

void LabPC(FLabBuilder& B)
{
    LabWorkstation::FCase Tower{B};
    Tower.Chassis();
    Tower.Motherboard();
    Tower.Graphics();
    Tower.Cooler();
}
