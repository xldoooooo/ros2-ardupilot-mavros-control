// Lab furniture in centimetres. Displays use synthetic UI rather than personal screenshots.
#include "LabBuilder.h"
#include "LabPlan.h"

namespace LabFurniture
{
using M = ELabMat;
constexpr uint32 Ink = 0x25262B, Shell = 0xECEBE7, Alloy = 0xADB0B2, ESD = 0x16604F;
constexpr uint32 Wire = 0x191B22, Frame = 0xC4C2BB, Amber = 0xEE6721;

static void Chair(FLabBuilder& B, double X, double Y, double Yaw, bool bOffice)
{
    const FRotator Facing(0, Yaw, 0);
    auto At = [&](double U, double V, double H)
    {
        return FVector(X, Y, 0) + Facing.RotateVector(FVector(U, V, H));
    };
    for (int32 I = 0; I < 5; ++I)
    {
        const double A = I * 2. * UE_DOUBLE_PI / 5.;
        const double U = 27 * FMath::Cos(A), V = 27 * FMath::Sin(A);
        B.Rod(At(0, 0, 12), At(U, V, 8), 1.65, Alloy, M::Metal);
        B.Rod(At(U, V, 8), At(U, V, 4), 1.2, Ink);
        B.Rod(At(U, V - 2, 3.4), At(U, V + 2, 3.4), 3.4, Ink, M::Rubber);
    }
    B.Rod(At(0, 0, 9), At(0, 0, 35), 3.4, Ink);
    B.Rod(At(0, 0, 35), At(0, 0, 42), 2, Alloy, M::Metal);
    B.Box(At(0, 0, 44), {43, 46, 7}, Ink, M::Rubber, Facing, 3.);
    B.Rod(At(-16, 0, 41), At(-24, 0, 62), 2.6, Ink);
    const FRotator Back(9, Yaw, 0);
    if (bOffice)
    {
        // Open-backed ribbed task chair with short arm rests.
        for (double Side : {-1., 1.})
        {
            B.Box(At(-25, Side * 21, 68), {4, 2, 41}, Ink, M::Rubber, Back, .8);
            B.Rod(At(-6, Side * 22, 43), At(-6, Side * 24, 63), 1.9, Alloy, M::Metal);
            B.Box(At(-3, Side * 24, 64), {23, 5.5, 3}, Ink, M::Rubber, Facing, 1.2);
        }
        for (int32 J = 0; J < 21; ++J)
        {
            B.Box(At(-22 - J * .31, 0, 49 + J * 1.9), {2, 42, 1.7},
                  J == 20 ? Ink : 0x3C3A3C, M::Rubber, Back);
        }
    }
    else
    {
        B.Box(At(-24, 0, 68), {6, 42, 24}, Ink, M::Rubber, Back, 2.9);
    }
}

static void KeySet(FLabBuilder& B, double X, double Y, double Base, bool bWhite)
{
    const uint32 Body = bWhite ? 0xDAD9D5 : 0x35373C;
    B.Box({X, Y, Base + .65}, {13, 36, 1.3}, Body, M::Paint, FRotator::ZeroRotator, .45);
    for (int32 Row = 0; Row < 6; ++Row)
    {
        for (int32 Key = 0; Key < 18; ++Key)
        {
            if (!Row && Key > 4 && Key < 11) continue;
            const bool Spacebar = !Row && Key == 4;
            const uint32 Cap = Row == 5 && !Key ? 0x409FAB : (bWhite ? Shell : Ink);
            B.Box({X - 5 + 2. * Row, Y - 16.6 + (Spacebar ? 7 : Key) * 1.95, Base + 1.6},
                  {1.74, Spacebar ? 13.4 : 1.7, .7}, Cap);
        }
    }
    B.Box({X, Y + 30, Base + .15}, {21, 20, .3}, 0x525260, M::Rubber);
    B.Box({X + 1.5, Y + 30, Base + 2.2}, {11, 6, 3.8}, bWhite ? Shell : Ink, M::Paint, FRotator::ZeroRotator, 1.86);
    B.Rod({X + 4, Y + 29.6, Base + 3.6}, {X + 4, Y + 30.4, Base + 3.6}, 1, Alloy);
}

enum class EUi { Sleep, Editor, ShellWindow, Stats };

static void Monitor(FLabBuilder& B, double Y, double Width, EUi Ui)
{
    const double X = 330., Z = 105., H = Width * .5625;
    B.Box({X, Y, 77}, {20, 24, 2}, Ink, M::Rubber, FRotator::ZeroRotator, .75);
    B.Box({X + 4, Y, 89}, {4, 5, 24}, 0x3B3C43, M::Metal);
    B.Box({X, Y, Z}, {2.8, Width, H}, Ink, M::Paint, FRotator::ZeroRotator, .6);
    B.Box({X + 2.3, Y, Z}, {2, Width * .63, H * .52}, 0x303036, M::Paint, FRotator::ZeroRotator, .9);
    for (int32 I = 0; I < 26; ++I)
    {
        const double S = Y + (I - 12.5) * Width * .021;
        B.Box({X + 3.34, S, Z + H * .185}, {.08, .46, 2.3}, Wire);
    }
    B.Box({X + 3.4, Y, Z + 3}, {.2, 5, .75}, Alloy, M::Metal);
    // A single bundled lead per stand goes into the cable tray through a grommet.
    B.Rod({X + 6, Y, 97}, {X + 11, Y, 76}, .45, Wire, M::Rubber);
    B.Rod({X + 11, Y, 75.9}, {X + 11, Y, 76.2}, 2.25, Ink, M::Rubber);
    B.Box({X - 1.43, Y + Width * .45, Z - H * .48}, {.14, .55, .16}, 0x60D2ED, M::Screen);
    if (Ui == EUi::Sleep) return;

    // Small inset windows, sidebars, tool icons and syntax lines.
    const bool Dark = Ui == EUi::Editor;
    auto Pixel = [&](double Layer, double U, double V, double W, double D, uint32 Color)
    {
        B.Box({X - 1.45 - Layer * .08, Y + U * Width, Z + V * H}, {.06, W * Width, D * H},
              Color, M::Screen);
    };
    Pixel(0, 0, 0, .972, .936, Ui == EUi::ShellWindow ? 0x822047 : 0x163140);
    Pixel(1, .023, .014, .862, .816, Dark ? 0x162132 : 0xD7E8EA);
    Pixel(2, -.315, .014, .147, .81, Dark ? 0x26374A : 0xA9C7DA);
    Pixel(2, .023, .394, .862, .048, 0x3A4656);
    for (int32 J = 0; J < 11; ++J)
    {
        Pixel(1, -.451, .4 - J * .057, .021, .037, J % 3 ? 0x93C5DC : Amber);
        Pixel(3, -.32, .32 - J * .044, .086, .013, Dark ? 0x9FBBCC : 0x435683);
    }
    for (int32 J = 0; J < 23; ++J)
    {
        const double Length = .09 + ((3 * J) % 7) * .056;
        const double Offset = (J % 6) * .012;
        Pixel(2, -.20 + Offset + .5 * Length, .329 - J * .03, Length, .01,
              Dark ? (J % 4 ? 0x89BFD7 : 0xF2B989) : 0x68869B);
    }
}

static void Table(FLabBuilder& B, double Y, double Width, uint32 Top, uint32 Leg)
{
    B.Box({310, Y, 74.4}, {80, Width, 3.2}, Top, Top == Shell ? M::Paint : M::Wood,
          FRotator::ZeroRotator, .55);
    // Edge band and recessed cable grommet at the back of each top.
    B.Box({269.99,Y,73.25},{.14,Width-1,.2},Top == Shell ? 0xCDCCC9 : 0x895D42);
    B.Rod({341,Y+Width*.5-14,75.96},{341,Y+Width*.5-14,76.18},3.36,Frame,M::Rubber,24);
    B.Rod({341,Y+Width*.5-14,76.18},{341,Y+Width*.5-14,76.27},2.86,0x505156,M::Metal,24);
    B.Box({340,Y+Width*.5-14,76.31},{1.81,3.7,.13},Ink,M::Rubber);
    B.Box({332, Y, 48}, {2, Width - 13, 40}, Leg);
    B.Box({343, Y, 68}, {10, Width - 10, 6}, 0x47464A);
    for (double Side : {-1., 1.})
    {
        const double End = Y + Side * (Width * .5 - 5);
        B.Box({310, End, 71}, {71, 4, 3.6}, Leg, M::Metal);
        for (double U : {277., 343.})
        {
            B.Box({U, End, 36}, {4, 4, 69}, Leg, M::Metal);
            B.Rod({U, End, 0}, {U, End, 1.8}, 2.65, Ink, M::Rubber);
        }
    }
}

static void Notebook(FLabBuilder& B, double Y, bool bOpen)
{
    B.Box({308, Y, 76.8}, {24, 35, 1.6}, Alloy, M::Metal, FRotator::ZeroRotator, .6);
    B.Box({300, Y, 77.7}, {6, 10, .2}, 0x898B93, M::Metal);
    for (int32 I = 0; I < 5; ++I)
        B.Box({305. + I * 3, Y, 77.76}, {2.6, 31, .32}, Ink);
    const FRotator Tilt(-15, 0, 0);
    B.Box({322.6, Y, 87.4}, {1.1, 35, 21}, Ink, M::Metal, Tilt, .5);
    if (bOpen)
    {
        B.Box({322, Y, 87.55}, {.15, 34, 19.5}, 0x7F2453, M::Screen, Tilt);
        B.Box({321.92, Y - 15.7, 87.59}, {.12, 1.6, 19.5}, 0x301A34, M::Screen, Tilt);
    }
}
} // namespace LabFurniture

void LabDesks(FLabBuilder& B)
{
    using namespace LabFurniture;
    Table(B, 287, 134, Shell, Shell);
    Table(B, 457, 200, 0xD7B387, 0x938F8A);
    Table(B, 660, 200, 0x93674B, Shell);
    // Side filing pedestal below the lighter desk.
    B.Box({312, 383, 36}, {65, 45, 66}, 0x6D6C6A, M::Paint, FRotator::ZeroRotator, .8);
    for (int32 I = 0; I < 3; ++I)
    {
        B.Box({279, 383, 15. + I * 21}, {2, 44, 20.3}, 0x898784);
        B.Box({277, 383, 21. + I * 21}, {2, 16, 1.4}, Ink);
    }
    Notebook(B, 296, false);
    Notebook(B, 383, true);
    Monitor(B, 437, 52, EUi::Stats);
    Monitor(B, 508, 69, EUi::Sleep);
    Monitor(B, 595, 61, EUi::ShellWindow);
    Monitor(B, 659, 56, EUi::Editor);
    KeySet(B, 282, 296, 76, false);
    KeySet(B, 286, 430, 76, false);
    KeySet(B, 288, 593, 76, true);
    KeySet(B, 286, 659, 76, true);
    // Soundbar, headphone arch, earpads and insulated bottle.
    B.Box({306, 659, 79}, {6, 35, 6}, Shell, M::Paint, FRotator::ZeroRotator, 1.2);
    B.Box({302.92, 659, 79}, {.24, 34, 4.2}, 0xAFADAE, M::Metal);
    B.Ring({311, 628, 84}, {1, 0, 0}, 7, 1, Shell, M::Rubber, 24);
    for (double Y : {621., 635.})
    {
        B.Rod({311, Y - 1.4, 80}, {311, Y + 1.4, 80}, 4, Shell);
        B.Rod({311, Y - .6, 80}, {311, Y + .6, 80}, 4.2, Ink, M::Rubber);
    }
    B.Rod({303, 570, 76}, {303, 570, 97}, 3.2, Ink, M::Metal, 20);
    B.Rod({303, 570, 97}, {303, 570, 99}, 3.4, Wire, M::Rubber, 20);
    B.Rod({344, 345, 76}, {344, 345, 144}, 1, Shell);
    B.Rod({344, 345, 144}, {344, 239, 144}, 1.1, Shell);
    B.Box({344, 293, 143}, {1.3, 101, .6}, 0xFFE9CE, M::Glow);
    Chair(B, 241, 291, -8, true);
    Chair(B, 232, 453, 8, true);
    Chair(B, 224, 640, -17, true);
}

namespace LabFurniture
{
// Each workbench module includes its own perforated tool rail and socket strip.
static void EquipmentBench(FLabBuilder& B, double Y)
{
    B.Box({41, Y, 77.4}, {76, 251, 3.2}, 0x363638, M::Paint, FRotator::ZeroRotator, .5);
    B.Box({41, Y, 79.35}, {75, 250, .7}, ESD, M::Rubber);
    B.Box({9, Y, 19}, {4, 245, 4}, Frame, M::Metal);
    B.Box({9, Y, 99}, {4, 245, 12}, Frame, M::Metal);
    B.Box({8, Y, 156}, {1.5, 245, 38}, Frame, M::Metal);
    for (double Lateral : {-121., 121.})
    {
        for (double X : {8., 73.})
        {
            const double Height = X < 20 ? 184 : 76;
            B.Box({X, Y + Lateral, Height * .5}, {4, 4, Height}, Frame, M::Metal);
            B.Box({X, Y + Lateral, 1}, {5, 5, 2}, Ink, M::Rubber);
        }
        B.Box({41, Y + Lateral, 18}, {66, 4, 4}, Frame, M::Metal);
        B.Rod({8, Y + Lateral, 116}, {34, Y + Lateral, 135}, 1.2, Frame, M::Metal);
    }
    for (int32 Socket = -2; Socket <= 2; ++Socket)
    {
        const double V = Y + Socket * 48;
        B.Box({11.35, V, 99}, {.7, 9, 9}, Shell, M::Paint, FRotator::ZeroRotator, .25);
        for (double D : {-1.2, 1.2})
            B.Box({11.8, V + D, 99}, {.25, .7, 1.7}, Ink);
    }
    // Black square perforations between the tool shelves.
    for (int32 I = -23; I <= 23; ++I)
    {
        for (int32 J = 0; J < 7; ++J)
        {
            const FVector Corner(8.82, Y + I * 5. - .54, 141. + J * 5.);
            B.Quad(Corner, Corner + FVector(0, 1.08, 0), Corner + FVector(0, 1.08, 1.08),
                   Corner + FVector(0, 0, 1.08), 0x514F4D);
        }
    }
    for (double H : {135., 177.})
    {
        B.Box({19, Y, H}, {33, 251, 3.6}, Frame, M::Metal, FRotator::ZeroRotator, .3);
        for (double End : {-125., 125.}) B.Box({19, Y + End, H}, {33, 1.2, 4}, Ink);
    }
    B.Box({31, Y, 174.6}, {3.4, 240, 1.2}, 0xFFF1D7, M::Glow);
    B.Box({60, Y - 81, 80.1}, {29, 51, .8}, 0x104135, M::Rubber);
}

static void Drawers(FLabBuilder& B, double Y)
{
    B.Box({24, Y, 103.65}, {23, 43, 48}, Amber, M::Paint, FRotator::ZeroRotator, .9);
    for (int32 Row = 0; Row < 9; ++Row)
    {
        const double V = 83.65 + 5 * Row;
        const int32 Count = Row < 4 ? 3 : 6;
        const double Pitch = 41. / Count;
        for (int32 D = 0; D < Count; ++D)
        {
            const double U = Y + (D + .5) * Pitch - 20.5;
            B.Box({35.8, U, V}, {1, Pitch - .6, 4.35}, (D + Row) % 3 ? 0x848083 : 0xA99B83);
            B.Box({36.4, U, V + 1.1}, {.4, Pitch - 1, .9}, 0xD4C9BC);
        }
    }
}

static void ICBoard(FLabBuilder& B, double Y)
{
    B.Box({51, Y, 80.4}, {18, 28, 1.4}, 0x194F36);
    for (int32 J = 0; J < 3; ++J)
    {
        const double V = Y + J * 8 - 8;
        B.Box({50, V, 81.5}, {6.6, 4.6, .8}, Wire);
        for (double Side : {-2.6, 2.6})
            for (int32 D = 0; D < 8; ++D)
                B.Box({47.35 + .73 * D, V + Side, 81.4}, {.36, .9, .48}, Alloy, M::Metal);
        B.Box({58, V, 82}, {3.9, 4, 1.8}, Alloy, M::Metal);
    }
    for (double Side : {-11., 11.})
        B.Rod({45, Y + Side, 81}, {45, Y + Side, 84}, 1.2, 0x464868, M::Metal);
}

static void Scope(FLabBuilder& B, double X, double Y, double Z)
{
    B.Box({X, Y, Z + 10}, {17, 37, 20}, 0xDEDCD1, M::Paint, FRotator::ZeroRotator, 1.2);
    B.Box({X + 8.6, Y - 6.7, Z + 11.5}, {1, 21, 14}, 0x38373D);
    B.Box({X + 9.2, Y - 6.7, Z + 11.5}, {.28, 19, 12}, 0x102733, M::Screen);
    for (int32 I = 0; I < 8; ++I)
    {
        B.Box({X + 9.38, Y - 13.7 + 2 * I, Z + 11.5}, {.06, .08, 11.9}, 0x3E656B, M::Screen);
        B.Box({X + 9.38, Y - 6.7, Z + 7.3 + I * 1.2}, {.06, 18.95, .08}, 0x3E656B, M::Screen);
    }
    auto Signal = [&](double T)
    {
        return FVector(X + 9.54, Y - 15.7 + 18 * T, Z + 11.65 + 3.1 * FMath::Sin(21 * T));
    };
    for (int32 I = 0; I < 36; ++I)
        B.Rod(Signal(I / 36.), Signal((I + 1) / 36.), .125, 0x62EFA9, M::Screen, 5);
    for (int32 Row = 0; Row < 4; ++Row)
        for (int32 Col = 0; Col < 3; ++Col)
        {
            const double U = Y + 6 + Col * 4, V = Z + 3.5 + Row * 4.;
            B.Rod({X + 8.5, U, V}, {X + 10.1, U, V}, .98, Row ? Alloy : 0x365577);
        }
    for (int32 J = 0; J < 4; ++J)
    {
        const double U = Y + J * 5 - 14.;
        B.Rod({X + 8.5, U, Z + 2.2}, {X + 10.1, U, Z + 2.2}, 1.14, Ink);
        B.Rod({X + 10.1, U, Z + 2.2}, {X + 10.7, U, Z + 2.2}, .74, Alloy, M::Metal);
    }
}
} // namespace LabFurniture

void LabWorkshop(FLabBuilder& B)
{
    using namespace LabFurniture;
    EquipmentBench(B, 367);
    EquipmentBench(B, 620);
    Drawers(B, 539);
    Drawers(B, 583);
    Scope(B, 24, 379, 136.8);
    Scope(B, 26, 477, 79.7);
    ICBoard(B, 314);
    ICBoard(B, 662);
    for (int32 I = 0; I < 7; ++I)
    {
        const double V = 484. + I * 11;
        B.Rod({9, V, 164}, {15, V, 164}, .64, Alloy, M::Metal);
        B.Rod({14, V, 145.5}, {14, V, 159}, .54, Alloy, M::Metal);
        B.Rod({14, V, 158}, {14, V, 166}, 1.72, I % 2 ? 0x264D80 : Amber, M::Rubber);
    }
    for (double V : {416., 439., 621.})
    {
        B.Rod({8.8, V, 163}, {16, V, 163}, .6, Alloy, M::Metal);
        B.Ring({13, V, 159}, {1, 0, 0}, 6.8, 2.5, V < 430 ? 0xDFB361 : 0x454957);
    }
    // Compact bench stations and carefully looped test leads.
    for (double V : {272., 419., 712.})
    {
        B.Box({24, V, 90.7}, {21, 17, 22}, 0x324B52, M::Paint, FRotator::ZeroRotator, .9);
        B.Box({34.7, V, 96}, {.6, 14, 6}, Wire);
        B.Box({35.2, V, 96}, {.6, 8, 2}, 0x30BCB6, M::Screen);
        B.Rod({34, V - 3, 87}, {37, V - 3, 87}, 2.4, Alloy, M::Metal);
        for (double Offset : {0., 1.2})
            B.Ring({51, V, 80.3 + Offset}, {0, 0, 1}, 9.5, .54, Offset > 0 ? Wire : 0xAA3928, M::Rubber);
    }
    for (int32 I = 0; I < 4; ++I)
    {
        const double V = 293 + I * 28;
        B.Box({18, V, 186}, {23, 26, 14.4}, I % 3 ? 0x435472 : 0xA88B66);
        B.Box({29.65, V, 185}, {.4, 16, 5}, Shell);
    }

    // White lockers with recessed toe kick, locks and vertical bar handles.
    B.Box({24, 140, 6}, {38, 154, 12}, Frame);
    B.Box({25, 140, 105}, {46, 160, 190}, 0xAEABA7);
    for (int32 D = 0; D < 4; ++D)
    {
        const double V = 80. + D * 40, U = V + (D % 2 ? -16 : 16);
        for (double Z : {57.5, 152.5})
        {
            B.Box({48.5, V, Z}, {3.1, 39.6, 94.5}, Shell, M::Paint, FRotator::ZeroRotator, .52);
            const double H = Z < 100 ? 75. : 134.;
            B.Rod({53, U, H - 9}, {53, U, H + 9}, .58, Alloy, M::Metal);
            for (double Offset : {-8., 8.})
                B.Rod({49, U, H + Offset}, {53, U, H + Offset}, .53, Alloy, M::Metal);
            if (D % 2) B.Rod({49, U, H + 12}, {51, U, H + 12}, .97, Ink);
        }
    }
    B.Box({25, 177, 213}, {36, 42, 26}, 0xAB8D69);
    B.Box({25, 177, 226.1}, {36, 6.2, .27}, 0xC0AE89);
    // Parts tower beside the safety net. Group drawers into five trays.
    B.Box({365, 24, 85}, {90, 43, 170}, 0x504F53);
    for (int32 J = 0; J < 25; ++J)
    {
        const double H = 7 + J * 6.55 + (J / 5) * .8;
        for (int32 D = 0; D < 6; ++D)
        {
            const double U = 329.5 + D * 14.2;
            B.Box({U, 46, H}, {13.1, 1.4, 6.1}, (J + D) % 4 ? 0x676361 : 0x676877);
            B.Box({U, 47, H + 1.5}, {11, .68, 1.84}, (D + J) % 11 ? 0xDDD7CA : Amber);
            B.Box({U, 47.2, H - 1.1}, {11.6, 1.1, .7}, Alloy, M::Metal);
        }
    }
}

void LabConsole(FLabBuilder& B)
{
    using namespace LabFurniture;
    B.Transform = LabPlan::ConsoleWall();
    B.Transform.AddToTranslation(B.Transform.TransformVector({LabPlan::Cut/UE_SQRT_2-1660,-801,0}));
    B.Box({1660, 765, 5.5}, {214, 58, 11}, Ink);
    B.Box({1660, 764, 39}, {217, 62, 62}, 0x777880);
    B.Box({1660, 759, 73}, {220, 78, 5}, Ink, M::Paint, FRotator::ZeroRotator, .8);
    B.Box({1660, 759, 76}, {218, 76, 1}, Shell, M::Paint, FRotator::ZeroRotator, .48);
    // Three angled operator panels backed by an enclosed plenum.
    B.Box({1660, 794, 88}, {218, 6, 23}, Frame);
    for (double X : {1552., 1768.})
    {
        const FVector P(X, 754, 76), Q(X, 794, 76), R(X, 794, 99), S(X, 754, 76.5);
        if (X > 1660) B.Quad(P, Q, R, S, Shell);
        else B.Quad(S, R, Q, P, Shell);
    }
    const FRotator Slope(0, 0, -30);
    for (int32 Panel = 0; Panel < 3; ++Panel)
    {
        const double X = 1588. + Panel * 72.;
        B.Box({X, 730, 69}, {57, 12, 2.4}, Ink, M::Rubber, FRotator::ZeroRotator, 1.1);
        for (double Side : {-1., 1.})
        {
            const double Lateral = X + Side * 18;
            B.Box({Lateral, 732, 39}, {35.5, 3.5, 60}, Shell, M::Metal, FRotator::ZeroRotator, .5);
            for (int32 J = 0; J < 9; ++J)
                for (int32 K = 0; K < 4; ++K)
                    B.Box({Lateral + 2.4 * J - 9.6, 730.2, 17. + K * 1.4}, {1.72, .22, .49}, 0x4E5158);
            if (Side > 0)
            {
                B.Rod({Lateral - 14, 730, 40}, {Lateral - 14, 728, 40}, 1.1, Alloy, M::Metal);
                B.Box({Lateral - 14, 727.7, 36}, {1, 1.2, 8}, Alloy, M::Metal);
            }
        }
        auto PanelBox = [&](double U, double V, double Layer, double W, double D,
                            double H, uint32 Tint, M Mat)
        {
            const FVector Center = FVector(X, 774.5, 87.4) + Slope.RotateVector(FVector(U, V, Layer));
            B.Box(Center, {W, D, H}, Tint, Mat, Slope);
        };
        PanelBox(0, 0, 0, 71.6, 48, 3, Shell, M::Paint);
        PanelBox(0, 0, 1.64, 52, 30.5, .32, Ink, M::Paint);
        PanelBox(0, 0, 1.93, 50.5, 28.5, .28, 0x254065, M::Screen);
        // Three related but distinct diagnostic screens with a chart and sidebar.
        PanelBox(-18.5, 0, 2.13, 11.5, 28, .13, 0x182640, M::Screen);
        PanelBox(6, 11, 2.13, 36.5, 4, .13, 0x406586, M::Screen);
        for (int32 J = 0; J < 9; ++J)
        {
            PanelBox(-18.5, 10 - J * 2.5, 2.26, 8, .5, .12, 0x86CCD9, M::Screen);
            const double Level = 4.7 + (J * 7 + Panel * 5) % 14;
            PanelBox(-9.3 + J * 3.8, -11.8 + Level * .5, 2.21, 2.2, Level, .15,
                     Panel == 0 ? 0x6E9AE0 : (Panel == 1 ? 0x43C6D0 : 0xD3B06A), M::Screen);
        }
    }
    for (double X : {1580., 1727.})
    {
        B.Box({X, 736, 76.7}, {23, 21, .4}, 0x38415B, M::Rubber);
        B.Box({X + 3, 738, 78.8}, {6, 10, 3.8}, Ink, M::Rubber, FRotator::ZeroRotator, 1.75);
    }
    B.Box({1660, 727, 77.1}, {30, 7, 1.2}, Alloy, M::Metal);
    B.Box({1660, 727, 81.7}, {29, 1, 9}, 0xA22622);
    B.Box({1660, 726.4, 78.3}, {28, .2, 1}, Shell);
    B.Rod({1754, 736, 76.5}, {1754, 736, 78.6}, 7, Shell);
    B.Rod({1754, 736, 78.6}, {1754, 736, 101}, .85, Alloy, M::Metal);
    B.Rod({1754, 736, 101}, {1746, 733, 108}, .8, Shell);
    B.Rod({1746, 733, 107}, {1746, 733, 108.5}, 7, Shell, M::Paint, 24);
    B.Rod({1746, 733, 106.8}, {1746, 733, 107}, 6.6, 0xFFEBCC, M::Glow, 24);
    Chair(B, 1591, 678, 90, false);
    Chair(B, 1671, 670, 74, false);
    B.Transform = FTransform::Identity;
}
