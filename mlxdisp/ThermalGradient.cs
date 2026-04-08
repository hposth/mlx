using System;
using System.Drawing;

namespace mlxdisp {
    /// <summary>Iron/fire gradient — black → purple → red → orange → yellow → white.</summary>
    internal static class ThermalGradient {
        // Keyframe stops: (normalised position, R, G, B)
        private static readonly (float t, byte r, byte g, byte b)[] Stops = [
            (0.000f,   0,   0,   0),
            (0.125f,  74,   0,  85),
            (0.250f, 150,   0,  47),
            (0.375f, 214,   0,   0),
            (0.500f, 255,  85,   0),
            (0.625f, 255, 170,   0),
            (0.750f, 255, 230,   0),
            (0.875f, 255, 255, 180),
            (1.000f, 255, 255, 255),
        ];

        public static Color Sample(float t) {
            t = Math.Clamp(t, 0f, 1f);
            for (int i = 1; i < Stops.Length; i++) {
                if (t <= Stops[i].t) {
                    float f = (t - Stops[i - 1].t) / (Stops[i].t - Stops[i - 1].t);
                    return Color.FromArgb(
                        (int)(Stops[i - 1].r + f * (Stops[i].r - Stops[i - 1].r)),
                        (int)(Stops[i - 1].g + f * (Stops[i].g - Stops[i - 1].g)),
                        (int)(Stops[i - 1].b + f * (Stops[i].b - Stops[i - 1].b)));
                }
            }
            return Color.White;
        }
    }
}
