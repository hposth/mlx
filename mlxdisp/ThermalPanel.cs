using System;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Drawing.Imaging;
using System.Runtime.InteropServices;
using System.Windows.Forms;

namespace mlxdisp {
    internal sealed class ThermalPanel : Control {
        private const int Cols = 32;
        private const int Rows = 24;
        private const int ScaleBarW  = 18;  // width of the colour bar strip
        private const int ScaleRight = 55;  // total right margin (bar + labels)

        private Bitmap? _bitmap;
        private float   _minTemp, _maxTemp;
        private int     _hotCol, _hotRow;
        private float   _hotTemp;

        public ThermalPanel() {
            DoubleBuffered = true;
            BackColor      = Color.Black;
        }

        // ── Public API ────────────────────────────────────────────────────────────

        /// <summary>Feed a new 768-element pixel array (row-major, 32 cols × 24 rows).</summary>
        public void UpdateFrame(float[] pixels) {
            if (pixels.Length < Cols * Rows) return;

            // Heavy work on the calling (background) thread
            float min = float.MaxValue, max = float.MinValue;
            int   hotIdx = 0;
            for (int i = 0; i < Cols * Rows; i++) {
                if (pixels[i] < min) min = pixels[i];
                if (pixels[i] > max) { max = pixels[i]; hotIdx = i; }
            }

            float range = max > min ? max - min : 1f;
            var   colors = new Color[Cols * Rows];
            for (int i = 0; i < Cols * Rows; i++)
                colors[i] = ThermalGradient.Sample((pixels[i] - min) / range);

            int hotRow = hotIdx / Cols;
            int hotCol = hotIdx % Cols;
            float hotTemp = pixels[hotIdx];

            // Bitmap write and invalidate must happen on the UI thread
            BeginInvoke(() => {
                _minTemp = min;
                _maxTemp = max;
                _hotRow  = hotRow;
                _hotCol  = hotCol;
                _hotTemp = hotTemp;
                RebuildBitmap(colors);
                Invalidate();
            });
        }

        // ── Rendering ─────────────────────────────────────────────────────────────

        protected override void OnPaint(PaintEventArgs e) {
            base.OnPaint(e);
            if (_bitmap == null) return;

            var g       = e.Graphics;
            var imgRect = ImageRect();

            g.InterpolationMode = InterpolationMode.NearestNeighbor;
            g.PixelOffsetMode   = PixelOffsetMode.Half;
            g.DrawImage(_bitmap, imgRect);

            DrawScaleBar(g);
            DrawHotspot(g, imgRect);
        }

        private Rectangle ImageRect() {
            int availW = Width - ScaleRight;
            int availH = Height;
            int w = availW;
            int h = w * Rows / Cols;
            if (h > availH) { h = availH; w = h * Cols / Rows; }
            return new Rectangle((availW - w) / 2, (availH - h) / 2, w, h);
        }

        private void DrawScaleBar(Graphics g) {
            int barX = Width - ScaleRight + 4;
            int barY = 10;
            int barH = Height - 20;

            // Gradient strip — one line per pixel row
            for (int py = 0; py < barH; py++) {
                float t = 1f - (float)py / barH;
                using var pen = new Pen(ThermalGradient.Sample(t));
                g.DrawLine(pen, barX, barY + py, barX + ScaleBarW - 1, barY + py);
            }
            g.DrawRectangle(Pens.Gray, barX, barY, ScaleBarW, barH);

            // Temperature labels: max (top), mid, min (bottom)
            using var font  = new Font("Segoe UI", 8f);
            using var brush = new SolidBrush(Color.White);
            float mid = (_minTemp + _maxTemp) * 0.5f;
            int   labelX = barX + ScaleBarW + 3;
            g.DrawString($"{_maxTemp:F1}°", font, brush, labelX, barY - 1);
            g.DrawString($"{mid:F1}°",      font, brush, labelX, barY + barH / 2 - 7);
            g.DrawString($"{_minTemp:F1}°", font, brush, labelX, barY + barH - 13);
        }

        private void DrawHotspot(Graphics g, Rectangle imgRect) {
            if (imgRect.Width == 0) return;

            float cellW = (float)imgRect.Width  / Cols;
            float cellH = (float)imgRect.Height / Rows;
            float cx    = imgRect.X + (_hotCol + 0.5f) * cellW;
            float cy    = imgRect.Y + (_hotRow + 0.5f) * cellH;
            float arm   = MathF.Min(cellW, cellH) * 0.75f;

            using var pen = new Pen(Color.White, 1.5f);
            g.DrawLine(pen, cx - arm, cy, cx - 5, cy);
            g.DrawLine(pen, cx + 5,   cy, cx + arm, cy);
            g.DrawLine(pen, cx, cy - arm, cx, cy - 5);
            g.DrawLine(pen, cx, cy + 5,   cx, cy + arm);
            g.DrawEllipse(pen, cx - 4, cy - 4, 8, 8);

            // Temperature label with dark background for readability
            string label = $"{_hotTemp:F1}°C";
            using var font = new Font("Segoe UI", 9f, FontStyle.Bold);
            SizeF sz = g.MeasureString(label, font);
            float lx = cx + 8;
            float ly = cy - sz.Height / 2;
            if (lx + sz.Width > imgRect.Right) lx = cx - 8 - sz.Width;
            if (ly < imgRect.Top) ly = imgRect.Top;
            g.FillRectangle(Brushes.Black, lx - 1, ly - 1, sz.Width + 2, sz.Height + 2);
            g.DrawString(label, font, Brushes.White, lx, ly);
        }

        // ── Helpers ───────────────────────────────────────────────────────────────

        private void RebuildBitmap(Color[] colors) {
            _bitmap?.Dispose();
            _bitmap = new Bitmap(Cols, Rows, PixelFormat.Format32bppRgb);
            var data   = _bitmap.LockBits(new Rectangle(0, 0, Cols, Rows),
                                          ImageLockMode.WriteOnly,
                                          PixelFormat.Format32bppRgb);
            var buffer = new byte[data.Stride * Rows];
            for (int i = 0; i < Cols * Rows; i++) {
                int off = (i / Cols) * data.Stride + (i % Cols) * 4;
                buffer[off]     = colors[i].B;
                buffer[off + 1] = colors[i].G;
                buffer[off + 2] = colors[i].R;
                buffer[off + 3] = 255;
            }
            Marshal.Copy(buffer, 0, data.Scan0, buffer.Length);
            _bitmap.UnlockBits(data);
        }

        protected override void Dispose(bool disposing) {
            if (disposing) _bitmap?.Dispose();
            base.Dispose(disposing);
        }
    }
}
