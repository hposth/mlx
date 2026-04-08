using System;
using System.Threading;

using MlxLibCs;

namespace mlxdisp {
    internal class MlxStream {
        private static readonly MlxCamera _mlxc = new MlxCamera();

        public event Action<float[]>? FrameReceived;

        public MlxStream() { }

        public void Start() {
            int i = 0;
            while (!_mlxc.IsAttached) {
                i++;
                try {
                    _mlxc.Open();
                } catch (MlxException e) {
                    if (e.Status == MlxStatus.Error) {
                        Console.Write($"MLX90640 not found, retrying... (attempt {i})\r");
                        Thread.Sleep(800);
                    } else {
                        Console.WriteLine("MLX90640 unable to connect: Unknown error.");
                        throw;
                    }
                }
            }
            Console.WriteLine("MLX90640 attached!");

            _mlxc.FrameReceived += (_, frame) => {
                Console.WriteLine($"seq={frame.Seq}  Ta={frame.Ta:F1}°C  cal={(_mlxc.IsCalibrationReady ? "ready" : "pending")}");
                FrameReceived?.Invoke(frame.Pixels);
            };
            _mlxc.Start();
        }
    }
}
