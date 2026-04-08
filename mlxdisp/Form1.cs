using System.Threading.Tasks;
using System.Windows.Forms;

namespace mlxdisp {
    public partial class Form1 : Form {
        private readonly ThermalPanel _panel = new ThermalPanel();
        private readonly MlxStream    _stream = new MlxStream();

        public Form1() {
            InitializeComponent();

            _panel.Dock = DockStyle.Fill;
            Controls.Add(_panel);

            _stream.FrameReceived += _panel.UpdateFrame;

            // Start() blocks on the retry loop until the device attaches,
            // so run it off the UI thread.
            Load += async (_, _) => await Task.Run(_stream.Start);
        }
    }
}
