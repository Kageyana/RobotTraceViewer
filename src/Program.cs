using System;
using System.Runtime.InteropServices;
using System.Windows.Forms;

namespace RobotTraceViewer
{
    internal static class Program
    {
        [DllImport("user32.dll")]
        private static extern bool SetProcessDPIAware();

        [STAThread]
        private static void Main(string[] args)
        {
            SetProcessDPIAware();
            Application.EnableVisualStyles();
            Application.SetCompatibleTextRenderingDefault(false);
            using (var viewer = new MainForm(args.Length == 0 ? null : args[0]))
                Application.Run(viewer);
        }
    }
}
