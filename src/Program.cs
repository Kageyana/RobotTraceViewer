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
            if (args.Length > 0 && args[0] == "--reconstruct")
            {
                if (args.Length != 3) { Environment.ExitCode = 2; return; }
                try
                {
                    var line = WhiteLine.Build(LogData.Read(args[1]));
                    if (line == null) throw new FormatException("一次走行ログを指定してください。");
                    line.Export(args[2]);
                    Console.Out.WriteLine(line.Correction + "　" + line.Forward + "　円弧 " + line.Arcs + "　補間 " + line.Filled + "　欠測 " + line.Gaps);
                    Environment.ExitCode = line.Complete ? 0 : 3;
                }
                catch (Exception e)
                {
                    Console.Error.WriteLine(e.Message);
                    Environment.ExitCode = 1;
                }
                return;
            }
            SetProcessDPIAware();
            Application.EnableVisualStyles();
            Application.SetCompatibleTextRenderingDefault(false);
            using (var viewer = new MainForm(args.Length == 0 ? null : args[0]))
                Application.Run(viewer);
        }
    }
}
