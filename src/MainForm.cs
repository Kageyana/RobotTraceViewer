using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using System.Threading.Tasks;
using System.Windows.Forms;

namespace RobotTraceViewer
{
    internal sealed class MainForm : Form
    {
        private readonly string startupFile;
        private readonly string settingsPath = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "RobotTraceViewer.settings.csv");
        private readonly string defaultFolder = Path.GetFullPath(Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "..", "v2"));
        private ViewerSettings settings;
        private LogData log;
        private Course course;
        private double rotation;
        private int row, rangeStart, rangeEnd;
        private double rangeTimeSpan, visibleStart, scrollTarget;
        private long scrollStamp;
        private readonly Timer scrollTimer = new Timer {Interval = 16};
        private bool updating, busy, expanded;
        private readonly List<LogItem> items = new List<LogItem>();
        private readonly CoursePlot coursePlot = new CoursePlot();
        private readonly CheckBox showPrimary = Check("一次走行");
        private readonly CheckBox showWhiteLine = Check("復元白線");
        private readonly Label primaryWarning = Label("", Palette.Orange);
        private PrimaryOverlay primary;
        private readonly TimePlot analysisPlot = new TimePlot();
        private readonly SensorView sensor = new SensorView();
        private readonly TimePlot[] plots = new TimePlot[5];
        private readonly ComboBox[] graphColumns = new ComboBox[5];
        private readonly ComboBox[] flagColumns = new ComboBox[3];
        private readonly CheckBox[] flagChecks = new CheckBox[3];
        private readonly AnalysisFields[] analysis = new AnalysisFields[2];
        private readonly ComboBox runList = Combo();
        private Button previousLog, nextLog;
        private readonly SeekBar slider = new SeekBar();
        private readonly TableLayoutPanel split = new TableLayoutPanel();
        private readonly TabControl tabs = new TabControl();
        private readonly Label status = Label("", Palette.Muted);
        private readonly Label loaded = Label("ログ未選択", Palette.Text);
        private readonly Label position = Label("—", Palette.Text);
        private readonly Label runTime = Label("走行タイム  —", Palette.Text);
        private readonly Label folderText = Label("", Palette.Muted);
        private readonly TextBox metadata = Output();
        private readonly TextBox console = Output();
        private readonly FormulaBox timeFormula = Input();
        private readonly FormulaBox speedFormula = Input();
        private readonly FormulaBox gyroFormula = Input();
        private readonly FormulaSuggestions formulaSuggestions;
        private readonly Label timeApplied = Label("", Palette.Muted);
        private readonly Label speedApplied = Label("", Palette.Muted);
        private readonly Label gyroApplied = Label("", Palette.Muted);
        private TableLayoutPanel settingsTable;
        private readonly CheckBox diff = Check("累積距離を差分化");
        private readonly CheckBox radians = Check("rad/s");
        private readonly CheckBox reverse = Check("左右を反転 (CCW)");
        private readonly CheckBox graphClick = Check("グラフのクリックで位置選択");
        private readonly CheckBox shortcut = Check("移動平均の軌跡を重ねる");
        private readonly CheckBox match = Check("左右のY軸範囲を揃える");
        private readonly NumericUpDown window = Number(1, 50, 15);
        private readonly NumericUpDown gyroScale = Number(0.9m, 1.4m, 1);
        private Button expand;
        private TableLayoutPanel graphTable, analysisTable;
        private readonly Button[] detailButtons = new Button[6];
        private int detailGraph = -1;

        public MainForm(string file)
        {
            startupFile = file;
            settings = new ViewerSettings {Folder = defaultFolder};
            Text = "RobotTrace Log Viewer";
            Font = new Font("Meiryo", 9f);
            BackColor = Palette.Background; ForeColor = Palette.Text;
            DoubleBuffered = true;
            AutoScaleMode = AutoScaleMode.Dpi;
            MinimumSize = new Size(1050, 680);
            ClientSize = new Size(1250, 838);
            StartPosition = FormStartPosition.CenterScreen;
            AllowDrop = true;
            DragEnter += (s, e) => {
                if (!busy && e.Data.GetDataPresent(DataFormats.FileDrop)) e.Effect = DragDropEffects.Copy;
            };
            DragDrop += async (s, e) => {
                var files = e.Data.GetData(DataFormats.FileDrop) as string[];
                if (files != null && files.Length == 1) await OpenFile(files[0]);
            };

            var root = Table(1, 4);
            root.Padding = new Padding(12, 6, 12, 6);
            root.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
            root.RowStyles.Add(new RowStyle(SizeType.Absolute, 42));
            root.RowStyles.Add(new RowStyle(SizeType.Absolute, 49));
            root.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
            root.RowStyles.Add(new RowStyle(SizeType.Absolute, 27));
            Controls.Add(root);
            var title = Label("RobotTrace  /  走行ログ", Palette.Text);
            title.Font = new Font(Font.FontFamily, 16f, FontStyle.Bold);
            title.Dock = DockStyle.Fill;
            root.Controls.Add(title, 0, 0);
            root.Controls.Add(BuildToolbar(), 0, 1);

            split.Dock = DockStyle.Fill; split.ColumnCount = 2; split.RowCount = 1;
            split.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 48));
            split.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 52));
            split.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
            root.Controls.Add(split, 0, 2);
            split.Controls.Add(BuildCourse(), 0, 0);
            tabs.Dock = DockStyle.Fill;
            tabs.Padding = new Point(14, 5);
            split.Controls.Add(tabs, 1, 0);
            BuildGraphs();
            BuildAnalysis();
            tabs.SelectedIndexChanged += (s, e) => { if (detailGraph >= 0) SetGraphDetail(-1); };
            Page("パラメータ").Controls.Add(metadata);
            Page("コンソール").Controls.Add(console);
            formulaSuggestions = new FormulaSuggestions(this, () => updating ? null : log, timeFormula, speedFormula, gyroFormula);
            BuildSettings();
            tabs.SelectedIndexChanged += (s, e) => formulaSuggestions.Hide();
            status.Dock = DockStyle.Fill;
            status.AutoSize = false;
            status.AutoEllipsis = true;
            root.Controls.Add(status, 0, 3);

            scrollTimer.Tick += (s, e) => AdvanceScroll();
            Disposed += (s, e) => scrollTimer.Dispose();
            Shown += async (s, e) => await Initialize();
            FormClosing += (s, e) => {
                try { settings.Save(settingsPath); }
                catch (Exception error) { MessageBox.Show(this, error.Message, "設定を保存できませんでした"); }
            };
        }

        private Control BuildToolbar()
        {
            var table = Table(8, 1);
            table.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 93));
            table.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 91));
            table.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 77));
            table.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 62));
            table.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 36));
            table.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 36));
            table.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 145));
            table.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 38));
            table.Controls.Add(Button("フォルダ", async () => await PickFolder()), 0, 0);
            table.Controls.Add(Button("CSVを開く", async () => await PickFile()), 1, 0);
            table.Controls.Add(Button("再読込", async () => await OpenDirectory(settings.Folder, log == null ? null : log.Path, settings)), 2, 0);
            runList.Dock = DockStyle.Fill;
            runList.DropDownWidth = 515;
            runList.AccessibleName = "走行ログの一覧";
            previousLog = Button("↑", () => runList.SelectedIndex--);
            previousLog.AccessibleName = "一覧の上のログを開く";
            nextLog = Button("↓", () => runList.SelectedIndex++);
            nextLog.AccessibleName = "一覧の下のログを開く";
            runList.SelectedIndexChanged += async (s, e) => {
                if (updating) return;
                UpdateLogNavigation();
                await LoadSelectedLog();
            };
            table.Controls.Add(runList, 3, 0);
            table.Controls.Add(previousLog, 4, 0);
            table.Controls.Add(nextLog, 5, 0);
            runTime.Dock = DockStyle.Fill;
            runTime.AutoSize = false;
            runTime.AutoEllipsis = true;
            table.Controls.Add(runTime, 6, 0);
            folderText.Dock = DockStyle.Fill; folderText.AutoSize = false; folderText.AutoEllipsis = true;
            table.Controls.Add(folderText, 7, 0);
            UpdateLogNavigation();
            return table;
        }

        private void UpdateLogNavigation()
        {
            int index = runList.SelectedIndex;
            previousLog.Enabled = index > 0;
            nextLog.Enabled = index + 1 < runList.Items.Count;
        }

        private Control BuildCourse()
        {
            var table = Table(1, 4);
            table.Margin = new Padding(0, 0, 8, 0);
            table.RowStyles.Add(new RowStyle(SizeType.Absolute, 36));
            table.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
            table.RowStyles.Add(new RowStyle(SizeType.Absolute, 126));
            table.RowStyles.Add(new RowStyle(SizeType.Absolute, 65));
            var header = Table(6, 1);
            header.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
            header.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
            header.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
            header.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
            header.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 85));
            header.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 85));
            loaded.Dock = DockStyle.Fill; loaded.AutoSize = false; loaded.AutoEllipsis = true;
            header.Controls.Add(loaded, 0, 0);
            showPrimary.Visible = false;
            showPrimary.Anchor = AnchorStyles.Left;
            showPrimary.ForeColor = Palette.Primary;
            showPrimary.CheckedChanged += (s, e) => {
                if (updating) return;
                settings.ShowPrimary = showPrimary.Checked;
                coursePlot.SetPrimary(showPrimary.Checked ? primary : null);
            };
            header.Controls.Add(showPrimary, 1, 0);
            primaryWarning.Visible = false;
            header.Controls.Add(primaryWarning, 2, 0);
            var rotate = Button("90° 回転", async () => {
                if (course != null && !busy) await UpdateCourse(settings, (rotation + 270) % 360);
            });
            expand = Button("拡大", ToggleExpand);
            showWhiteLine.Visible = false;
            showWhiteLine.Anchor = AnchorStyles.Left;
            showWhiteLine.ForeColor = Palette.Text;
            showWhiteLine.CheckedChanged += (s, e) => {
                if (updating) return;
                settings.ShowWhiteLine = showWhiteLine.Checked;
                coursePlot.ShowLine(showWhiteLine.Checked);
            };
            header.Controls.Add(showWhiteLine, 3, 0);
            header.Controls.Add(rotate, 4, 0);
            header.Controls.Add(expand, 5, 0);
            table.Controls.Add(header, 0, 0);

            coursePlot.Dock = DockStyle.Fill;
            coursePlot.RowSelected += SelectRow;
            coursePlot.RowStepped += Step;
            coursePlot.Expanded += ToggleExpand;
            table.Controls.Add(coursePlot, 0, 1);
            sensor.Dock = DockStyle.Fill;
            sensor.MouseWheel += (s, e) => Step(-3 * Math.Sign(e.Delta));
            table.Controls.Add(sensor, 0, 2);
            var seek = Table(1, 2);
            seek.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
            seek.RowStyles.Add(new RowStyle(SizeType.Absolute, 30));
            seek.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
            position.Dock = DockStyle.Fill;
            position.AutoSize = false;
            position.AutoEllipsis = true;
            seek.Controls.Add(position, 0, 0);
            slider.Dock = DockStyle.Fill;
            slider.Enabled = false;
            slider.AccessibleName = "表示するログ行";
            slider.RowSelected += SelectRow;
            seek.Controls.Add(slider, 0, 1);
            table.Controls.Add(seek, 0, 3);
            return table;
        }

        private void BuildGraphs()
        {
            var page = Page("グラフ");
            var body = Table(1, 2);
            body.RowStyles.Add(new RowStyle(SizeType.Absolute, 35));
            body.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
            body.Controls.Add(TimeZoomBar(), 0, 0);
            var table = Table(1, 10);
            graphTable = table;
            for (int i = 0; i < plots.Length; i++)
            {
                int ix = i;
                table.RowStyles.Add(new RowStyle(SizeType.Absolute, 27));
                table.RowStyles.Add(new RowStyle(SizeType.Percent, 20));
                var select = Table(3, 1);
                select.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 75));
                select.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
                select.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 90));
                select.Controls.Add(Label("系列 " + (i + 1), Palette.Muted), 0, 0);
                var col = Combo();
                col.Dock = DockStyle.Fill;
                col.AccessibleName = "系列 " + (i + 1) + " のログ列";
                graphColumns[i] = col;
                col.SelectedIndexChanged += (s, e) => {
                    if (updating || course == null || col.SelectedItem == null) return;
                    settings.Graphs[ix] = (string)col.SelectedItem;
                    RefreshGraph(ix);
                };
                select.Controls.Add(col, 1, 0);
                select.Controls.Add(DetailButton(ix), 2, 0);
                table.Controls.Add(select, 0, 2 * i);
                plots[i] = new TimePlot {Dock = DockStyle.Fill};
                WirePlot(plots[i]);
                table.Controls.Add(plots[i], 0, 2 * i + 1);
            }
            body.Controls.Add(table, 0, 1);
            page.Controls.Add(body);
        }

        private void BuildAnalysis()
        {
            var page = Page("波形解析");
            var table = Table(1, 5);
            analysisTable = table;
            table.RowStyles.Add(new RowStyle(SizeType.Absolute, 98));
            table.RowStyles.Add(new RowStyle(SizeType.Absolute, 98));
            table.RowStyles.Add(new RowStyle(SizeType.Absolute, 38));
            table.RowStyles.Add(new RowStyle(SizeType.Absolute, 35));
            table.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
            for (int i = 0; i < 2; i++)
            {
                var fields = new AnalysisFields();
                analysis[i] = fields;
                var box = Table(2, 3);
                box.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 100));
                box.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
                for (int j = 0; j < 3; j++) box.RowStyles.Add(new RowStyle(SizeType.Absolute, 30));
                box.Controls.Add(Label(i == 0 ? "左軸" : "右軸", i == 0 ? Palette.Cyan : Palette.Orange), 0, 0);
                fields.Column.Dock = DockStyle.Fill;
                fields.Column.AccessibleName = i == 0 ? "左軸のログ列" : "右軸のログ列";
                box.Controls.Add(fields.Column, 1, 0);
                box.Controls.Add(Label("平滑化 / 窓", Palette.Muted), 0, 1);
                fields.Method.Width = 123;
                fields.Window.Width = 88;
                box.Controls.Add(Row(fields.Method, fields.Window), 1, 1);
                box.Controls.Add(Row(fields.Normalize, fields.Detrend), 1, 2);
                table.Controls.Add(box, 0, i);
            }
            var options = Row(match, Button("解析を適用", async () => await UpdateAnalysis()));
            table.Controls.Add(options, 0, 2);
            table.Controls.Add(TimeZoomBar(DetailButton(plots.Length)), 0, 3);
            analysisPlot.Dock = DockStyle.Fill;
            WirePlot(analysisPlot);
            table.Controls.Add(analysisPlot, 0, 4);
            page.Controls.Add(table);
        }

        private FlowLayoutPanel TimeZoomBar(Button detail = null)
        {
            var more = Button("＋", () => ZoomAtCursor(1));
            var less = Button("－", () => ZoomAtCursor(-1));
            more.AccessibleName = "時間軸を拡大";
            less.AccessibleName = "時間軸を縮小";
            var all = Button("全範囲", () => Zoom(-1, 0));
            var caption = Label("時間軸", Palette.Muted);
            return detail == null ? Row(caption, more, less, all) : Row(caption, more, less, all, detail);
        }

        private void ZoomAtCursor(int sign)
        {
            int center = row >= rangeStart && row <= rangeEnd ? row : rangeStart + (rangeEnd - rangeStart) / 2;
            Zoom(center, sign);
        }

        private Button DetailButton(int index)
        {
            var button = Button("拡大表示", () => SetGraphDetail(detailGraph == index ? -1 : index));
            button.Padding = new Padding(3, 0, 3, 0);
            button.Margin = new Padding(3, 0, 3, 0);
            detailButtons[index] = button;
            return button;
        }

        private void SetGraphDetail(int index)
        {
            detailGraph = index;
            split.SuspendLayout();
            graphTable.SuspendLayout();
            analysisTable.SuspendLayout();
            try
            {
                bool single = index >= 0 && index < plots.Length;
                for (int i = 0; i < plots.Length; i++)
                {
                    bool visible = !single || i == index;
                    graphTable.GetControlFromPosition(0, 2 * i).Visible = visible;
                    plots[i].Visible = visible;
                    graphTable.RowStyles[2 * i].Height = visible ? 27 : 0;
                    var style = graphTable.RowStyles[2 * i + 1];
                    style.SizeType = visible ? SizeType.Percent : SizeType.Absolute;
                    style.Height = visible ? 100 : 0;
                }
                for (int i = 0; i < detailButtons.Length; i++)
                    detailButtons[i].Text = i == index ? "元に戻す" : "拡大表示";
                bool analysisDetail = index == plots.Length;
                for (int i = 0; i < 3; i++)
                {
                    analysisTable.GetControlFromPosition(0, i).Visible = !analysisDetail;
                    analysisTable.RowStyles[i].Height = analysisDetail ? 0 : (i == 2 ? 38 : 98);
                }
                split.GetControlFromPosition(0, 0).Visible = index < 0;
                split.ColumnStyles[0].Width = index < 0 ? 48 : 0;
                split.ColumnStyles[1].Width = index < 0 ? 52 : 100;
            }
            finally
            {
                graphTable.ResumeLayout(true);
                analysisTable.ResumeLayout(true);
                split.ResumeLayout(true);
            }
        }

        private void BuildSettings()
        {
            var page = Page("設定");
            var table = Table(2, 13);
            settingsTable = table;
            table.AutoScroll = true;
            table.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 135));
            table.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
            for (int i = 0; i < 12; i++) table.RowStyles.Add(new RowStyle(SizeType.Absolute, 34));
            table.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
            AddFormulaSetting(table, 0, "時間 [s]", timeFormula, timeApplied);
            AddFormulaSetting(table, 1, "速度 / 距離", speedFormula, speedApplied);
            AddSetting(table, 2, "速度換算", diff);
            AddFormulaSetting(table, 3, "角速度", gyroFormula, gyroApplied);
            gyroScale.DecimalPlaces = 3; gyroScale.Increment = 0.001m; gyroScale.Width = 83;
            AddSetting(table, 4, "角速度の単位・倍率", Row(radians, gyroScale));
            AddSetting(table, 5, "操作・コース方向", Row(reverse, graphClick));
            window.Width = 70;
            AddSetting(table, 6, "短縮の参考線 / 窓", Row(shortcut, window));
            for (int i = 0; i < 3; i++)
            {
                int index = i;
                flagChecks[i] = Check("表示");
                flagColumns[i] = Combo();
                flagColumns[i].Width = 200;
                flagChecks[i].CheckedChanged += (s, e) => ApplyPlotFlag(index, true);
                flagColumns[i].SelectedIndexChanged += (s, e) => ApplyPlotFlag(index, false);
                AddSetting(table, 7 + i, "フラグ " + (i + 1), Row(flagChecks[i], flagColumns[i]));
            }
            var note = Label("空欄・auto は自動換算。速度 mm/s、累積距離 mm。", Palette.Muted);
            note.Dock = DockStyle.Fill;
            table.RowStyles[10].Height = 28;
            table.Controls.Add(note, 0, 10); table.SetColumnSpan(note, 2);
            var actions = Row(Button("適用", async () => await ApplySettings()),
                Button("設定CSVを読込", async () => await ImportSettings()),
                Button("設定CSVを保存", async () => await ExportSettings()));
            table.Controls.Add(actions, 0, 11); table.SetColumnSpan(actions, 2);
            page.Controls.Add(table);
        }

        private void AddFormulaSetting(TableLayoutPanel table, int row, string caption, FormulaBox editor, Label applied)
        {
            var fields = Table(2, 2);
            fields.RowStyles.Add(new RowStyle(SizeType.Absolute, 30));
            fields.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
            fields.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
            fields.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 65));
            editor.Dock = DockStyle.Fill;
            fields.Controls.Add(editor, 0, 0);
            var button = Button("候補", () => {
                if (log == null) { Report("ログを開くと列候補を表示できます。", false); return; }
                editor.Focus();
                formulaSuggestions.Show(editor, true);
            });
            button.AccessibleName = caption + "の列候補";
            button.Margin = new Padding(3, 1, 3, 1);
            fields.Controls.Add(button, 1, 0);
            applied.AutoSize = false;
            applied.AutoEllipsis = true;
            applied.Dock = DockStyle.Fill;
            applied.Margin = new Padding(4, 0, 4, 0);
            fields.Controls.Add(applied, 0, 1);
            fields.SetColumnSpan(applied, 2);
            AddSetting(table, row, caption, fields);
        }

        private void UpdateAppliedFormulas()
        {
            SetAppliedFormula(0, timeApplied, settings.Time, course == null ? null : course.TimeEquation);
            SetAppliedFormula(1, speedApplied, settings.Speed, course == null ? null :
                course.SpeedEquation + (settings.Diff ? " [mm]" : " [mm/s]"));
            SetAppliedFormula(3, gyroApplied, settings.Gyro, course == null ? null :
                course.AngularSource + (course.UsesRecordedAngle ? " （ログの保存角度 [deg]）" :
                    settings.Radians ? " [rad/s]" : " [deg/s]"));
        }

        private void SetAppliedFormula(int row, Label label, string setting, string value)
        {
            bool show = value != null && Course.IsAuto(setting);
            label.Text = show ? "適用中  " + value : "";
            label.Visible = show;
            var fields = (TableLayoutPanel)label.Parent;
            settingsTable.RowStyles[row].Height = fields.RowStyles[0].Height + (show ? label.Font.Height + 3 : 0);
        }

        private void ApplyPlotFlag(int index, bool changedCheck)
        {
            if (updating || log == null) return;
            string name = Chosen(flagColumns[index], "none");
            bool enabled = flagChecks[index].Checked;
            settings.Flags[index] = name;
            settings.FlagEnabled[index] = enabled;
            var values = enabled && name != "none" ? log.Column(name) : null;
            coursePlot.SetFlag(index, values);

            string label = "フラグ " + (index + 1);
            if (!enabled)
            {
                if (changedCheck) Report(label + " を非表示にしました。", false);
            }
            else if (values == null) Report(label + " の表示列を選んでください。", false);
            else if (!Array.Exists(values, value => value > 0)) Report(name + " に 0 より大きい値がありません。", false);
            else Report(label + " を軌跡に表示しました（" + name + "）。", false);
        }

        private static void AddSetting(TableLayoutPanel table, int row, string caption, Control input)
        {
            table.Controls.Add(Label(caption, Palette.Muted), 0, row);
            input.Dock = DockStyle.Fill;
            table.Controls.Add(input, 1, row);
        }

        private TabPage Page(string title)
        {
            var page = new TabPage(title) {BackColor = Palette.Background, ForeColor = Palette.Text, Padding = new Padding(4)};
            tabs.TabPages.Add(page);
            return page;
        }

        private void WirePlot(TimePlot plot)
        {
            plot.RowSelected += i => { if (settings.GraphClick) SelectRow(i); };
            plot.RowStepped += Step;
            plot.Zoomed += Zoom;
            plot.PanStarted += StopFollowForPan;
            plot.PanRequested += PanTime;
        }

        private async Task Initialize()
        {
            ViewerSettings candidate = settings;
            if (File.Exists(settingsPath))
            {
                try { candidate = ViewerSettings.Read(settingsPath, defaultFolder); }
                catch (Exception error) { Report(error.Message, true); }
            }
            ApplySettingsControls(candidate);
            if (!string.IsNullOrWhiteSpace(startupFile))
            {
                string path = Path.GetFullPath(startupFile);
                await OpenDirectory(Path.GetDirectoryName(path), path, candidate);
            }
            else await OpenDirectory(candidate.Folder, null, candidate);
        }

        private async Task PickFolder()
        {
            if (busy) return;
            using (var file = new FolderBrowserDialog {Description = "走行CSVのフォルダ", ShowNewFolderButton = false})
            {
                if (Directory.Exists(settings.Folder)) file.SelectedPath = settings.Folder;
                if (file.ShowDialog(this) == DialogResult.OK) await OpenDirectory(file.SelectedPath, null, settings);
            }
        }

        private async Task PickFile()
        {
            if (busy) return;
            using (var file = new OpenFileDialog {Filter = "走行ログ (*.csv)|*.csv", InitialDirectory = settings.Folder})
                if (file.ShowDialog(this) == DialogResult.OK) await OpenFile(file.FileName);
        }

        private async Task OpenFile(string file)
        {
            if (!string.Equals(Path.GetExtension(file), ".csv", StringComparison.OrdinalIgnoreCase))
            {
                Report("走行ログのCSVを指定してください。", true);
                return;
            }
            await OpenDirectory(Path.GetDirectoryName(file), file, settings);
        }

        private async Task OpenDirectory(string folder, string chosen, ViewerSettings candidate, bool importing = false)
        {
            await Work("ログ一覧を読み込み中…", async () => {
                var selection = await Task.Run(() => {
                    var list = LogItem.List(folder);
                    if (chosen == null)
                    {
                        string rejected = null;
                        foreach (var entry in list.Take(8))
                        {
                            try { return Tuple.Create(list, entry, RenderData.Read(entry.Path, candidate, 0), rejected); }
                            catch (Exception error)
                            {
                                if (!(error is FormatException || error is IOException || error is UnauthorizedAccessException
                                    || error is DecoderFallbackException || error is ArithmeticException)) throw;
                                if (rejected == null) rejected = entry.Name + "  " + error.Message;
                            }
                        }
                        if (importing && rejected != null) throw new FormatException(rejected);
                        return Tuple.Create(list, (LogItem)null, (RenderData)null, rejected);
                    }
                    var open = list.Find(x => SamePath(x.Path, chosen));
                    if (open == null)
                    {
                        open = LogItem.Read(new FileInfo(chosen));
                        list.Insert(0, open);
                    }
                    return Tuple.Create(list, open, RenderData.Read(open.Path, candidate, 0), (string)null);
                });
                if (IsDisposed) return;
                bool settingsChanged = !ReferenceEquals(settings, candidate);
                settings = candidate;
                settings.Folder = Path.GetFullPath(folder);
                folderText.Text = settings.Folder;
                items.Clear(); items.AddRange(selection.Item1);
                UpdateList(selection.Item2);
                rotation = 0;
                Display(selection.Item3, true, settingsChanged);
                if (selection.Item4 != null) Report(selection.Item4, true);
                else if (selection.Item2 == null) Report("このフォルダには数字名の走行CSVがありません。", false);
                else Report(string.Format("{0} 件  |  Ctrl + ホイールで時間軸を拡大  |  右クリックで全体表示", items.Count), false);
            });
        }

        private LogItem SelectedLogToLoad()
        {
            var item = runList.SelectedItem as LogItem;
            return item != null && (log == null || !SamePath(item.Path, log.Path)) ? item : null;
        }

        private async Task LoadSelectedLog()
        {
            if (updating || busy || IsDisposed) return;
            var item = SelectedLogToLoad();
            if (item == null) return;

            string previousStatus = status.Text;
            Color previousColor = status.ForeColor;
            await Work(item.Name + " を読み込み中…", async () => {
                try
                {
                    var data = await Task.Run(() => RenderData.Read(item.Path, settings, 0));
                    if (IsDisposed || runList.SelectedItem != item) return;
                    rotation = 0;
                    Display(data, true, false);
                    Report(item.Name + " を読み込みました。", false);
                }
                catch
                {
                    if (IsDisposed || runList.SelectedItem != item) return;
                    updating = true;
                    try { runList.SelectedItem = items.Find(x => log != null && SamePath(x.Path, log.Path)); }
                    finally { updating = false; UpdateLogNavigation(); }
                    throw;
                }
                finally
                {
                    if (!IsDisposed && runList.SelectedItem != item)
                    {
                        status.Text = previousStatus;
                        status.ForeColor = previousColor;
                    }
                }
            });
        }

        private static bool SamePath(string a, string b) { return string.Equals(a, b, StringComparison.OrdinalIgnoreCase); }

        private void UpdateList(LogItem selected)
        {
            updating = true;
            runList.BeginUpdate();
            try
            {
                runList.Items.Clear();
                runList.Items.AddRange(items.ToArray());
                runList.SelectedItem = selected;
            }
            finally { runList.EndUpdate(); updating = false; UpdateLogNavigation(); }
        }

        private void Display(RenderData data, bool newFile, bool settingsChanged)
        {
            formulaSuggestions.Hide();
            string[] names = data == null ? new string[0] : data.Log.Names;
            bool columnsChanged = log == null || !log.Names.SequenceEqual(names);
            log = data == null ? null : data.Log;
            course = data == null ? null : data.Course;
            int count = log == null ? 0 : log.Count;
            if (newFile) { rangeStart = 0; rangeEnd = count - 1; row = 0; }
            updating = true;
            try
            {
                for (int i = 0; i < graphColumns.Length; i++)
                    SetColumns(graphColumns[i], names, settings.Graphs[i], false, columnsChanged);
                for (int i = 0; i < flagColumns.Length; i++)
                    SetColumns(flagColumns[i], names, settings.Flags[i], true, columnsChanged);
                for (int i = 0; i < analysis.Length; i++)
                {
                    var column = analysis[i].Column;
                    string choice = settingsChanged ? settings.Analysis[i].Name : Chosen(column, settings.Analysis[i].Name);
                    SetColumns(column, names, choice, true, columnsChanged);
                }
                if (settingsChanged) LoadFields(settings);
                primary = data == null ? null : data.Primary;
                var line = data == null ? null : data.Line;
                bool ready = line != null && line.Error == null;
                showWhiteLine.Visible = ready;
                showWhiteLine.Checked = ready && settings.ShowWhiteLine;
                if (ready)
                {
                    showWhiteLine.Text = line.Complete ? "復元白線" : "復元白線（一部）";
                    Report(showWhiteLine.Text + "　一次 " + (primary == null ? Path.GetFileNameWithoutExtension(log.Path) : primary.Number)
                        + "　" + line.Samples.Count + " 点　円弧 " + line.Arcs + " か所　補間 " + line.Filled
                        + " 点　欠測 " + line.Gaps + " 区間　" + line.Correction + "　" + line.Forward, false);
                }
                else if (line != null) Report("白線の復元不可　" + line.Error, true);
                bool available = primary != null && primary.Error == null;
                showPrimary.Visible = available;
                showPrimary.Checked = available && settings.ShowPrimary;
                primaryWarning.Visible = primary != null && !available;
                if (available) showPrimary.Text = "一次 " + primary.Number;
                else if (primary != null)
                {
                    primaryWarning.Text = primary.Number == null ? "一次の参照先不明" : "一次 " + primary.Number + "（読込不可）";
                    Report(primaryWarning.Text + "　" + primary.Error, true);
                }
            }
            finally { updating = false; }
            UpdateAppliedFormulas();
            loaded.Text = log == null ? "ログ未選択" : Path.GetFileName(log.Path) + "  ·  " + count.ToString("N0") + " 行  ·  " + log.Names.Length + " 列";
            runTime.Text = course == null ? "走行タイム  —" : string.Format(CultureInfo.InvariantCulture,
                "走行タイム  {0:F3} s", course.Time[count - 1]);
            metadata.Lines = log == null ? new string[0] : log.Metadata;
            if (log != null && log.Metadata.All(string.IsNullOrWhiteSpace)) metadata.Text = "メタデータの記録がありません。";
            var flags = new double[flagColumns.Length][];
            if (log != null)
                for (int i = 0; i < flags.Length; i++)
                    if (settings.FlagEnabled[i]) flags[i] = log.Column(settings.Flags[i]);
            coursePlot.SetData(course, data == null ? null : data.ShortcutX, data == null ? null : data.ShortcutY, flags, settings.Reverse);
            coursePlot.SetLine(data == null ? null : data.Line, rotation, showWhiteLine.Checked);
            coursePlot.SetPrimary(showPrimary.Checked ? primary : null);
            sensor.SetData(log, course);
            for (int i = 0; i < plots.Length; i++) RefreshGraph(i);
            SetAnalysis(data == null ? null : data.Left, data == null ? null : data.Right);
            RefreshRange();
            slider.SetPosition(Math.Max(0, count - 1), row);
            slider.Enabled = course != null;
            SelectRow(row);
        }

        private void RefreshGraph(int i)
        {
            string name = graphColumns[i].SelectedItem as string;
            plots[i].SetData(course == null ? null : course.Time, log == null || name == null ? null : log.Column(name),
                name, null, null, false, false, i == plots.Length - 1);
        }

        private void SetAnalysis(double[] first, double[] second)
        {
            analysisPlot.SetData(course == null ? null : course.Time, first, settings.Analysis[0].Name,
                second, settings.Analysis[1].Name, settings.Match, true, true);
        }

        private void RefreshRange()
        {
            scrollTimer.Stop();
            visibleStart = scrollTarget = course == null ? 0 : course.Time[rangeStart];
            rangeTimeSpan = course == null ? 0 : course.Time[rangeEnd] - visibleStart;
            foreach (var p in plots) p.SetRange(rangeStart, rangeEnd);
            analysisPlot.SetRange(rangeStart, rangeEnd);
        }

        private void FollowSelectedTime()
        {
            double[] time = course.Time;
            double latestStart = time[time.Length - 1] - rangeTimeSpan;
            if (latestStart <= time[0]) return;

            // The cursor can move in the central half before the view begins to scroll.
            double offset = time[row] - scrollTarget;
            double next = scrollTarget;
            if (offset < rangeTimeSpan * 0.25) next = time[row] - rangeTimeSpan * 0.25;
            else if (offset > rangeTimeSpan * 0.75) next = time[row] - rangeTimeSpan * 0.75;
            scrollTarget = Math.Max(time[0], Math.Min(latestStart, next));
            if (scrollTarget != visibleStart && !scrollTimer.Enabled)
            {
                scrollStamp = Stopwatch.GetTimestamp();
                scrollTimer.Start();
            }
        }

        private void AdvanceScroll()
        {
            long now = Stopwatch.GetTimestamp();
            double seconds = Math.Min(0.05, (double)(now - scrollStamp) / Stopwatch.Frequency);
            scrollStamp = now;
            double next = scrollTarget + (visibleStart - scrollTarget) * Math.Exp(-seconds / 0.04);
            if (next == visibleStart || Math.Abs(next - scrollTarget) <= rangeTimeSpan * 0.0004)
            {
                next = scrollTarget;
                scrollTimer.Stop();
            }
            SetVisibleWindow(next);
        }

        private void StopFollowForPan()
        {
            scrollTimer.Stop();
            scrollTarget = visibleStart;
        }

        private void PanTime(double start)
        {
            if (course == null) return;
            double[] time = course.Time;
            double next = Math.Max(time[0], Math.Min(time[time.Length - 1] - rangeTimeSpan, start));
            if (next == visibleStart) return;
            // Keep the Y locations of all charts while their shared time axis moves.
            foreach (var plot in plots) plot.PinVerticalRange();
            analysisPlot.PinVerticalRange();
            scrollTarget = next;
            SetVisibleWindow(next);
        }

        private void SetVisibleWindow(double next)
        {
            visibleStart = next;
            double[] time = course.Time;
            double end = Math.Min(time[time.Length - 1], next + rangeTimeSpan);
            rangeStart = Math.Min(time.Length - 2, Course.NearestTime(time, next));
            rangeEnd = Math.Max(rangeStart + 1, Course.NearestTime(time, end));
            foreach (var plot in plots) plot.SetWindow(next, end);
            analysisPlot.SetWindow(next, end);
        }

        private void SelectRow(int index)
        {
            if (course == null) { position.Text = "—"; return; }
            row = Math.Max(0, Math.Min(index, course.Time.Length - 1));
            FollowSelectedTime();
            slider.MoveTo(row);
            position.Text = string.Format(CultureInfo.InvariantCulture, "{0:F3} s  |  行 {1:N0}/{2:N0}  |  {3:F3} m/s  |  {4:F1} mm",
                course.Time[row], row + 1, course.Time.Length, course.Speed[row] / 1000, course.Distance[row]);
            coursePlot.SetIndex(row);
            foreach (var p in plots) p.SetIndex(row);
            analysisPlot.SetIndex(row);
            sensor.SelectRow(row);
        }

        private void Step(int step) { SelectRow(row + step); }
        private void Zoom(int target, int sign)
        {
            if (course == null) return;
            int last = course.Time.Length - 1;
            if (target < 0) { rangeStart = 0; rangeEnd = last; }
            else
            {
                int width = rangeEnd - rangeStart;
                double fraction = (double)(target - rangeStart) / Math.Max(1, width);
                int newWidth = Math.Min(last, Math.Max(1, (int)Math.Round(width * (sign > 0 ? 0.65 : 1.55))));
                rangeStart = Math.Max(0, Math.Min(last - newWidth, target - (int)Math.Round(newWidth * fraction)));
                rangeEnd = rangeStart + newWidth;
            }
            RefreshRange();
        }

        private void ToggleExpand()
        {
            expanded = !expanded;
            tabs.Visible = !expanded;
            split.ColumnStyles[0].Width = expanded ? 100 : 48;
            split.ColumnStyles[1].Width = expanded ? 0 : 52;
            expand.Text = expanded ? "元に戻す" : "拡大";
        }

        protected override bool ProcessCmdKey(ref Message msg, Keys keyData)
        {
            if (keyData == Keys.Escape && detailGraph >= 0)
            {
                SetGraphDetail(-1);
                return true;
            }
            var focused = FindFocused(this);
            if (course != null && !(focused is TextBoxBase) && !(focused is ComboBox) && !(focused is NumericUpDown)
                && ((keyData == Keys.Left) || (keyData == Keys.Right)))
            {
                Step(keyData == Keys.Left ? -1 : 1);
                return true;
            }
            return base.ProcessCmdKey(ref msg, keyData);
        }
        private static Control FindFocused(Control root)
        {
            foreach (Control control in root.Controls)
                if (control.ContainsFocus) return FindFocused(control);
            return root;
        }

        private async Task ApplySettings()
        {
            if (busy) return;
            var candidate = new ViewerSettings {
                Folder = settings.Folder, Time = timeFormula.Text.Trim(), Speed = speedFormula.Text.Trim(),
                Gyro = gyroFormula.Text.Trim(), Diff = diff.Checked, Radians = radians.Checked, Reverse = reverse.Checked,
                GraphClick = graphClick.Checked, Shortcut = shortcut.Checked, ShortcutWindow = (int)window.Value,
                Scale = (double)gyroScale.Value, Match = settings.Match, ShowPrimary = settings.ShowPrimary,
                ShowWhiteLine = settings.ShowWhiteLine
            };
            candidate.Graphs = (string[])settings.Graphs.Clone();
            for (int i = 0; i < 3; i++)
            {
                candidate.Flags[i] = Chosen(flagColumns[i], settings.Flags[i]);
                candidate.FlagEnabled[i] = flagChecks[i].Checked;
            }
            for (int i = 0; i < 2; i++) candidate.Analysis[i] = settings.Analysis[i];
            await UpdateCourse(candidate, rotation);
        }

        private async Task UpdateCourse(ViewerSettings candidate, double angle)
        {
            await Work("軌跡を計算中…", async () => {
                var source = log;
                var data = await Task.Run(() => {
                    foreach (string expression in new[] {candidate.Time, candidate.Speed, candidate.Gyro})
                        if (!Course.IsAuto(expression)) Equation.Compile(expression);
                    return source == null ? null : new RenderData(source, candidate, angle);
                });
                if (IsDisposed) return;
                settings = candidate; rotation = angle;
                Display(data, false, true);
                Report("軌跡と表示設定を更新しました。", false);
            });
        }

        private async Task UpdateAnalysis()
        {
            if (log == null || busy) return;
            var left = analysis[0].Selection();
            var right = analysis[1].Selection();
            bool axes = match.Checked;
            var source = log;
            await Work("波形を解析中…", async () => {
                var pair = await Task.Run(() => Tuple.Create(left.Apply(source), right.Apply(source)));
                if (IsDisposed) return;
                settings.Analysis[0] = left; settings.Analysis[1] = right; settings.Match = axes;
                SetAnalysis(pair.Item1, pair.Item2);
                Report("波形を更新しました。", false);
            });
        }

        private async Task ImportSettings()
        {
            if (busy) return;
            using (var file = new OpenFileDialog {Filter = "設定CSV (*.csv)|*.csv"})
            {
                if (file.ShowDialog(this) != DialogResult.OK) return;
                ViewerSettings candidate;
                try { candidate = ViewerSettings.Read(file.FileName, settings.Folder); }
                catch (Exception error) { Report(error.Message, true); return; }
                string chosen = !SamePath(settings.Folder, candidate.Folder) || log == null ? null : log.Path;
                await OpenDirectory(candidate.Folder, chosen, candidate, true);
            }
        }

        private Task ExportSettings()
        {
            if (!busy)
                using (var file = new SaveFileDialog {Filter = "設定CSV (*.csv)|*.csv", FileName = "LogViewerSetting.csv"})
                    if (file.ShowDialog(this) == DialogResult.OK)
                    {
                        try { settings.Save(file.FileName); Report("適用済みの設定を保存しました。", false); }
                        catch (Exception error) { Report(error.Message, true); }
                    }
            return Task.FromResult(0);
        }

        private void ApplySettingsControls(ViewerSettings candidate)
        {
            updating = true;
            try { LoadFields(candidate); }
            finally { updating = false; }
        }

        private void LoadFields(ViewerSettings candidate)
        {
            timeFormula.Text = candidate.Time; speedFormula.Text = candidate.Speed; gyroFormula.Text = candidate.Gyro;
            diff.Checked = candidate.Diff; radians.Checked = candidate.Radians; reverse.Checked = candidate.Reverse;
            graphClick.Checked = candidate.GraphClick; shortcut.Checked = candidate.Shortcut;
            window.Value = candidate.ShortcutWindow; gyroScale.Value = (decimal)candidate.Scale;
            match.Checked = candidate.Match;
            for (int i = 0; i < 3; i++) flagChecks[i].Checked = candidate.FlagEnabled[i];
            for (int i = 0; i < 2; i++) analysis[i].SetOptions(candidate.Analysis[i]);
        }

        private static string Chosen(ComboBox combo, string fallback)
        {
            string selected = combo.SelectedItem as string;
            return selected == null ? fallback : selected;
        }

        private static void SetColumns(ComboBox combo, string[] names, string choice, bool optional, bool columnsChanged)
        {
            if (columnsChanged) combo.BeginUpdate();
            try
            {
                if (columnsChanged)
                {
                    combo.Items.Clear();
                    if (optional) combo.Items.Add("none");
                    combo.Items.AddRange(names);
                }
                int index = combo.Items.IndexOf(choice);
                if (index < 0 && combo.Items.Count > 0) index = 0;
                if (combo.SelectedIndex != index) combo.SelectedIndex = index;
            }
            finally { if (columnsChanged) combo.EndUpdate(); }
        }

        private async Task Work(string caption, Func<Task> action)
        {
            if (busy) return;
            busy = true;
            status.Text = caption; status.ForeColor = Palette.Cyan;
            try { await action(); }
            catch (Exception error) { if (!IsDisposed) Report(error.Message, true); }
            finally
            {
                busy = false;
                if (!IsDisposed && SelectedLogToLoad() != null)
                    BeginInvoke(new Action(async () => await LoadSelectedLog()));
            }
        }

        private void Report(string message, bool error)
        {
            status.Text = message;
            status.ForeColor = error ? Palette.Cursor : Palette.Muted;
            if (console.TextLength > 12000) console.Clear();
            console.AppendText(DateTime.Now.ToString("HH:mm:ss") + "  " + message + Environment.NewLine);
        }

        private static Label Label(string text, Color color)
        {
            return new Label {Text = text, ForeColor = color, AutoSize = true,
                TextAlign = ContentAlignment.MiddleLeft, Anchor = AnchorStyles.Left, Margin = new Padding(4)};
        }
        private static Button Button(string text, Action click)
        {
            var b = new Button {Text = text, AutoSize = true, BackColor = Palette.Surface, ForeColor = Palette.Text,
                FlatStyle = FlatStyle.Flat, AutoSizeMode = AutoSizeMode.GrowAndShrink, Padding = new Padding(5, 2, 5, 2)};
            b.FlatAppearance.BorderColor = Palette.Grid;
            b.Click += (s, e) => click();
            return b;
        }
        private static ComboBox Combo()
        {
            return new ComboBox {DropDownStyle = ComboBoxStyle.DropDownList, BackColor = Palette.Surface,
                ForeColor = Palette.Text, FlatStyle = FlatStyle.Flat, IntegralHeight = false, MaxDropDownItems = 17, DropDownHeight = 275};
        }
        private static CheckBox Check(string text)
        {
            return new CheckBox {Text = text, AutoSize = true, ForeColor = Palette.Text, Margin = new Padding(4, 6, 4, 3)};
        }
        private static NumericUpDown Number(decimal minimum, decimal maximum, decimal value)
        {
            return new NumericUpDown {Minimum = minimum, Maximum = maximum, Value = value,
                BorderStyle = BorderStyle.FixedSingle, BackColor = Palette.Surface, ForeColor = Palette.Text};
        }
        private static FormulaBox Input()
        {
            return new FormulaBox {BackColor = Palette.Surface, ForeColor = Palette.Text, BorderStyle = BorderStyle.FixedSingle,
                MaxLength = 512};
        }
        private static TextBox Output()
        {
            return new TextBox {Multiline = true, ReadOnly = true, Dock = DockStyle.Fill, ScrollBars = ScrollBars.Both,
                WordWrap = false, BackColor = Palette.Inset, ForeColor = Palette.Text, BorderStyle = BorderStyle.FixedSingle};
        }
        private static TableLayoutPanel Table(int columns, int rows)
        {
            return new TableLayoutPanel {Dock = DockStyle.Fill, ColumnCount = columns, RowCount = rows,
                Margin = Padding.Empty, Padding = Padding.Empty};
        }
        private static FlowLayoutPanel Row(params Control[] controls)
        {
            var row = new FlowLayoutPanel {Dock = DockStyle.Fill, WrapContents = false, Margin = Padding.Empty};
            row.Controls.AddRange(controls);
            return row;
        }

        private sealed class AnalysisFields
        {
            public readonly ComboBox Column = Combo(), Method = Combo();
            public readonly NumericUpDown Window = Number(2, int.MaxValue, 2);
            public readonly CheckBox Normalize = Check("標準化"), Detrend = Check("線形トレンド除去");
            public AnalysisFields() { Method.Items.AddRange(Wave.Methods); Method.SelectedIndex = 0; }
            public AnalysisChoice Selection()
            {
                return new AnalysisChoice {Name = Chosen(Column, "none"), Method = Chosen(Method, "none"),
                    Window = (int)Window.Value, Normalize = Normalize.Checked, Detrend = Detrend.Checked};
            }
            public void SetOptions(AnalysisChoice choice)
            {
                Method.SelectedItem = choice.Method; Window.Value = choice.Window;
                Normalize.Checked = choice.Normalize; Detrend.Checked = choice.Detrend;
            }
        }
    }

    internal sealed class RenderData
    {
        public readonly LogData Log;
        public readonly Course Course;
        public readonly PrimaryOverlay Primary;
        public readonly WhiteLine Line;
        public readonly double[] Left, Right, ShortcutX, ShortcutY;
        public RenderData(LogData log, ViewerSettings settings, double rotation)
        {
            Log = log;
            Course = Course.Build(log, settings, rotation);
            Primary = PrimaryOverlay.Read(log, settings, rotation);
            Line = Primary == null ? WhiteLine.Build(log) : Primary.Line;
            Left = settings.Analysis[0].Apply(log);
            Right = settings.Analysis[1].Apply(log);
            if (settings.Shortcut)
            {
                ShortcutX = Wave.MovingMean(Course.X, settings.ShortcutWindow);
                ShortcutY = Wave.MovingMean(Course.Y, settings.ShortcutWindow);
            }
        }
        public static RenderData Read(string file, ViewerSettings settings, double rotation)
        {
            return new RenderData(LogData.Read(file), settings, rotation);
        }
    }

    internal sealed class PrimaryOverlay
    {
        public readonly string Number, Error;
        public readonly double[] X, Y;

        public readonly WhiteLine Line;
        private PrimaryOverlay(string number, Course course, string error, WhiteLine line = null)
        {
            Line = line;
            Number = number;
            Error = error;
            if (course != null) { X = course.X; Y = course.Y; }
        }

        private static int ReadNumber(LogData log, string key)
        {
            string value;
            int number;
            return log.Meta.TryGetValue(key, out value) && int.TryParse(value.Trim(),
                NumberStyles.AllowDecimalPoint, CultureInfo.InvariantCulture, out number) ? number : -1;
        }

        public static PrimaryOverlay Read(LogData log, ViewerSettings settings, double rotation)
        {
            // 自動走行の一次ログは自分自身の番号を持つ。SLIPの参照先も一次番号で決める。
            string mode = LogItem.Mode(log.Meta);
            if (mode == "PRIMARY" || mode == "?") return null;
            int number = ReadNumber(log, "primaryLogNumber");
            if (number <= 0) return new PrimaryOverlay(null, null, "primaryLogNumber が未記録または不正です。");
            string id = number.ToString(CultureInfo.InvariantCulture);
            try
            {
                string file = Path.Combine(Path.GetDirectoryName(log.Path), id + ".csv");
                var source = LogData.Read(file);
                if (LogItem.Mode(source.Meta) != "PRIMARY" ||
                    (source.Meta.ContainsKey("binaryLogNumber") && ReadNumber(source, "binaryLogNumber") != number))
                    throw new FormatException("参照番号に一致する一次走行ログではありません。");
                if (source.Meta.ContainsKey("logExpectedRows") && ReadNumber(source, "logExpectedRows") != source.Count)
                    throw new FormatException("一次走行の記録行数が一致しません。");
                return new PrimaryOverlay(id, Course.Build(source, settings, rotation), null, WhiteLine.Build(source));
            }
            catch (Exception error)
            {
                if (!(error is IOException || error is UnauthorizedAccessException || error is FormatException
                    || error is DecoderFallbackException || error is ArithmeticException)) throw;
                return new PrimaryOverlay(id, null, error.Message);
            }
        }
    }

    internal sealed class LogItem
    {
        public string Path, Name, Caption;
        public decimal Number;
        public override string ToString() { return Caption; }

        public static List<LogItem> List(string folder)
        {
            var entries = new List<LogItem>();
            foreach (var file in new DirectoryInfo(folder).EnumerateFiles("*.csv"))
            {
                string stem = System.IO.Path.GetFileNameWithoutExtension(file.Name);
                decimal number;
                if (stem.Length > 0 && stem.All(c => c >= '0' && c <= '9')
                    && decimal.TryParse(stem, NumberStyles.None, CultureInfo.InvariantCulture, out number))
                {
                    var entry = Read(file);
                    entry.Number = number;
                    entries.Add(entry);
                }
            }
            entries.Sort((a, b) => b.Number.CompareTo(a.Number));
            return entries;
        }

        public static LogItem Read(FileInfo file)
        {
            string mode = "?", stop = "?", date = "?", size = "?";
            try
            {
                date = file.CreationTime.ToString("MM/dd HH:mm", CultureInfo.InvariantCulture);
                size = Math.Ceiling(file.Length / 1024d).ToString(CultureInfo.InvariantCulture);
                var meta = LogData.ReadListingHeader(file.FullName);
                mode = Mode(meta);
                double code;
                if (double.TryParse(Metadata(meta, "emcStop"), NumberStyles.Float, CultureInfo.InvariantCulture, out code)
                    && Course.Finite(code) && code >= 0 && code == Math.Truncate(code))
                    stop = code.ToString("0", CultureInfo.InvariantCulture);
            }
            catch (IOException) { }
            catch (UnauthorizedAccessException) { }
            catch (FormatException) { }
            catch (DecoderFallbackException) { }
            return new LogItem {Path = file.FullName, Name = file.Name,
                Caption = file.Name + "    " + date + "    " + mode + "    Stop:" + stop + "    " + size + " KB"};
        }

        private static string Metadata(Dictionary<string, string> meta, string key)
        {
            string value;
            return meta.TryGetValue(key, out value) ? value.Trim().ToUpperInvariant() : "";
        }

        public static string Mode(Dictionary<string, string> meta)
        {
            string value = Metadata(meta, "optimalTrace"), requested = Metadata(meta, "requestedMode");
            string[] labels = {"PRIMARY", "", "DISTANCE", "SHORTCUT", "PATH", "PATH_CURVE", "SHORTCUT_CURVE"};
            if (value == "SLIP" || (value.Length > 0 && labels.Contains(value))) return value;
            double n;
            if (double.TryParse(value, NumberStyles.Float, CultureInfo.InvariantCulture, out n)
                && n >= 0 && n <= 6 && n != 1 && n == Math.Truncate(n))
                return n == 2 && requested == "SLIP" ? "SLIP" : labels[(int)n];
            return "?";
        }
    }
}
