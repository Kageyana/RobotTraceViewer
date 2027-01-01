using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Runtime.InteropServices;
using System.Text;
using System.Threading.Tasks;
using System.Windows.Forms;

namespace RobotTraceViewer
{
    internal sealed class MainForm : Form, IMessageFilter
    {
        private const int GraphHeaderHeight = 32;
        private const int NormalView = -1, CourseView = -2;
        private const string AllModes = "すべての走行モード";
        private static readonly string[] GraphTitles = {"速度", "角速度"};
        private static readonly Color[] SeriesColors = {
            Palette.Cyan, Palette.Orange, Palette.Primary, Color.FromArgb(151, 224, 140),
            Color.FromArgb(255, 145, 194), Color.FromArgb(130, 178, 255)
        };
        private readonly string startupFile;
        private readonly string settingsPath = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "RobotTraceViewer.settings.json");
        private readonly string legacySettingsPath = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "RobotTraceViewer.settings.csv");
        private readonly string defaultFolder = Path.GetFullPath(Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "..", "v2"));
        private ViewerSettings settings;
        private LogData log;
        private Course course;
        private double rotation;
        private int row, rangeStart, rangeEnd;
        private double rangeTimeSpan, visibleStart, scrollTarget;
        private long scrollStamp;
        private readonly Timer scrollTimer = new Timer {Interval = 16};
        private bool updating, busy;
        private readonly List<LogItem> items = new List<LogItem>();
        private readonly List<ComparisonRun> comparisonRuns = new List<ComparisonRun>();
        private readonly TextBox graphSearch = new TextBox {
            AccessibleName = "ログ名で検索", Dock = DockStyle.Fill, Margin = new Padding(2, 4, 0, 4),
            BackColor = Palette.Surface, ForeColor = Palette.Text, BorderStyle = BorderStyle.FixedSingle
        };
        private DataGridView graphLegend;
        private int activeGraph;
        private Button addComparison, endComparison;
        private double[] comparisonTime;
        private double comparisonStart, comparisonSpan;
        private bool Comparing { get { return comparisonRuns.Count > 0; } }
        private readonly CoursePlot coursePlot = new CoursePlot();
        private readonly CheckBox showPrimary = Check("一次走行");
        private readonly CheckBox showWhiteLine = Check("復元白線");
        private readonly CheckBox showHeading = Check("角度補正");
        private readonly CheckBox showCorrected = Check("補正後");
        private readonly CheckBox showPlan = Check("計画");
        private readonly CheckBox showError = Check("横ずれ");
        private readonly ToolTip toolTip = new ToolTip();
        private readonly ToolTip copyTip = new ToolTip();
        private double[] pathError;
        private readonly Label primaryWarning = Label("", Palette.Orange);
        private PrimaryOverlay primary;
        private readonly TimePlot analysisPlot = new TimePlot();
        private readonly SensorView sensor = new SensorView();
        private readonly TimePlot[] plots = new TimePlot[GraphTitles.Length];
        private readonly Button[] graphCaptions = new Button[GraphTitles.Length];
        private readonly ComboBox[] flagColumns = new ComboBox[3];
        private readonly CheckBox[] flagChecks = new CheckBox[3];
        private readonly AnalysisFields[] analysis = new AnalysisFields[2];
        private readonly ComboBox runList = Combo();
        private readonly ComboBox modeFilter = Combo();
        private Button previousLog, nextLog;
        private readonly SeekBar slider = new SeekBar();
        private readonly TableLayoutPanel split = new TableLayoutPanel();
        private readonly TabControl tabs = new TabControl();
        private readonly Label status = Label("", Palette.Muted);
        private readonly Label headingInfo = Label("", Palette.Cyan);
        private readonly Label loaded = Label("ログ未選択", Palette.Text);
        private readonly Label position = Label("—", Palette.Text);
        private readonly Label runTime = Label("走行タイム  —", Palette.Text);
        private readonly LinkLabel folderText = new FolderPathLink {
            Dock = DockStyle.Fill, AutoSize = false, AutoEllipsis = true, UseMnemonic = false,
            TextAlign = ContentAlignment.MiddleLeft, Margin = new Padding(4), Enabled = false,
            LinkColor = Palette.Cyan, ActiveLinkColor = Palette.Text, LinkBehavior = LinkBehavior.HoverUnderline,
            AccessibleDescription = "Enter キーでログフォルダのパスをコピーします。"
        };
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
        private TableLayoutPanel graphTable, analysisTable;
        private int expandedPane = NormalView;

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
                else if (files != null && files.Length > 1) await AddComparisonFiles(files, false);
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
            tabs.SelectedIndexChanged += (s, e) => { if (expandedPane >= 0) SetExpandedPane(NormalView); };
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
            Application.AddMessageFilter(this);
            Disposed += (s, e) => {
                Application.RemoveMessageFilter(this);
                scrollTimer.Dispose();
                toolTip.Dispose();
                copyTip.Dispose();
            };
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
            table.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 77));
            table.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 165));
            table.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 72));
            table.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 36));
            table.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 36));
            table.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 145));
            table.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 28));
            table.Controls.Add(Button("フォルダ", async () => await PickFolder()), 0, 0);
            table.Controls.Add(Button("再読込", async () => await OpenDirectory(settings.Folder, log == null ? null : log.Path, settings)), 1, 0);
            modeFilter.Dock = DockStyle.Fill;
            modeFilter.AccessibleName = "走行モードで絞り込む";
            modeFilter.Items.Add(AllModes);
            modeFilter.SelectedIndex = 0;
            modeFilter.SelectedIndexChanged += (s, e) => {
                if (updating) return;
                UpdateList(items.Find(x => log != null && SamePath(x.Path, log.Path)));
            };
            table.Controls.Add(modeFilter, 2, 0);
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
            folderText.LinkClicked += (s, e) => { if (e.Button == MouseButtons.Left) CopyFolderPath(); };
            table.Controls.Add(folderText, 7, 0);
            UpdateLogNavigation();
            return table;
        }

        private void CopyFolderPath()
        {
            if (folderText.Text.Length == 0) return;
            copyTip.Hide(folderText);
            try { Clipboard.SetText(folderText.Text, TextDataFormat.UnicodeText); }
            catch (ExternalException)
            {
                Report("パスをコピーできませんでした。もう一度クリックしてください。", true);
                return;
            }
            toolTip.Hide(folderText);
            copyTip.Show("コピーしました", folderText, 0, folderText.Height, 1000);
        }

        private void UpdateLogNavigation()
        {
            int index = runList.SelectedIndex;
            runList.Enabled = runList.Items.Count > 0;
            previousLog.Enabled = index > 0;
            nextLog.Enabled = index + 1 < runList.Items.Count;
        }

        private Control BuildCourse()
        {
            var table = Table(1, 4);
            table.Margin = new Padding(0, 0, 8, 0);
            table.RowStyles.Add(new RowStyle(SizeType.Absolute, 65));
            table.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
            table.RowStyles.Add(new RowStyle(SizeType.Absolute, 176));
            table.RowStyles.Add(new RowStyle(SizeType.Absolute, 65));
            var top = Table(1, 2);
            top.RowStyles.Add(new RowStyle(SizeType.Absolute, 29));
            top.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
            var caption = Table(3, 1);
            caption.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
            caption.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
            caption.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
            top.Controls.Add(caption, 0, 0);
            var header = Table(8, 1);
            header.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
            header.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
            header.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
            header.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
            header.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
            header.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
            header.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
            header.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 85));
            loaded.Dock = DockStyle.Fill; loaded.AutoSize = false; loaded.AutoEllipsis = true;
            caption.Controls.Add(loaded, 0, 0);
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
            showWhiteLine.Visible = false;
            showWhiteLine.Anchor = AnchorStyles.Left;
            showWhiteLine.ForeColor = Palette.Text;
            showWhiteLine.CheckedChanged += (s, e) => {
                if (updating) return;
                settings.ShowWhiteLine = showWhiteLine.Checked;
                coursePlot.ShowLine(showWhiteLine.Checked);
            };
            header.Controls.Add(showWhiteLine, 3, 0);
            showCorrected.Visible = false;
            showCorrected.Anchor = AnchorStyles.Left;
            showCorrected.CheckedChanged += async (s, e) => {
                if (updating) return;
                if (busy)
                {
                    // 読込中は切り替えず、チェックを元へ戻す。
                    updating = true;
                    showCorrected.Checked = settings.ShowCorrected;
                    updating = false;
                    return;
                }
                settings.ShowCorrected = showCorrected.Checked;
                await UpdateCourse(settings, rotation);
            };
            var methods = new ContextMenuStrip();
            var automatic = new ToolStripMenuItem("センサー推定（EKF＋RTS）");
            var legacy = new ToolStripMenuItem("従来の係数補正");
            methods.Items.AddRange(new ToolStripItem[] { automatic, legacy });
            methods.Opening += (s, e) => {
                e.Cancel = busy || log == null || Course.HasStoredCorrection(log);
                automatic.Checked = !settings.LegacySlip;
                legacy.Checked = settings.LegacySlip;
            };
            methods.ItemClicked += async (s, e) => {
                if (busy || updating) return;
                settings.LegacySlip = e.ClickedItem == legacy;
                settings.ShowCorrected = true;
                await UpdateCourse(settings, rotation);
            };
            showCorrected.ContextMenuStrip = methods;
            showCorrected.Disposed += (s, e) => methods.Dispose();
            header.Controls.Add(showCorrected, 4, 0);
            showPlan.Visible = false;
            showPlan.Anchor = AnchorStyles.Left;
            showPlan.ForeColor = Palette.Plan;
            showPlan.CheckedChanged += (s, e) => {
                if (updating) return;
                settings.ShowPlan = showPlan.Checked;
                coursePlot.ShowPlan(showPlan.Checked);
            };
            header.Controls.Add(showPlan, 5, 0);
            showError.Visible = false;
            showError.Anchor = AnchorStyles.Left;
            showError.CheckedChanged += (s, e) => {
                if (updating) return;
                settings.ShowError = showError.Checked;
                coursePlot.ShowError(showError.Checked);
            };
            header.Controls.Add(showError, 6, 0);

            toolTip.SetToolTip(showPlan, "機体が追従しようとした計画経路を赤線で重ねます");
            toolTip.SetToolTip(showError, "計画経路からの横ずれを、選択中の周だけ10倍の長さの矢印で示します");
            showHeading.Visible = false;
            showHeading.Anchor = AnchorStyles.Left;
            showHeading.CheckedChanged += async (s, e) => {
                if (updating) return;
                if (busy)
                {
                    updating = true;
                    showHeading.Checked = settings.ShowHeading && showHeading.Enabled;
                    updating = false;
                    return;
                }
                settings.ShowHeading = showHeading.Checked;
                await UpdateCourse(settings, rotation);
            };
            var headingMethods = new ContextMenuStrip();
            var autoHeading = new ToolStripMenuItem("自動（白線の方向・横位置と交差点）");
            var previousAuto = new ToolStripMenuItem("従来の自動（白線方向と交差点を統合）");
            var shortHeading = new ToolStripMenuItem("短い直線の横位置を推定＋交差点照合");
            var crossingHeading = new ToolStripMenuItem("白線方向と交差点を照合");
            var checkedLine = new ToolStripMenuItem("発進時の白線方向を照合");
            var previousHeading = new ToolStripMenuItem("従来の角度補正");
            headingMethods.Items.AddRange(new ToolStripItem[] {autoHeading, crossingHeading, checkedLine, previousHeading, shortHeading, previousAuto});
            headingMethods.Opening += (s, e) => {
                e.Cancel = busy || log == null || !showHeading.Enabled;
                autoHeading.Checked = settings.AutoHeading && !settings.PreviousAuto;
                previousAuto.Checked = settings.AutoHeading && settings.PreviousAuto;
                shortHeading.Checked = settings.LearnLateral && !settings.LegacyHeading && !settings.SkipCrossings;
                crossingHeading.Checked = settings.ManualCrossings && !settings.LegacyHeading && !settings.SkipCrossings && !settings.LearnLateral;
                checkedLine.Checked = !settings.LegacyHeading && settings.SkipCrossings;
                previousHeading.Checked = settings.LegacyHeading;
            };
            headingMethods.ItemClicked += async (s, e) => {
                if (busy || updating) return;
                settings.PreviousAuto = e.ClickedItem == previousAuto;
                settings.ManualCrossings = e.ClickedItem == crossingHeading;
                settings.LearnLateral = e.ClickedItem == shortHeading;
                settings.LegacyHeading = e.ClickedItem == previousHeading;
                settings.SkipCrossings = e.ClickedItem == checkedLine;
                settings.ShowHeading = true;
                await UpdateCourse(settings, rotation);
            };
            showHeading.ContextMenuStrip = headingMethods;
            showHeading.Disposed += (s, e) => headingMethods.Dispose();
            caption.Controls.Add(showHeading, 2, 0);
            headingInfo.Anchor = AnchorStyles.Left;
            caption.Controls.Add(headingInfo, 1, 0);
            header.Controls.Add(rotate, 7, 0);
            top.Controls.Add(header, 0, 1);
            table.Controls.Add(top, 0, 0);

            coursePlot.Dock = DockStyle.Fill;
            coursePlot.RowSelected += SelectRow;
            coursePlot.RowStepped += Step;
            coursePlot.Expanded += () => SetExpandedPane(expandedPane == CourseView ? NormalView : CourseView);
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
            var body = Table(2, 2);
            body.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
            body.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 245));
            body.RowStyles.Add(new RowStyle(SizeType.Absolute, 35));
            body.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
            var toolbar = TimeZoomBar(comparisonControls: true);
            addComparison = Button("CSVを比較", async () => await PickComparisonFiles());
            endComparison = Button("比較を終了", EndComparison);
            endComparison.Visible = false;
            toolbar.Controls.Add(addComparison);
            toolbar.Controls.Add(endComparison);
            body.Controls.Add(toolbar, 0, 0);
            body.SetColumnSpan(toolbar, 2);

            var sidebar = Table(1, 2);
            sidebar.Margin = new Padding(8, 0, 0, 0);
            sidebar.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
            sidebar.RowStyles.Add(new RowStyle(SizeType.Absolute, GraphHeaderHeight));
            sidebar.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
            var searchBar = Table(2, 1);
            searchBar.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
            searchBar.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
            searchBar.Controls.Add(Label("検索", Palette.Text), 0, 0);
            searchBar.Controls.Add(graphSearch, 1, 0);
            sidebar.Controls.Add(searchBar, 0, 0);
            graphLegend = BuildGraphLegend();
            graphSearch.TextChanged += (s, e) => RebuildGraphLegend();
            sidebar.Controls.Add(graphLegend, 0, 1);
            body.Controls.Add(sidebar, 1, 1);

            var table = Table(1, 2 * plots.Length);
            graphTable = table;
            for (int i = 0; i < plots.Length; i++)
            {
                int graph = i;
                table.RowStyles.Add(new RowStyle(SizeType.Absolute, GraphHeaderHeight));
                table.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
                var caption = Button(GraphTitles[i], () => SetActiveGraph(graph));
                caption.AutoSize = false;
                caption.Dock = DockStyle.Fill;
                caption.Margin = new Padding(0, 1, 0, 2);
                caption.TextAlign = ContentAlignment.MiddleLeft;
                graphCaptions[i] = caption;
                table.Controls.Add(caption, 0, 2 * i);
                plots[i] = new TimePlot {Dock = DockStyle.Fill};
                plots[i].MouseDown += (s, e) => SetActiveGraph(graph);
                WirePlot(plots[i], comparisonControls: true);
                table.Controls.Add(plots[i], 0, 2 * i + 1);
            }
            UpdateGraphCaptions();
            body.Controls.Add(table, 0, 1);
            page.Controls.Add(body);
        }

        private void SetActiveGraph(int graph)
        {
            if (activeGraph == graph) return;
            activeGraph = graph;
            UpdateGraphCaptions();
            RebuildGraphLegend(keepScroll: true);
        }

        private void UpdateGraphCaptions()
        {
            for (int i = 0; i < plots.Length; i++)
            {
                var caption = graphCaptions[i];
                caption.Text = GraphTitles[i] + (Comparing ? (i == 0 ? " (m/s)" : " (°/s)") : "");
                caption.ForeColor = i == activeGraph ? Palette.Cyan : Palette.Text;
                caption.FlatAppearance.BorderColor = i == activeGraph ? Palette.Cyan : Palette.Grid;
            }
        }

        private DataGridView BuildGraphLegend()
        {
            var grid = new DataGridView {
                AccessibleName = "グラフに表示するログ", Dock = DockStyle.Fill, Margin = Padding.Empty,
                BackgroundColor = Palette.Inset, BorderStyle = BorderStyle.None, GridColor = Palette.Grid,
                AllowUserToAddRows = false, AllowUserToDeleteRows = false, AllowUserToResizeRows = false,
                AllowUserToResizeColumns = false, RowHeadersVisible = false, MultiSelect = false,
                SelectionMode = DataGridViewSelectionMode.CellSelect, ScrollBars = ScrollBars.Vertical,
                CellBorderStyle = DataGridViewCellBorderStyle.SingleHorizontal, EnableHeadersVisualStyles = false,
                ColumnHeadersHeightSizeMode = DataGridViewColumnHeadersHeightSizeMode.DisableResizing,
                ColumnHeadersHeight = GraphHeaderHeight
            };
            grid.RowTemplate.Height = 24;
            grid.DefaultCellStyle.BackColor = Palette.Inset;
            grid.DefaultCellStyle.ForeColor = Palette.Text;
            grid.DefaultCellStyle.SelectionBackColor = Palette.Grid;
            grid.DefaultCellStyle.SelectionForeColor = Palette.Text;
            grid.ColumnHeadersDefaultCellStyle.BackColor = Palette.Surface;
            grid.ColumnHeadersDefaultCellStyle.ForeColor = Palette.Text;
            grid.ColumnHeadersDefaultCellStyle.Alignment = DataGridViewContentAlignment.MiddleCenter;
            grid.Columns.Add(new DataGridViewTextBoxColumn {
                HeaderText = "ログ列", ReadOnly = true, SortMode = DataGridViewColumnSortMode.NotSortable,
                AutoSizeMode = DataGridViewAutoSizeColumnMode.Fill
            });
            grid.Columns[0].HeaderCell.Style.Alignment = DataGridViewContentAlignment.MiddleLeft;
            grid.Columns.Add(new DataGridViewCheckBoxColumn {
                HeaderText = GraphTitles[activeGraph], Width = 56, SortMode = DataGridViewColumnSortMode.NotSortable
            });
            grid.CurrentCellDirtyStateChanged += (s, e) => {
                if (grid.IsCurrentCellDirty) grid.CommitEdit(DataGridViewDataErrorContexts.Commit);
            };
            grid.CellMouseDown += (s, e) => {
                if (e.Button != MouseButtons.Left || e.RowIndex < 0 || e.ColumnIndex != 0) return;
                var check = grid.Rows[e.RowIndex].Cells[1] as DataGridViewCheckBoxCell;
                if (check != null && !check.ReadOnly) check.Value = !(bool)check.Value;
            };
            grid.CellValueChanged += GraphVisibilityChanged;
            grid.CellPainting += PaintGraphLegendColor;
            return grid;
        }

        private void RebuildGraphLegend(bool keepScroll = false)
        {
            int firstRow = keepScroll ? graphLegend.FirstDisplayedScrollingRowIndex : -1;
            string query = graphSearch.Text.Trim();
            bool wasUpdating = updating;
            updating = true;
            graphLegend.SuspendLayout();
            try
            {
                graphLegend.Columns[0].HeaderText = Comparing ? "走行ログ" : "ログ列";
                graphLegend.Columns[1].HeaderText = GraphTitles[activeGraph];
                graphLegend.AccessibleName = GraphTitles[activeGraph] + "グラフに表示するログ";
                graphLegend.Rows.Clear();
                if (Comparing)
                    AddComparisonLegendRows(query);
                else if (log != null)
                {
                    var entries = settings.Graphs[activeGraph];
                    foreach (string name in log.Names)
                    {
                        if (!MatchesGraphSearch(name, query)) continue;
                        int index = entries.FindIndex(entry => entry.Name == name);
                        bool visible = index >= 0 && entries[index].Visible;
                        var row = AddGraphLegendRow(name, name, visible);
                        if (visible) row.Cells[1].Tag = SeriesColor(index);
                    }
                }
            }
            finally
            {
                graphLegend.ResumeLayout(true);
                updating = wasUpdating;
            }
            if (firstRow >= 0 && firstRow < graphLegend.Rows.Count)
                graphLegend.FirstDisplayedScrollingRowIndex = firstRow;
        }

        private static bool MatchesGraphSearch(string name, string query)
        {
            return name.IndexOf(query, StringComparison.OrdinalIgnoreCase) >= 0;
        }

        private DataGridViewRow AddGraphLegendRow(string name, string tooltip, bool visible)
        {
            var row = graphLegend.Rows[graphLegend.Rows.Add(name, visible)];
            row.Cells[0].ToolTipText = tooltip;
            return row;
        }

        private void GraphVisibilityChanged(object sender, DataGridViewCellEventArgs e)
        {
            if (updating || e.RowIndex < 0 || e.ColumnIndex < 1) return;
            var row = graphLegend.Rows[e.RowIndex];
            var cell = row.Cells[e.ColumnIndex] as DataGridViewCheckBoxCell;
            if (cell == null) return;

            int graph = activeGraph;
            bool visible = (bool)cell.Value;
            var run = row.Tag as ComparisonRun;
            if (run != null)
            {
                run.Visible[graph] = visible;
                cell.Tag = visible ? (object)ComparisonColor(comparisonRuns.IndexOf(run)) : null;
                RefreshComparisonGraph(graph, ComparisonCursor());
            }
            else
            {
                string name = (string)row.Cells[0].Value;
                var entries = settings.Graphs[graph];
                int index = entries.FindIndex(entry => entry.Name == name);
                if (index < 0)
                {
                    if (!visible) return;
                    index = entries.Count;
                    entries.Add(new GraphSeries(name));
                }
                entries[index].Visible = visible;
                cell.Tag = visible ? (object)SeriesColor(index) : null;
                RefreshGraphWindow(graph);
            }
            graphLegend.InvalidateCell(cell);
        }

        private void PaintGraphLegendColor(object sender, DataGridViewCellPaintingEventArgs e)
        {
            if (e.RowIndex < 0 || e.ColumnIndex < 1) return;
            var color = graphLegend.Rows[e.RowIndex].Cells[e.ColumnIndex].Tag;
            if (!(color is Color)) return;
            e.Paint(e.ClipBounds, e.PaintParts);
            using (var pen = new Pen((Color)color, 2))
            {
                int y = e.CellBounds.Top + e.CellBounds.Height / 2;
                e.Graphics.DrawLine(pen, e.CellBounds.Right - 14, y, e.CellBounds.Right - 6, y);
            }
            e.Handled = true;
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
            table.Controls.Add(TimeZoomBar(), 0, 3);
            analysisPlot.Dock = DockStyle.Fill;
            WirePlot(analysisPlot);
            table.Controls.Add(analysisPlot, 0, 4);
            page.Controls.Add(table);
        }

        private FlowLayoutPanel TimeZoomBar(bool comparisonControls = false)
        {
            return Row(Button("全範囲", () => ResetZoom(comparisonControls)));
        }

        bool IMessageFilter.PreFilterMessage(ref Message message)
        {
            const int mouseWheel = 0x020A, controlKey = 0x0008;
            long state = message.WParam.ToInt64();
            if (message.Msg != mouseWheel || (state & controlKey) == 0 || !ContainsFocus) return false;

            // Windows can send the wheel message to the focused control instead of the chart under the pointer.
            var target = Control.FromChildHandle(message.HWnd);
            if (target == null || target.FindForm() != this) return false;
            long location = message.LParam.ToInt64();
            var screen = new Point(unchecked((short)location), unchecked((short)(location >> 16)));
            int delta = unchecked((short)(state >> 16));
            foreach (var plot in plots)
                if (plot.Visible && plot.ZoomAtPointer(plot.PointToClient(screen), delta)) return true;
            return analysisPlot.Visible && analysisPlot.ZoomAtPointer(analysisPlot.PointToClient(screen), delta);
        }

        private void SetExpandedPane(int pane)
        {
            expandedPane = pane;
            split.SuspendLayout();
            graphTable.SuspendLayout();
            analysisTable.SuspendLayout();
            try
            {
                bool single = pane >= 0 && pane < plots.Length;
                if (single) SetActiveGraph(pane);
                for (int i = 0; i < plots.Length; i++)
                {
                    bool visible = !single || i == pane;
                    graphTable.GetControlFromPosition(0, 2 * i).Visible = visible;
                    plots[i].Visible = visible;
                    graphTable.RowStyles[2 * i].Height = visible ? GraphHeaderHeight : 0;
                    var style = graphTable.RowStyles[2 * i + 1];
                    style.SizeType = visible ? SizeType.Percent : SizeType.Absolute;
                    style.Height = visible ? 100 : 0;
                }
                bool analysisDetail = pane == plots.Length;
                for (int i = 0; i < 3; i++)
                {
                    analysisTable.GetControlFromPosition(0, i).Visible = !analysisDetail;
                    analysisTable.RowStyles[i].Height = analysisDetail ? 0 : (i == 2 ? 38 : 98);
                }
                bool courseOnly = pane == CourseView;
                split.GetControlFromPosition(0, 0).Visible = pane < 0;
                tabs.Visible = !courseOnly;
                float courseWidth = courseOnly ? 100 : pane == NormalView ? 48 : 0;
                split.ColumnStyles[0].Width = courseWidth;
                split.ColumnStyles[1].Width = 100 - courseWidth;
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
                Button("設定を読み込む", async () => await ImportSettings()),
                Button("設定を保存", async () => await ExportSettings()));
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

        private void WirePlot(TimePlot plot, bool comparisonControls = false)
        {
            plot.RowSelected += i => { if (settings.GraphClick) SelectRow(i); };
            plot.RowStepped += Step;
            plot.ZoomRequested += (start, span) => {
                if (comparisonControls && Comparing) SetComparisonWindow(start, span);
                else if (course != null)
                {
                    scrollTimer.Stop();
                    rangeTimeSpan = span;
                    scrollTarget = start;
                    SetVisibleWindow(start);
                }
            };
            plot.ResetRequested += () => ResetZoom(comparisonControls);
            plot.PanStarted += () => { if (!comparisonControls || !Comparing) StopFollowForPan(); };
            plot.PanRequested += start => {
                if (comparisonControls && Comparing) SetComparisonWindow(start, comparisonSpan);
                else PanTime(start);
            };
        }

        private async Task Initialize()
        {
            string sourcePath = File.Exists(settingsPath) ? settingsPath : legacySettingsPath;
            if (File.Exists(sourcePath))
            {
                try { settings = ViewerSettings.Read(sourcePath, defaultFolder); }
                catch (Exception error) { Report(error.Message, true); }
            }
            ApplySettingsControls(settings);
            if (!string.IsNullOrWhiteSpace(startupFile))
            {
                string path = Path.GetFullPath(startupFile);
                await OpenDirectory(Path.GetDirectoryName(path), path, settings);
            }
            else await OpenDirectory(settings.Folder, null, settings);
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

        private async Task PickComparisonFiles()
        {
            if (busy) return;
            using (var file = new OpenFileDialog {
                Title = "比較する走行ログを選択", Filter = "走行ログ (*.csv)|*.csv",
                InitialDirectory = settings.Folder, Multiselect = true
            })
                if (file.ShowDialog(this) == DialogResult.OK) await AddComparisonFiles(file.FileNames, true);
        }

        private async Task AddComparisonFiles(string[] files, bool includeCurrent)
        {
            if (busy) return;
            var requested = includeCurrent && !Comparing && log != null
                ? new[] {log.Path}.Concat(files) : files.AsEnumerable();
            var existing = new HashSet<string>(comparisonRuns.Select(run => run.Path), StringComparer.OrdinalIgnoreCase);
            string[] paths = requested.Select(Path.GetFullPath).Where(existing.Add).ToArray();
            if (paths.Length == 0)
            {
                Report("選択したCSVは比較に追加済みです。", false);
                return;
            }
            await Work("比較するCSVを読み込み中…", async () => {
                var result = await Task.Run(() => ReadComparisonFiles(paths));
                if (IsDisposed) return;
                comparisonRuns.AddRange(result.Item1);
                if (result.Item1.Count > 0)
                {
                    comparisonTime = comparisonRuns.OrderByDescending(run => run.Time[run.Time.Length - 1]).First().Time;
                    comparisonStart = 0;
                    comparisonSpan = comparisonTime[comparisonTime.Length - 1];
                    if (expandedPane == CourseView) SetExpandedPane(NormalView);
                    tabs.SelectedIndex = 0;
                    UpdateComparisonControls();
                    RefreshComparisonPlots();
                }
                foreach (string error in result.Item2) Report(error, true);
                string summary = result.Item1.Count == 0 ? "比較に追加できるCSVがありません。"
                    : string.Format("比較する走行ログ {0} 件", comparisonRuns.Count);
                if (result.Item2.Count > 0) summary += "　読み込み結果はコンソールに表示されます。";
                Report(summary, result.Item2.Count > 0);
            });
        }

        private static Tuple<List<ComparisonRun>, List<string>> ReadComparisonFiles(string[] paths)
        {
            var runs = new List<ComparisonRun>();
            var messages = new List<string>();
            foreach (string path in paths)
            {
                string name = Path.GetFileName(path);
                try
                {
                    if (!string.Equals(Path.GetExtension(path), ".csv", StringComparison.OrdinalIgnoreCase))
                        throw new FormatException("走行ログのCSVを指定してください。");
                    var run = ComparisonRun.Read(path);
                    runs.Add(run);
                    if (run.Speed == null) messages.Add(name + "　速度の列がありません。");
                    if (run.Yaw == null) messages.Add(name + "　角速度の列 gyroVal_Z がありません。");
                }
                catch (Exception error)
                {
                    if (!(error is FormatException || error is IOException || error is UnauthorizedAccessException
                        || error is DecoderFallbackException || error is ArithmeticException)) throw;
                    messages.Add(name + "　" + error.Message);
                }
            }
            return Tuple.Create(runs, messages);
        }

        private void UpdateComparisonControls()
        {
            addComparison.Text = Comparing ? "比較CSVを追加" : "CSVを比較";
            endComparison.Visible = Comparing;
            UpdateGraphCaptions();
            RebuildGraphLegend();
        }

        private void AddComparisonLegendRows(string query)
        {
            var duplicates = new HashSet<string>(comparisonRuns.GroupBy(run => Path.GetFileName(run.Path), StringComparer.OrdinalIgnoreCase)
                .Where(group => group.Count() > 1).Select(group => group.Key), StringComparer.OrdinalIgnoreCase);
            for (int i = 0; i < comparisonRuns.Count; i++)
            {
                var run = comparisonRuns[i];
                string name = Path.GetFileName(run.Path);
                if (!MatchesGraphSearch(name, query)) continue;
                bool available = run.Values(activeGraph) != null;
                bool visible = available && run.Visible[activeGraph];
                var row = AddGraphLegendRow(duplicates.Contains(name) ? (i + 1) + "  " + name : name, run.Path, visible);
                row.Tag = run;
                if (!available)
                {
                    row.Cells[1] = new DataGridViewTextBoxCell {
                        Value = "—", ToolTipText = GraphTitles[activeGraph] + "の列がありません。",
                        Style = new DataGridViewCellStyle {Alignment = DataGridViewContentAlignment.MiddleCenter}
                    };
                    row.Cells[1].ReadOnly = true;
                }
                else if (visible) row.Cells[1].Tag = ComparisonColor(i);
            }
        }

        private double[] ComparisonCursor()
        {
            var active = comparisonRuns.Find(run => log != null && SamePath(run.Path, log.Path));
            return active != null && active.Time.Length == log.Count ? active.Time : null;
        }

        private static Color ComparisonColor(int index)
        {
            if (index < SeriesColors.Length) return SeriesColors[index];
            double angle = index * Math.PI * (3 - Math.Sqrt(5));
            return Color.FromArgb(
                (int)(176 + 72 * Math.Cos(angle)),
                (int)(176 + 72 * Math.Cos(angle + 2 * Math.PI / 3)),
                (int)(176 + 72 * Math.Cos(angle + 4 * Math.PI / 3)));
        }

        private void RefreshComparisonPlots()
        {
            var cursorTime = ComparisonCursor();
            for (int graph = 0; graph < plots.Length; graph++) RefreshComparisonGraph(graph, cursorTime);
        }

        private void RefreshComparisonGraph(int graph, double[] cursorTime)
        {
            var series = new List<PlotSeries>();
            for (int i = 0; i < comparisonRuns.Count; i++)
            {
                var run = comparisonRuns[i];
                var values = run.Values(graph);
                if (run.Visible[graph] && values != null)
                    series.Add(new PlotSeries(run.Time, values, ComparisonColor(i), Path.GetFileName(run.Path),
                        graph == 0 ? "m/s" : "°/s"));
            }
            plots[graph].SetComparison(comparisonTime, cursorTime, series.ToArray());
            plots[graph].SetWindow(comparisonStart, comparisonStart + comparisonSpan);
        }

        private void SetComparisonWindow(double start, double span)
        {
            double duration = comparisonTime[comparisonTime.Length - 1];
            comparisonStart = Math.Max(0, Math.Min(duration - span, start));
            comparisonSpan = span;
            foreach (var plot in plots) plot.SetWindow(comparisonStart, Math.Min(duration, comparisonStart + span));
        }

        private void EndComparison()
        {
            if (busy) return;
            comparisonRuns.Clear();
            comparisonTime = null;
            UpdateComparisonControls();
            for (int i = 0; i < plots.Length; i++) RefreshGraphWindow(i);
            Report("走行比較を終了しました。", false);
        }

        private async Task OpenFile(string file)
        {
            if (!string.Equals(Path.GetExtension(file), ".csv", StringComparison.OrdinalIgnoreCase))
            {
                Report("走行ログのCSVを指定してください。", true);
                return;
            }
            await OpenDirectory(Path.GetDirectoryName(file), file, settings, revealChosen: true);
        }

        private async Task OpenDirectory(string folder, string chosen, ViewerSettings candidate, bool importing = false, bool revealChosen = false)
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
                string fullFolder = Path.GetFullPath(folder);
                bool folderChanged = !SamePath(fullFolder, settings.Folder);
                settings = candidate;
                settings.Folder = fullFolder;
                folderText.Text = fullFolder;
                folderText.Enabled = true;
                toolTip.SetToolTip(folderText, fullFolder + Environment.NewLine + "クリックしてパスをコピー");
                items.Clear(); items.AddRange(selection.Item1);
                UpdateModes(folderChanged, revealChosen ? selection.Item2 : null);
                UpdateList(selection.Item2);
                rotation = 0;
                Display(selection.Item3, true, settingsChanged);
                if (selection.Item4 != null) Report(selection.Item4, true);
                else if (selection.Item2 == null) Report("このフォルダには数字名の走行CSVがありません。", false);
                else Report(string.Format("{0} 件  |  F11で拡大表示  |  右クリックで全体表示", items.Count), false);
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
                    UpdateList(items.Find(x => log != null && SamePath(x.Path, log.Path)));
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

        private void UpdateModes(bool reset, LogItem reveal)
        {
            string previous = reset ? AllModes : modeFilter.SelectedItem as string;
            if (reveal != null && previous != AllModes && previous != reveal.RunMode) previous = AllModes;
            var modes = items.Select(x => x.RunMode).Distinct().OrderBy(mode => mode, StringComparer.Ordinal).ToArray();
            updating = true;
            modeFilter.BeginUpdate();
            try
            {
                modeFilter.Items.Clear();
                modeFilter.Items.Add(AllModes);
                modeFilter.Items.AddRange(modes);
                modeFilter.SelectedItem = modes.Contains(previous) ? previous : AllModes;
                modeFilter.Enabled = modes.Length > 0;
            }
            finally { modeFilter.EndUpdate(); updating = false; }
        }

        private void UpdateList(LogItem selected)
        {
            updating = true;
            runList.BeginUpdate();
            try
            {
                runList.Items.Clear();
                string mode = modeFilter.SelectedItem as string;
                runList.Items.AddRange(items.Where(x => mode == AllModes || x.RunMode == mode).ToArray());
                if (selected != null && runList.Items.Contains(selected)) runList.SelectedItem = selected;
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
                bool stored = log != null && Course.HasStoredCorrection(log);
                string unavailable = log == null || stored ? null : WheelTrajectory.UnavailableReason(log);
                showCorrected.Text = stored ? "補正後" : unavailable == null ? "滑り補正" : "滑り補正（" + unavailable + "）";
                toolTip.SetToolTip(showCorrected, stored ? "CSVに保存された補正後の座標が表示されます" :
                    "この走行のログだけで縦滑りと横滑りが補正されます。右クリックで方式を選べます。速度と距離は変わりません。" +
                    (course == null || course.CorrectionInfo == null ? "" : Environment.NewLine + course.CorrectionInfo));
                showCorrected.Enabled = log != null && unavailable == null;
                showCorrected.Visible = log != null;
                showCorrected.Checked = showCorrected.Enabled && settings.ShowCorrected;
                var adjustment = course == null ? null : course.Adjustment;
                showHeading.Text = settings.AutoHeading ? (settings.PreviousAuto ? "角度補正（旧自動）" : "角度補正（自動）") : "角度補正";
                showHeading.Visible = log != null && adjustment != null;
                showHeading.Enabled = adjustment != null && adjustment.Available;
                showHeading.Checked = showHeading.Enabled && settings.ShowHeading;
                headingInfo.Text = showHeading.Checked ? adjustment.Summary : adjustment != null && !adjustment.Available ? "推定不可" : "";
                toolTip.SetToolTip(headingInfo, adjustment == null ? "" : adjustment.Description);
                toolTip.SetToolTip(showHeading, adjustment == null ? "" :
                    (showHeading.Checked ? "適用中　" : "未適用　") + adjustment.Description + Environment.NewLine + "右クリックで角度補正の方式を選べます。");
                showPlan.Visible = data != null && data.PlanX != null;
                showPlan.Checked = settings.ShowPlan;
                pathError = data == null || data.PlanX == null ? null : log.Column("pathErrorY_mm");
                showError.Visible = pathError != null;
                showError.Checked = settings.ShowError;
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
            coursePlot.SetPlan(data == null ? null : data.PlanX, data == null ? null : data.PlanY, showPlan.Checked);
            double lap = 0;
            string lapText;
            if (log != null && log.Meta.TryGetValue("pathLoopPeriod_mm", out lapText) &&
                (!double.TryParse(lapText, NumberStyles.Float, CultureInfo.InvariantCulture, out lap) || !Course.Finite(lap) || lap < 1000)) lap = 0;
            coursePlot.SetError(pathError, lap, showError.Checked);
            coursePlot.SetPrimary(showPrimary.Checked ? primary : null);
            sensor.SetData(log, course);
            if (Comparing)
            {
                var cursorTime = ComparisonCursor();
                foreach (var plot in plots) plot.SetCursorTime(cursorTime);
            }
            else
            {
                RebuildGraphLegend();
                for (int i = 0; i < plots.Length; i++) RefreshGraph(i);
            }
            SetAnalysis(data == null ? null : data.Left, data == null ? null : data.Right);
            RefreshRange();
            slider.SetPosition(Math.Max(0, count - 1), row);
            slider.Enabled = course != null;
            SelectRow(row);
        }

        private void RefreshGraph(int i)
        {
            var series = new List<PlotSeries>();
            if (log != null)
            {
                var graph = settings.Graphs[i];
                for (int j = 0; j < graph.Count; j++)
                {
                    var entry = graph[j];
                    if (!entry.Visible) continue;
                    var values = log.Column(entry.Name);
                    if (values != null) series.Add(new PlotSeries(course.Time, values, SeriesColor(j), entry.Name));
                }
            }
            plots[i].SetSeries(course == null ? null : course.Time, series.ToArray());
        }

        private static Color SeriesColor(int index) { return SeriesColors[index % SeriesColors.Length]; }

        private void RefreshGraphWindow(int index)
        {
            RefreshGraph(index);
            if (course != null)
                plots[index].SetWindow(visibleStart, Math.Min(course.Time[course.Time.Length - 1], visibleStart + rangeTimeSpan));
            else plots[index].SetWindow(0, 0);
        }

        private void SetAnalysis(double[] first, double[] second)
        {
            analysisPlot.SetAnalysis(course == null ? null : course.Time, first, settings.Analysis[0].Name,
                second, settings.Analysis[1].Name, settings.Match);
        }

        private void RefreshRange()
        {
            scrollTimer.Stop();
            visibleStart = scrollTarget = course == null ? 0 : course.Time[rangeStart];
            rangeTimeSpan = course == null ? 0 : course.Time[rangeEnd] - visibleStart;
            if (!Comparing)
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
            if (!Comparing)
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
            if (!Comparing)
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
            if (pathError != null)
                position.Text += string.Format(CultureInfo.InvariantCulture, "  |  横ずれ {0}{1:F1} mm",
                    pathError[row] < 0 ? "左 " : "右 ", Math.Abs(pathError[row]));
            coursePlot.SetIndex(row);
            foreach (var p in plots) p.SetIndex(row);
            analysisPlot.SetIndex(row);
            sensor.SelectRow(row);
        }

        private void Step(int step) { SelectRow(row + step); }
        private void ResetZoom(bool comparisonControls)
        {
            if (comparisonControls && Comparing)
            {
                comparisonStart = 0;
                comparisonSpan = comparisonTime[comparisonTime.Length - 1];
                foreach (var plot in plots) plot.ResetView();
                return;
            }
            if (course == null) return;
            rangeStart = 0;
            rangeEnd = course.Time.Length - 1;
            RefreshRange();
        }

        private void ToggleExpandedPane(Point screen)
        {
            SetExpandedPane(expandedPane == NormalView ? PaneAtPointer(screen) : NormalView);
        }

        private int PaneAtPointer(Point screen)
        {
            var coursePane = split.GetControlFromPosition(0, 0);
            if (PointerIsOver(coursePane, screen)) return CourseView;
            if (PointerIsOver(analysisTable, screen)) return plots.Length;
            if (graphTable.Visible)
            {
                for (int i = 0; i < plots.Length; i++)
                {
                    var header = graphTable.GetControlFromPosition(0, 2 * i);
                    if (PointerIsOver(plots[i], screen) || PointerIsOver(header, screen)) return i;
                }
                if (PointerIsOver(tabs.SelectedTab, screen)) return activeGraph;
            }
            if (coursePane.ContainsFocus) return CourseView;
            if (analysisTable.Visible) return plots.Length;
            if (!graphTable.Visible) return CourseView;
            for (int i = 0; i < plots.Length; i++)
                if (graphTable.GetControlFromPosition(0, 2 * i).ContainsFocus) return i;
            return activeGraph;
        }

        private static bool PointerIsOver(Control control, Point screen)
        {
            return control.Visible && control.ClientRectangle.Contains(control.PointToClient(screen));
        }

        protected override bool ProcessCmdKey(ref Message msg, Keys keyData)
        {
            if (keyData == Keys.F11)
            {
                if ((msg.LParam.ToInt64() & (1L << 30)) == 0)
                    ToggleExpandedPane(Cursor.Position);
                return true;
            }
            if (keyData == Keys.Escape && expandedPane != NormalView)
            {
                SetExpandedPane(NormalView);
                return true;
            }
            var focused = FindFocused(this);
            if (course != null && !graphLegend.ContainsFocus && !(focused is TextBoxBase) && !(focused is ComboBox) && !(focused is NumericUpDown)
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
                ShowWhiteLine = settings.ShowWhiteLine, ShowCorrected = settings.ShowCorrected, ShowHeading = settings.ShowHeading, LegacySlip = settings.LegacySlip, LegacyHeading = settings.LegacyHeading, SkipCrossings = settings.SkipCrossings, LearnLateral = settings.LearnLateral,
                PreviousAuto = settings.PreviousAuto, ManualCrossings = settings.ManualCrossings, ShowPlan = settings.ShowPlan, ShowError = settings.ShowError, Graphs = settings.Graphs
            };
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
                Report(course != null && showHeading.Checked ? "角度補正　" + course.Adjustment.Description :
                      "軌跡と表示設定を更新しました。", false);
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
            using (var file = new OpenFileDialog {Filter = "設定ファイル (*.json;*.csv)|*.json;*.csv"})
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
                using (var file = new SaveFileDialog {
                    Filter = "設定JSON (*.json)|*.json", DefaultExt = "json", FileName = "LogViewerSetting.json"
                })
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

        private sealed class FolderPathLink : LinkLabel
        {
            private bool mouseFocused;

            protected override bool ShowFocusCues { get { return !mouseFocused && base.ShowFocusCues; } }

            protected override void OnMouseDown(MouseEventArgs e)
            {
                mouseFocused = true;
                base.OnMouseDown(e);
                Invalidate();
            }

            protected override void OnLostFocus(EventArgs e)
            {
                mouseFocused = false;
                base.OnLostFocus(e);
            }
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

    internal sealed class ComparisonRun
    {
        public readonly string Path;
        public readonly double[] Time, Speed, Yaw;
        public readonly bool[] Visible = {true, true};

        private ComparisonRun(string path, double[] time, double[] speed, double[] yaw)
        {
            Path = path;
            Time = time;
            Speed = speed;
            Yaw = yaw;
        }

        public double[] Values(int graph) { return graph == 0 ? Speed : Yaw; }

        public static ComparisonRun Read(string path)
        {
            var log = LogData.Read(path);
            string applied;
            var time = Course.ReadTime(log, "auto", out applied);
            double start = time[0];
            for (int i = 0; i < time.Length; i++) time[i] -= start;

            bool legacyV1 = log.Has("angle_Z") && log.Has("encTotalN")
                && (log.Has("markerSensor") || log.Has("patternTrace"))
                && !log.Has("imuAngle_Z") && !log.Has("encCurrentCorr_p");
            double[] speed = null;
            if (log.Has("encCurrentCorr_p") || log.Has("encCurrentN"))
            {
                speed = Course.ReadSpeedInput(log, "auto", false, out applied, legacyV1 ? 60.074 : 58.019);
                for (int i = 0; i < speed.Length; i++) speed[i] /= 1000;
            }
            var yaw = log.Column("gyroVal_Z");
            if (yaw != null && legacyV1)
            {
                // v1 records counterclockwise angular velocity in units of 0.0001 rad/s.
                yaw = yaw.Select(value => value * (-180.0 / (10000 * Math.PI))).ToArray();
            }
            if (speed == null && yaw == null) throw new FormatException("速度と角速度の列がありません。");
            return new ComparisonRun(log.Path, time, speed, yaw);
        }
    }

    internal sealed class RenderData
    {
        public readonly LogData Log;
        public readonly Course Course;
        public readonly PrimaryOverlay Primary;
        public readonly WhiteLine Line;
        public readonly double[] Left, Right, ShortcutX, ShortcutY, PlanX, PlanY;
        public RenderData(LogData log, ViewerSettings settings, double rotation)
        {
            Log = log;
            Course = Course.Build(log, settings, rotation);
            Course.ReadPlan(log, rotation, out PlanX, out PlanY);
            Primary = PrimaryOverlay.Read(log, settings, rotation, Course.Adjustment != null && Course.Adjustment.Available);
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

        public static PrimaryOverlay Read(LogData log, ViewerSettings settings, double rotation, bool allowHeading)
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
                // 選択中のログを補正できなければ、一次も補正前で重ねて条件をそろえる。
                return new PrimaryOverlay(id, Course.Build(source, settings, rotation, Course.HasCorrected(log), allowHeading), null, WhiteLine.Build(source));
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
        public string Path, Name, Caption, RunMode;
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
            string runMode = mode == "?" ? "モード不明" : mode;
            return new LogItem {Path = file.FullName, Name = file.Name, RunMode = runMode,
                Caption = file.Name + "    " + date + "    " + runMode + "    Stop:" + stop + "    " + size + " KB"};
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
