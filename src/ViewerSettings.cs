using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Runtime.Serialization;
using System.Runtime.Serialization.Json;
using System.Text;

namespace RobotTraceViewer
{
    [DataContract]
    internal sealed class ViewerSettings
    {
        [DataMember] public string Folder, Time, Speed, Gyro;
        [DataMember] public bool Diff, Radians, Shortcut, Match, Reverse;
        [DataMember] public bool GraphClick, ShowPrimary, ShowWhiteLine, ShowCorrected, ShowHeading, ShowPlan, ShowError;
        // Optional comparison for this session. Keep the saved file format unchanged.
        internal bool LegacySlip;
        [DataMember] public bool LegacyHeading;
        [DataMember] public bool SkipCrossings;
        [DataMember] public bool LearnLateral;
        // 旧設定で個別の方式が指定されている場合はその選択を残す。
        [DataMember] public bool ManualCrossings;
        [DataMember] public bool PreviousAuto;
        public bool AutoHeading { get { return !ManualCrossings && !LearnLateral && !LegacyHeading && !SkipCrossings; } }
        [DataMember] public int ShortcutWindow;
        [DataMember] public double Scale;
        [DataMember] public List<GraphSeries>[] Graphs;
        [DataMember] public string[] Flags;
        [DataMember] public bool[] FlagEnabled;
        [DataMember(Name = "Analysis")] private AnalysisChoice[] analysis;
        public AnalysisChoice[] Analysis { get { return analysis; } }

        private static readonly string[] GraphKeys = {"graphSpeed", "graphYaw"};

        public ViewerSettings() { SetDefaults(); }

        [OnDeserializing]
        private void SetDefaultsBeforeRead(StreamingContext context) { SetDefaults(); }

        private void SetDefaults()
        {
            Time = Speed = Gyro = "auto";
            GraphClick = ShowPrimary = ShowWhiteLine = ShowCorrected = ShowHeading = ShowPlan = ShowError = true;
            ShortcutWindow = 15;
            Scale = 1;
            Graphs = new[] {
                new List<GraphSeries> {new GraphSeries("encCurrentN"), new GraphSeries("targetSpeed"), new GraphSeries("encCurrentCorr_p")},
                new List<GraphSeries> {new GraphSeries("gyroVal_Z"), new GraphSeries("targetAngularvelo")}
            };
            Flags = new[] {"courseMarker", "", ""};
            FlagEnabled = new bool[Flags.Length];
            analysis = new[] {new AnalysisChoice(), new AnalysisChoice()};
        }

        public static ViewerSettings Read(string path, string defaultFolder)
        {
            var settings = string.Equals(Path.GetExtension(path), ".csv", StringComparison.OrdinalIgnoreCase)
                ? ReadCsv(path, defaultFolder) : ReadJson(path);
            if (string.IsNullOrWhiteSpace(settings.Folder)) settings.Folder = defaultFolder;
            settings.Validate();
            return settings;
        }

        private static ViewerSettings ReadJson(string path)
        {
            using (var stream = File.OpenRead(path))
            {
                try
                {
                    var settings = (ViewerSettings)new DataContractJsonSerializer(typeof(ViewerSettings)).ReadObject(stream);
                    if (settings != null) return settings;
                }
                catch (SerializationException error) { throw new FormatException("設定JSONを読み込めませんでした。", error); }
            }
            throw new FormatException("設定JSONには設定オブジェクトが必要です。");
        }

        private static ViewerSettings ReadCsv(string path, string defaultFolder)
        {
            var settings = new ViewerSettings {Folder = defaultFolder};
            var fields = new Dictionary<string, string>(StringComparer.Ordinal);
            using (var stream = new StreamReader(path, new UTF8Encoding(true, true), false))
            {
                var header = Csv.Split(stream.ReadLine());
                if (header.Count != 2 || header[0] != "key" || header[1] != "value")
                    throw new FormatException("設定CSVの先頭行は key,value です。");
                string line;
                while ((line = stream.ReadLine()) != null)
                {
                    if (string.IsNullOrWhiteSpace(line)) continue;
                    var cells = Csv.Split(line);
                    if (cells.Count != 2 || cells[0].Trim().Length == 0 || fields.ContainsKey(cells[0].Trim()))
                        throw new FormatException("設定CSVに空欄、重複キー、または列数の誤りがあります。");
                    fields.Add(cells[0].Trim(), cells[1]);
                }
            }
            settings.Folder = Get(fields, "logFolderDir", defaultFolder);
            settings.Time = Get(fields, "timeEquation", settings.Time);
            settings.Speed = Get(fields, "velocityEquation", settings.Speed);
            settings.Gyro = Get(fields, "angularVelocityEquation", settings.Gyro);
            settings.Diff = Boolean(fields, "diffCheckBox", false);
            settings.Radians = Boolean(fields, "radsCheckBox", false);
            settings.Shortcut = Boolean(fields, "plotSwitch", false);
            settings.ShowPrimary = Boolean(fields, "showPrimary", true);
            settings.ShowWhiteLine = Boolean(fields, "showWhiteLine", true);
            settings.ShowCorrected = Boolean(fields, "showCorrected", true);
            settings.ShowHeading = Boolean(fields, "showHeading", true);
            settings.ShowPlan = Boolean(fields, "showPlan", true);
            settings.ShowError = Boolean(fields, "showError", true);
            settings.Match = Boolean(fields, "ylimMatch", false);
            settings.GraphClick = Boolean(fields, "graphClick", true);
            settings.ShortcutWindow = Integer(fields, "windowSlider", settings.ShortcutWindow, 1, 50);
            string direction = Get(fields, "switchDirection", "CW").Trim();
            if (direction != "CW" && direction != "CCW") throw new FormatException("switchDirection は CW または CCW です。");
            settings.Reverse = direction == "CCW";
            double scale;
            if (!double.TryParse(Get(fields, "gyroScale", "1"), NumberStyles.Float, CultureInfo.InvariantCulture, out scale))
                throw new FormatException("gyroScale は 0.9～1.4 です。");
            settings.Scale = scale;
            settings.ReadGraphs(fields);
            for (int i = 0; i < settings.Flags.Length; i++)
            {
                settings.Flags[i] = Get(fields, "flag" + (i + 1), settings.Flags[i]);
                settings.FlagEnabled[i] = Boolean(fields, "flagEnabled" + (i + 1), false);
            }
            for (int i = 0; i < settings.Analysis.Length; i++)
            {
                string suffix = i == 0 ? "Left" : "Right";
                var choice = settings.Analysis[i];
                choice.Name = Get(fields, "analysis" + suffix, choice.Name);
                choice.Method = Get(fields, "smooth" + suffix, choice.Method);
                choice.Window = Integer(fields, "window" + suffix, choice.Window, 2, int.MaxValue);
                choice.Normalize = Boolean(fields, "normalize" + suffix, false);
                choice.Detrend = Boolean(fields, "detrend" + suffix, false);
            }
            return settings;
        }

        private void Validate()
        {
            foreach (string formula in new[] {Time, Speed, Gyro})
                if (!Course.IsAuto(formula)) Equation.Compile(formula);
            if (ShortcutWindow < 1 || ShortcutWindow > 50)
                throw new FormatException("移動平均の窓幅は1～50の整数で指定してください。");
            if (!Course.Finite(Scale) || Scale < 0.9 || Scale > 1.4)
                throw new FormatException("角度倍率は0.9～1.4で指定してください。");
            if (Graphs == null || Graphs.Length != GraphKeys.Length)
                throw new FormatException("速度と角速度の系列設定が必要です。");
            for (int i = 0; i < Graphs.Length; i++)
            {
                var graph = Graphs[i];
                if (graph == null || graph.Any(series => series == null || string.IsNullOrEmpty(series.Name))
                    || graph.Select(series => series.Name).Distinct(StringComparer.Ordinal).Count() != graph.Count)
                    throw new FormatException(GraphKeys[i] + " の系列設定が不正です。");
            }
            if (Flags == null || Flags.Length != 3 || Flags.Any(name => name == null)
                || FlagEnabled == null || FlagEnabled.Length != Flags.Length)
                throw new FormatException("フラグ設定は3件指定してください。");
            if (Analysis == null || Analysis.Length != 2)
                throw new FormatException("左右の波形解析設定が必要です。");
            foreach (var choice in Analysis)
                if (choice == null || choice.Name == null || choice.Window < 2 || Array.IndexOf(Wave.Methods, choice.Method) < 0)
                    throw new FormatException("波形解析の列名、窓幅、または平滑化方法を確認してください。");
        }

        public void Save(string path)
        {
            string full = Path.GetFullPath(path);
            if (!string.Equals(Path.GetExtension(full), ".json", StringComparison.OrdinalIgnoreCase))
                throw new FormatException("設定はファイル名の末尾を .json にして保存してください。");
            string temp = Path.Combine(Path.GetDirectoryName(full), Guid.NewGuid().ToString("N") + ".tmp");
            try
            {
                using (var stream = new FileStream(temp, FileMode.CreateNew, FileAccess.Write))
                using (var writer = JsonReaderWriterFactory.CreateJsonWriter(stream, Encoding.UTF8, false, true, "  "))
                    new DataContractJsonSerializer(typeof(ViewerSettings)).WriteObject(writer, this);
                if (File.Exists(full)) File.Replace(temp, full, null);
                else File.Move(temp, full);
            }
            finally { if (File.Exists(temp)) File.Delete(temp); }
        }

        private void ReadGraphs(Dictionary<string, string> fields)
        {
            string[][] legacyKeys = {new[] {"data1", "data2", "data5"}, new[] {"data3", "data4"}};
            for (int i = 0; i < Graphs.Length; i++)
            {
                var graph = Graphs[i];
                string saved;
                if (!fields.TryGetValue(GraphKeys[i], out saved))
                {
                    foreach (string key in legacyKeys[i])
                    {
                        string name = Get(fields, key, "");
                        if (name.Length > 0 && !graph.Any(s => s.Name == name))
                            graph.Add(new GraphSeries(name, false));
                    }
                    continue;
                }
                graph.Clear();
                if (saved.Length == 0) continue;
                var cells = Csv.Split(saved);
                if (cells.Count % 2 != 0) throw new FormatException(GraphKeys[i] + " の系列設定が不正です。");
                for (int j = 0; j < cells.Count; j += 2)
                {
                    bool visible;
                    string name = cells[j];
                    if (name.Length == 0 || graph.Any(s => s.Name == name) || !bool.TryParse(cells[j + 1], out visible))
                        throw new FormatException(GraphKeys[i] + " の系列設定が不正です。");
                    graph.Add(new GraphSeries(name, visible));
                }
            }
        }

        private static string Get(Dictionary<string, string> fields, string key, string fallback)
        {
            string value;
            return fields.TryGetValue(key, out value) ? value : fallback;
        }

        private static bool Boolean(Dictionary<string, string> fields, string key, bool fallback)
        {
            string value = Get(fields, key, State(fallback)).Trim().ToLowerInvariant();
            if (value == "true" || value == "on") return true;
            if (value == "false" || value == "off") return false;
            throw new FormatException(key + " は true/false または On/Off です。");
        }

        private static int Integer(Dictionary<string, string> fields, string key, int fallback, int min, int max)
        {
            double value;
            if (!double.TryParse(Get(fields, key, fallback.ToString(CultureInfo.InvariantCulture)), NumberStyles.Float,
                CultureInfo.InvariantCulture, out value) || value != Math.Truncate(value) || value < min || value > max)
                throw new FormatException(key + " は範囲内の整数で指定してください。");
            return (int)value;
        }

        private static string State(bool value) { return value ? "true" : "false"; }
    }

    [DataContract]
    internal sealed class GraphSeries
    {
        [DataMember] public readonly string Name;
        [DataMember] public bool Visible;

        public GraphSeries(string name, bool visible = true)
        {
            Name = name;
            Visible = visible;
        }

        [OnDeserializing]
        private void SetDefaultsBeforeRead(StreamingContext context) { Visible = true; }
    }

    [DataContract]
    internal sealed class AnalysisChoice
    {
        [DataMember] public string Name, Method;
        [DataMember] public int Window;
        [DataMember] public bool Normalize, Detrend;

        public AnalysisChoice() { SetDefaults(); }

        [OnDeserializing]
        private void SetDefaultsBeforeRead(StreamingContext context) { SetDefaults(); }

        private void SetDefaults() { Name = Method = "none"; Window = 2; }

        public double[] Apply(LogData log)
        {
            return Name == "none" || Name == "" ? null : Wave.Process(log.Column(Name), Method, Window, Normalize, Detrend);
        }
    }
}
