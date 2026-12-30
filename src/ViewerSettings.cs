using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;

namespace RobotTraceViewer
{
    internal sealed class ViewerSettings
    {
        public string Folder, Time = "auto", Speed = "auto", Gyro = "auto";
        public bool Diff, Radians, Shortcut, Match, Reverse;
        public bool GraphClick = true;
        public bool ShowPrimary = true;
        public bool ShowWhiteLine = true;
        public bool ShowCorrected = true;
        public bool ShowPlan = true;
        public bool ShowError = true;
        public int ShortcutWindow = 15;
        public double Scale = 1;
        private static readonly string[] GraphKeys = {"graphSpeed", "graphYaw"};
        public List<GraphSeries>[] Graphs = {
            new List<GraphSeries> {new GraphSeries("encCurrentN"), new GraphSeries("targetSpeed"), new GraphSeries("encCurrentCorr_p")},
            new List<GraphSeries> {new GraphSeries("gyroVal_Z"), new GraphSeries("targetAngularvelo")}
        };
        public string[] Flags = {"courseMarker", "", ""};
        public bool[] FlagEnabled = new bool[3];
        public readonly AnalysisChoice[] Analysis = {new AnalysisChoice(), new AnalysisChoice()};

        public static ViewerSettings Read(string path, string defaultFolder)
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
            settings.Time = Formula(fields, "timeEquation", settings.Time);
            settings.Speed = Formula(fields, "velocityEquation", settings.Speed);
            settings.Gyro = Formula(fields, "angularVelocityEquation", settings.Gyro);
            settings.Diff = Boolean(fields, "diffCheckBox", false);
            settings.Radians = Boolean(fields, "radsCheckBox", false);
            settings.Shortcut = Boolean(fields, "plotSwitch", false);
            settings.ShowPrimary = Boolean(fields, "showPrimary", true);
            settings.ShowWhiteLine = Boolean(fields, "showWhiteLine", true);
            settings.ShowCorrected = Boolean(fields, "showCorrected", true);
            settings.ShowPlan = Boolean(fields, "showPlan", true);
            settings.ShowError = Boolean(fields, "showError", true);
            settings.Match = Boolean(fields, "ylimMatch", false);
            settings.GraphClick = Boolean(fields, "graphClick", true);
            settings.ShortcutWindow = Integer(fields, "windowSlider", settings.ShortcutWindow, 1, 50);
            string direction = Get(fields, "switchDirection", "CW").Trim();
            if (direction != "CW" && direction != "CCW") throw new FormatException("switchDirection は CW または CCW です。");
            settings.Reverse = direction == "CCW";
            double scale;
            if (!double.TryParse(Get(fields, "gyroScale", "1"), NumberStyles.Float, CultureInfo.InvariantCulture, out scale)
                || !Course.Finite(scale) || scale < 0.9 || scale > 1.4)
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
                if (Array.IndexOf(Wave.Methods, choice.Method) < 0)
                    throw new FormatException("smooth" + suffix + " の平滑化方法が不明です。");
                choice.Window = Integer(fields, "window" + suffix, choice.Window, 2, int.MaxValue);
                choice.Normalize = Boolean(fields, "normalize" + suffix, false);
                choice.Detrend = Boolean(fields, "detrend" + suffix, false);
            }
            return settings;
        }

        public void Save(string path)
        {
            string full = Path.GetFullPath(path);
            string temp = Path.Combine(Path.GetDirectoryName(full), Guid.NewGuid().ToString("N") + ".tmp");
            try
            {
                using (var w = new StreamWriter(temp, false, new UTF8Encoding(true)))
                {
                    w.WriteLine("key,value");
                    Put(w, "logFolderDir", Folder);
                    Put(w, "timeEquation", Time); Put(w, "velocityEquation", Speed); Put(w, "angularVelocityEquation", Gyro);
                    Put(w, "diffCheckBox", State(Diff)); Put(w, "radsCheckBox", State(Radians));
                    Put(w, "switchDirection", Reverse ? "CCW" : "CW");
                    Put(w, "showPrimary", State(ShowPrimary));
                    Put(w, "showWhiteLine", State(ShowWhiteLine));
                    Put(w, "showCorrected", State(ShowCorrected));
                    Put(w, "showPlan", State(ShowPlan));
                    Put(w, "showError", State(ShowError));
                    Put(w, "graphClick", State(GraphClick)); Put(w, "ylimMatch", On(Match)); Put(w, "plotSwitch", On(Shortcut));
                    Put(w, "windowSlider", ShortcutWindow.ToString(CultureInfo.InvariantCulture));
                    Put(w, "gyroScale", Scale.ToString("R", CultureInfo.InvariantCulture));
                    for (int i = 0; i < Graphs.Length; i++)
                        Put(w, GraphKeys[i], string.Join(",", Graphs[i].SelectMany(s => new[] {Csv.Escape(s.Name), State(s.Visible)})));
                    for (int i = 0; i < Flags.Length; i++)
                    {
                        Put(w, "flag" + (i + 1), Flags[i]); Put(w, "flagEnabled" + (i + 1), State(FlagEnabled[i]));
                    }
                    for (int i = 0; i < Analysis.Length; i++)
                    {
                        string suffix = i == 0 ? "Left" : "Right";
                        var choice = Analysis[i];
                        Put(w, "analysis" + suffix, choice.Name); Put(w, "smooth" + suffix, choice.Method);
                        Put(w, "window" + suffix, choice.Window.ToString(CultureInfo.InvariantCulture));
                        Put(w, "normalize" + suffix, On(choice.Normalize)); Put(w, "detrend" + suffix, On(choice.Detrend));
                    }
                }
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

        private static string Formula(Dictionary<string, string> fields, string key, string fallback)
        {
            string value = Get(fields, key, fallback);
            if (!Course.IsAuto(value)) Equation.Compile(value);
            return value;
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

        private static void Put(StreamWriter writer, string key, string value) { writer.WriteLine(key + "," + Csv.Escape(value)); }
        private static string State(bool value) { return value ? "true" : "false"; }
        private static string On(bool value) { return value ? "On" : "Off"; }
    }

    internal sealed class GraphSeries
    {
        public readonly string Name;
        public bool Visible;

        public GraphSeries(string name, bool visible = true)
        {
            Name = name;
            Visible = visible;
        }
    }

    internal sealed class AnalysisChoice
    {
        public string Name = "none", Method = "none";
        public int Window = 2;
        public bool Normalize, Detrend;

        public double[] Apply(LogData log)
        {
            return Name == "none" || Name == "" ? null : Wave.Process(log.Column(Name), Method, Window, Normalize, Detrend);
        }
    }
}
