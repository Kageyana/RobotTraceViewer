// RobotTraceViewer: 走行ログ数値CSV（メタデータ行＋列名行、旧形式は列名行から）の軽量読み出し。
// C# 5 / .NET Framework 4.8 想定。行単位で流し読みし、生のCSV本文や行オブジェクトは保持しない。
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;

namespace RobotTraceViewer
{
    internal sealed class LogData
    {
        public readonly string Path;
        public readonly string[] Names;
        public readonly string[] Metadata;
        public readonly Dictionary<string, string> Meta;
        public readonly int Count;
        private readonly Dictionary<string, double[]> cols;

        private LogData(string path, string[] names, List<string> metaRaw, Dictionary<string, string> meta, Dictionary<string, double[]> cols, int count)
        {
            this.Path = path;
            Names = names;
            Metadata = metaRaw.ToArray();
            Meta = meta;
            this.cols = cols;
            Count = count;
        }

        public double[] Column(string name)
        {
            double[] v;
            return cols.TryGetValue(name, out v) ? v : null;
        }

        public bool Has(string name) { return cols.ContainsKey(name); }

        // 一覧表示用に1行目のメタデータだけ読む。旧形式（1行目が列名）では空の辞書を返す。例外は呼び出し側で扱う。
        public static Dictionary<string, string> ReadListingHeader(string path)
        {
            using (StreamReader r = OpenReader(path, 4096))
            {
                string line = r.ReadLine();
                Dictionary<string, string> meta = new Dictionary<string, string>(StringComparer.Ordinal);
                if (line == null) { return meta; }
                FailOnNul(line, 1);
                List<string> cells = Csv.Split(line);
                if (LooksLikeMetadata(cells)) { AddMeta(cells, meta, 1); }
                return meta;
            }
        }

        public static LogData Read(string path)
        {
            List<string> metaRaw = new List<string>();
            Dictionary<string, string> meta = new Dictionary<string, string>(StringComparer.Ordinal);
            string[] names;
            List<double>[] buf = null;
            int count = 0;
            int row = 1;
            using (StreamReader r = OpenReader(path))
            {
                string line = r.ReadLine();
                if (line == null) { throw Bad(0, 0, path, "file is empty"); }
                FailOnNul(line, row);
                List<string> cells = Csv.Split(line);
                if (LooksLikeMetadata(cells))
                {
                    metaRaw.AddRange(cells);
                    AddMeta(cells, meta, row);
                    row++;
                    line = r.ReadLine();
                    if (line == null) { throw Bad(row, 0, path, "column header row is missing"); }
                    FailOnNul(line, row);
                    cells = Csv.Split(line);
                }
                names = HeaderNames(cells, row, path);
                buf = new List<double>[names.Length];
                for (int i = 0; i < names.Length; i++) { buf[i] = new List<double>(); }
                while ((line = r.ReadLine()) != null)
                {
                    row++;
                    FailOnNul(line, row);
                    cells = TrimTrailing(SplitAt(line, row, path));
                    if (cells.Count == 0)
                    {
                        if (r.Peek() < 0) { break; }
                        throw Bad(row, 1, path, "blank data row");
                    }
                    if (cells.Count != names.Length) { throw Bad(row, cells.Count + 1, path, "row has " + cells.Count + " cells, header has " + names.Length); }
                    for (int c = 0; c < names.Length; c++)
                    {
                        string s = cells[c];
                        double v;
                        if (s.Length == 0) { throw Bad(row, c + 1, path, "empty value in column '" + names[c] + "'"); }
                        if (!double.TryParse(s, NumberStyles.Float, CultureInfo.InvariantCulture, out v) || double.IsNaN(v) || double.IsInfinity(v))
                        { throw Bad(row, c + 1, path, "value '" + s + "' in column '" + names[c] + "' is not a finite number"); }
                        buf[c].Add(v);
                    }
                    count++;
                }
            }
            if (count < 2) { throw Bad(row, 0, path, "found " + count + " data row(s), at least 2 are required"); }
            Dictionary<string, double[]> cols = new Dictionary<string, double[]>(StringComparer.Ordinal);
            for (int i = 0; i < names.Length; i++) { cols[names[i]] = buf[i].ToArray(); }
            return new LogData(path, names, metaRaw, meta, cols, count);
        }

        private static StreamReader OpenReader(string path, int bufferSize = 16384)
        {
            return new StreamReader(path, new System.Text.UTF8Encoding(true, true), false, bufferSize);
        }

        private static List<string> SplitAt(string line, int row, string path)
        {
            try { return Csv.Split(line); }
            catch (FormatException e) { throw Bad(row, 0, path, e.Message); }
        }

        // 1行目に key=value が1つでもあればメタデータ行、全域が空も可。列名行（旧形式）は偽とする。
        private static bool LooksLikeMetadata(List<string> cells)
        {
            bool blank = true;
            for (int i = 0; i < cells.Count; i++)
            {
                if (!string.IsNullOrWhiteSpace(cells[i])) { blank = false; }
                if (cells[i].IndexOf('=') >= 0) { return true; }
            }
            return blank;
        }

        // key=value を収集する。同じキーが複数出たものは曖昧なので adopt しない。
        private static void AddMeta(List<string> cells, Dictionary<string, string> meta, int row)
        {
            for (int c = 0; c < cells.Count; c++)
            {
                string s = cells[c];
                if (string.IsNullOrWhiteSpace(s)) { continue; }
                int eq = s.IndexOf('=');
                if (eq <= 0) { throw Bad(row, c + 1, "metadata cell", "is not a key=value pair"); }
                string key = s.Substring(0, eq).Trim();
                if (key.Length == 0) { throw Bad(row, c + 1, "metadata key", "is empty"); }
                if (meta.ContainsKey(key)) { meta.Remove(key); meta[key] = null; continue; }
                if (!meta.ContainsKey(key)) { meta.Add(key, s.Substring(eq + 1)); }
            }
            List<string> drop = new List<string>();
            foreach (KeyValuePair<string, string> kv in meta) { if (kv.Value == null) { drop.Add(kv.Key); } }
            for (int i = 0; i < drop.Count; i++) { meta.Remove(drop[i]); }
        }

        private static string[] HeaderNames(List<string> cells, int row, string path)
        {
            for (int c = 0; c < cells.Count; c++) { cells[c] = cells[c].Trim(); }
            cells = TrimTrailing(cells);
            if (cells.Count == 0) { throw Bad(row, 1, path, "column header row is empty"); }
            string[] names = new string[cells.Count];
            for (int c = 0; c < cells.Count; c++)
            {
                names[c] = cells[c];
                if (names[c].Length == 0) { throw Bad(row, c + 1, path, "column name is empty"); }
                for (int p = 0; p < c; p++)
                {
                    if (names[p] == names[c]) { throw Bad(row, c + 1, path, "duplicate column name '" + names[c] + "' (also column " + (p + 1) + ")"); }
                }
            }
            return names;
        }

        private static List<string> TrimTrailing(List<string> cells)
        {
            while (cells.Count > 0 && cells[cells.Count - 1].Length == 0) { cells.RemoveAt(cells.Count - 1); }
            return cells;
        }

        private static void FailOnNul(string line, int row)
        {
            int i = line.IndexOf('\0');
            if (i >= 0) { throw Bad(row, i + 1, "line", "contains NUL"); }
        }

        private static FormatException Bad(int row, int col, string where, string message)
        {
            string pos;
            if (row <= 0 && col <= 0) { pos = "file"; }
            else if (col <= 0) { pos = "row " + row; }
            else if (row <= 0) { pos = "column " + col; }
            else { pos = "row " + row + ", column " + col; }
            return new FormatException(where + ": " + pos + ": " + message);
        }
    }

    internal static class Csv
    {
        // 引用は開始位置の " のみ認める。閉じ " の直後は , か行末。"" は " 1個へ戻す。
        public static List<string> Split(string line)
        {
            List<string> cells = new List<string>();
            if (line == null) { return cells; }
            if (line.IndexOf('"') < 0)
            {
                int start = 0;
                for (int i = 0; i <= line.Length; i++)
                {
                    if (i == line.Length || line[i] == ',') { cells.Add(line.Substring(start, i - start)); start = i + 1; }
                }
                return cells;
            }
            int pos = 0;
            System.Text.StringBuilder sb = new System.Text.StringBuilder();
            while (true)
            {
                sb.Length = 0;
                if (pos < line.Length && line[pos] == '"')
                {
                    int startCol = pos + 1;
                    pos++;
                    bool closed = false;
                    while (pos < line.Length)
                    {
                        char ch = line[pos];
                        if (ch != '"') { sb.Append(ch); pos++; continue; }
                        if (pos + 1 < line.Length && line[pos + 1] == '"') { sb.Append('"'); pos += 2; continue; }
                        pos++;
                        closed = true;
                        break;
                    }
                    if (!closed) { throw new FormatException("row ends inside a quoted field opened at column " + startCol); }
                    if (pos < line.Length && line[pos] != ',') { throw new FormatException("unexpected text right after the closing quote at column " + (pos + 1)); }
                }
                else
                {
                    while (pos < line.Length && line[pos] != ',')
                    {
                        if (line[pos] == '"') { throw new FormatException("quote in the middle of an unquoted field at column " + (pos + 1)); }
                        sb.Append(line[pos]);
                        pos++;
                    }
                }
                cells.Add(sb.ToString());
                if (pos >= line.Length) { break; }
                pos++;
            }
            return cells;
        }

        // 1行に収まる形へ逃がす。改行は空白へ直し、, " 改行のいずれかを含む場合は引用する。
        public static string Escape(string text)
        {
            if (text == null) { return ""; }
            System.Text.StringBuilder sb = new System.Text.StringBuilder(text.Length + 8);
            bool quote = false;
            for (int i = 0; i < text.Length; i++)
            {
                char ch = text[i];
                if (ch == '\r' || ch == '\n') { ch = ' '; quote = true; }
                if (ch == '"') { quote = true; sb.Append('"'); }
                if (ch == ',') { quote = true; }
                sb.Append(ch);
            }
            if (!quote) { return sb.ToString(); }
            return "\"" + sb.ToString() + "\"";
        }
    }
}
