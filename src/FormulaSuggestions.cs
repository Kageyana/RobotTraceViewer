using System;
using System.Drawing;
using System.Linq;
using System.Windows.Forms;

namespace RobotTraceViewer
{
    internal sealed class FormulaBox : TextBox
    {
        public FormulaSuggestions Suggestions { get; set; }

        protected override bool ProcessCmdKey(ref Message message, Keys key)
        {
            return (Suggestions != null && Suggestions.HandleKey(this, key)) || base.ProcessCmdKey(ref message, key);
        }
    }

    internal sealed class FormulaSuggestions
    {
        private readonly Form owner;
        private readonly Func<LogData> source;
        private readonly ListBox list;
        private FormulaBox active;
        private bool committing;

        public FormulaSuggestions(Form owner, Func<LogData> source, params FormulaBox[] editors)
        {
            this.owner = owner;
            this.source = source;
            list = new ListBox {
                Visible = false, TabStop = false, IntegralHeight = false, AccessibleName = "ログ列の候補",
                BackColor = Palette.Surface, ForeColor = Palette.Text, BorderStyle = BorderStyle.FixedSingle
            };
            owner.Controls.Add(list);
            owner.Resize += (s, e) => Hide();
            list.Leave += (s, e) => HideWhenFocusLeaves();
            list.MouseDown += (s, e) => {
                if (e.Button == MouseButtons.Left)
                {
                    int index = list.IndexFromPoint(e.Location);
                    if (index >= 0) Insert(index);
                }
            };
            foreach (var editor in editors)
            {
                editor.Suggestions = this;
                editor.TextChanged += (s, e) => {
                    if (!committing && editor.Focused && source() != null)
                        editor.BeginInvoke(new Action(() => { if (editor.Focused) Show(editor, false); }));
                };
                editor.Leave += (s, e) => HideWhenFocusLeaves();
                editor.MouseUp += (s, e) => { if (active == editor && list.Visible) Show(editor, false); };
                editor.KeyUp += (s, e) => {
                    if (active == editor && list.Visible &&
                        (e.KeyCode == Keys.Left || e.KeyCode == Keys.Right || e.KeyCode == Keys.Home || e.KeyCode == Keys.End))
                        Show(editor, false);
                };
            }
        }

        public void Hide()
        {
            list.Visible = false;
            active = null;
        }

        private void HideWhenFocusLeaves()
        {
            if (owner.IsDisposed || !owner.IsHandleCreated) return;
            owner.BeginInvoke(new Action(() => {
                if (!list.Focused && (active == null || !active.Focused)) Hide();
            }));
        }

        public void Show(FormulaBox editor, bool force)
        {
            LogData log = source();
            if (log == null || !editor.Focused || committing) { Hide(); return; }
            string prefix;
            int start, end;
            Token(editor, out start, out end, out prefix);
            if (!force && (prefix.Length == 0 || !NameStart(prefix[0]))) { Hide(); return; }
            if (force && Course.IsAuto(editor.Text)) prefix = "";

            var columns = log.Names.Where(name => name.Length > 0 && NameStart(name[0]) && name.All(NamePart)
                && editor.TextLength - (end - start) + name.Length <= editor.MaxLength);
            var matches = columns.Where(name => name.StartsWith(prefix, StringComparison.OrdinalIgnoreCase)).ToArray();
            if (matches.Length == 0 && force) matches = columns.ToArray();
            if (matches.Length == 0) { Hide(); return; }

            active = editor;
            list.BeginUpdate();
            try
            {
                list.Items.Clear();
                list.Items.AddRange(matches);
                list.SelectedIndex = 0;
            }
            finally { list.EndUpdate(); }
            Point anchor = owner.PointToClient(editor.PointToScreen(Point.Empty));
            int width = Math.Min(owner.ClientSize.Width, Math.Max(200, editor.Width));
            int height = list.ItemHeight * Math.Min(8, matches.Length) + 4;
            int left = Math.Max(0, Math.Min(anchor.X, owner.ClientSize.Width - width));
            int top = anchor.Y + editor.Height;
            if (top + height > owner.ClientSize.Height)
                top = Math.Max(0, anchor.Y - height);
            list.SetBounds(left, top, width, height);
            list.BringToFront();
            list.Show();
        }

        public bool HandleKey(FormulaBox editor, Keys key)
        {
            if (key == (Keys.Control | Keys.Space))
            {
                Show(editor, true);
                return true;
            }
            if (active != editor || !list.Visible) return false;
            if (key == Keys.Escape) { Hide(); return true; }
            if (key == Keys.Enter || key == Keys.Tab) { Insert(list.SelectedIndex); return true; }
            if (key != Keys.Down && key != Keys.Up) return false;
            int step = key == Keys.Down ? 1 : -1;
            list.SelectedIndex = Math.Max(0, Math.Min(list.Items.Count - 1, list.SelectedIndex + step));
            return true;
        }

        private void Insert(int index)
        {
            if (active == null || index < 0 || index >= list.Items.Count) return;
            var editor = active;
            string name = (string)list.Items[index];
            int start, end;
            string prefix;
            Token(editor, out start, out end, out prefix);
            Hide();
            committing = true;
            try
            {
                editor.Focus();
                editor.Select(start, end - start);
                editor.SelectedText = name;
            }
            finally { committing = false; }
        }

        private static void Token(FormulaBox editor, out int start, out int end, out string prefix)
        {
            string text = editor.Text;
            int caret = editor.SelectionStart;
            start = caret;
            end = caret + editor.SelectionLength;
            if (editor.SelectionLength == 0)
            {
                while (start > 0 && NamePart(text[start - 1])) start--;
                while (end < text.Length && NamePart(text[end])) end++;
            }
            prefix = text.Substring(start, caret - start);
        }

        private static bool NameStart(char c)
        {
            return c == '_' || (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z');
        }
        private static bool NamePart(char c) { return NameStart(c) || (c >= '0' && c <= '9'); }
    }
}
