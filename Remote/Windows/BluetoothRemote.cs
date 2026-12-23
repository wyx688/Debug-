using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.IO;
using System.IO.Ports;
using System.Windows.Forms;

sealed class BluetoothRemote : Form
{
    readonly ComboBox ports = new ComboBox();
    readonly ComboBox speed = new ComboBox();
    readonly Button connect = new Button();
    readonly Label status = new Label();
    readonly Panel pad = new Panel();
    readonly Timer timer = new Timer();
    readonly Stopwatch clock = Stopwatch.StartNew();
    readonly HashSet<Keys> keys = new HashSet<Keys>();
    SerialPort port;
    Button pressed;
    string pressedDirection;
    string sent;
    string pending = "";
    long lastWrite;
    long lastQuery;
    long lastReply;
    bool ready;

    [STAThread]
    static void Main()
    {
        Application.EnableVisualStyles();
        Application.SetCompatibleTextRenderingDefault(false);
        Application.Run(new BluetoothRemote());
    }

    BluetoothRemote()
    {
        Text = "小车蓝牙遥控";
        ClientSize = new Size(456, 394);
        FormBorderStyle = FormBorderStyle.FixedDialog;
        MaximizeBox = false;
        KeyPreview = true;
        StartPosition = FormStartPosition.CenterScreen;
        Font = new Font("Microsoft YaHei UI", 10);
        BackColor = Color.FromArgb(245, 248, 252);

        AddLabel("小车蓝牙遥控", 20, 15, 416, 34).Font = new Font(Font.FontFamily, 16, FontStyle.Bold);
        ports.SetBounds(20, 63, 157, 34);
        ports.DropDownStyle = ComboBoxStyle.DropDownList;
        var refresh = new Button { Text = "刷新串口" };
        refresh.SetBounds(185, 60, 110, 34);
        refresh.Click += delegate { if (port == null) RefreshPorts(); };
        connect.Text = "连接";
        connect.SetBounds(303, 60, 132, 34);
        connect.Click += delegate { if (port == null) Open(); else ClosePort("已断开"); };
        Controls.AddRange(new Control[] { ports, refresh, connect });

        AddLabel("速度档位", 20, 112, 92, 32);
        speed.SetBounds(113, 111, 322, 32);
        speed.DropDownStyle = ComboBoxStyle.DropDownList;
        speed.Items.AddRange(new object[] { "1   低速", "2   中速", "3   高速" });
        speed.SelectedIndex = 0;
        speed.SelectedIndexChanged += delegate { UpdateDrive(); };
        Controls.Add(speed);

        pad.SetBounds(20, 160, 416, 154);
        pad.Enabled = false;
        Controls.Add(pad);
        AddDrive("↖  左前", "q", 0, 0); AddDrive("↑  前进", "f", 1, 0); AddDrive("↗  右前", "e", 2, 0);
        AddDrive("←  左转", "l", 0, 1); AddDrive("停车", "x", 1, 1); AddDrive("→  右转", "r", 2, 1);
        AddDrive("↙  左后", "z", 0, 2); AddDrive("↓  后退", "b", 1, 2); AddDrive("↘  右后", "c", 2, 2);
        AddLabel("方向键或鼠标按住行驶 · 松开停车 · 空格急停", 20, 324, 416, 26);
        status.SetBounds(20, 356, 416, 30);
        status.Text = "未连接。请选择蓝牙出站 COM 口。";
        Controls.Add(status);

        RefreshPorts();
        timer.Interval = 40;
        timer.Tick += delegate { Poll(); };
        timer.Start();
        Deactivate += delegate { StopNow(); };
        FormClosing += delegate { timer.Stop(); ClosePort("已断开"); };
    }

    Label AddLabel(string text, int x, int y, int width, int height)
    {
        var label = new Label { Text = text, TextAlign = ContentAlignment.MiddleLeft };
        label.SetBounds(x, y, width, height);
        Controls.Add(label);
        return label;
    }

    void AddDrive(string caption, string direction, int col, int row)
    {
        var button = new Button { Text = caption, TabStop = false };
        button.SetBounds(col * 140, row * 51, 134, 46);
        pad.Controls.Add(button);
        if (direction == "x") {
            button.ForeColor = Color.DarkRed;
            button.Click += delegate { StopNow(); };
            button.MouseDown += delegate(object sender, MouseEventArgs e) { if (e.Button == MouseButtons.Left) StopNow(); };
            return;
        }
        button.MouseDown += delegate(object sender, MouseEventArgs e) {
            if (e.Button != MouseButtons.Left || !ready) return;
            keys.Clear();
            pressed = button;
            pressedDirection = direction;
            button.Capture = true;
            UpdateDrive();
        };
        button.MouseUp += delegate { if (pressed == button) StopNow(); };
        button.MouseCaptureChanged += delegate { if (!button.Capture && pressed == button) StopNow(); };
    }

    void RefreshPorts()
    {
        string previous = ports.Text;
        string[] names = SerialPort.GetPortNames();
        Array.Sort(names);
        ports.Items.Clear();
        ports.Items.AddRange(names);
        if (ports.Items.Contains(previous)) ports.SelectedItem = previous;
        else if (names.Length > 0) ports.SelectedIndex = 0;
    }

    void Open()
    {
        if (ports.SelectedItem == null) {
            status.Text = "请先配对蓝牙模块，再刷新串口。";
            return;
        }
        try {
            port = new SerialPort(ports.Text, 9600, Parity.None, 8, StopBits.One);
            port.WriteTimeout = 100;
            port.NewLine = "\n";
            port.Open();
            connect.Text = "断开";
            ports.Enabled = false;
            lastReply = clock.ElapsedMilliseconds;
            status.Text = "等待小车进入蓝牙遥控页面";
            Send("x");
        } catch (Exception error) {
            ClosePort("连接失败  " + error.Message);
        }
    }

    void ClosePort(string message)
    {
        SerialPort previous = port;
        port = null;
        ClearInput();
        ready = false;
        sent = null;
        pending = "";
        if (previous != null) {
            try { if (previous.IsOpen) previous.WriteLine("x"); } catch (IOException) { }
            catch (InvalidOperationException) { }
            catch (TimeoutException) { }
            previous.Dispose();
        }
        connect.Text = "连接";
        ports.Enabled = true;
        pad.Enabled = false;
        status.Text = message;
    }

    void Send(string command)
    {
        if (port == null) return;
        try {
            port.WriteLine(command);
            lastWrite = clock.ElapsedMilliseconds;
        } catch (Exception error) {
            ClosePort("串口已断开  " + error.Message);
        }
    }

    void ClearInput()
    {
        Button previous = pressed;
        pressed = null;
        pressedDirection = null;
        keys.Clear();
        if (previous != null) previous.Capture = false;
    }

    void StopNow()
    {
        ClearInput();
        UpdateDrive();
    }

    string ReadDirection()
    {
        if (pressedDirection != null) return pressedDirection;
        int vertical = (keys.Contains(Keys.Up) ? 1 : 0) - (keys.Contains(Keys.Down) ? 1 : 0);
        int horizontal = (keys.Contains(Keys.Right) ? 1 : 0) - (keys.Contains(Keys.Left) ? 1 : 0);
        if (vertical > 0) return "qfe".Substring(1 + horizontal, 1);
        if (vertical < 0) return "zbc".Substring(1 + horizontal, 1);
        return horizontal < 0 ? "l" : horizontal > 0 ? "r" : "x";
    }

    void UpdateDrive()
    {
        if (!ready) return;
        string direction = ReadDirection();
        string command = direction == "x" ? direction : direction + (speed.SelectedIndex + 1);
        if (command == sent) return;
        sent = command;
        Send(command);
    }

    bool HandleKeyDown(Keys key, bool repeat)
    {
        if (!ready) return false;
        if (key == Keys.Space) { StopNow(); return true; }
        if (key != Keys.Up && key != Keys.Down && key != Keys.Left && key != Keys.Right) return false;
        if (!repeat && !keys.Contains(key)) {
            if (pressed != null) ClearInput();
            keys.Add(key);
            UpdateDrive();
        }
        return true;
    }

    protected override bool ProcessCmdKey(ref Message msg, Keys key)
    {
        return HandleKeyDown(key, IsRepeat(msg)) || base.ProcessCmdKey(ref msg, key);
    }

    static bool IsRepeat(Message msg)
    {
        return (msg.LParam.ToInt64() & 0x40000000) != 0;
    }

    protected override bool ProcessKeyPreview(ref Message msg)
    {
        if (msg.Msg == 0x0100 && HandleKeyDown((Keys)msg.WParam.ToInt32(), IsRepeat(msg)))
            return true;
        return base.ProcessKeyPreview(ref msg);
    }

    protected override void OnKeyUp(KeyEventArgs e)
    {
        if (keys.Remove(e.KeyCode)) {
            UpdateDrive();
            e.Handled = true;
        }
        base.OnKeyUp(e);
    }

    static string StateText(string frame)
    {
        switch (frame.Trim()) {
        case "FORWARD": return "前进";
        case "BACKWARD": return "后退";
        case "LEFT": return "左转";
        case "RIGHT": return "右转";
        case "FORWARD_LEFT": return "左前";
        case "FORWARD_RIGHT": return "右前";
        case "BACKWARD_LEFT": return "左后";
        case "BACKWARD_RIGHT": return "右后";
        case "STOP": return "停车";
        default: return null;
        }
    }

    void Poll()
    {
        if (port == null) return;
        try {
            long now = clock.ElapsedMilliseconds;
            pending += port.ReadExisting();
            int end;
            while ((end = pending.IndexOf('\n')) >= 0) {
                string state = StateText(pending.Substring(0, end));
                pending = pending.Substring(end + 1);
                if (state == null) continue;
                lastReply = now;
                if (state == "停车" && sent != null && sent != "x") StopNow();
                ready = true;
                pad.Enabled = true;
                status.Text = "小车回报  " + state;
            }
            if (pending.Length > 256) pending = "";
            bool moving = sent != null && sent != "x";
            if (now - lastReply >= 2500) {
                ClosePort("未收到小车回报，请检查遥控页面和串口");
            } else if (moving && now - lastWrite >= 100) {
                Send(sent);
            } else if (now - lastQuery >= 600) {
                lastQuery = now;
                Send("?");
            }
        } catch (Exception error) {
            ClosePort("串口已断开  " + error.Message);
        }
    }
}
