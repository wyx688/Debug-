using System;
using System.Drawing;
using System.IO.Ports;
using System.Windows.Forms;

sealed class BluetoothRemote : Form
{
    readonly ComboBox ports = new ComboBox();
    readonly Button connect = new Button();
    readonly Label status = new Label();
    readonly Panel controls = new Panel();
    readonly Timer timer = new Timer();
    readonly System.Diagnostics.Stopwatch clock = System.Diagnostics.Stopwatch.StartNew();
    SerialPort port;
    string held, pending = "";
    long lastSend;
    Keys heldKey;

    [STAThread]
    static void Main()
    {
        Application.EnableVisualStyles();
        Application.Run(new BluetoothRemote());
    }

    BluetoothRemote()
    {
        Text = "小车蓝牙遥控";
        ClientSize = new Size(420, 332); FormBorderStyle = FormBorderStyle.FixedDialog;
        MaximizeBox = false; KeyPreview = true; StartPosition = FormStartPosition.CenterScreen;
        Font = new Font("Microsoft YaHei UI", 10);
        Label hint = new Label { Text = "先进入小车的「蓝牙遥控」，再选蓝牙出站串口。", AutoSize = true, Location = new Point(14, 12) };
        ports.SetBounds(16, 45, 145, 32); ports.DropDownStyle = ComboBoxStyle.DropDownList;
        Button refresh = new Button { Text = "刷新串口" }; refresh.SetBounds(170, 43, 102, 32);
        connect.Text = "连接"; connect.SetBounds(279, 43, 120, 32);
        refresh.Click += delegate { if (port == null) RefreshPorts(); };
        connect.Click += delegate { if (port == null) Open(); else ClosePort("已断开"); };
        controls.SetBounds(16, 86, 384, 152); controls.Enabled = false;
        AddDrive("前进 ↑", "f", 128, 0); AddDrive("左转 ←", "l", 0, 50);
        AddDrive("停车", "x", 128, 50); AddDrive("右转 →", "r", 256, 50); AddDrive("后退 ↓", "b", 128, 100);
        Label keys = new Label { Text = "按住方向键或按钮行驶，松开停车。空格也可停车。", AutoSize = true, Location = new Point(14, 246) };
        status.SetBounds(14, 280, 390, 48); status.Text = "未连接";
        Controls.AddRange(new Control[] { hint,ports,refresh,connect,controls,keys,status });
        RefreshPorts(); timer.Interval = 50; timer.Tick += delegate { Poll(); }; timer.Start();
        Deactivate += delegate { Release(); };
        FormClosing += delegate { timer.Stop(); ClosePort("已断开"); };
    }

    void AddDrive(string caption, string command, int x, int y)
    {
        Button b = new Button { Text=caption, TabStop=false };
        b.SetBounds(x, y, 125, 48); controls.Controls.Add(b);
        b.MouseDown += delegate(object sender, MouseEventArgs e) {
            if (e.Button != MouseButtons.Left) return;
            if (command == "x") { StopNow(); return; }
            heldKey = Keys.None; b.Capture = true; Hold(command);
        };
        b.MouseUp += delegate { if (held == command && heldKey == Keys.None) Release(); };
        b.MouseCaptureChanged += delegate { if (!b.Capture && held == command && heldKey == Keys.None) Release(); };
    }

    void RefreshPorts()
    {
        string old = ports.Text;
        ports.Items.Clear(); string[] names = SerialPort.GetPortNames(); Array.Sort(names);
        ports.Items.AddRange(names);
        if (ports.Items.Contains(old)) ports.SelectedItem = old;
        else if (names.Length > 0) ports.SelectedIndex = 0;
    }

    void Open()
    {
        if (ports.SelectedItem == null) { status.Text = "请先配对蓝牙模块，再刷新串口。"; return; }
        try {
            port = new SerialPort(ports.Text, 9600, Parity.None, 8, StopBits.One);
            port.WriteTimeout = 250; port.NewLine = "\n"; port.Open(); pending = "";
            connect.Text = "断开"; controls.Enabled = true; ports.Enabled = false;
            status.Text = "串口已连接，等待小车回报"; Send("x");
        } catch (Exception e) { ClosePort("连接失败：" + e.Message); }
    }

    void ClosePort(string message)
    {
        SerialPort previous = port; port = null; held = null; heldKey = Keys.None; pending = "";
        if (previous != null) {
            try { if (previous.IsOpen) previous.WriteLine("x"); } catch (Exception) { }
            try { previous.Dispose(); } catch (Exception) { }
        }
        connect.Text = "连接"; controls.Enabled = false; ports.Enabled = true; status.Text = message;
    }

    void Send(string command)
    {
        if (port == null) return;
        try { port.WriteLine(command); lastSend = clock.ElapsedMilliseconds; }
        catch (Exception e) { ClosePort("串口已断开：" + e.Message); }
    }

    void Hold(string cmd) { if (held != cmd) { held = cmd; Send(cmd); } }
    void StopNow() { held = null; heldKey = Keys.None; Send("x"); }
    void Release() { if (held != null) StopNow(); }

    static string Direction(Keys key)
    {
        switch (key) {
        case Keys.Up: return "f"; case Keys.Down: return "b";
        case Keys.Left: return "l"; case Keys.Right: return "r"; default: return null;
        }
    }

    protected override bool ProcessCmdKey(ref Message msg, Keys key)
    {
        string cmd = Direction(key);
        if (port != null && cmd != null) { heldKey = key; Hold(cmd); return true; }
        if (port != null && key == Keys.Space) { StopNow(); return true; }
        return base.ProcessCmdKey(ref msg, key);
    }

    protected override void OnKeyDown(KeyEventArgs e)
    {
        string cmd = Direction(e.KeyData);
        if (port != null && cmd != null) { heldKey = e.KeyCode; Hold(cmd); e.Handled = true; }
        else if (port != null && e.KeyData == Keys.Space) { StopNow(); e.Handled = true; }
        base.OnKeyDown(e);
    }

    protected override void OnKeyUp(KeyEventArgs e)
    {
        if (heldKey != Keys.None && e.KeyCode == heldKey) { Release(); e.Handled = true; }
        base.OnKeyUp(e);
    }

    public static string StateText(string frame)
    {
        switch (frame.Trim()) {
        case "FORWARD": return "前进"; case "BACKWARD": return "后退";
        case "LEFT": return "左转"; case "RIGHT": return "右转"; case "STOP": return "停车";
        default: return null;
        }
    }

    void Poll()
    {
        if (port == null) return;
        try {
            pending += port.ReadExisting(); int end;
            while ((end = pending.IndexOf('\n')) >= 0) {
                string state = StateText(pending.Substring(0, end)); pending = pending.Substring(end + 1);
                if (state != null) status.Text = "小车回报　" + state;
            }
            if (pending.Length > 256) pending = "";
            if (held != null && clock.ElapsedMilliseconds - lastSend >= 180) Send(held);
        } catch (Exception e) { ClosePort("串口已断开：" + e.Message); }
    }
}
