package local.linecar.remote;

import android.Manifest;
import android.app.Activity;
import android.bluetooth.BluetoothAdapter;
import android.bluetooth.BluetoothDevice;
import android.bluetooth.BluetoothManager;
import android.bluetooth.BluetoothSocket;
import android.content.pm.PackageManager;
import android.graphics.drawable.GradientDrawable;
import android.os.Build;
import android.os.Bundle;
import android.os.SystemClock;
import android.view.Gravity;
import android.view.MotionEvent;
import android.view.View;
import android.widget.ArrayAdapter;
import android.widget.Button;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.Spinner;
import android.widget.TextView;
import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStreamReader;
import java.io.OutputStream;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Collections;
import java.util.UUID;

public final class RemoteActivity extends Activity {
    private static final UUID SPP = UUID.fromString("00001101-0000-1000-8000-00805f9b34fb");
    private static final String[] CODES = {"q", "f", "e", "l", "x", "r", "z", "b", "c"};
    private static final String[] LABELS = {"↖ 左前", "↑ 前进", "↗ 右前", "← 左转", "停车",
                                            "→ 右转", "↙ 左后", "↓ 后退", "↘ 右后"};
    private static final String[] STATES = {"FORWARD_LEFT", "FORWARD", "FORWARD_RIGHT", "LEFT", "STOP",
                                            "RIGHT", "BACKWARD_LEFT", "BACKWARD", "BACKWARD_RIGHT"};
    private static final String[] SENSOR_NAMES = {"左外", "左内", "中间", "右内", "右外"};
    private static final int SENSOR_QUERY_MS = 200;
    private static final int SENSOR_STALE_MS = 1200;
    private final ArrayList<BluetoothDevice> devices = new ArrayList<>();
    private final Button[] pad = new Button[9];
    private final TextView[] sensorReadings = new TextView[SENSOR_NAMES.length];
    private final Runnable clearSensors = () -> showSensors(-1);
    private int shownMask = -2;
    private Spinner deviceList;
    private Spinner speed;
    private TextView status;
    private Button connect;
    private Connection connection;
    private View pressed;
    private int pointer = -1;
    private String direction = "x";

    @Override public void onCreate(Bundle state) {
        super.onCreate(state);
        ScrollView scroll = new ScrollView(this);
        LinearLayout page = new LinearLayout(this);
        page.setOrientation(LinearLayout.VERTICAL);
        page.setPadding(dp(20), dp(18), dp(20), dp(18));
        scroll.setFillViewport(true);
        scroll.addView(page);
        setContentView(scroll);

        TextView title = label(page, "小车蓝牙遥控", 26);
        title.setTextColor(0xff16334f);
        label(page, "先在系统设置配对小车的蓝牙模块", 15);
        deviceList = new Spinner(this);
        page.addView(deviceList, new LinearLayout.LayoutParams(-1, dp(52)));
        LinearLayout actions = row(page);
        Button refresh = button(actions, "刷新设备", 50);
        refresh.setOnClickListener(v -> refreshDevices(true));
        connect = button(actions, "连接", 50);
        connect.setOnClickListener(v -> {
            if (connection == null) connectSelected();
            else disconnect(connection, "已断开");
        });

        addSensorRow(page);
        label(page, "速度档位", 15);
        speed = new Spinner(this);
        speed.setAdapter(adapter(new String[]{"1  低速", "2  中速", "3  高速"}));
        page.addView(speed, new LinearLayout.LayoutParams(-1, dp(48)));
        for (int i = 0; i < CODES.length; i++) {
            if (i % 3 == 0) actions = row(page);
            final String code = CODES[i];
            Button key = button(actions, LABELS[i], 65);
            pad[i] = key;
            if (code.equals("x")) {
                key.setTextColor(0xffa62727);
                key.setOnTouchListener((v, event) -> {
                    if (event.getActionMasked() == MotionEvent.ACTION_DOWN) stop();
                    return false;
                });
                key.setOnClickListener(v -> stop());
            } else {
                key.setOnTouchListener((v, event) -> driveTouch(v, event, code));
            }
        }
        setDriveEnabled(false);
        label(page, "按住方向行驶，松开停车。", 15);
        status = label(page, "未连接", 16);
        status.setTextColor(0xff16334f);
        refreshDevices(false);
    }

    private int dp(int value) {
        return Math.round(value * getResources().getDisplayMetrics().density);
    }

    private TextView label(LinearLayout parent, String text, int size) {
        TextView view = new TextView(this);
        view.setText(text);
        view.setTextSize(size);
        view.setPadding(0, dp(8), 0, dp(8));
        parent.addView(view);
        return view;
    }

    private LinearLayout row(LinearLayout parent) {
        LinearLayout result = new LinearLayout(this);
        result.setGravity(Gravity.CENTER);
        parent.addView(result, new LinearLayout.LayoutParams(-1, -2));
        return result;
    }

    private void addSensorRow(LinearLayout page) {
        label(page, "五路巡线传感器", 15);
        LinearLayout readings = row(page);
        for (int i = 0; i < sensorReadings.length; i++) {
            LinearLayout cell = new LinearLayout(this);
            cell.setOrientation(LinearLayout.VERTICAL);
            LinearLayout.LayoutParams params = new LinearLayout.LayoutParams(0, -2, 1);
            params.setMargins(dp(3), 0, dp(3), 0);
            readings.addView(cell, params);

            TextView name = new TextView(this);
            name.setText(SENSOR_NAMES[i]);
            name.setTextSize(12);
            name.setGravity(Gravity.CENTER);
            name.setPadding(0, 0, 0, dp(4));
            cell.addView(name);

            TextView value = new TextView(this);
            value.setTextSize(18);
            value.setGravity(Gravity.CENTER);
            cell.addView(value, new LinearLayout.LayoutParams(-1, dp(38)));
            sensorReadings[i] = value;
        }
        showSensors(-1);
    }

    private void showSensors(int mask) {
        if (mask == shownMask) return;
        shownMask = mask;
        for (int i = 0; i < sensorReadings.length; i++) {
            boolean black = mask >= 0 && (mask & (16 >> i)) != 0;
            String text = mask < 0 ? "—" : black ? "黑" : "白";
            GradientDrawable tile = new GradientDrawable();
            tile.setCornerRadius(dp(8));
            tile.setColor(mask < 0 ? 0xffedf1f5 : black ? 0xff182331 : 0xffffffff);
            tile.setStroke(dp(1), black ? 0xff182331 : 0xffaebbc8);
            TextView value = sensorReadings[i];
            value.setBackground(tile);
            value.setTextColor(black ? 0xffffffff : 0xff182331);
            value.setText(text);
            value.setContentDescription(SENSOR_NAMES[i] + " " + (mask < 0 ? "待读取" : text));
        }
    }

    private static int parseSensorMask(String line) {
        if (line.length() != 7 || !line.startsWith("S ")) return -1;
        int mask = 0;
        for (int i = 2; i < line.length(); i++) {
            char bit = line.charAt(i);
            if (bit != '0' && bit != '1') return -1;
            mask = (mask << 1) | (bit - '0');
        }
        return mask;
    }

    private Button button(LinearLayout parent, String text, int height) {
        Button result = new Button(this);
        result.setText(text);
        parent.addView(result, new LinearLayout.LayoutParams(0, dp(height), 1));
        return result;
    }

    private ArrayAdapter<String> adapter(String[] names) {
        ArrayAdapter<String> result = new ArrayAdapter<>(this, android.R.layout.simple_spinner_item, names);
        result.setDropDownViewResource(android.R.layout.simple_spinner_dropdown_item);
        return result;
    }

    private void refreshDevices(boolean askPermission) {
        if (connection != null) return;
        if (Build.VERSION.SDK_INT >= 31 &&
            checkSelfPermission(Manifest.permission.BLUETOOTH_CONNECT) != PackageManager.PERMISSION_GRANTED) {
            status.setText("请给应用授予「附近设备」权限");
            if (askPermission) requestPermissions(new String[]{Manifest.permission.BLUETOOTH_CONNECT}, 1);
            return;
        }
        BluetoothManager manager = getSystemService(BluetoothManager.class);
        BluetoothAdapter radio = manager == null ? null : manager.getAdapter();
        devices.clear();
        if (radio == null || !radio.isEnabled()) {
            deviceList.setAdapter(adapter(new String[0]));
            status.setText("请在系统设置打开蓝牙");
            return;
        }
        devices.addAll(radio.getBondedDevices());
        Collections.sort(devices, (a, b) -> deviceLabel(a).compareTo(deviceLabel(b)));
        String[] names = new String[devices.size()];
        for (int i = 0; i < devices.size(); i++) names[i] = deviceLabel(devices.get(i));
        deviceList.setAdapter(adapter(names));
        status.setText(devices.isEmpty() ? "配对模块后，返回这里刷新设备" : "请选择小车蓝牙模块");
    }

    private String deviceLabel(BluetoothDevice device) {
        String name = device.getName();
        return (name == null ? "蓝牙设备" : name) + "  " + device.getAddress();
    }

    @Override public void onRequestPermissionsResult(int request, String[] permissions, int[] results) {
        super.onRequestPermissionsResult(request, permissions, results);
        if (request == 1) refreshDevices(false);
    }

    private void connectSelected() {
        int index = deviceList.getSelectedItemPosition();
        if (index < 0 || index >= devices.size()) {
            refreshDevices(true);
            return;
        }
        try {
            Connection link = new Connection(devices.get(index).createRfcommSocketToServiceRecord(SPP));
            connection = link;
            connect.setText("断开");
            deviceList.setEnabled(false);
            status.setText("正在连接经典蓝牙");
            new Thread(link, "spp-send").start();
        } catch (IOException | SecurityException error) {
            status.setText("无法打开蓝牙串口  " + error.getMessage());
        }
    }

    private boolean driveTouch(View view, MotionEvent event, String code) {
        switch (event.getActionMasked()) {
        case MotionEvent.ACTION_DOWN:
            if (pressed == null && connection != null) {
                pressed = view;
                pointer = event.getPointerId(0);
                direction = code;
                view.setPressed(true);
                view.getParent().requestDisallowInterceptTouchEvent(true);
                connection.command = direction + (speed.getSelectedItemPosition() + 1);
            }
            return true;
        case MotionEvent.ACTION_UP:
        case MotionEvent.ACTION_CANCEL:
            if (pressed == view) stop();
            return true;
        case MotionEvent.ACTION_POINTER_UP:
            if (pressed == view && event.getPointerId(event.getActionIndex()) == pointer) stop();
            return true;
        default:
            return true;
        }
    }

    private void setDriveEnabled(boolean enabled) {
        for (Button key : pad) key.setEnabled(enabled);
    }

    private void stop() {
        if (pressed != null) {
            pressed.setPressed(false);
            pressed.getParent().requestDisallowInterceptTouchEvent(false);
            pressed = null;
            pointer = -1;
        }
        direction = "x";
        if (connection != null) connection.command = "x";
    }

    private void disconnect(Connection link, String message) {
        if (connection != link) return;
        stop();
        connection = null;
        link.closed = true;
        new Thread(link::close, "spp-close").start();
        setDriveEnabled(false);
        sensorReadings[0].removeCallbacks(clearSensors);
        showSensors(-1);
        deviceList.setEnabled(true);
        connect.setText("连接");
        status.setText(message);
    }

    @Override protected void onPause() {
        stop();
        super.onPause();
    }

    @Override public void onWindowFocusChanged(boolean focused) {
        super.onWindowFocusChanged(focused);
        if (!focused) stop();
    }

    @Override protected void onDestroy() {
        if (connection != null) disconnect(connection, "已断开");
        super.onDestroy();
    }

    private final class Connection implements Runnable {
        private final BluetoothSocket socket;
        private volatile String command = "x";
        private volatile boolean closed;
        private volatile long lastReply;

        Connection(BluetoothSocket socket) { this.socket = socket; }

        @Override public void run() {
            String message = "蓝牙连接已断开";
            try {
                socket.connect();
                OutputStream output = socket.getOutputStream();
                lastReply = SystemClock.elapsedRealtime();
                new Thread(this::read, "spp-read").start();
                runOnUiThread(() -> {
                    if (connection == this) status.setText("等待小车进入蓝牙遥控页面");
                });
                String sent = "";
                long lastDrive = 0;
                long lastQuery = 0;
                long lastSensorQuery = 0;
                while (!closed) {
                    long now = SystemClock.elapsedRealtime();
                    if (now - lastReply > 2500) {
                        message = "未收到小车回报，请检查遥控页面和蓝牙";
                        break;
                    }
                    String next = command;
                    if (!next.equals(sent) || (!next.equals("x") && now - lastDrive >= 100)) {
                        write(output, next);
                        sent = next;
                        lastDrive = now;
                    } else if (now - lastQuery >= 600) {
                        write(output, "?");
                        lastQuery = now;
                    } else if (now - lastSensorQuery >= SENSOR_QUERY_MS) {
                        write(output, "?s");
                        lastSensorQuery = now;
                    }
                    SystemClock.sleep(20);
                }
            } catch (IOException | SecurityException error) {
                if (!closed && lastReply == 0) message = "连接失败，请检查配对或断开另一台遥控设备";
            } finally {
                close();
                String result = message;
                runOnUiThread(() -> disconnect(this, result));
            }
        }

        private void write(OutputStream output, String frame) throws IOException {
            output.write((frame + "\n").getBytes(StandardCharsets.US_ASCII));
        }

        private void read() {
            try (BufferedReader input = new BufferedReader(new InputStreamReader(socket.getInputStream(),
                                                                                  StandardCharsets.US_ASCII))) {
                String line;
                while (!closed && (line = input.readLine()) != null) {
                    int mask = parseSensorMask(line);
                    if (mask >= 0) {
                        runOnUiThread(() -> {
                            if (connection != this) return;
                            showSensors(mask);
                            sensorReadings[0].removeCallbacks(clearSensors);
                            sensorReadings[0].postDelayed(clearSensors, SENSOR_STALE_MS);
                        });
                        continue;
                    }
                    for (int i = 0; i < STATES.length; i++) {
                        if (!STATES[i].equals(line)) continue;
                        lastReply = SystemClock.elapsedRealtime();
                        final int state = i;
                        runOnUiThread(() -> {
                            if (connection != this) return;
                            if (state == 4 && !direction.equals("x")) stop();
                            setDriveEnabled(true);
                            status.setText("小车回报  " + LABELS[state]);
                        });
                        break;
                    }
                }
            } catch (IOException ignored) {
                // Closing the socket wakes the writer and ends the same connection.
            } finally {
                close();
            }
        }

        void close() {
            try { socket.close(); } catch (IOException ignored) { }
        }
    }
}
