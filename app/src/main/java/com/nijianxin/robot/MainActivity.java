package com.nijianxin.robot;

import android.app.Activity;
import android.graphics.Color;
import android.graphics.Typeface;
import android.graphics.drawable.GradientDrawable;
import android.opengl.GLSurfaceView;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.view.Gravity;
import android.view.MotionEvent;
import android.view.ScaleGestureDetector;
import android.view.View;
import android.widget.ArrayAdapter;
import android.widget.Button;
import android.widget.FrameLayout;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.SeekBar;
import android.widget.Spinner;
import android.widget.TextView;
import android.widget.Toast;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

public final class MainActivity extends Activity {
    private static final int BG = Color.rgb(10, 17, 28);
    private static final int CARD = Color.rgb(19, 29, 43);
    private static final int CARD_ALT = Color.rgb(25, 38, 54);
    private static final int TEXT = Color.rgb(234, 241, 246);
    private static final int MUTED = Color.rgb(142, 159, 175);
    private static final int TEAL = Color.rgb(41, 214, 178);
    private static final int ORANGE = Color.rgb(249, 125, 62);

    private final Handler handler = new Handler(Looper.getMainLooper());
    private final List<Pose> taughtPoints = new ArrayList<>();
    private RobotView robotView;
    private RobotRenderer renderer;
    private LinearLayout content;
    private LinearLayout tabRow;
    private TextView tcpReadout;
    private TextView jointReadout;
    private TextView pointCount;
    private TextView pathList;
    private Button[] tabButtons;
    private int coordinateFrame;
    private double linearStep = 0.01;
    private int angularStep = 5;
    private boolean playing;
    private long playStarted;
    private List<Pose> playbackPoints;
    private int pathType;
    private final Runnable playbackTick = new Runnable() {
        @Override public void run() {
            if (!playing || playbackPoints == null || playbackPoints.size() < 2) return;
            long elapsed = System.currentTimeMillis() - playStarted;
            double segmentTime = 900.0;
            double progress = Math.min((playbackPoints.size() - 1) - 1.0e-6, elapsed / segmentTime);
            int segment = (int) progress;
            double t = progress - segment;
            double[] target = pathPosition(playbackPoints, segment, t, pathType);
            Pose from = playbackPoints.get(segment), to = playbackPoints.get(segment + 1);
            double[] q = renderer.getJoints();
            q[3] = mix(from.joints[3], to.joints[3], t);
            q[5] = mix(from.joints[5], to.joints[5], t);
            renderer.setJoints(q);
            boolean reached = renderer.moveTo(target);
            if (!reached && t > 0.95) {
                stopPlayback();
                Toast.makeText(MainActivity.this, "轨迹超出工作空间，已停止", Toast.LENGTH_SHORT).show();
                return;
            }
            if (elapsed >= (playbackPoints.size() - 1) * segmentTime) {
                renderer.setJoints(playbackPoints.get(playbackPoints.size() - 1).joints);
                renderer.moveTo(playbackPoints.get(playbackPoints.size() - 1).position);
                stopPlayback();
                return;
            }
            handler.postDelayed(this, 16);
        }
    };
    private final Runnable readoutTick = new Runnable() {
        @Override public void run() {
            if (renderer != null && tcpReadout != null) refreshReadouts();
            if (!isFinishing()) handler.postDelayed(this, 180);
        }
    };

    @Override public void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        getWindow().setStatusBarColor(BG);
        getWindow().setNavigationBarColor(BG);
        getWindow().getDecorView().setSystemUiVisibility(0);
        buildInterface();
    }

    @Override protected void onResume() {
        super.onResume();
        if (robotView != null) robotView.onResume();
        handler.removeCallbacks(readoutTick);
        handler.post(readoutTick);
    }

    @Override protected void onPause() {
        stopPlayback();
        handler.removeCallbacks(readoutTick);
        if (robotView != null) robotView.onPause();
        super.onPause();
    }

    private void buildInterface() {
        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        root.setBackgroundColor(BG);
        root.setPadding(dp(18), dp(10), dp(18), 0);

        LinearLayout titleRow = new LinearLayout(this);
        titleRow.setGravity(Gravity.CENTER_VERTICAL);
        TextView title = label("ROBOT STUDIO", 16, TEXT, true);
        title.setLetterSpacing(0.12f);
        titleRow.addView(title, new LinearLayout.LayoutParams(0, dp(27), 1));
        TextView badge = label("6-DOF SIM", 10, TEAL, true);
        badge.setGravity(Gravity.CENTER);
        badge.setPadding(dp(10), 0, dp(10), 0);
        badge.setBackground(background(TEAL, 28, 0x2229D6B2));
        titleRow.addView(badge, new LinearLayout.LayoutParams(-2, dp(26)));
        root.addView(titleRow);
        TextView subtitle = label("工业机械臂 · 离线仿真与示教", 12, MUTED, false);
        root.addView(subtitle, new LinearLayout.LayoutParams(-1, dp(23)));

        FrameLayout scene = new FrameLayout(this);
        scene.setBackground(background(CARD, 20, CARD));
        scene.setClipToOutline(true);
        renderer = new RobotRenderer();
        robotView = new RobotView(this, renderer);
        scene.addView(robotView, new FrameLayout.LayoutParams(-1, -1));

        TextView live = label("●  实时仿真", 11, TEAL, true);
        live.setPadding(dp(10), dp(6), dp(10), dp(6));
        live.setBackground(background(CARD, 18, 0xCC101A27));
        FrameLayout.LayoutParams liveParams = new FrameLayout.LayoutParams(-2, -2,
                Gravity.TOP | Gravity.START);
        liveParams.setMargins(dp(12), dp(12), 0, 0);
        scene.addView(live, liveParams);
        TextView gestureHint = label("拖动旋转  ·  双指缩放", 10, MUTED, false);
        gestureHint.setPadding(dp(9), dp(5), dp(9), dp(5));
        gestureHint.setBackground(background(CARD, 16, 0xCC101A27));
        FrameLayout.LayoutParams hintParams = new FrameLayout.LayoutParams(-2, -2,
                Gravity.BOTTOM | Gravity.END);
        hintParams.setMargins(0, 0, dp(10), dp(10));
        scene.addView(gestureHint, hintParams);
        LinearLayout.LayoutParams sceneParams = new LinearLayout.LayoutParams(-1, dp(280));
        sceneParams.topMargin = dp(10);
        root.addView(scene, sceneParams);

        LinearLayout readouts = new LinearLayout(this);
        readouts.setOrientation(LinearLayout.HORIZONTAL);
        readouts.setPadding(dp(2), dp(10), dp(2), dp(10));
        tcpReadout = label("", 11, TEXT, true);
        tcpReadout.setGravity(Gravity.CENTER_VERTICAL);
        jointReadout = label("", 11, MUTED, false);
        jointReadout.setGravity(Gravity.CENTER_VERTICAL);
        readouts.addView(tcpReadout, new LinearLayout.LayoutParams(0, dp(42), 1.1f));
        readouts.addView(jointReadout, new LinearLayout.LayoutParams(0, dp(42), 1));
        root.addView(readouts);

        tabRow = new LinearLayout(this);
        tabRow.setOrientation(LinearLayout.HORIZONTAL);
        tabButtons = new Button[3];
        String[] tabs = {"关节", "笛卡尔", "示教"};
        for (int i = 0; i < tabs.length; i++) {
            final int index = i;
            Button button = button(tabs[i], CARD_ALT, MUTED, false);
            button.setOnClickListener(v -> showTab(index));
            LinearLayout.LayoutParams params = new LinearLayout.LayoutParams(0, dp(42), 1);
            if (i > 0) params.leftMargin = dp(7);
            tabRow.addView(button, params);
            tabButtons[i] = button;
        }
        root.addView(tabRow);

        ScrollView scroll = new ScrollView(this);
        scroll.setFillViewport(true);
        content = new LinearLayout(this);
        content.setOrientation(LinearLayout.VERTICAL);
        content.setPadding(0, dp(10), 0, dp(14));
        scroll.addView(content);
        root.addView(scroll, new LinearLayout.LayoutParams(-1, 0, 1));
        setContentView(root);
        showTab(0);
        refreshReadouts();
    }

    private void showTab(int index) {
        for (int i = 0; i < tabButtons.length; i++) {
            tabButtons[i].setTextColor(i == index ? BG : MUTED);
            tabButtons[i].setBackground(background(i == index ? TEAL : CARD_ALT, 12,
                    i == index ? TEAL : CARD_ALT));
        }
        content.removeAllViews();
        if (index == 0) buildJointPanel();
        else if (index == 1) buildCartesianPanel();
        else buildTeachPanel();
    }

    private void buildJointPanel() {
        sectionTitle("关节运动", "拖动滑杆或点按 ± 调整角度");
        String[] names = {"J1  基座回转", "J2  肩部俯仰", "J3  肘部俯仰",
                "J4  腕部回转", "J5  腕部俯仰", "J6  法兰旋转"};
        double[] joints = renderer.getJoints();
        for (int i = 0; i < 6; i++) {
            final int axis = i;
            LinearLayout card = cardColumn();
            LinearLayout title = new LinearLayout(this);
            title.setGravity(Gravity.CENTER_VERTICAL);
            title.addView(label(names[i], 12, TEXT, true),
                    new LinearLayout.LayoutParams(0, dp(24), 1));
            TextView value = label(formatAngle(joints[i]), 12, TEAL, true);
            value.setGravity(Gravity.RIGHT | Gravity.CENTER_VERTICAL);
            title.addView(value, new LinearLayout.LayoutParams(dp(60), dp(24)));
            card.addView(title);

            LinearLayout controls = new LinearLayout(this);
            controls.setGravity(Gravity.CENTER_VERTICAL);
            Button minus = smallButton("−");
            SeekBar seek = new SeekBar(this);
            seek.setMax(3600);
            seek.setProgress((int) Math.round((joints[i] + 180) * 10));
            seek.setProgressTintList(android.content.res.ColorStateList.valueOf(TEAL));
            seek.setThumbTintList(android.content.res.ColorStateList.valueOf(TEAL));
            seek.setMinimumHeight(dp(36));
            Button plus = smallButton("+");
            controls.addView(minus, new LinearLayout.LayoutParams(dp(42), dp(36)));
            controls.addView(seek, new LinearLayout.LayoutParams(0, dp(42), 1));
            controls.addView(plus, new LinearLayout.LayoutParams(dp(42), dp(36)));
            card.addView(controls);
            seek.setOnSeekBarChangeListener(new SeekBar.OnSeekBarChangeListener() {
                @Override public void onProgressChanged(SeekBar bar, int progress, boolean user) {
                    if (!user) return;
                    double valueDegrees = progress / 10.0 - 180;
                    renderer.setJoint(axis, valueDegrees);
                    value.setText(formatAngle(renderer.getJoints()[axis]));
                }
                @Override public void onStartTrackingTouch(SeekBar bar) { }
                @Override public void onStopTrackingTouch(SeekBar bar) { }
            });
            minus.setOnClickListener(v -> jogJoint(axis, -angularStep, seek, value));
            plus.setOnClickListener(v -> jogJoint(axis, angularStep, seek, value));
            content.addView(card, spaceTop(7));
        }
        Button home = button("回到 HOME 姿态", ORANGE, Color.WHITE, true);
        home.setOnClickListener(v -> {
            renderer.setJoints(RobotKinematics.copy(RobotKinematics.HOME));
            showTab(0);
        });
        content.addView(home, spaceTop(12, 48));
    }

    private void buildCartesianPanel() {
        sectionTitle("TCP 笛卡尔点动", "位置采用数值逆解 · 方向轴可独立微调");
        LinearLayout frameRow = new LinearLayout(this);
        String[] frames = {"世界坐标", "基座坐标", "工具坐标"};
        for (int i = 0; i < frames.length; i++) {
            final int frame = i;
            Button choice = button(frames[i], frame == coordinateFrame ? TEAL : CARD_ALT,
                    frame == coordinateFrame ? BG : TEXT, true);
            choice.setOnClickListener(v -> {
                coordinateFrame = frame;
                showTab(1);
            });
            LinearLayout.LayoutParams params = new LinearLayout.LayoutParams(0, dp(38), 1);
            if (i > 0) params.leftMargin = dp(6);
            frameRow.addView(choice, params);
        }
        content.addView(frameRow, spaceTop(8));

        LinearLayout stepRow = new LinearLayout(this);
        stepRow.setGravity(Gravity.CENTER_VERTICAL);
        stepRow.addView(label("位置步距", 11, MUTED, false),
                new LinearLayout.LayoutParams(0, dp(34), 1));
        double[] steps = {0.001, 0.01, 0.05};
        String[] stepNames = {"1 mm", "10 mm", "50 mm"};
        for (int i = 0; i < steps.length; i++) {
            final double step = steps[i];
            Button option = smallButton(stepNames[i]);
            option.setOnClickListener(v -> {
                linearStep = step;
                showTab(1);
            });
            stepRow.addView(option, new LinearLayout.LayoutParams(dp(62), dp(32)));
            if (i < steps.length - 1) {
                View gap = new View(this);
                stepRow.addView(gap, new LinearLayout.LayoutParams(dp(5), 1));
            }
        }
        content.addView(stepRow, spaceTop(8));

        String[] axes = {"X", "Y", "Z"};
        for (int axis = 0; axis < 3; axis++) {
            final int selectedAxis = axis;
            LinearLayout row = jogRow(axes[axis], "−", "+",
                    () -> jogLinear(selectedAxis, -linearStep),
                    () -> jogLinear(selectedAxis, linearStep));
            content.addView(row, spaceTop(7));
        }

        sectionTitle("姿态微调", "绕腕部 Rx / Ry / Rz 旋转");
        String[] rotations = {"Rx", "Ry", "Rz"};
        int[] joints = {3, 4, 5};
        for (int i = 0; i < 3; i++) {
            final int joint = joints[i];
            content.addView(jogRow(rotations[i], "− 5°", "+ 5°",
                    () -> jogJointDirect(joint, -angularStep),
                    () -> jogJointDirect(joint, angularStep)), spaceTop(7));
        }
        TextView hint = label("坐标变换以当前 TCP 姿态为参考；位置越界时会保持在可达范围内。",
                10, MUTED, false);
        hint.setPadding(dp(2), dp(10), dp(2), dp(4));
        content.addView(hint);
    }

    private void buildTeachPanel() {
        LinearLayout title = new LinearLayout(this);
        title.setGravity(Gravity.CENTER_VERTICAL);
        title.addView(label("示教点", 14, TEXT, true),
                new LinearLayout.LayoutParams(0, dp(34), 1));
        pointCount = label(taughtPoints.size() + " 个", 11, TEAL, true);
        title.addView(pointCount);
        content.addView(title);

        LinearLayout actions = new LinearLayout(this);
        Button add = button("＋ 记录当前点", TEAL, BG, true);
        add.setOnClickListener(v -> addTeachPoint());
        Button clear = button("清空", CARD_ALT, TEXT, true);
        clear.setOnClickListener(v -> clearTeachPoints());
        actions.addView(add, new LinearLayout.LayoutParams(0, dp(44), 1.3f));
        LinearLayout.LayoutParams clearParams = new LinearLayout.LayoutParams(0, dp(44), 0.7f);
        clearParams.leftMargin = dp(8);
        actions.addView(clear, clearParams);
        content.addView(actions, spaceTop(7));

        Spinner spinner = new Spinner(this);
        String[] modes = {"直线插补", "圆弧（三点）", "自由曲线"};
        ArrayAdapter<String> adapter = new ArrayAdapter<>(this,
                android.R.layout.simple_spinner_dropdown_item, modes);
        spinner.setAdapter(adapter);
        spinner.setSelection(pathType);
        spinner.setBackground(background(CARD_ALT, 10, CARD_ALT));
        content.addView(spinner, spaceTop(9, 44));
        spinner.setOnItemSelectedListener(new android.widget.AdapterView.OnItemSelectedListener() {
            @Override public void onItemSelected(android.widget.AdapterView<?> parent,
                                                 View view, int position, long id) {
                pathType = position;
            }
            @Override public void onNothingSelected(android.widget.AdapterView<?> parent) { }
        });

        LinearLayout playRow = new LinearLayout(this);
        Button play = button("▶  开始运行", ORANGE, Color.WHITE, true);
        play.setOnClickListener(v -> startPlayback());
        Button stop = button("■  停止", CARD_ALT, TEXT, true);
        stop.setOnClickListener(v -> stopPlayback());
        playRow.addView(play, new LinearLayout.LayoutParams(0, dp(44), 1));
        LinearLayout.LayoutParams stopParams = new LinearLayout.LayoutParams(0, dp(44), 1);
        stopParams.leftMargin = dp(8);
        playRow.addView(stop, stopParams);
        content.addView(playRow, spaceTop(8));

        pathList = label("", 11, MUTED, false);
        pathList.setPadding(dp(12), dp(9), dp(12), dp(9));
        pathList.setBackground(background(CARD, 12, CARD));
        content.addView(pathList, spaceTop(9));
        updatePointList();
    }

    private void jogJoint(int joint, double delta, SeekBar seek, TextView value) {
        jogJointDirect(joint, delta);
        double angle = renderer.getJoints()[joint];
        seek.setProgress((int) Math.round((angle + 180) * 10));
        value.setText(formatAngle(angle));
    }

    private void jogJointDirect(int joint, double delta) {
        double[] joints = renderer.getJoints();
        renderer.setJoint(joint, joints[joint] + delta);
    }

    private void jogLinear(int axis, double amount) {
        double[] delta = RobotKinematics.transformedJog(renderer.getJoints(), axis, amount,
                coordinateFrame);
        if (!renderer.jogCartesian(delta)) {
            Toast.makeText(this, "目标点超出机械臂工作空间", Toast.LENGTH_SHORT).show();
        }
    }

    private void addTeachPoint() {
        if (taughtPoints.size() >= 50) {
            Toast.makeText(this, "最多可记录 50 个示教点", Toast.LENGTH_SHORT).show();
            return;
        }
        taughtPoints.add(new Pose(renderer.getJoints(), renderer.getTcp()));
        updatePointList();
        Toast.makeText(this, "已记录 P" + taughtPoints.size(), Toast.LENGTH_SHORT).show();
    }

    private void clearTeachPoints() {
        stopPlayback();
        taughtPoints.clear();
        updatePointList();
    }

    private void startPlayback() {
        if (taughtPoints.size() < 2) {
            Toast.makeText(this, "请先记录至少两个示教点", Toast.LENGTH_SHORT).show();
            return;
        }
        if (pathType == 1 && taughtPoints.size() < 3) {
            Toast.makeText(this, "圆弧轨迹需要至少三个示教点", Toast.LENGTH_SHORT).show();
            return;
        }
        playbackPoints = new ArrayList<>(taughtPoints);
        renderer.setJoints(playbackPoints.get(0).joints);
        playStarted = System.currentTimeMillis();
        playing = true;
        handler.removeCallbacks(playbackTick);
        handler.post(playbackTick);
    }

    private void stopPlayback() {
        playing = false;
        handler.removeCallbacks(playbackTick);
    }

    private void updatePointList() {
        if (pointCount != null) pointCount.setText(taughtPoints.size() + " 个");
        if (pathList == null) return;
        if (taughtPoints.isEmpty()) {
            pathList.setText("暂无示教点\n调整机器人姿态后，点击“记录当前点”");
            return;
        }
        StringBuilder text = new StringBuilder();
        for (int i = 0; i < taughtPoints.size(); i++) {
            double[] p = taughtPoints.get(i).position;
            text.append(String.format(Locale.US, "P%-2d  X %+.3f  Y %+.3f  Z %+.3f m",
                    i + 1, p[0], p[1], p[2]));
            if (i < taughtPoints.size() - 1) text.append('\n');
        }
        pathList.setText(text);
    }

    private void refreshReadouts() {
        double[] position = renderer.getTcp();
        double[] joints = renderer.getJoints();
        tcpReadout.setText(String.format(Locale.US, "TCP  X %+.3f\n        Y %+.3f  Z %+.3f m",
                position[0], position[1], position[2]));
        jointReadout.setText(String.format(Locale.US,
                "J1 %+.0f°  J2 %+.0f°  J3 %+.0f°\nJ4 %+.0f°  J5 %+.0f°  J6 %+.0f°",
                joints[0], joints[1], joints[2], joints[3], joints[4], joints[5]));
    }

    private void sectionTitle(String title, String detail) {
        LinearLayout heading = new LinearLayout(this);
        heading.setGravity(Gravity.CENTER_VERTICAL);
        TextView main = label(title, 14, TEXT, true);
        heading.addView(main, new LinearLayout.LayoutParams(-2, dp(30)));
        TextView sub = label("  " + detail, 10, MUTED, false);
        heading.addView(sub, new LinearLayout.LayoutParams(0, dp(30), 1));
        content.addView(heading, spaceTop(5));
    }

    private LinearLayout jogRow(String axis, String minusText, String plusText,
                                Runnable minusAction, Runnable plusAction) {
        LinearLayout row = new LinearLayout(this);
        row.setGravity(Gravity.CENTER_VERTICAL);
        row.setPadding(dp(12), dp(5), dp(8), dp(5));
        row.setBackground(background(CARD, 12, CARD));
        TextView label = label(axis, 14, TEAL, true);
        label.setGravity(Gravity.CENTER_VERTICAL);
        row.addView(label, new LinearLayout.LayoutParams(0, dp(42), 1));
        Button minus = button(minusText, CARD_ALT, TEXT, true);
        Button plus = button(plusText, CARD_ALT, TEXT, true);
        row.addView(minus, new LinearLayout.LayoutParams(dp(66), dp(36)));
        LinearLayout.LayoutParams plusParams = new LinearLayout.LayoutParams(dp(66), dp(36));
        plusParams.leftMargin = dp(7);
        row.addView(plus, plusParams);
        minus.setOnClickListener(v -> minusAction.run());
        plus.setOnClickListener(v -> plusAction.run());
        return row;
    }

    private LinearLayout cardColumn() {
        LinearLayout card = new LinearLayout(this);
        card.setOrientation(LinearLayout.VERTICAL);
        card.setPadding(dp(12), dp(7), dp(12), dp(3));
        card.setBackground(background(CARD, 12, CARD));
        return card;
    }

    private Button smallButton(String text) {
        return button(text, CARD_ALT, TEXT, true);
    }

    private Button button(String text, int color, int textColor, boolean allCapsOff) {
        Button button = new Button(this);
        button.setText(text);
        button.setTextColor(textColor);
        button.setTextSize(11);
        button.setTypeface(Typeface.DEFAULT, Typeface.BOLD);
        button.setAllCaps(!allCapsOff);
        button.setMinHeight(0);
        button.setMinimumHeight(0);
        button.setPadding(dp(6), 0, dp(6), 0);
        button.setBackground(background(color, 11, color));
        button.setStateListAnimator(null);
        return button;
    }

    private TextView label(String text, int size, int color, boolean bold) {
        TextView view = new TextView(this);
        view.setText(text);
        view.setTextSize(size);
        view.setTextColor(color);
        if (bold) view.setTypeface(Typeface.DEFAULT, Typeface.BOLD);
        return view;
    }

    private GradientDrawable background(int fill, int radiusDp, int stroke) {
        GradientDrawable drawable = new GradientDrawable();
        drawable.setColor(fill);
        drawable.setCornerRadius(dp(radiusDp));
        if (stroke != fill) drawable.setStroke(dp(1), stroke);
        return drawable;
    }

    private LinearLayout.LayoutParams spaceTop(int margin) {
        return spaceTop(margin, -2);
    }

    private LinearLayout.LayoutParams spaceTop(int margin, int height) {
        LinearLayout.LayoutParams params = new LinearLayout.LayoutParams(-1,
                height == -2 ? -2 : dp(height));
        params.topMargin = dp(margin);
        return params;
    }

    private int dp(float value) {
        return Math.round(value * getResources().getDisplayMetrics().density);
    }

    private static String formatAngle(double value) {
        return String.format(Locale.US, "%+.1f°", value);
    }

    private static double[] pathPosition(List<Pose> points, int segment, double t, int type) {
        double[] a = points.get(segment).position;
        double[] b = points.get(segment + 1).position;
        double[] result = new double[3];
        if (type == 1 && points.size() >= 3 && segment < 2) {
            double arcT = (segment + t) / 2.0;
            double[] arc = circularArc(points.get(0).position, points.get(1).position,
                    points.get(2).position, arcT);
            if (arc != null) return arc;
            double[] start = points.get(0).position;
            double[] control = points.get(1).position;
            double[] end = points.get(2).position;
            double u = 1 - arcT;
            for (int axis = 0; axis < 3; axis++) {
                result[axis] = u * u * start[axis] + 2 * u * arcT * control[axis]
                        + arcT * arcT * end[axis];
            }
            return result;
        }
        for (int axis = 0; axis < 3; axis++) {
            if (type == 2) {
                double[] p0 = points.get(Math.max(0, segment - 1)).position;
                double[] p3 = points.get(Math.min(points.size() - 1, segment + 2)).position;
                double t2 = t * t, t3 = t2 * t;
                result[axis] = 0.5 * ((2 * a[axis]) + (-p0[axis] + b[axis]) * t
                        + (2 * p0[axis] - 5 * a[axis] + 4 * b[axis] - p3[axis]) * t2
                        + (-p0[axis] + 3 * a[axis] - 3 * b[axis] + p3[axis]) * t3);
            } else {
                result[axis] = mix(a[axis], b[axis], t);
            }
        }
        return result;
    }

    private static double[] circularArc(double[] a, double[] b, double[] c, double t) {
        double[] u = subtract(b, a), v = subtract(c, a);
        double[] normal = cross(u, v);
        double normalLengthSquared = dot(normal, normal);
        if (normalLengthSquared < 1.0e-12) return null;
        double uLengthSquared = dot(u, u), vLengthSquared = dot(v, v);
        double[] centerOffset = add(
                scale(cross(v, normal), uLengthSquared),
                scale(cross(normal, u), vLengthSquared));
        double[] center = add(a, scale(centerOffset, 1.0 / (2 * normalLengthSquared)));
        double[] radial = subtract(a, center);
        double radius = Math.sqrt(dot(radial, radial));
        if (radius < 1.0e-8) return null;
        double[] unitU = scale(radial, 1 / radius);
        double[] unitNormal = scale(normal, 1 / Math.sqrt(normalLengthSquared));
        double[] unitV = cross(unitNormal, unitU);
        double[] middle = subtract(b, center), end = subtract(c, center);
        double middleAngle = positiveAngle(Math.atan2(dot(middle, unitV), dot(middle, unitU)));
        double endAngle = positiveAngle(Math.atan2(dot(end, unitV), dot(end, unitU)));
        double sweep = middleAngle <= endAngle ? endAngle : endAngle - Math.PI * 2;
        double angle = sweep * t;
        return add(center, scale(add(scale(unitU, Math.cos(angle)),
                scale(unitV, Math.sin(angle))), radius));
    }

    private static double positiveAngle(double angle) {
        return angle < 0 ? angle + Math.PI * 2 : angle;
    }

    private static double[] subtract(double[] a, double[] b) {
        return new double[] {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
    }

    private static double[] add(double[] a, double[] b) {
        return new double[] {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
    }

    private static double[] scale(double[] vector, double amount) {
        return new double[] {vector[0] * amount, vector[1] * amount, vector[2] * amount};
    }

    private static double dot(double[] a, double[] b) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    }

    private static double[] cross(double[] a, double[] b) {
        return new double[] {a[1] * b[2] - a[2] * b[1],
                a[2] * b[0] - a[0] * b[2],
                a[0] * b[1] - a[1] * b[0]};
    }

    private static double mix(double a, double b, double t) {
        return a + (b - a) * t;
    }

    private static final class Pose {
        final double[] joints;
        final double[] position;
        Pose(double[] joints, double[] position) {
            this.joints = RobotKinematics.copy(joints);
            this.position = RobotKinematics.copy(position);
        }
    }

    private static final class RobotView extends GLSurfaceView {
        private final RobotRenderer renderer;
        private final ScaleGestureDetector scaleDetector;
        private float lastX, lastY;
        private boolean scaling;

        RobotView(Activity activity, RobotRenderer renderer) {
            super(activity);
            this.renderer = renderer;
            setEGLContextClientVersion(2);
            setRenderer(renderer);
            setRenderMode(GLSurfaceView.RENDERMODE_CONTINUOUSLY);
            scaleDetector = new ScaleGestureDetector(activity,
                    new ScaleGestureDetector.SimpleOnScaleGestureListener() {
                        @Override public boolean onScale(ScaleGestureDetector detector) {
                            RobotView.this.renderer.zoom(detector.getScaleFactor());
                            return true;
                        }
                        @Override public boolean onScaleBegin(ScaleGestureDetector detector) {
                            scaling = true;
                            return true;
                        }
                        @Override public void onScaleEnd(ScaleGestureDetector detector) {
                            scaling = false;
                        }
                    });
        }

        @Override public boolean onTouchEvent(MotionEvent event) {
            scaleDetector.onTouchEvent(event);
            int action = event.getActionMasked();
            if (action == MotionEvent.ACTION_DOWN) {
                lastX = event.getX();
                lastY = event.getY();
                scaling = false;
                return true;
            }
            if (action == MotionEvent.ACTION_POINTER_DOWN) {
                scaling = true;
                return true;
            }
            if (action == MotionEvent.ACTION_MOVE && event.getPointerCount() == 1 && !scaling) {
                float x = event.getX(), y = event.getY();
                renderer.orbit(x - lastX, y - lastY);
                lastX = x;
                lastY = y;
                return true;
            }
            if (action == MotionEvent.ACTION_UP || action == MotionEvent.ACTION_CANCEL) {
                scaling = false;
                performClick();
            }
            return true;
        }

        @Override public boolean performClick() {
            super.performClick();
            return true;
        }
    }
}
