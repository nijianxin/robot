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
import android.widget.CheckBox;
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
    private final List<RobotTrajectory.Waypoint> taughtPoints = new ArrayList<>();
    private final List<RobotTrajectory.Motion> segmentMotions = new ArrayList<>();
    private RobotView robotView;
    private RobotRenderer renderer;
    private LinearLayout content;
    private LinearLayout tabRow;
    private TextView tcpReadout;
    private TextView jointReadout;
    private TextView pointCount;
    private Button[] tabButtons;
    private int coordinateFrame;
    private double linearStep = 0.01;
    private int angularStep = 5;
    private boolean playing;
    private long playStarted;
    private List<RobotTrajectory.Waypoint> playbackPoints;
    private List<RobotTrajectory.Block> playbackBlocks;
    private long playbackDuration;
    private boolean loopPlayback;
    private final Runnable playbackTick = new Runnable() {
        @Override public void run() {
            if (!playing || playbackPoints == null || playbackBlocks == null
                    || playbackBlocks.isEmpty()) return;
            long elapsed = System.currentTimeMillis() - playStarted;
            if (elapsed >= playbackDuration && !loopPlayback) {
                RobotTrajectory.Waypoint last = playbackPoints.get(playbackPoints.size() - 1);
                if (!renderer.setJoints(last.joints)) {
                    Toast.makeText(MainActivity.this, "终点姿态触发限位或碰撞",
                            Toast.LENGTH_SHORT).show();
                }
                stopPlayback();
                return;
            }
            if (loopPlayback) elapsed %= playbackDuration;
            long blockStart = 0;
            RobotTrajectory.Block selected = playbackBlocks.get(playbackBlocks.size() - 1);
            for (RobotTrajectory.Block block : playbackBlocks) {
                if (elapsed < blockStart + block.durationMillis()) {
                    selected = block;
                    break;
                }
                blockStart += block.durationMillis();
            }
            double t = Math.max(0, Math.min(1,
                    (elapsed - blockStart) / (double) selected.durationMillis()));
            if (selected.motion == RobotTrajectory.Motion.JOINT) {
                if (!renderer.setJoints(RobotTrajectory.sampleJoints(playbackPoints, selected, t))) {
                    stopPlayback();
                    Toast.makeText(MainActivity.this, "关节轨迹触发限位或碰撞，已停止",
                            Toast.LENGTH_SHORT).show();
                    return;
                }
            } else {
                if (!renderer.moveTo(RobotTrajectory.samplePosition(playbackPoints, selected, t),
                        RobotTrajectory.sampleRotation(playbackPoints, selected, t))) {
                    stopPlayback();
                    Toast.makeText(MainActivity.this, "轨迹点不可达或触发碰撞，已停止播放",
                            Toast.LENGTH_SHORT).show();
                    return;
                }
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
        readouts.addView(tcpReadout, new LinearLayout.LayoutParams(0, dp(54), 1.1f));
        readouts.addView(jointReadout, new LinearLayout.LayoutParams(0, dp(54), 1));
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
                "J4  腕部左右摆", "J5  腕部俯仰", "J6  法兰旋转"};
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
            seek.setMax(1000);
            seek.setProgress(jointProgress(axis, joints[i]));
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
                    double[] limit = RobotKinematics.LIMITS[axis];
                    double valueDegrees = limit[0] + (limit[1] - limit[0]) * progress / bar.getMax();
                    if (!renderer.setJoint(axis, valueDegrees)) {
                        bar.setProgress(jointProgress(axis, renderer.getJoints()[axis]));
                        Toast.makeText(MainActivity.this, "该姿态会触发碰撞，已阻止",
                                Toast.LENGTH_SHORT).show();
                        return;
                    }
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
            if (renderer.setJoints(RobotKinematics.copy(RobotKinematics.HOME))) {
                showTab(0);
            } else {
                Toast.makeText(MainActivity.this, "HOME 姿态不可达或触发碰撞",
                        Toast.LENGTH_SHORT).show();
            }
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

        sectionTitle("姿态微调", "绕腕部左右摆 / 俯仰 / 法兰旋转");
        String[] rotations = {"腕部左右摆 J4", "腕部俯仰 J5", "法兰旋转 J6"};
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
        pointCount = label(taughtPoints.size() + " 个  ·  最多 50 点", 11, TEAL, true);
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

        CheckBox loop = new CheckBox(this);
        loop.setText("自动循环播放");
        loop.setTextColor(TEXT);
        loop.setTextSize(12);
        loop.setButtonTintList(android.content.res.ColorStateList.valueOf(TEAL));
        loop.setChecked(loopPlayback);
        loop.setOnCheckedChangeListener((button, checked) -> loopPlayback = checked);
        content.addView(loop, spaceTop(5, 42));

        for (int index = 0; index < taughtPoints.size(); index++) {
            addWaypointCard(index);
            if (index < taughtPoints.size() - 1) addSegmentEditor(index);
        }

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
    }

    private void addWaypointCard(int index) {
        RobotTrajectory.Waypoint waypoint = taughtPoints.get(index);
        LinearLayout card = cardColumn();
        LinearLayout heading = new LinearLayout(this);
        heading.setGravity(Gravity.CENTER_VERTICAL);
        heading.addView(label(String.format(Locale.US, "P%d", index + 1), 14, TEAL, true),
                new LinearLayout.LayoutParams(dp(42), dp(28)));
        Button copy = button("复制为新点", CARD_ALT, TEXT, true);
        heading.addView(copy, new LinearLayout.LayoutParams(-2, dp(30)));
        copy.setOnClickListener(v -> copyTeachPoint(index));
        card.addView(heading);
        TextView coordinates = label(String.format(Locale.US,
                "TCP  X %+.3f  Y %+.3f  Z %+.3f m",
                waypoint.position[0], waypoint.position[1], waypoint.position[2]), 11, TEXT, false);
        card.addView(coordinates);
        TextView axes = label(String.format(Locale.US,
                "J1 %+.1f°  J2 %+.1f°  J3 %+.1f°  J4 %+.1f°  J5 %+.1f°  J6 %+.1f°",
                waypoint.joints[0], waypoint.joints[1], waypoint.joints[2],
                waypoint.joints[3], waypoint.joints[4], waypoint.joints[5]), 9, MUTED, false);
        axes.setPadding(0, dp(3), 0, dp(4));
        card.addView(axes);
        content.addView(card, spaceTop(7));
    }

    private void addSegmentEditor(int index) {
        LinearLayout segment = new LinearLayout(this);
        segment.setOrientation(LinearLayout.VERTICAL);
        segment.setPadding(dp(10), dp(7), dp(10), dp(7));
        segment.setBackground(background(CARD_ALT, 10, CARD_ALT));

        TextView description = label(segmentDescription(index), 11, TEXT, true);
        segment.addView(description);
        Spinner motionSpinner = new Spinner(this);
        String[] names = new String[RobotTrajectory.Motion.values().length];
        for (int i = 0; i < names.length; i++) {
            names[i] = RobotTrajectory.Motion.values()[i].label;
        }
        ArrayAdapter<String> adapter = new ArrayAdapter<>(this,
                android.R.layout.simple_spinner_dropdown_item, names);
        motionSpinner.setAdapter(adapter);
        motionSpinner.setBackground(background(CARD, 9, CARD));
        RobotTrajectory.Motion current = segmentMotions.get(index);
        motionSpinner.setSelection(current.ordinal());
        boolean viaPoint = index > 0
                && segmentMotions.get(index - 1) == RobotTrajectory.Motion.ARC;
        motionSpinner.setEnabled(!viaPoint);
        if (viaPoint) description.setText(String.format(Locale.US, "P%d  ·  上一圆弧经由点 → P%d",
                index + 1, index + 2));
        motionSpinner.setOnItemSelectedListener(new android.widget.AdapterView.OnItemSelectedListener() {
            private boolean initialized;

            @Override public void onItemSelected(android.widget.AdapterView<?> parent,
                                                 View view, int position, long id) {
                if (!initialized) {
                    initialized = true;
                    return;
                }
                RobotTrajectory.Motion selected = RobotTrajectory.Motion.values()[position];
                if (selected == RobotTrajectory.Motion.ARC && index + 2 >= taughtPoints.size()) {
                    Toast.makeText(MainActivity.this, "圆弧需要起点、经由点和终点三个点",
                            Toast.LENGTH_SHORT).show();
                    motionSpinner.setSelection(segmentMotions.get(index).ordinal());
                    return;
                }
                segmentMotions.set(index, selected);
                if (selected == RobotTrajectory.Motion.ARC && index + 1 < segmentMotions.size()) {
                    segmentMotions.set(index + 1, RobotTrajectory.Motion.LINEAR);
                }
                showTab(2);
            }

            @Override public void onNothingSelected(android.widget.AdapterView<?> parent) { }
        });
        LinearLayout.LayoutParams spinnerParams = new LinearLayout.LayoutParams(-1, dp(42));
        spinnerParams.topMargin = dp(3);
        segment.addView(motionSpinner, spinnerParams);
        content.addView(segment, spaceTop(4));
    }

    private String segmentDescription(int index) {
        RobotTrajectory.Motion motion = segmentMotions.get(index);
        if (motion == RobotTrajectory.Motion.ARC && index + 2 < taughtPoints.size()) {
            return String.format(Locale.US, "P%d → P%d  ·  圆弧经由 P%d",
                    index + 1, index + 3, index + 2);
        }
        return String.format(Locale.US, "P%d → P%d", index + 1, index + 2);
    }

    private void jogJoint(int joint, double delta, SeekBar seek, TextView value) {
        jogJointDirect(joint, delta);
        double angle = renderer.getJoints()[joint];
        seek.setProgress(jointProgress(joint, angle));
        value.setText(formatAngle(angle));
    }

    private boolean jogJointDirect(int joint, double delta) {
        double[] joints = renderer.getJoints();
        boolean moved = renderer.setJoint(joint, joints[joint] + delta);
        if (!moved) {
            Toast.makeText(this, "该姿态会触发碰撞，已阻止", Toast.LENGTH_SHORT).show();
        }
        return moved;
    }

    private void jogLinear(int axis, double amount) {
        double[] delta = RobotKinematics.transformedJog(renderer.getJoints(), axis, amount,
                coordinateFrame);
        if (!renderer.jogCartesian(delta)) {
            Toast.makeText(this, "目标点不可达、超出限位或触发碰撞", Toast.LENGTH_SHORT).show();
        }
    }

    private void addTeachPoint() {
        if (taughtPoints.size() >= 50) {
            Toast.makeText(this, "最多可记录 50 个示教点", Toast.LENGTH_SHORT).show();
            return;
        }
        stopPlayback();
        taughtPoints.add(new RobotTrajectory.Waypoint(renderer.getJoints(), renderer.getTcp()));
        ensureSegmentMotions();
        showTab(2);
        Toast.makeText(this, "已记录 P" + taughtPoints.size(), Toast.LENGTH_SHORT).show();
    }

    private void copyTeachPoint(int index) {
        if (taughtPoints.size() >= 50) {
            Toast.makeText(this, "最多可记录 50 个示教点", Toast.LENGTH_SHORT).show();
            return;
        }
        stopPlayback();
        RobotTrajectory.Waypoint source = taughtPoints.get(index);
        taughtPoints.add(new RobotTrajectory.Waypoint(source.joints, source.position));
        ensureSegmentMotions();
        showTab(2);
        Toast.makeText(this, "已复制为 P" + taughtPoints.size(), Toast.LENGTH_SHORT).show();
    }

    private void ensureSegmentMotions() {
        while (segmentMotions.size() < Math.max(0, taughtPoints.size() - 1)) {
            segmentMotions.add(RobotTrajectory.Motion.LINEAR);
        }
    }

    private void clearTeachPoints() {
        stopPlayback();
        taughtPoints.clear();
        segmentMotions.clear();
        showTab(2);
    }

    private void startPlayback() {
        if (taughtPoints.size() < 2) {
            Toast.makeText(this, "请先记录至少两个示教点", Toast.LENGTH_SHORT).show();
            return;
        }
        try {
            playbackBlocks = RobotTrajectory.build(taughtPoints, segmentMotions);
            if (loopPlayback) {
                playbackBlocks = new ArrayList<>(playbackBlocks);
                playbackBlocks.add(new RobotTrajectory.Block(taughtPoints.size() - 1, -1,
                        0, RobotTrajectory.Motion.LINEAR));
            }
        } catch (IllegalArgumentException error) {
            Toast.makeText(this, error.getMessage(), Toast.LENGTH_LONG).show();
            return;
        }
        playbackPoints = new ArrayList<>(taughtPoints);
        playbackDuration = playbackBlocks.stream()
                .mapToLong(RobotTrajectory.Block::durationMillis).sum();
        if (!renderer.setJoints(playbackPoints.get(0).joints)) {
            Toast.makeText(this, "起点姿态已触发限位或碰撞", Toast.LENGTH_SHORT).show();
            return;
        }
        playStarted = System.currentTimeMillis();
        playing = true;
        handler.removeCallbacks(playbackTick);
        handler.post(playbackTick);
    }

    private void stopPlayback() {
        playing = false;
        handler.removeCallbacks(playbackTick);
    }

    private void refreshReadouts() {
        RobotKinematics.Pose pose = renderer.getPose();
        double[] position = pose.position;
        double[] joints = renderer.getJoints();
        double[][] rotation = pose.rotation;
        double pitch = Math.asin(Math.max(-1, Math.min(1, -rotation[2][0])));
        double roll, yaw;
        if (Math.abs(Math.cos(pitch)) > 1.0e-6) {
            roll = Math.atan2(rotation[2][1], rotation[2][2]);
            yaw = Math.atan2(rotation[1][0], rotation[0][0]);
        } else {
            roll = 0;
            yaw = Math.atan2(-rotation[0][1], rotation[1][1]);
        }
        tcpReadout.setText(String.format(Locale.US,
                "TCP  X %+.3f  Y %+.3f  Z %+.3f m\n姿态 Rz %+.0f°  Ry %+.0f°  Rx %+.0f°",
                position[0], position[1], position[2], Math.toDegrees(yaw),
                Math.toDegrees(pitch), Math.toDegrees(roll)));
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

    private int jointProgress(int joint, double value) {
        double[] limit = RobotKinematics.LIMITS[joint];
        return (int) Math.round(1000 * (value - limit[0]) / (limit[1] - limit[0]));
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
