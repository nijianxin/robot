package com.nijianxin.robot;

import android.opengl.GLES20;
import android.opengl.GLSurfaceView;
import android.opengl.Matrix;
import android.view.MotionEvent;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.FloatBuffer;
import java.util.ArrayList;
import java.util.List;

import javax.microedition.khronos.egl.EGLConfig;
import javax.microedition.khronos.opengles.GL10;

final class RobotRenderer implements GLSurfaceView.Renderer {
    private static final String VERTEX_SHADER =
            "uniform mat4 uMvp; uniform mat4 uModel; uniform mat3 uNormal; " +
            "attribute vec3 aPosition; attribute vec3 aNormal; varying vec3 vNormal; " +
            "varying vec3 vWorld; void main(){ vec4 world=uModel*vec4(aPosition,1.0);" +
            "vWorld=world.xyz; vNormal=normalize(uNormal*aNormal);" +
            "gl_Position=uMvp*vec4(aPosition,1.0); }";
    private static final String FRAGMENT_SHADER =
            "precision mediump float; uniform vec4 uColor; varying vec3 vNormal;" +
            "varying vec3 vWorld; void main(){ vec3 n=normalize(vNormal);" +
            "vec3 l=normalize(vec3(-0.45,0.82,0.58));" +
            "vec3 v=normalize(vec3(1.0,1.5,2.5)-vWorld);" +
            "float d=max(dot(n,l),0.0); float s=pow(max(dot(reflect(-l,n),v),0.0),28.0);" +
            "float rim=pow(1.0-max(dot(n,v),0.0),3.0);" +
            "vec3 rgb=uColor.rgb*(0.32+0.68*d)+vec3(0.22)*s+uColor.rgb*0.10*rim;" +
            "gl_FragColor=vec4(rgb,uColor.a); }";

    private final double[] joints = RobotKinematics.copy(RobotKinematics.HOME);
    private final float[] view = new float[16];
    private final float[] projection = new float[16];
    private final float[] vp = new float[16];
    private volatile int program;
    private volatile float orbitX = 26, orbitY = -35, distance = 2.05f;
    private int mvpLocation, modelLocation, normalLocation, colorLocation;
    private int positionLocation, vertexNormalLocation;
    private Mesh cylinder, sphere, ground, grid;

    @Override public void onSurfaceCreated(GL10 gl, EGLConfig config) {
        GLES20.glClearColor(0.035f, 0.055f, 0.085f, 1f);
        GLES20.glEnable(GLES20.GL_DEPTH_TEST);
        GLES20.glEnable(GLES20.GL_CULL_FACE);
        GLES20.glCullFace(GLES20.GL_BACK);
        program = linkProgram(VERTEX_SHADER, FRAGMENT_SHADER);
        GLES20.glUseProgram(program);
        mvpLocation = GLES20.glGetUniformLocation(program, "uMvp");
        modelLocation = GLES20.glGetUniformLocation(program, "uModel");
        normalLocation = GLES20.glGetUniformLocation(program, "uNormal");
        colorLocation = GLES20.glGetUniformLocation(program, "uColor");
        positionLocation = GLES20.glGetAttribLocation(program, "aPosition");
        vertexNormalLocation = GLES20.glGetAttribLocation(program, "aNormal");
        cylinder = makeCylinder(32);
        sphere = makeSphere(24, 16);
        ground = makeGround();
        grid = makeGrid();
    }

    @Override public void onSurfaceChanged(GL10 gl, int width, int height) {
        GLES20.glViewport(0, 0, width, height);
        Matrix.perspectiveM(projection, 0, 38f, (float) width / Math.max(height, 1), 0.08f, 20f);
    }

    @Override public void onDrawFrame(GL10 gl) {
        GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT | GLES20.GL_DEPTH_BUFFER_BIT);
        double yaw = Math.toRadians(orbitY);
        double pitch = Math.toRadians(orbitX);
        float cx = (float) (distance * Math.cos(pitch) * Math.sin(yaw));
        float cy = (float) (distance * Math.sin(pitch));
        float cz = (float) (distance * Math.cos(pitch) * Math.cos(yaw));
        Matrix.setLookAtM(view, 0, cx, cy + 0.48f, cz, 0, 0.55f, 0, 0, 1, 0);
        Matrix.multiplyMM(vp, 0, projection, 0, view, 0);
        GLES20.glUseProgram(program);

        drawGround();
        drawShadow();
        drawAxes(new float[] {0, 0.015f, 0}, 0, 0, 0);
        drawRobot();
    }

    synchronized void setJoint(int axis, double value) {
        joints[axis] = Math.max(RobotKinematics.LIMITS[axis][0],
                Math.min(RobotKinematics.LIMITS[axis][1], value));
    }

    synchronized double[] getJoints() {
        return RobotKinematics.copy(joints);
    }

    synchronized boolean jogCartesian(double[] delta) {
        double[] before = RobotKinematics.copy(joints);
        double[] target = RobotKinematics.position(joints);
        for (int axis = 0; axis < 3; axis++) target[axis] += delta[axis];
        boolean reached = RobotKinematics.moveTo(joints, target);
        if (!reached) System.arraycopy(before, 0, joints, 0, joints.length);
        return reached;
    }

    synchronized boolean moveTo(double[] target) {
        double[] before = RobotKinematics.copy(joints);
        boolean reached = RobotKinematics.moveTo(joints, target);
        if (!reached) System.arraycopy(before, 0, joints, 0, joints.length);
        return reached;
    }

    synchronized void setJoints(double[] values) {
        System.arraycopy(values, 0, joints, 0, Math.min(values.length, joints.length));
    }

    synchronized double[] getTcp() {
        return RobotKinematics.position(joints);
    }

    void orbit(float dx, float dy) {
        orbitY -= dx * 0.48f;
        orbitX = Math.max(8f, Math.min(78f, orbitX + dy * 0.42f));
    }

    void zoom(float factor) {
        distance = Math.max(1.15f, Math.min(4.0f, distance / factor));
    }

    private void drawRobot() {
        double[] q = getJoints();
        double yaw = Math.toRadians(q[0]);
        double a1 = Math.toRadians(q[1]);
        double a2 = a1 + Math.toRadians(q[2]);
        double a3 = a2 + Math.toRadians(q[4]);
        float[] base = {0, 0.34f, 0};
        float[] p1 = point(yaw, 0.34, RobotKinematics.LINKS[0], a1);
        float[] p2 = point(yaw, 0.34, RobotKinematics.LINKS[0],
                RobotKinematics.LINKS[1], a1, a2);
        float[] p3 = point(yaw, 0.34, RobotKinematics.LINKS[0],
                RobotKinematics.LINKS[1], RobotKinematics.LINKS[2], a1, a2, a3);

        drawCylinder(new float[] {0, 0.14f, 0}, new float[] {0, 0.34f, 0}, 0.17f,
                color(0.16f, 0.22f, 0.30f));
        drawCylinder(new float[] {0, 0.32f, 0}, new float[] {0, 0.365f, 0}, 0.184f,
                color(0.75f, 0.80f, 0.84f));
        drawCylinder(new float[] {0, 0.36f, 0}, new float[] {0, 0.48f, 0}, 0.105f,
                color(0.12f, 0.18f, 0.25f));
        drawSphere(new float[] {0, 0.43f, 0}, 0.055f, color(0.95f, 0.36f, 0.12f));
        drawJoint(base, 0.102f, (float) q[0], color(0.80f, 0.84f, 0.86f));

        drawLink(base, p1, 0.070f, color(0.90f, 0.92f, 0.93f));
        drawJoint(p1, 0.084f, (float) q[1], color(0.96f, 0.40f, 0.14f));
        drawLink(p1, p2, 0.056f, color(0.80f, 0.84f, 0.88f));
        drawJoint(p2, 0.071f, (float) q[2], color(0.94f, 0.38f, 0.12f));
        drawLink(p2, p3, 0.035f, color(0.70f, 0.76f, 0.81f));

        drawCylinder(p2, offset(p2, p3, -0.045f), 0.052f, color(0.94f, 0.39f, 0.13f));
        drawJoint(p3, 0.053f, (float) q[3], color(0.78f, 0.82f, 0.86f));
        float[] tool = offset(p3, p2, (float) -RobotKinematics.TOOL_LENGTH);
        drawCylinder(p3, tool, 0.026f, color(0.18f, 0.24f, 0.30f));
        drawSphere(tool, 0.031f, color(0.98f, 0.44f, 0.13f));
        double wristRoll = Math.toRadians(q[3] + q[5]);
        drawGripper(tool, yaw, a3, wristRoll);
        drawAxes(tool, yaw, a3, wristRoll);
    }

    private void drawJoint(float[] center, float radius, float rotation, float[] tint) {
        drawSphere(center, radius, tint);
        float[] top = {center[0], center[1] + radius * 0.78f, center[2]};
        drawCylinder(center, top, radius * 0.38f, color(0.12f, 0.17f, 0.21f));
        float[] axle = {
                center[0] + (float) (Math.cos(rotation) * radius * 0.92),
                center[1],
                center[2] - (float) (Math.sin(rotation) * radius * 0.92)
        };
        drawSphere(axle, radius * 0.24f, color(0.94f, 0.45f, 0.17f));
    }

    private void drawGripper(float[] at, double yaw, double pitch, double roll) {
        float[] forward = toolForward(yaw, pitch);
        float[] up = toolUp(yaw, pitch);
        float[] side = toolSide(yaw);
        double cos = Math.cos(roll), sin = Math.sin(roll);
        float[] rolledSide = combine(side, cos, up, sin);
        drawCylinder(at, offsetAlong(at, forward, 0.055f), 0.026f,
                color(0.83f, 0.86f, 0.88f));
        for (int sideDirection : new int[] {-1, 1}) {
            float[] offset = {rolledSide[0] * sideDirection * 0.035f,
                    rolledSide[1] * sideDirection * 0.035f,
                    rolledSide[2] * sideDirection * 0.035f};
            float[] fingerBase = {
                    at[0] + offset[0] + forward[0] * 0.035f,
                    at[1] + offset[1] + forward[1] * 0.035f,
                    at[2] + offset[2] + forward[2] * 0.035f
            };
            float[] finger = {
                    at[0] + offset[0] + forward[0] * 0.125f,
                    at[1] + offset[1] + forward[1] * 0.125f,
                    at[2] + offset[2] + forward[2] * 0.125f
            };
            drawCylinder(fingerBase, finger, 0.012f,
                    color(0.91f, 0.93f, 0.94f));
            drawSphere(finger, 0.015f, color(0.23f, 0.31f, 0.37f));
        }
    }

    private void drawAxes(float[] origin, double yaw, double pitch, double roll) {
        float length = 0.16f;
        double cosRoll = Math.cos(roll), sinRoll = Math.sin(roll);
        float[] xAxis = toolForward(yaw, pitch);
        float[] yAxis = toolUp(yaw, pitch);
        float[] zAxis = toolSide(yaw);
        float[] rolledY = combine(yAxis, cosRoll, zAxis, sinRoll);
        float[] rolledZ = combine(yAxis, -sinRoll, zAxis, cosRoll);
        float[][] dirs = {
                xAxis, rolledY, rolledZ
        };
        float[][] colors = {color(0.96f, 0.22f, 0.20f), color(0.18f, 0.90f, 0.46f),
                color(0.20f, 0.56f, 1.0f)};
        for (int i = 0; i < dirs.length; i++) {
            float[] end = {origin[0] + dirs[i][0] * length,
                    origin[1] + dirs[i][1] * length,
                    origin[2] + dirs[i][2] * length};
            drawCylinder(origin, end, 0.0045f, colors[i]);
            drawSphere(end, 0.008f, colors[i]);
        }
    }

    private void drawGround() {
        drawMesh(ground, identity(), color(0.055f, 0.083f, 0.12f), GLES20.GL_TRIANGLES);
        drawMesh(grid, identity(), color(0.12f, 0.18f, 0.24f), GLES20.GL_LINES);
    }

    private static float[] toolForward(double yaw, double pitch) {
        return new float[] {(float) (Math.cos(yaw) * Math.cos(pitch)),
                (float) Math.sin(pitch), (float) (-Math.sin(yaw) * Math.cos(pitch))};
    }

    private static float[] toolUp(double yaw, double pitch) {
        return new float[] {(float) (-Math.cos(yaw) * Math.sin(pitch)),
                (float) Math.cos(pitch), (float) (Math.sin(yaw) * Math.sin(pitch))};
    }

    private static float[] toolSide(double yaw) {
        return new float[] {(float) Math.sin(yaw), 0, (float) Math.cos(yaw)};
    }

    private static float[] combine(float[] a, double aScale, float[] b, double bScale) {
        return new float[] {(float) (a[0] * aScale + b[0] * bScale),
                (float) (a[1] * aScale + b[1] * bScale),
                (float) (a[2] * aScale + b[2] * bScale)};
    }

    private static float[] offsetAlong(float[] origin, float[] direction, float distance) {
        return new float[] {origin[0] + direction[0] * distance,
                origin[1] + direction[1] * distance,
                origin[2] + direction[2] * distance};
    }

    private void drawShadow() {
        float[] model = identity();
        Matrix.translateM(model, 0, 0.02f, 0.006f, 0.02f);
        Matrix.scaleM(model, 0, 0.49f, 0.006f, 0.39f);
        GLES20.glEnable(GLES20.GL_BLEND);
        GLES20.glBlendFunc(GLES20.GL_SRC_ALPHA, GLES20.GL_ONE_MINUS_SRC_ALPHA);
        GLES20.glDepthMask(false);
        drawMesh(sphere, model, new float[] {0.008f, 0.014f, 0.022f, 0.52f},
                GLES20.GL_TRIANGLES);
        GLES20.glDepthMask(true);
        GLES20.glDisable(GLES20.GL_BLEND);
    }

    private void drawLink(float[] from, float[] to, float radius, float[] tint) {
        drawCylinder(from, to, radius, tint);
        drawSphere(from, radius * 1.11f, tint);
        drawSphere(to, radius * 1.11f, tint);
    }

    private void drawSphere(float[] center, float radius, float[] tint) {
        float[] model = identity();
        Matrix.translateM(model, 0, center[0], center[1], center[2]);
        Matrix.scaleM(model, 0, radius, radius, radius);
        drawMesh(sphere, model, tint, GLES20.GL_TRIANGLES);
    }

    private void drawCylinder(float[] from, float[] to, float radius, float[] tint) {
        float dx = to[0] - from[0], dy = to[1] - from[1], dz = to[2] - from[2];
        float length = (float) Math.sqrt(dx * dx + dy * dy + dz * dz);
        if (length < 0.0001f) return;
        float[] model = identity();
        Matrix.translateM(model, 0, (from[0] + to[0]) / 2f,
                (from[1] + to[1]) / 2f, (from[2] + to[2]) / 2f);
        float[] axis = {dz, 0, -dx};
        float dot = dy / length;
        float angle = (float) Math.toDegrees(Math.acos(Math.max(-1f, Math.min(1f, dot))));
        if (Math.abs(angle) > 0.01f) Matrix.rotateM(model, 0, angle, axis[0], axis[1], axis[2]);
        Matrix.scaleM(model, 0, radius, length, radius);
        drawMesh(cylinder, model, tint, GLES20.GL_TRIANGLES);
    }

    private void drawMesh(Mesh mesh, float[] model, float[] tint, int mode) {
        float[] modelView = new float[16], mvp = new float[16], inverse = new float[16];
        float[] normal = new float[9];
        Matrix.multiplyMM(modelView, 0, view, 0, model, 0);
        Matrix.multiplyMM(mvp, 0, projection, 0, modelView, 0);
        Matrix.invertM(inverse, 0, model, 0);
        Matrix.transposeM(inverse, 0, inverse, 0);
        for (int row = 0; row < 3; row++) {
            for (int column = 0; column < 3; column++) normal[column * 3 + row] = inverse[column * 4 + row];
        }
        GLES20.glUniformMatrix4fv(mvpLocation, 1, false, mvp, 0);
        GLES20.glUniformMatrix4fv(modelLocation, 1, false, model, 0);
        GLES20.glUniformMatrix3fv(normalLocation, 1, false, normal, 0);
        GLES20.glUniform4fv(colorLocation, 1, tint, 0);
        mesh.vertices.position(0);
        GLES20.glEnableVertexAttribArray(positionLocation);
        GLES20.glVertexAttribPointer(positionLocation, 3, GLES20.GL_FLOAT, false,
                6 * 4, mesh.vertices);
        mesh.vertices.position(3);
        GLES20.glEnableVertexAttribArray(vertexNormalLocation);
        GLES20.glVertexAttribPointer(vertexNormalLocation, 3, GLES20.GL_FLOAT, false,
                6 * 4, mesh.vertices);
        GLES20.glDrawArrays(mode, 0, mesh.count);
        GLES20.glDisableVertexAttribArray(positionLocation);
        GLES20.glDisableVertexAttribArray(vertexNormalLocation);
    }

    private static Mesh makeCylinder(int slices) {
        List<Float> data = new ArrayList<>();
        for (int i = 0; i < slices; i++) {
            double a = i * Math.PI * 2 / slices, b = (i + 1) * Math.PI * 2 / slices;
            float x1 = (float) Math.cos(a), z1 = (float) Math.sin(a);
            float x2 = (float) Math.cos(b), z2 = (float) Math.sin(b);
            vertex(data, x1, -0.5f, z1, x1, 0, z1);
            vertex(data, x2, 0.5f, z2, x2, 0, z2);
            vertex(data, x2, -0.5f, z2, x2, 0, z2);
            vertex(data, x1, -0.5f, z1, x1, 0, z1);
            vertex(data, x1, 0.5f, z1, x1, 0, z1);
            vertex(data, x2, 0.5f, z2, x2, 0, z2);
            vertex(data, 0, 0.5f, 0, 0, 1, 0);
            vertex(data, x2, 0.5f, z2, 0, 1, 0);
            vertex(data, x1, 0.5f, z1, 0, 1, 0);
            vertex(data, 0, -0.5f, 0, 0, -1, 0);
            vertex(data, x1, -0.5f, z1, 0, -1, 0);
            vertex(data, x2, -0.5f, z2, 0, -1, 0);
        }
        return mesh(data);
    }

    private static Mesh makeSphere(int slices, int stacks) {
        List<Float> data = new ArrayList<>();
        for (int stack = 0; stack < stacks; stack++) {
            double p1 = Math.PI * stack / stacks, p2 = Math.PI * (stack + 1) / stacks;
            for (int slice = 0; slice < slices; slice++) {
                double t1 = Math.PI * 2 * slice / slices, t2 = Math.PI * 2 * (slice + 1) / slices;
                float[] a = sphereVertex(p1, t1), b = sphereVertex(p1, t2);
                float[] c = sphereVertex(p2, t2), d = sphereVertex(p2, t1);
                vertex(data, a[0], a[1], a[2], a[0], a[1], a[2]);
                vertex(data, b[0], b[1], b[2], b[0], b[1], b[2]);
                vertex(data, c[0], c[1], c[2], c[0], c[1], c[2]);
                vertex(data, a[0], a[1], a[2], a[0], a[1], a[2]);
                vertex(data, c[0], c[1], c[2], c[0], c[1], c[2]);
                vertex(data, d[0], d[1], d[2], d[0], d[1], d[2]);
            }
        }
        return mesh(data);
    }

    private static Mesh makeGround() {
        List<Float> data = new ArrayList<>();
        float extent = 4;
        vertex(data, -extent, 0, -extent, 0, 1, 0);
        vertex(data, -extent, 0, extent, 0, 1, 0);
        vertex(data, extent, 0, -extent, 0, 1, 0);
        vertex(data, extent, 0, -extent, 0, 1, 0);
        vertex(data, -extent, 0, extent, 0, 1, 0);
        vertex(data, extent, 0, extent, 0, 1, 0);
        return mesh(data);
    }

    private static Mesh makeGrid() {
        List<Float> data = new ArrayList<>();
        for (int i = -10; i <= 10; i++) {
            float p = i * 0.2f;
            vertex(data, p, 0.001f, -2, 0, 1, 0);
            vertex(data, p, 0.001f, 2, 0, 1, 0);
            vertex(data, -2, 0.001f, p, 0, 1, 0);
            vertex(data, 2, 0.001f, p, 0, 1, 0);
        }
        return mesh(data);
    }

    private static float[] sphereVertex(double polar, double azimuth) {
        return new float[] {(float) (Math.sin(polar) * Math.cos(azimuth)),
                (float) Math.cos(polar), (float) (Math.sin(polar) * Math.sin(azimuth))};
    }

    private static void vertex(List<Float> data, float x, float y, float z,
                               float nx, float ny, float nz) {
        data.add(x); data.add(y); data.add(z); data.add(nx); data.add(ny); data.add(nz);
    }

    private static Mesh mesh(List<Float> values) {
        float[] data = new float[values.size()];
        for (int i = 0; i < values.size(); i++) data[i] = values.get(i);
        FloatBuffer buffer = ByteBuffer.allocateDirect(data.length * 4)
                .order(ByteOrder.nativeOrder()).asFloatBuffer();
        buffer.put(data).position(0);
        return new Mesh(buffer, data.length / 6);
    }

    private static float[] point(double yaw, double baseY, double l1, double a1) {
        return point(yaw, baseY, l1, 0, 0, a1, a1, a1);
    }

    private static float[] point(double yaw, double baseY, double l1, double l2,
                                 double a1, double a2) {
        return point(yaw, baseY, l1, l2, 0, a1, a2, a2);
    }

    private static float[] point(double yaw, double baseY, double l1, double l2, double l3,
                                 double a1, double a2, double a3) {
        double reach = l1 * Math.cos(a1) + l2 * Math.cos(a2) + l3 * Math.cos(a3);
        double height = baseY + l1 * Math.sin(a1) + l2 * Math.sin(a2) + l3 * Math.sin(a3);
        return new float[] {(float) (reach * Math.cos(yaw)), (float) height,
                (float) (-reach * Math.sin(yaw))};
    }

    private static float[] offset(float[] from, float[] toward, float amount) {
        float dx = toward[0] - from[0], dy = toward[1] - from[1], dz = toward[2] - from[2];
        float length = (float) Math.sqrt(dx * dx + dy * dy + dz * dz);
        return new float[] {from[0] + dx / length * amount, from[1] + dy / length * amount,
                from[2] + dz / length * amount};
    }

    private static float[] identity() {
        float[] matrix = new float[16];
        Matrix.setIdentityM(matrix, 0);
        return matrix;
    }

    private static float[] color(float r, float g, float b) {
        return new float[] {r, g, b, 1};
    }

    private static int linkProgram(String vertex, String fragment) {
        int vs = compileShader(GLES20.GL_VERTEX_SHADER, vertex);
        int fs = compileShader(GLES20.GL_FRAGMENT_SHADER, fragment);
        int result = GLES20.glCreateProgram();
        GLES20.glAttachShader(result, vs);
        GLES20.glAttachShader(result, fs);
        GLES20.glLinkProgram(result);
        int[] status = new int[1];
        GLES20.glGetProgramiv(result, GLES20.GL_LINK_STATUS, status, 0);
        if (status[0] == 0) {
            String error = GLES20.glGetProgramInfoLog(result);
            GLES20.glDeleteProgram(result);
            throw new IllegalStateException("OpenGL program link failed: " + error);
        }
        GLES20.glDeleteShader(vs);
        GLES20.glDeleteShader(fs);
        return result;
    }

    private static int compileShader(int type, String source) {
        int shader = GLES20.glCreateShader(type);
        GLES20.glShaderSource(shader, source);
        GLES20.glCompileShader(shader);
        int[] status = new int[1];
        GLES20.glGetShaderiv(shader, GLES20.GL_COMPILE_STATUS, status, 0);
        if (status[0] == 0) {
            String error = GLES20.glGetShaderInfoLog(shader);
            GLES20.glDeleteShader(shader);
            throw new IllegalStateException("OpenGL shader compile failed: " + error);
        }
        return shader;
    }

    private static final class Mesh {
        final FloatBuffer vertices;
        final int count;
        Mesh(FloatBuffer vertices, int count) { this.vertices = vertices; this.count = count; }
    }
}
