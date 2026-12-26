package com.nijianxin.robot;

import java.util.ArrayList;
import java.util.List;

final class RobotTrajectory {
    enum Motion {
        JOINT("关节 PTP"),
        LINEAR("直线 LIN"),
        ARC("圆弧 ARC"),
        SMOOTH("平滑曲线");

        final String label;
        Motion(String label) { this.label = label; }
    }

    static final class Waypoint {
        final double[] joints;
        final double[] position;
        final double[][] rotation;

        Waypoint(double[] joints, double[] position) {
            this.joints = RobotKinematics.copy(joints);
            this.position = RobotKinematics.copy(position);
            this.rotation = RobotKinematics.forward(joints).rotation;
        }
    }

    static final class Block {
        final int start;
        final int via;
        final int end;
        final Motion motion;

        Block(int start, int via, int end, Motion motion) {
            this.start = start;
            this.via = via;
            this.end = end;
            this.motion = motion;
        }

        int intervals() { return motion == Motion.ARC ? 2 : 1; }
        long durationMillis() { return intervals() * 900L; }
    }

    private RobotTrajectory() { }

    static List<Block> build(List<Waypoint> points, List<Motion> motions) {
        if (motions.size() != Math.max(0, points.size() - 1)) {
            throw new IllegalArgumentException("Each adjacent waypoint pair needs one motion mode");
        }
        List<Block> blocks = new ArrayList<>();
        int index = 0;
        while (index < points.size() - 1) {
            Motion motion = motions.get(index);
            if (motion == Motion.ARC) {
                if (index + 2 >= points.size()) {
                    throw new IllegalArgumentException("An arc needs start, via, and end waypoints");
                }
                if (motions.get(index + 1) == Motion.ARC) {
                    throw new IllegalArgumentException("An arc via point cannot start another segment");
                }
                double[] start = points.get(index).position;
                double[] via = points.get(index + 1).position;
                double[] end = points.get(index + 2).position;
                if (arcPosition(start, via, end, 0.5) == null) {
                    throw new IllegalArgumentException("Arc waypoints must not be collinear");
                }
                blocks.add(new Block(index, index + 1, index + 2, motion));
                index += 2;
            } else {
                blocks.add(new Block(index, -1, index + 1, motion));
                index++;
            }
        }
        return blocks;
    }

    static double[] samplePosition(List<Waypoint> points, Block block, double t) {
        double[] a = points.get(block.start).position;
        double[] b = points.get(block.end).position;
        if (block.motion == Motion.ARC) {
            return arcPosition(a, points.get(block.via).position, b, t);
        }
        if (block.motion == Motion.SMOOTH) {
            double[] p0 = points.get(Math.max(0, block.start - 1)).position;
            double[] p3 = points.get(Math.min(points.size() - 1, block.end + 1)).position;
            double t2 = t * t, t3 = t2 * t;
            double[] result = new double[3];
            for (int axis = 0; axis < 3; axis++) {
                result[axis] = 0.5 * (2 * a[axis] + (-p0[axis] + b[axis]) * t
                        + (2 * p0[axis] - 5 * a[axis] + 4 * b[axis] - p3[axis]) * t2
                        + (-p0[axis] + 3 * a[axis] - 3 * b[axis] + p3[axis]) * t3);
            }
            return result;
        }
        return interpolate(a, b, t);
    }

    static double[] sampleJoints(List<Waypoint> points, Block block, double t) {
        return interpolate(points.get(block.start).joints, points.get(block.end).joints, t);
    }

    static double[][] sampleRotation(List<Waypoint> points, Block block, double t) {
        return RobotKinematics.interpolateRotation(points.get(block.start).rotation,
                points.get(block.end).rotation, t);
    }

    private static double[] arcPosition(double[] a, double[] b, double[] c, double t) {
        double[] u = subtract(b, a), v = subtract(c, a);
        double[] normal = cross(u, v);
        double normalLengthSquared = dot(normal, normal);
        if (normalLengthSquared < 1.0e-12) return null;
        double[] centerOffset = add(scale(cross(v, normal), dot(u, u)),
                scale(cross(normal, u), dot(v, v)));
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

    private static double[] interpolate(double[] a, double[] b, double t) {
        double[] result = new double[a.length];
        for (int i = 0; i < a.length; i++) result[i] = a[i] + (b[i] - a[i]) * t;
        return result;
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
}
