package com.nijianxin.robot;

import java.util.Arrays;

final class RobotKinematics {
    static final double BASE_HEIGHT = 0.34;
    static final double[] LINKS = {0.36, 0.32, 0.14};
    static final double TOOL_LENGTH = 0.10;
    static final double[][] LIMITS = {
            {-170, 170}, {-115, 115}, {-150, 150},
            {-180, 180}, {-120, 120}, {-360, 360}
    };
    static final double[] HOME = {15, -25, 65, 0, -40, 0};

    private RobotKinematics() { }

    static double[] position(double[] joints) {
        double base = Math.toRadians(joints[0]);
        double a1 = Math.toRadians(joints[1]);
        double a2 = a1 + Math.toRadians(joints[2]);
        double a3 = a2 + Math.toRadians(joints[4]);
        double reach = LINKS[0] * Math.cos(a1) + LINKS[1] * Math.cos(a2)
                + (LINKS[2] + TOOL_LENGTH) * Math.cos(a3);
        double height = BASE_HEIGHT + LINKS[0] * Math.sin(a1)
                + LINKS[1] * Math.sin(a2) + (LINKS[2] + TOOL_LENGTH) * Math.sin(a3);
        return new double[] {reach * Math.cos(base), height, -reach * Math.sin(base)};
    }

    static boolean moveTo(double[] joints, double[] target) {
        int[] movable = {0, 1, 2, 4};
        for (int iteration = 0; iteration < 30; iteration++) {
            double[] current = position(joints);
            double[] error = {
                    target[0] - current[0], target[1] - current[1], target[2] - current[2]
            };
            double errorLength = Math.sqrt(error[0] * error[0] + error[1] * error[1]
                    + error[2] * error[2]);
            if (errorLength < 0.0015) return true;

            double[][] jacobian = new double[3][movable.length];
            for (int column = 0; column < movable.length; column++) {
                int axis = movable[column];
                double before = joints[axis];
                joints[axis] = before + 0.1;
                double[] shifted = position(joints);
                joints[axis] = before;
                for (int row = 0; row < 3; row++) {
                    jacobian[row][column] = (shifted[row] - current[row])
                            / Math.toRadians(0.1);
                }
            }

            double[][] normal = new double[3][3];
            for (int row = 0; row < 3; row++) {
                for (int column = 0; column < 3; column++) {
                    for (int axis = 0; axis < movable.length; axis++) {
                        normal[row][column] += jacobian[row][axis] * jacobian[column][axis];
                    }
                }
                normal[row][row] += 0.0025;
            }
            double[] correction = solve3(normal, error);
            if (correction == null) return false;

            for (int axis = 0; axis < movable.length; axis++) {
                double delta = 0;
                for (int row = 0; row < 3; row++) {
                    delta += jacobian[row][axis] * correction[row];
                }
                int joint = movable[axis];
                joints[joint] = clamp(joints[joint] + Math.toDegrees(delta),
                        LIMITS[joint][0], LIMITS[joint][1]);
            }
        }
        double[] end = position(joints);
        double dx = end[0] - target[0], dy = end[1] - target[1], dz = end[2] - target[2];
        return dx * dx + dy * dy + dz * dz < 0.004 * 0.004;
    }

    static double[] transformedJog(double[] joints, int axis, double amount, int frame) {
        double[] vector = new double[3];
        vector[axis] = amount;
        if (frame == 0) return vector;
        double yaw = Math.toRadians(joints[0]);
        double pitch = frame == 1 ? 0
                : Math.toRadians(joints[1] + joints[2] + joints[4]);
        double pitchX = vector[0] * Math.cos(pitch) - vector[1] * Math.sin(pitch);
        double pitchY = vector[0] * Math.sin(pitch) + vector[1] * Math.cos(pitch);
        double pitchZ = vector[2];
        return new double[] {
                pitchX * Math.cos(yaw) + pitchZ * Math.sin(yaw),
                pitchY,
                -pitchX * Math.sin(yaw) + pitchZ * Math.cos(yaw)
        };
    }

    static double[] copy(double[] source) {
        return Arrays.copyOf(source, source.length);
    }

    private static double[] solve3(double[][] matrix, double[] rhs) {
        double[][] a = new double[3][4];
        for (int row = 0; row < 3; row++) {
            System.arraycopy(matrix[row], 0, a[row], 0, 3);
            a[row][3] = rhs[row];
        }
        for (int column = 0; column < 3; column++) {
            int pivot = column;
            for (int row = column + 1; row < 3; row++) {
                if (Math.abs(a[row][column]) > Math.abs(a[pivot][column])) pivot = row;
            }
            if (Math.abs(a[pivot][column]) < 1.0e-10) return null;
            double[] swap = a[column];
            a[column] = a[pivot];
            a[pivot] = swap;
            double divisor = a[column][column];
            for (int cell = column; cell < 4; cell++) a[column][cell] /= divisor;
            for (int row = 0; row < 3; row++) {
                if (row == column) continue;
                double factor = a[row][column];
                for (int cell = column; cell < 4; cell++) a[row][cell] -= factor * a[column][cell];
            }
        }
        return new double[] {a[0][3], a[1][3], a[2][3]};
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
