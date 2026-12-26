package com.nijianxin.robot;

import java.util.Arrays;

final class RobotKinematics {
    static final double BASE_HEIGHT = 0.34;
    static final double[] LINKS = {0.36, 0.32, 0.14};
    static final double WRIST_OFFSET = 0.06;
    static final double TOOL_LENGTH = 0.10;
    static final double[][] LIMITS = {
            {-170, 170}, {-115, 115}, {-150, 150},
            {-180, 180}, {-120, 120}, {-360, 360}
    };
    static final double[] HOME = {15, 25, 40, 0, -35, 0};
    private static final double DAMPING = 0.035;

    static final class Pose {
        final double[] position;
        final double[][] rotation;
        final double[][] jointOrigins;
        final double[][] jointAxes;
        final double[][] linkPoints;

        Pose(double[] position, double[][] rotation, double[][] jointOrigins,
             double[][] jointAxes, double[][] linkPoints) {
            this.position = position;
            this.rotation = rotation;
            this.jointOrigins = jointOrigins;
            this.jointAxes = jointAxes;
            this.linkPoints = linkPoints;
        }
    }

    private RobotKinematics() { }

    static Pose forward(double[] joints) {
        double[][] transform = identity4();
        transform = multiply(transform, translation(0, BASE_HEIGHT, 0));
        double[][] origins = new double[6][3];
        double[][] axes = new double[6][3];
        double[][] links = new double[6][3];

        recordJoint(origins, axes, 0, transform, 0, 1, 0);
        transform = multiply(transform, rotationY(joints[0]));
        recordJoint(origins, axes, 1, transform, 0, 0, 1);
        links[0] = point(transform);
        transform = multiply(transform, rotationZ(joints[1]));
        transform = multiply(transform, translation(LINKS[0], 0, 0));
        recordJoint(origins, axes, 2, transform, 0, 0, 1);
        links[1] = point(transform);
        transform = multiply(transform, rotationZ(joints[2]));
        transform = multiply(transform, translation(LINKS[1], 0, 0));
        recordJoint(origins, axes, 3, transform, 1, 0, 0);
        links[2] = point(transform);
        transform = multiply(transform, rotationX(joints[3]));
        transform = multiply(transform, translation(LINKS[2], 0, 0));
        recordJoint(origins, axes, 4, transform, 0, 0, 1);
        links[3] = point(transform);
        transform = multiply(transform, rotationZ(joints[4]));
        transform = multiply(transform, translation(WRIST_OFFSET, 0, 0));
        recordJoint(origins, axes, 5, transform, 1, 0, 0);
        links[4] = point(transform);
        transform = multiply(transform, rotationX(joints[5]));
        transform = multiply(transform, translation(TOOL_LENGTH, 0, 0));
        links[5] = point(transform);
        return new Pose(point(transform), rotation(transform), origins, axes, links);
    }

    static double[] position(double[] joints) {
        return forward(joints).position;
    }

    static boolean moveTo(double[] joints, double[] targetPosition, double[][] targetRotation) {
        if (targetPosition == null || targetPosition.length != 3
                || !isValidOrientation(targetRotation)) return false;
        for (double value : targetPosition) if (!Double.isFinite(value)) return false;
        double[] original = copy(joints);
        for (int iteration = 0; iteration < 80; iteration++) {
            Pose current = forward(joints);
            double[] error = poseError(current, targetPosition, targetRotation);
            if (norm(error, 0, 3) < 0.0008 && norm(error, 3, 6) < Math.toRadians(0.35)) {
                return isSafe(joints);
            }

            double[][] jacobian = new double[6][6];
            for (int joint = 0; joint < 6; joint++) {
                double[] axis = current.jointAxes[joint];
                double[] offset = subtract(current.position, current.jointOrigins[joint]);
                double[] linear = cross(axis, offset);
                for (int row = 0; row < 3; row++) {
                    jacobian[row][joint] = linear[row];
                    jacobian[row + 3][joint] = axis[row];
                }
            }

            double[][] normal = new double[6][6];
            for (int row = 0; row < 6; row++) {
                for (int column = 0; column < 6; column++) {
                    for (int joint = 0; joint < 6; joint++) {
                        normal[row][column] += jacobian[row][joint] * jacobian[column][joint];
                    }
                }
                normal[row][row] += DAMPING * DAMPING;
            }
            double[] taskDelta = solve6(normal, error);
            if (taskDelta == null) break;

            double[] delta = new double[6];
            double scale = 1;
            for (int joint = 0; joint < 6; joint++) {
                for (int row = 0; row < 6; row++) {
                    delta[joint] += jacobian[row][joint] * taskDelta[row];
                }
                delta[joint] = clamp(delta[joint], -0.18, 0.18);
            }
            double[] candidate = new double[6];
            boolean accepted = false;
            for (int attempt = 0; attempt < 9; attempt++) {
                for (int joint = 0; joint < 6; joint++) {
                    candidate[joint] = clamp(joints[joint] + scale * Math.toDegrees(delta[joint]),
                            LIMITS[joint][0], LIMITS[joint][1]);
                }
                if (isSafe(candidate)
                        && poseErrorLength(forward(candidate), targetPosition, targetRotation)
                        < poseErrorLength(current, targetPosition, targetRotation)) {
                    System.arraycopy(candidate, 0, joints, 0, joints.length);
                    accepted = true;
                    break;
                }
                scale *= 0.5;
            }
            if (!accepted) break;
        }
        System.arraycopy(original, 0, joints, 0, joints.length);
        return false;
    }

    static boolean isSafe(double[] joints) {
        if (joints.length != 6) return false;
        for (int joint = 0; joint < 6; joint++) {
            if (!Double.isFinite(joints[joint]) || joints[joint] < LIMITS[joint][0]
                    || joints[joint] > LIMITS[joint][1]) return false;
        }
        Pose pose = forward(joints);
        double[][] points = pose.linkPoints;
        double[] radii = {0.064, 0.060, 0.045, 0.035, 0.025};
        for (int link = 0; link < points.length - 1; link++) {
            if (Math.min(points[link][1], points[link + 1][1]) - radii[link] < 0.006) {
                return false;
            }
            if (link == 0 && intersectsBase(points[link], points[link + 1])) return false;
        }
        for (int first = 0; first < radii.length; first++) {
            for (int second = first + 2; second < radii.length; second++) {
                if (first == 2 && second == 4) continue;
                if (segmentDistance(points[first], points[first + 1],
                        points[second], points[second + 1])
                        < radii[first] + radii[second] + 0.008) return false;
            }
        }
        return true;
    }

    static double[] transformedJog(double[] joints, int axis, double amount, int frame) {
        double[] vector = new double[3];
        vector[axis] = amount;
        if (frame == 0) return vector;
        Pose pose = forward(joints);
        double[] world = new double[3];
        double[][] basis = frame == 1 ? rotationY(joints[0]) : pose.rotation;
        for (int row = 0; row < 3; row++) {
            for (int column = 0; column < 3; column++) {
                world[row] += basis[row][column] * vector[column];
            }
        }
        return world;
    }

    static boolean isValidOrientation(double[][] rotation) {
        if (rotation == null || rotation.length != 3) return false;
        for (double[] row : rotation) {
            if (row.length != 3) return false;
            for (double value : row) if (!Double.isFinite(value)) return false;
        }
        return true;
    }

    static double[][] copy(double[][] source) {
        double[][] result = new double[source.length][];
        for (int row = 0; row < source.length; row++) result[row] = Arrays.copyOf(source[row],
                source[row].length);
        return result;
    }

    static double[][] interpolateRotation(double[][] from, double[][] to, double t) {
        double[] a = quaternion(from), b = quaternion(to);
        double dot = 0;
        for (int i = 0; i < 4; i++) dot += a[i] * b[i];
        if (dot < 0) {
            dot = -dot;
            for (int i = 0; i < 4; i++) b[i] = -b[i];
        }
        double left, right;
        if (dot > 0.9995) {
            left = 1 - t;
            right = t;
        } else {
            double angle = Math.acos(clamp(dot, -1, 1));
            double sine = Math.sin(angle);
            left = Math.sin((1 - t) * angle) / sine;
            right = Math.sin(t * angle) / sine;
        }
        double[] q = new double[4];
        double length = 0;
        for (int i = 0; i < 4; i++) {
            q[i] = left * a[i] + right * b[i];
            length += q[i] * q[i];
        }
        length = Math.sqrt(length);
        for (int i = 0; i < 4; i++) q[i] /= length;
        double w = q[0], x = q[1], y = q[2], z = q[3];
        return new double[][] {
                {1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)},
                {2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)},
                {2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)}
        };
    }

    static double[] copy(double[] source) {
        return Arrays.copyOf(source, source.length);
    }

    private static double[] poseError(Pose current, double[] targetPosition,
                                      double[][] targetRotation) {
        double[] error = new double[6];
        for (int axis = 0; axis < 3; axis++) {
            error[axis] = targetPosition[axis] - current.position[axis];
        }
        double[][] relative = new double[3][3];
        for (int row = 0; row < 3; row++) {
            for (int column = 0; column < 3; column++) {
                for (int inner = 0; inner < 3; inner++) {
                    relative[row][column] += targetRotation[row][inner]
                            * current.rotation[column][inner];
                }
            }
        }
        double cosine = clamp((relative[0][0] + relative[1][1] + relative[2][2] - 1) / 2,
                -1, 1);
        double angle = Math.acos(cosine);
        double[] skew = {relative[2][1] - relative[1][2],
                relative[0][2] - relative[2][0], relative[1][0] - relative[0][1]};
        if (angle < 1.0e-7) {
            for (int axis = 0; axis < 3; axis++) error[axis + 3] = skew[axis] * 0.5;
        } else if (Math.PI - angle < 1.0e-5) {
            double[] axis = rotationAxisAtPi(relative);
            for (int index = 0; index < 3; index++) error[index + 3] = axis[index] * angle;
        } else {
            double divisor = 2 * Math.sin(angle);
            if (Math.abs(divisor) < 1.0e-8) divisor = Math.copySign(1.0e-8, divisor);
            for (int axis = 0; axis < 3; axis++) {
                error[axis + 3] = skew[axis] * angle / divisor;
            }
        }
        return error;
    }

    private static double[] rotationAxisAtPi(double[][] rotation) {
        double x = Math.sqrt(Math.max(0, (rotation[0][0] + 1) / 2));
        double y = Math.sqrt(Math.max(0, (rotation[1][1] + 1) / 2));
        double z = Math.sqrt(Math.max(0, (rotation[2][2] + 1) / 2));
        if (x >= y && x >= z && x > 1.0e-8) {
            y = (rotation[0][1] + rotation[1][0]) / (4 * x);
            z = (rotation[0][2] + rotation[2][0]) / (4 * x);
        } else if (y >= z && y > 1.0e-8) {
            x = (rotation[0][1] + rotation[1][0]) / (4 * y);
            z = (rotation[1][2] + rotation[2][1]) / (4 * y);
        } else if (z > 1.0e-8) {
            x = (rotation[0][2] + rotation[2][0]) / (4 * z);
            y = (rotation[1][2] + rotation[2][1]) / (4 * z);
        }
        return normalize(new double[] {x, y, z});
    }

    private static double poseErrorLength(Pose current, double[] targetPosition,
                                          double[][] targetRotation) {
        double[] error = poseError(current, targetPosition, targetRotation);
        return norm(error, 0, 3) + 0.35 * norm(error, 3, 6);
    }

    private static double norm(double[] values, int start, int end) {
        double sum = 0;
        for (int index = start; index < end; index++) sum += values[index] * values[index];
        return Math.sqrt(sum);
    }

    private static double[] solve6(double[][] matrix, double[] rhs) {
        double[][] values = new double[6][7];
        for (int row = 0; row < 6; row++) {
            System.arraycopy(matrix[row], 0, values[row], 0, 6);
            values[row][6] = rhs[row];
        }
        for (int column = 0; column < 6; column++) {
            int pivot = column;
            for (int row = column + 1; row < 6; row++) {
                if (Math.abs(values[row][column]) > Math.abs(values[pivot][column])) pivot = row;
            }
            if (Math.abs(values[pivot][column]) < 1.0e-12) return null;
            double[] swap = values[column];
            values[column] = values[pivot];
            values[pivot] = swap;
            double divisor = values[column][column];
            for (int cell = column; cell < 7; cell++) values[column][cell] /= divisor;
            for (int row = 0; row < 6; row++) {
                if (row == column) continue;
                double factor = values[row][column];
                for (int cell = column; cell < 7; cell++) {
                    values[row][cell] -= factor * values[column][cell];
                }
            }
        }
        double[] solution = new double[6];
        for (int row = 0; row < 6; row++) solution[row] = values[row][6];
        return solution;
    }

    private static void recordJoint(double[][] origins, double[][] axes, int joint,
                                    double[][] transform, double x, double y, double z) {
        origins[joint] = point(transform);
        axes[joint] = normalize(transformVector(transform, x, y, z));
    }

    private static boolean intersectsBase(double[] from, double[] to) {
        for (int sample = 1; sample <= 20; sample++) {
            double t = sample / 20.0;
            double x = from[0] + (to[0] - from[0]) * t;
            double y = from[1] + (to[1] - from[1]) * t;
            double z = from[2] + (to[2] - from[2]) * t;
            if (y < BASE_HEIGHT - 0.025 && Math.hypot(x, z) < 0.19) return true;
        }
        return false;
    }

    private static double segmentDistance(double[] p1, double[] q1, double[] p2, double[] q2) {
        double[] d1 = subtract(q1, p1), d2 = subtract(q2, p2), r = subtract(p1, p2);
        double a = dot(d1, d1), e = dot(d2, d2), f = dot(d2, r);
        double s, t;
        if (a <= 1.0e-12 && e <= 1.0e-12) return distance(p1, p2);
        if (a <= 1.0e-12) {
            s = 0;
            t = clamp(f / e, 0, 1);
        } else {
            double c = dot(d1, r);
            if (e <= 1.0e-12) {
                t = 0;
                s = clamp(-c / a, 0, 1);
            } else {
                double b = dot(d1, d2);
                double denominator = a * e - b * b;
                s = denominator == 0 ? 0 : clamp((b * f - c * e) / denominator, 0, 1);
                t = (b * s + f) / e;
                if (t < 0) {
                    t = 0;
                    s = clamp(-c / a, 0, 1);
                } else if (t > 1) {
                    t = 1;
                    s = clamp((b - c) / a, 0, 1);
                }
            }
        }
        double[] nearest1 = add(p1, scale(d1, s));
        double[] nearest2 = add(p2, scale(d2, t));
        return distance(nearest1, nearest2);
    }

    private static double distance(double[] a, double[] b) {
        return Math.sqrt(dot(subtract(a, b), subtract(a, b)));
    }

    private static double[] point(double[][] matrix) {
        return new double[] {matrix[0][3], matrix[1][3], matrix[2][3]};
    }

    private static double[] quaternion(double[][] rotation) {
        double trace = rotation[0][0] + rotation[1][1] + rotation[2][2];
        double w, x, y, z;
        if (trace > 0) {
            double s = Math.sqrt(trace + 1) * 2;
            w = 0.25 * s;
            x = (rotation[2][1] - rotation[1][2]) / s;
            y = (rotation[0][2] - rotation[2][0]) / s;
            z = (rotation[1][0] - rotation[0][1]) / s;
        } else if (rotation[0][0] > rotation[1][1] && rotation[0][0] > rotation[2][2]) {
            double s = Math.sqrt(1 + rotation[0][0] - rotation[1][1] - rotation[2][2]) * 2;
            w = (rotation[2][1] - rotation[1][2]) / s;
            x = 0.25 * s;
            y = (rotation[0][1] + rotation[1][0]) / s;
            z = (rotation[0][2] + rotation[2][0]) / s;
        } else if (rotation[1][1] > rotation[2][2]) {
            double s = Math.sqrt(1 + rotation[1][1] - rotation[0][0] - rotation[2][2]) * 2;
            w = (rotation[0][2] - rotation[2][0]) / s;
            x = (rotation[0][1] + rotation[1][0]) / s;
            y = 0.25 * s;
            z = (rotation[1][2] + rotation[2][1]) / s;
        } else {
            double s = Math.sqrt(1 + rotation[2][2] - rotation[0][0] - rotation[1][1]) * 2;
            w = (rotation[1][0] - rotation[0][1]) / s;
            x = (rotation[0][2] + rotation[2][0]) / s;
            y = (rotation[1][2] + rotation[2][1]) / s;
            z = 0.25 * s;
        }
        return new double[] {w, x, y, z};
    }

    private static double[][] rotation(double[][] matrix) {
        double[][] result = new double[3][3];
        for (int row = 0; row < 3; row++) {
            System.arraycopy(matrix[row], 0, result[row], 0, 3);
        }
        return result;
    }

    private static double[] transformVector(double[][] transform, double x, double y, double z) {
        return new double[] {transform[0][0] * x + transform[0][1] * y + transform[0][2] * z,
                transform[1][0] * x + transform[1][1] * y + transform[1][2] * z,
                transform[2][0] * x + transform[2][1] * y + transform[2][2] * z};
    }

    private static double[][] identity4() {
        double[][] result = new double[4][4];
        for (int index = 0; index < 4; index++) result[index][index] = 1;
        return result;
    }

    private static double[][] translation(double x, double y, double z) {
        double[][] result = identity4();
        result[0][3] = x;
        result[1][3] = y;
        result[2][3] = z;
        return result;
    }

    private static double[][] rotationX(double degrees) {
        double angle = Math.toRadians(degrees), cosine = Math.cos(angle), sine = Math.sin(angle);
        double[][] result = identity4();
        result[1][1] = cosine; result[1][2] = -sine;
        result[2][1] = sine; result[2][2] = cosine;
        return result;
    }

    private static double[][] rotationY(double degrees) {
        double angle = Math.toRadians(degrees), cosine = Math.cos(angle), sine = Math.sin(angle);
        double[][] result = identity4();
        result[0][0] = cosine; result[0][2] = sine;
        result[2][0] = -sine; result[2][2] = cosine;
        return result;
    }

    private static double[][] rotationZ(double degrees) {
        double angle = Math.toRadians(degrees), cosine = Math.cos(angle), sine = Math.sin(angle);
        double[][] result = identity4();
        result[0][0] = cosine; result[0][1] = -sine;
        result[1][0] = sine; result[1][1] = cosine;
        return result;
    }

    private static double[][] multiply(double[][] a, double[][] b) {
        double[][] result = new double[4][4];
        for (int row = 0; row < 4; row++) {
            for (int column = 0; column < 4; column++) {
                for (int inner = 0; inner < 4; inner++) {
                    result[row][column] += a[row][inner] * b[inner][column];
                }
            }
        }
        return result;
    }

    private static double[] normalize(double[] vector) {
        double length = Math.sqrt(dot(vector, vector));
        return new double[] {vector[0] / length, vector[1] / length, vector[2] / length};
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

    private static double[] cross(double[] a, double[] b) {
        return new double[] {a[1] * b[2] - a[2] * b[1],
                a[2] * b[0] - a[0] * b[2],
                a[0] * b[1] - a[1] * b[0]};
    }

    private static double dot(double[] a, double[] b) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    }

    private static double clamp(double value, double minimum, double maximum) {
        return Math.max(minimum, Math.min(maximum, value));
    }
}
