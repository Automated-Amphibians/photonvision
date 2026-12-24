/*
 * Copyright (C) Photon Vision.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

package org.photonvision.vision.calibration;

import java.util.ArrayList;
import java.util.Collection;
import java.util.List;
import java.util.Random;
import org.ejml.simple.SimpleMatrix;
import org.opencv.calib3d.Calib3d;
import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.MatOfDouble;
import org.opencv.core.MatOfPoint2f;
import org.opencv.core.MatOfPoint3f;
import org.opencv.core.Point;
import org.opencv.core.Point3;
import org.opencv.core.Size;
import org.photonvision.vision.calibration.ShotAdvisor.Advice;
import org.photonvision.vision.calibration.ShotAdvisor.Tilt;

/**
 * Works out where to hold the calibration board next.
 *
 * <p>Each view of the board constrains the camera's intrinsics to some degree, which can be
 * computed for views that haven't been taken yet as well. The advisor tries a range of poses a
 * person can easily be told to hold, and picks the one after which AprilTags could be located most
 * accurately.
 */
final class PoseAdvisor implements AutoCloseable {
    static final double TILT_RADIANS = Math.toRadians(35);
    // Anything closer would be more accurate in theory, but lenses focused for the field blur it
    private static final double[] SIZES = {0.35, 0.5, 0.65};
    // The whole outline has to be visible for people to line up the board with it
    private static final double MAX_OVERHANG = 0.03;

    private static final int POSE = 6;
    private static final int INTRINSICS = 12;
    private static final double CORNER_NOISE_PX = 0.3;
    private static final int TAGS = 80;
    private static final double TAG_HALF_SIZE = 0.0826; // 6.5 in

    private final Size imageSize;
    private final int columns;
    private final int rows;
    private final double spacing;
    private final Mat cameraMatrix;
    private final MatOfDouble distortion;
    private final double[] k;
    // How errors in the intrinsics affect tag positions, on average
    private final SimpleMatrix effectOnTags;
    private final List<Candidate> candidates = new ArrayList<>();

    /**
     * A view of the board that has been taken.
     *
     * @param information what it tells about the intrinsics
     * @param normal of the board, relative to the camera
     */
    record Observation(SimpleMatrix information, double x, double y, double size, Point3 normal) {}

    private record Candidate(Advice advice, SimpleMatrix information) {}

    /**
     * @param calibration a rough calibration, made from the views so far
     * @param columns of corners on the board
     * @param rows of corners on the board
     * @param spacing between corners, in meters
     */
    public PoseAdvisor(
            CameraCalibrationCoefficients calibration, int columns, int rows, double spacing) {
        this.imageSize = calibration.resolution;
        this.columns = columns;
        this.rows = rows;
        this.spacing = spacing;
        this.cameraMatrix = calibration.getCameraIntrinsicsMat().clone();
        this.distortion = new MatOfDouble(calibration.getDistCoeffsArr());
        this.k = calibration.getIntrinsicsArr();
        this.effectOnTags = effectOnTags();
        for (double size : SIZES) {
            // Including the outer squares
            double height = size * (boardSize() + 2 * spacing) / boardSize();
            double width = height * imageSize.height / imageSize.width;
            for (double y : positions(height)) {
                for (double x : positions(width)) {
                    for (var tilt : Tilt.values()) {
                        var candidate = candidate(x, y, size, tilt);
                        if (candidate != null) candidates.add(candidate);
                    }
                }
            }
        }
    }

    /** In the middle, and touching either side of the image if that makes a difference. */
    private static double[] positions(double extent) {
        double first = extent / 2 + 0.01;
        return first < 0.4 ? new double[] {first, 0.5, 1 - first} : new double[] {0.5};
    }

    @Override
    public void close() {
        cameraMatrix.release();
        distortion.release();
    }

    /**
     * Describes a view of the board.
     *
     * @return null if the board's pose can't be determined
     */
    Observation describe(MatOfPoint3f objectPoints, MatOfPoint2f imagePoints) {
        var pixels = imagePoints.toArray();
        var undistorted = new MatOfPoint2f(undistort(pixels));
        var identity = Mat.eye(3, 3, CvType.CV_64F);
        var none = new MatOfDouble(0, 0, 0, 0);
        var rotation = new Mat();
        var translation = new Mat();
        var matrix = new Mat();
        try {
            if (!Calib3d.solvePnP(objectPoints, undistorted, identity, none, rotation, translation))
                return null;
            var information = information(objectPoints, rotation, translation, null);
            if (information == null) return null;

            Calib3d.Rodrigues(rotation, matrix);
            var r = new double[9];
            matrix.get(0, 0, r);
            // Which side is up depends on the kind of board, but it's always the printed one we see
            double sign = r[8] < 0 ? -1 : 1;
            var normal = new Point3(sign * r[2], sign * r[5], sign * r[8]);

            double x = 0, y = 0, z = translation.get(2, 0)[0];
            var points = objectPoints.toArray();
            for (int i = 0; i < pixels.length; i++) {
                x += pixels[i].x / pixels.length;
                y += pixels[i].y / pixels.length;
                z += (r[6] * points[i].x + r[7] * points[i].y) / pixels.length;
            }
            return new Observation(
                    information,
                    x / imageSize.width,
                    y / imageSize.height,
                    k[4] * boardSize() / (z * imageSize.height),
                    normal);
        } finally {
            undistorted.release();
            identity.release();
            none.release();
            rotation.release();
            translation.release();
            matrix.release();
        }
    }

    /**
     * Whether a view is about what was asked for, as far as a person can be expected to do that.
     */
    static boolean matches(Advice advice, Observation view) {
        double sin = Math.sin(TILT_RADIANS), cos = Math.cos(TILT_RADIANS);
        boolean tilted = advice.tilt() != Tilt.NONE;
        double cosine =
                view.normal().x * advice.tilt().aboutY * sin
                        - view.normal().y * advice.tilt().aboutX * sin
                        + view.normal().z * (tilted ? cos : 1);
        return Math.abs(view.x() - advice.x()) < 0.15
                && Math.abs(view.y() - advice.y()) < 0.15
                && view.size() > 0.7 * advice.size()
                && view.size() < 1.4 * advice.size()
                && cosine > Math.cos(Math.toRadians(18));
    }

    private double boardSize() {
        return Math.max(columns - 1, rows - 1) * spacing;
    }

    /** What's known before the first view: the intrinsics are within a plausible range. */
    SimpleMatrix prior() {
        var ret = new SimpleMatrix(INTRINSICS, INTRINSICS);
        for (int i = 0; i < INTRINSICS; i++) {
            double sigma = i < 2 ? 0.2 * k[0] : i < 4 ? 0.1 * imageSize.width : 0.5;
            ret.set(i, i, 1 / (sigma * sigma));
        }
        return ret;
    }

    /**
     * @param known sum of {@link #prior} and {@link #describe} for all views so far
     * @param exclude poses not to suggest
     * @return the most useful pose, or null if there is none
     */
    Advice advise(SimpleMatrix known, Collection<Advice> exclude) {
        Candidate best = null;
        double lowest = Double.POSITIVE_INFINITY;
        for (var candidate : candidates) {
            if (exclude.stream().anyMatch(it -> samePose(it, candidate.advice()))) continue;
            double error = expectedError(known.plus(candidate.information()));
            if (error < lowest) {
                lowest = error;
                best = candidate;
            }
        }
        return best == null ? null : best.advice();
    }

    private static boolean samePose(Advice a, Advice b) {
        return a.x() == b.x() && a.y() == b.y() && a.size() == b.size() && a.tilt() == b.tilt();
    }

    /** Expected mean squared error of a tag's position relative to its distance. */
    double expectedError(SimpleMatrix known) {
        return known.solve(effectOnTags).trace();
    }

    private Candidate candidate(double x, double y, double size, Tilt tilt) {
        double width = (columns - 1) * spacing, height = (rows - 1) * spacing;
        double z = k[4] * boardSize() / (size * imageSize.height);
        var ray = undistort(new Point(x * imageSize.width, y * imageSize.height))[0];

        double aboutX = tilt.aboutX * TILT_RADIANS, aboutY = tilt.aboutY * TILT_RADIANS;
        // Only ever about one axis, so the rotation vector is simply this
        var rotation = new MatOfDouble(aboutX, aboutY, 0);
        var translation = new MatOfDouble(ray.x * z, ray.y * z, z);
        var points = new ArrayList<Point3>();
        for (int row = 0; row < rows; row++) {
            for (int column = 0; column < columns; column++) {
                points.add(new Point3(column * spacing - width / 2, row * spacing - height / 2, 0));
            }
        }
        var object = new MatOfPoint3f();
        object.fromList(points);
        // The outer edge of the outermost squares
        var outline =
                new MatOfPoint3f(
                        new Point3(-width / 2 - spacing, -height / 2 - spacing, 0),
                        new Point3(width / 2 + spacing, -height / 2 - spacing, 0),
                        new Point3(width / 2 + spacing, height / 2 + spacing, 0),
                        new Point3(-width / 2 - spacing, height / 2 + spacing, 0));
        try {
            var information = information(object, rotation, translation, null);
            if (information == null) return null;

            var shape = new ArrayList<Point>();
            for (var p : project(outline, rotation, translation)) {
                var corner = new Point(p.x / imageSize.width, p.y / imageSize.height);
                if (Math.abs(corner.x - 0.5) > 0.5 + MAX_OVERHANG
                        || Math.abs(corner.y - 0.5) > 0.5 + MAX_OVERHANG) return null;
                shape.add(corner);
            }
            return new Candidate(new Advice(x, y, size, tilt, shape), information);
        } finally {
            object.release();
            outline.release();
            rotation.release();
            translation.release();
        }
    }

    /**
     * Fisher information about the intrinsics from seeing the given points, taking into account
     * that their pose has to be estimated from the same view.
     *
     * @param poseEffect if not null, receives how the pose's estimate changes with the intrinsics
     */
    private SimpleMatrix information(
            MatOfPoint3f object, Mat rotation, Mat translation, SimpleMatrix[] poseEffect) {
        var image = new MatOfPoint2f();
        var jacobian = new Mat();
        try {
            Calib3d.projectPoints(
                    object, rotation, translation, cameraMatrix, distortion, image, jacobian);
            var data = new double[(int) jacobian.total()];
            jacobian.get(0, 0, data);
            var j = new SimpleMatrix(jacobian.rows(), jacobian.cols(), true, data);
            var pose = j.cols(0, POSE);
            var intrinsics = j.cols(POSE, POSE + INTRINSICS);
            var cross = pose.transpose().mult(intrinsics);
            var effect = pose.transpose().mult(pose).solve(cross);
            if (effect.hasUncountable()) return null;
            if (poseEffect != null) poseEffect[0] = effect;
            return intrinsics
                    .transpose()
                    .mult(intrinsics)
                    .minus(cross.transpose().mult(effect))
                    .divide(CORNER_NOISE_PX * CORNER_NOISE_PX);
        } catch (RuntimeException e) {
            // Singular: the board is seen edge-on
            return null;
        } finally {
            image.release();
            jacobian.release();
        }
    }

    private SimpleMatrix effectOnTags() {
        var random = new Random(0);
        var sum = new SimpleMatrix(INTRINSICS, INTRINSICS);
        int count = 0;
        for (int i = 0; i < TAGS; i++) {
            var pixel =
                    new Point(
                            (0.05 + 0.9 * random.nextDouble()) * imageSize.width,
                            (0.05 + 0.9 * random.nextDouble()) * imageSize.height);
            var ray = undistort(pixel)[0];
            double z = 1 + 3 * random.nextDouble();
            var object =
                    new MatOfPoint3f(
                            new Point3(-TAG_HALF_SIZE, -TAG_HALF_SIZE, 0),
                            new Point3(TAG_HALF_SIZE, -TAG_HALF_SIZE, 0),
                            new Point3(TAG_HALF_SIZE, TAG_HALF_SIZE, 0),
                            new Point3(-TAG_HALF_SIZE, TAG_HALF_SIZE, 0));
            var rotation = new MatOfDouble(0, 1.6 * random.nextDouble() - 0.8, 0);
            var translation = new MatOfDouble(ray.x * z, ray.y * z, z);
            var effect = new SimpleMatrix[1];
            if (information(object, rotation, translation, effect) != null) {
                double distance = z * Math.sqrt(ray.x * ray.x + ray.y * ray.y + 1);
                var position = effect[0].rows(3, POSE).divide(distance);
                sum = sum.plus(position.transpose().mult(position));
                count++;
            }
            object.release();
            rotation.release();
            translation.release();
        }
        return sum.divide(Math.max(count, 1));
    }

    private Point[] project(MatOfPoint3f object, Mat rotation, Mat translation) {
        var image = new MatOfPoint2f();
        try {
            Calib3d.projectPoints(object, rotation, translation, cameraMatrix, distortion, image);
            return image.toArray();
        } finally {
            image.release();
        }
    }

    private Point[] undistort(Point... pixels) {
        return CalibrationRepeatability.undistort(pixels, k, cameraMatrix, distortion);
    }
}
