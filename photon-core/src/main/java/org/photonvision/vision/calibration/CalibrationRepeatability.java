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

import io.avaje.jsonb.Json;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Random;
import java.util.function.Function;
import org.opencv.calib3d.Calib3d;
import org.opencv.core.Mat;
import org.opencv.core.MatOfDouble;
import org.opencv.core.MatOfPoint2f;
import org.opencv.core.MatOfPoint3f;
import org.opencv.core.Point;
import org.opencv.core.Point3;
import org.opencv.core.Size;

/**
 * How much a calibration would be likely to change if it was done again, as the resulting error in
 * an AprilTag's position.
 *
 * <p>The snapshots are split into halves which are calibrated separately, and both results are used
 * to locate the same simulated tags. Reprojection error can't show this: it says how well a model
 * fits the snapshots, not how well the snapshots pin down the model. Errors common to all
 * snapshots, such as wrong board dimensions, can't be detected by either.
 *
 * @param typicalPercent disagreement for a tag anywhere in the image, as a percentage of its
 *     distance (median)
 * @param edgePercent disagreement where it is worst, usually near the edges (95th percentile)
 */
@Json
public record CalibrationRepeatability(double typicalPercent, double edgePercent) {
    /** Fewer snapshots than this can't be split into two meaningful calibrations. */
    public static final int MIN_SNAPSHOTS = 20;

    // Keep in sync with photon-client's lib/CalibrationTrust.ts
    private static final double GOOD_TYPICAL_PERCENT = 0.75;
    private static final double GOOD_EDGE_PERCENT = 2.5;

    private static final int RANDOM_SPLITS = 3;
    // Consecutive snapshots tend to be similar, which would make the halves look too much alike
    private static final int BLOCK = 3;

    private static final int TAGS = 300;
    private static final int UNDISTORT_ITERATIONS = 60;
    private static final double TAG_HALF_SIZE = 0.0826; // 6.5 in
    // Not a Mat, since this class may be loaded before OpenCV's native library
    private static final List<Point3> TAG_CORNERS =
            List.of(
                    new Point3(-TAG_HALF_SIZE, TAG_HALF_SIZE, 0),
                    new Point3(TAG_HALF_SIZE, TAG_HALF_SIZE, 0),
                    new Point3(TAG_HALF_SIZE, -TAG_HALF_SIZE, 0),
                    new Point3(-TAG_HALF_SIZE, -TAG_HALF_SIZE, 0));

    /** Whether more snapshots are unlikely to make a difference that matters. */
    public boolean good() {
        return typicalPercent < GOOD_TYPICAL_PERCENT && edgePercent < GOOD_EDGE_PERCENT;
    }

    private record Tag(MatOfPoint2f image, Point3 position) {}

    /**
     * @param snapshots in the order they were taken
     * @param full the calibration from all snapshots
     * @param solver calibrates a subset of the snapshots, returning null if that fails
     * @return null if there are too few snapshots or they can't be calibrated in halves
     */
    public static <T> CalibrationRepeatability estimate(
            List<T> snapshots,
            CameraCalibrationCoefficients full,
            Function<List<T>, CameraCalibrationCoefficients> solver) {
        if (snapshots.size() < MIN_SNAPSHOTS) return null;

        var tags = simulateTags(full);
        try {
            if (tags.size() < TAGS / 2) return null;

            // Random halves show the effect of noise and of too few or too similar views. The first
            // and second half of the session also differ in anything that drifted meanwhile.
            var random = new Random(0);
            var typical = new ArrayList<Double>();
            var edge = new ArrayList<Double>();
            for (int i = 0; i < RANDOM_SPLITS; i++) {
                var result = compareHalves(shuffleBlocks(snapshots, random), tags, solver);
                if (result == null) return null;
                typical.add(result.typicalPercent());
                edge.add(result.edgePercent());
            }
            var drift = compareHalves(snapshots, tags, solver);
            if (drift == null) return null;
            Collections.sort(typical);
            Collections.sort(edge);
            return new CalibrationRepeatability(
                    Math.max(typical.get(RANDOM_SPLITS / 2), drift.typicalPercent()),
                    Math.max(edge.get(RANDOM_SPLITS / 2), drift.edgePercent()));
        } finally {
            tags.forEach(tag -> tag.image().release());
        }
    }

    private static <T> List<T> shuffleBlocks(List<T> snapshots, Random random) {
        var blocks = new ArrayList<List<T>>();
        for (int i = 0; i < snapshots.size(); i += BLOCK) {
            blocks.add(snapshots.subList(i, Math.min(i + BLOCK, snapshots.size())));
        }
        Collections.shuffle(blocks, random);
        return blocks.stream().flatMap(List::stream).toList();
    }

    private static <T> CalibrationRepeatability compareHalves(
            List<T> snapshots,
            List<Tag> tags,
            Function<List<T>, CameraCalibrationCoefficients> solver) {
        int half = snapshots.size() / 2;
        var first = solver.apply(snapshots.subList(0, half));
        if (first == null) return null;
        try {
            var second = solver.apply(snapshots.subList(half, snapshots.size()));
            if (second == null) return null;
            try {
                var percent = new double[tags.size()];
                for (int i = 0; i < percent.length; i++) {
                    var tag = tags.get(i);
                    percent[i] =
                            100
                                    * distance(locate(tag, first), locate(tag, second))
                                    / distance(tag.position(), new Point3());
                }
                Arrays.sort(percent);
                return new CalibrationRepeatability(
                        percent[percent.length / 2], percent[percent.length * 95 / 100]);
            } finally {
                second.release();
            }
        } finally {
            first.release();
        }
    }

    /**
     * Tags 1 to 4 meters away, evenly spread over the image, as the given calibration sees them.
     */
    private static List<Tag> simulateTags(CameraCalibrationCoefficients cal) {
        var random = new Random(0);
        Size size = cal.resolution;
        var pixels = new Point[4 * TAGS];
        for (int i = 0; i < pixels.length; i++) {
            pixels[i] =
                    new Point(random.nextDouble() * size.width, random.nextDouble() * size.height);
        }
        var rays = undistort(pixels, cal);

        var tags = new ArrayList<Tag>();
        for (int i = 0; i < pixels.length && tags.size() < TAGS; i++) {
            double z = 1 + 3 * random.nextDouble();
            double yaw = 1.6 * random.nextDouble() - 0.8;
            var center = new Point3(rays[i].x * z, rays[i].y * z, z);
            var corners = new Point3[5];
            for (int c = 0; c < 4; c++) {
                var corner = TAG_CORNERS.get(c);
                corners[c] =
                        new Point3(
                                center.x + corner.x * Math.cos(yaw),
                                center.y - corner.y,
                                center.z + corner.x * Math.sin(yaw));
            }
            corners[4] = center;
            var points = project(corners, cal);

            // The lens model may not be invertible at the very edge of a wide angle lens
            boolean usable = Math.hypot(points[4].x - pixels[i].x, points[4].y - pixels[i].y) < 0.5;
            for (int c = 0; c < 4; c++) {
                usable &= points[c].x >= 0 && points[c].x < size.width;
                usable &= points[c].y >= 0 && points[c].y < size.height;
            }
            if (usable) {
                var image = new MatOfPoint2f(points[0], points[1], points[2], points[3]);
                tags.add(new Tag(image, center));
            }
        }
        return tags;
    }

    private static Point[] project(Point3[] points, CameraCalibrationCoefficients cal) {
        return project(points, cal.getCameraIntrinsicsMat(), cal.getDistCoeffsMat());
    }

    private static Point[] project(Point3[] points, Mat cameraMatrix, MatOfDouble distortion) {
        var object = new MatOfPoint3f(points);
        var image = new MatOfPoint2f();
        var zero = new MatOfDouble(0, 0, 0);
        try {
            Calib3d.projectPoints(object, zero, zero, cameraMatrix, distortion, image);
            return image.toArray();
        } finally {
            object.release();
            image.release();
            zero.release();
        }
    }

    private static Point[] undistort(Point[] pixels, CameraCalibrationCoefficients cal) {
        return undistort(
                pixels,
                cal.getIntrinsicsArr(),
                cal.getCameraIntrinsicsMat(),
                cal.getDistCoeffsMat());
    }

    /**
     * Inverts {@link #project} by repeatedly correcting the remaining error. OpenCV's
     * undistortPoints stops while it's still several pixels off for wide angle lenses.
     *
     * @param k the camera matrix's values
     */
    static Point[] undistort(Point[] pixels, double[] k, Mat cameraMatrix, MatOfDouble distortion) {
        var rays = new Point3[pixels.length];
        for (int i = 0; i < rays.length; i++) {
            rays[i] = new Point3((pixels[i].x - k[2]) / k[0], (pixels[i].y - k[5]) / k[4], 1);
        }
        for (int iteration = 0; iteration < UNDISTORT_ITERATIONS; iteration++) {
            var projected = project(rays, cameraMatrix, distortion);
            for (int i = 0; i < rays.length; i++) {
                rays[i].x += (pixels[i].x - projected[i].x) / k[0];
                rays[i].y += (pixels[i].y - projected[i].y) / k[4];
            }
        }
        return Arrays.stream(rays).map(ray -> new Point(ray.x, ray.y)).toArray(Point[]::new);
    }

    private static Point3 locate(Tag tag, CameraCalibrationCoefficients cal) {
        var rotations = new ArrayList<Mat>();
        var translations = new ArrayList<Mat>();
        var object = new MatOfPoint3f();
        object.fromList(TAG_CORNERS);
        Calib3d.solvePnPGeneric(
                object,
                tag.image(),
                cal.getCameraIntrinsicsMat(),
                cal.getDistCoeffsMat(),
                rotations,
                translations,
                false,
                Calib3d.SOLVEPNP_IPPE_SQUARE);
        object.release();
        // Pose ambiguity isn't the calibration's fault, so take the solution that's closest
        Point3 best = null;
        for (var translation : translations) {
            var t = new double[3];
            translation.get(0, 0, t);
            var candidate = new Point3(t);
            if (best == null
                    || distance(candidate, tag.position()) < distance(best, tag.position())) {
                best = candidate;
            }
        }
        rotations.forEach(Mat::release);
        translations.forEach(Mat::release);
        return best;
    }

    private static double distance(Point3 a, Point3 b) {
        double x = a.x - b.x, y = a.y - b.y, z = a.z - b.z;
        return Math.sqrt(x * x + y * y + z * z);
    }
}
