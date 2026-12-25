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

package org.photonvision.vision.pipeline;

import static org.junit.jupiter.api.Assertions.*;

import java.util.ArrayList;
import java.util.List;
import org.ejml.simple.SimpleMatrix;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.opencv.calib3d.Calib3d;
import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.MatOfDouble;
import org.opencv.core.MatOfPoint2f;
import org.opencv.core.MatOfPoint3f;
import org.opencv.core.Point;
import org.opencv.core.Point3;
import org.opencv.core.Size;
import org.opencv.imgproc.Imgproc;
import org.photonvision.common.LoadJNI;
import org.photonvision.estimation.OpenCVHelp;
import org.photonvision.vision.calibration.CameraCalibrationCoefficients;
import org.photonvision.vision.calibration.CameraLensModel;
import org.photonvision.vision.calibration.JsonMatOfDouble;
import org.photonvision.vision.pipe.CVPipe;
import org.photonvision.vision.pipe.impl.ArucoPoseEstimatorPipe;
import org.photonvision.vision.pipe.impl.PoseEstimatorPipeParams;
import org.photonvision.vision.pipe.impl.UmichPoseEstimatorPipe;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N8;
import org.wpilib.vision.apriltag.AprilTagDetection;
import org.wpilib.vision.apriltag.AprilTagPoseEstimate;

/** Checks that poses are right everywhere in the image of a camera with a wide angle lens. */
public class WideAnglePoseTest {
    private static final double TAG_WIDTH = 0.1651;
    // From a real OV9281 with a ~120 degree lens
    private static final double[] INTRINSICS = {692.25, 0, 682.99, 0, 692.06, 433.18, 0, 0, 1};
    private static final double[] DISTORTION = {
        -0.344678, 0.173512, 0.000121, 0.000029, 0.043925, 0.022719, -0.023315, 0.143775
    };

    private CameraCalibrationCoefficients calibration;

    @BeforeAll
    public static void loadLibraries() {
        LoadJNI.loadLibraries();
    }

    @BeforeEach
    public void createCalibration() {
        calibration =
                new CameraCalibrationCoefficients(
                        new Size(1280, 800),
                        new JsonMatOfDouble(3, 3, CvType.CV_64FC1, INTRINSICS),
                        new JsonMatOfDouble(1, 8, CvType.CV_64FC1, DISTORTION),
                        new double[2],
                        List.of(),
                        new Size(8, 8),
                        0.0254,
                        CameraLensModel.LENSMODEL_OPENCV,
                        null);
    }

    @AfterEach
    public void releaseCalibration() {
        calibration.release();
    }

    /** Corners are in the order the detectors return them: BL, BR, TR, TL. Z is forward. */
    private record Tag(Point3 center, Point3[] corners, Point[] pixels) {}

    /** Slightly turned tags at 3 meters, in a grid that reaches into the corners of the image. */
    private List<Tag> createTags() {
        double yaw = 0.35;
        double[][] signs = {{-1, 1}, {1, 1}, {1, -1}, {-1, -1}};
        var tags = new ArrayList<Tag>();
        for (double x : new double[] {-3.4, -2, 0, 2, 3}) {
            for (double y : new double[] {-1.9, -1, 0, 1, 1.6}) {
                var corners = new Point3[4];
                for (int i = 0; i < 4; i++) {
                    double across = signs[i][0] * TAG_WIDTH / 2;
                    corners[i] =
                            new Point3(
                                    x + across * Math.cos(yaw),
                                    y + signs[i][1] * TAG_WIDTH / 2,
                                    3 + across * Math.sin(yaw));
                }
                var pixels = project(corners);
                for (var p : pixels) {
                    assertTrue(p.x > 0 && p.x < 1280 && p.y > 0 && p.y < 800, "Not in view: " + p);
                }
                tags.add(new Tag(new Point3(x, y, 3), corners, pixels));
            }
        }
        return tags;
    }

    private Point[] project(Point3[] points) {
        var object = new MatOfPoint3f(points);
        var zero = new MatOfDouble(0, 0, 0);
        var image = new MatOfPoint2f();
        Calib3d.projectPoints(
                object,
                zero,
                zero,
                calibration.getCameraIntrinsicsMat(),
                calibration.getDistCoeffsMat(),
                image);
        var pixels = image.toArray();
        object.release();
        zero.release();
        image.release();
        return pixels;
    }

    private static void assertClose(Point3 expected, double x, double y, double z) {
        var error = Math.hypot(Math.hypot(x - expected.x, y - expected.y), z - expected.z);
        assertTrue(error < 0.003, "Tag at " + expected + " is off by " + error + " m");
    }

    private static double[] findHomography(Point[] pixels) {
        var from =
                new MatOfPoint2f(
                        new Point(-1, 1), new Point(1, 1), new Point(1, -1), new Point(-1, -1));
        var to = new MatOfPoint2f(pixels);
        var homography = Imgproc.getPerspectiveTransform(from, to);
        var values = new double[9];
        homography.get(0, 0, values);
        from.release();
        to.release();
        homography.release();
        return values;
    }

    private void checkSingleTag(
            CVPipe<AprilTagDetection, AprilTagPoseEstimate, PoseEstimatorPipeParams> pipe) {
        pipe.setParams(new PoseEstimatorPipeParams(calibration, TAG_WIDTH, 40));
        for (var tag : createTags()) {
            var corners = new double[8];
            for (int i = 0; i < 4; i++) {
                corners[i * 2] = tag.pixels[i].x;
                corners[i * 2 + 1] = tag.pixels[i].y;
            }
            var detection =
                    new AprilTagDetection(
                            "tag36h11",
                            1,
                            0,
                            100,
                            findHomography(tag.pixels),
                            tag.pixels[0].x,
                            tag.pixels[0].y,
                            corners);
            var estimate = pipe.run(detection).output;
            var pose = estimate.error1 <= estimate.error2 ? estimate.pose1 : estimate.pose2;
            assertClose(tag.center, pose.getX(), pose.getY(), pose.getZ());
        }
        pipe.release();
    }

    @Test
    public void umichEstimator() {
        checkSingleTag(new UmichPoseEstimatorPipe());
    }

    @Test
    public void arucoEstimator() {
        checkSingleTag(new ArucoPoseEstimatorPipe());
    }

    @Test
    public void multiTag() {
        Matrix<N8, N1> distortion = new Matrix<>(new SimpleMatrix(8, 1, true, DISTORTION));
        var tags = createTags();
        for (int i = 0; i + 1 < tags.size(); i++) {
            var object = new ArrayList<Translation3d>();
            var pixels = new ArrayList<Point>();
            for (var tag : List.of(tags.get(i), tags.get(i + 1))) {
                for (var corner : tag.corners) {
                    object.add(new Translation3d(corner.z, -corner.x, -corner.y));
                }
                pixels.addAll(List.of(tag.pixels));
            }
            var result =
                    OpenCVHelp.solvePNP_SQPNP(
                                    calibration.cameraIntrinsics.getAsWpilibMat(),
                                    distortion,
                                    object,
                                    pixels.toArray(Point[]::new))
                            .orElseThrow();
            // The camera is at the origin, so that's what the solver should find
            assertEquals(0, result.best.getTranslation().getNorm(), 0.01);
            assertEquals(0, result.bestReprojErr, 0.01);
        }
    }

    @Test
    public void iterative() {
        double w = TAG_WIDTH / 2;
        var object =
                new MatOfPoint3f(
                        new Point3(-w, w, 0),
                        new Point3(w, w, 0),
                        new Point3(w, -w, 0),
                        new Point3(-w, -w, 0));
        for (var tag : createTags()) {
            var image = new MatOfPoint2f(tag.pixels);
            var rvec = new Mat();
            var tvec = new Mat();
            assertTrue(
                    OpenCVHelp.solvePNP_ITERATIVE(
                            object,
                            image,
                            calibration.getCameraIntrinsicsMat(),
                            calibration.getDistCoeffsMat(),
                            rvec,
                            tvec));
            assertClose(tag.center, tvec.get(0, 0)[0], tvec.get(1, 0)[0], tvec.get(2, 0)[0]);
            image.release();
            rvec.release();
            tvec.release();
        }
        object.release();
    }
}
