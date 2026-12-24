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

import static org.junit.jupiter.api.Assertions.*;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.function.Function;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.opencv.calib3d.Calib3d;
import org.opencv.core.CvType;
import org.opencv.core.MatOfDouble;
import org.opencv.core.MatOfPoint2f;
import org.opencv.core.MatOfPoint3f;
import org.opencv.core.Point;
import org.opencv.core.Point3;
import org.opencv.core.Size;
import org.photonvision.common.LoadJNI;
import org.photonvision.vision.calibration.ShotAdvisor.Advice;
import org.photonvision.vision.calibration.ShotAdvisor.Tilt;
import org.photonvision.vision.pipe.impl.FindBoardCornersPipe.FindBoardCornersPipeResult;

class ShotAdvisorTest {
    private static final Size SIZE = new Size(1280, 800);
    private static final double GRID = 0.0254;
    private static final double FOCAL = 900;
    private static final long SECOND = 1_000_000_000L;

    @BeforeAll
    static void init() {
        LoadJNI.loadLibraries();
    }

    private static CameraCalibrationCoefficients calibration() {
        return new CameraCalibrationCoefficients(
                SIZE,
                new JsonMatOfDouble(
                        3,
                        3,
                        CvType.CV_64FC1,
                        new double[] {FOCAL, 0, 640, 0, FOCAL, 400, 0, 0, 1}),
                new JsonMatOfDouble(
                        1, 8, CvType.CV_64FC1, new double[] {0.05, -0.07, 0, 0, 0.01, 0, 0, 0}),
                new double[0],
                List.of(),
                new Size(7, 7),
                GRID,
                CameraLensModel.LENSMODEL_OPENCV,
                null);
    }

    /** A snapshot of the board around a point in the image, turned about the x and y axes. */
    private static FindBoardCornersPipeResult snapshot(
            double x, double y, double size, double aboutX, double aboutY) {
        double z = FOCAL * 6 * GRID / (size * SIZE.height);
        var object = new MatOfPoint3f();
        var points = new ArrayList<Point3>();
        for (int i = 0; i < 49; i++) {
            points.add(new Point3((i % 7 - 3) * GRID, (i / 7 - 3) * GRID, 0));
        }
        object.fromList(points);
        var image = new MatOfPoint2f();
        var calibration = calibration();
        Calib3d.projectPoints(
                object,
                new MatOfDouble(aboutX, aboutY, 0),
                new MatOfDouble(
                        (x - 0.5) * SIZE.width / FOCAL * z, (y - 0.5) * SIZE.height / FOCAL * z, z),
                calibration.getCameraIntrinsicsMat(),
                calibration.getDistCoeffsMat(),
                image);
        calibration.release();
        return new FindBoardCornersPipeResult(SIZE, object, image, 0, null);
    }

    private static FindBoardCornersPipeResult matching(Advice advice) {
        double tilt = PoseAdvisor.TILT_RADIANS;
        return snapshot(
                advice.x(),
                advice.y(),
                advice.size(),
                advice.tilt().aboutX * tilt,
                advice.tilt().aboutY * tilt);
    }

    private static List<FindBoardCornersPipeResult> flatSnapshots(int count) {
        var ret = new ArrayList<FindBoardCornersPipeResult>();
        for (int i = 0; i < count; i++) {
            ret.add(snapshot(0.35 + 0.1 * (i % 4), 0.4 + 0.1 * (i / 4 % 3), 0.4, 0, 0));
        }
        return ret;
    }

    private static final Function<List<FindBoardCornersPipeResult>, CameraCalibrationCoefficients>
            SOLVER = snapshots -> calibration();

    @Test
    void asksForTiltAfterFlatViews() {
        try (var advisor = new ShotAdvisor(7, 7, GRID)) {
            assertNull(advisor.update(flatSnapshots(7), SOLVER, 0));
            var advice = advisor.update(flatSnapshots(12), SOLVER, 0);
            assertNotEquals(Tilt.NONE, advice.tilt());
            assertEquals(4, advice.outline().size());
        }
    }

    @Test
    void outlineShowsWhichEdgeIsFarther() {
        var calibration = calibration();
        try (var poses = new PoseAdvisor(calibration, 7, 7, GRID)) {
            var known = poses.prior();
            for (var snapshot : flatSnapshots(12)) {
                known =
                        known.plus(
                                poses.describe(snapshot.objectPoints, snapshot.imagePoints)
                                        .information());
            }
            var seen = new HashSet<Tilt>();
            var exclude = new ArrayList<Advice>();
            Advice advice;
            while ((advice = poses.advise(known, exclude)) != null) {
                exclude.add(advice);
                seen.add(advice.tilt());

                // Corners are in the order top left, top right, bottom right, bottom left
                var o = advice.outline();
                for (var corner : o) {
                    assertTrue(corner.x > -0.04 && corner.x < 1.04, advice.toString());
                    assertTrue(corner.y > -0.04 && corner.y < 1.04, advice.toString());
                }
                double top = length(o.get(0), o.get(1)), bottom = length(o.get(3), o.get(2));
                double left = length(o.get(0), o.get(3)), right = length(o.get(1), o.get(2));
                switch (advice.tilt()) {
                    case TOP_AWAY -> assertTrue(top < 0.9 * bottom);
                    case BOTTOM_AWAY -> assertTrue(bottom < 0.9 * top);
                    case LEFT_AWAY -> assertTrue(left < 0.9 * right);
                    case RIGHT_AWAY -> assertTrue(right < 0.9 * left);
                    case NONE -> assertEquals(1, top / bottom, 0.1);
                }

                // Doing exactly that has to count, and doing it the other way round must not
                var view = matching(advice);
                var description = poses.describe(view.objectPoints, view.imagePoints);
                assertTrue(PoseAdvisor.matches(advice, description), advice.toString());
                if (advice.tilt() != Tilt.NONE) {
                    double tilt = PoseAdvisor.TILT_RADIANS;
                    var wrong =
                            snapshot(
                                    advice.x(),
                                    advice.y(),
                                    advice.size(),
                                    -advice.tilt().aboutX * tilt,
                                    -advice.tilt().aboutY * tilt);
                    assertFalse(
                            PoseAdvisor.matches(
                                    advice, poses.describe(wrong.objectPoints, wrong.imagePoints)));
                }
            }
            assertTrue(exclude.size() > 30);
            assertEquals(5, seen.size());
        } finally {
            calibration.release();
        }
    }

    private static double length(Point a, Point b) {
        return Math.hypot((a.x - b.x) * SIZE.width, (a.y - b.y) * SIZE.height);
    }

    @Test
    void adviceStaysUntilFollowed() {
        try (var advisor = new ShotAdvisor(7, 7, GRID)) {
            var snapshots = flatSnapshots(12);
            var first = advisor.update(snapshots, SOLVER, 0);

            // Something else on the way there, even if that comes with a new calibration
            for (int i = 0; i < 10; i++) snapshots.add(snapshot(0.5, 0.5, 0.3, 0, 0));
            assertEquals(first, advisor.update(snapshots, SOLVER, 5 * SECOND));

            snapshots.add(matching(first));
            var second = advisor.update(snapshots, SOLVER, 6 * SECOND);
            assertNotEquals(first, second);

            // Can't reach it: suggest something else after a while
            assertEquals(second, advisor.update(snapshots, SOLVER, 17 * SECOND));
            var third = advisor.update(snapshots, SOLVER, 19 * SECOND);
            assertNotEquals(second, third);
            assertNotEquals(first, third);
        }
    }

    @Test
    void worksWithoutACalibrationAtFirst() {
        try (var advisor = new ShotAdvisor(7, 7, GRID)) {
            assertNull(advisor.update(flatSnapshots(12), subset -> null, 0));
            assertNotNull(advisor.update(flatSnapshots(12), SOLVER, SECOND));
        }
    }
}
