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

import io.avaje.jsonb.Jsonb;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.opencv.core.CvType;
import org.opencv.core.Size;
import org.photonvision.common.LoadJNI;

class CalibrationRepeatabilityTest {
    private static final double[] NORMAL = {0.05, -0.07, 0, 0, 0.01, 0, 0, 0};
    // An actual 120 degree lens
    private static final double[] WIDE = {
        -0.3443, 0.1701, 1.29e-4, 3.08e-5, 0.0437, 0.0231, -0.0265, 0.1424
    };

    @BeforeAll
    static void init() {
        LoadJNI.loadLibraries();
    }

    private static CameraCalibrationCoefficients calibration(double focal, double[] distortion) {
        return new CameraCalibrationCoefficients(
                new Size(1280, 800),
                new JsonMatOfDouble(
                        3,
                        3,
                        CvType.CV_64FC1,
                        new double[] {focal, 0, 640, 0, focal, 400, 0, 0, 1}),
                new JsonMatOfDouble(1, 8, CvType.CV_64FC1, distortion),
                new double[0],
                List.of(),
                new Size(7, 7),
                0.0254,
                CameraLensModel.LENSMODEL_OPENCV,
                null);
    }

    private static List<Integer> snapshots(int count) {
        var ret = new ArrayList<Integer>();
        for (int i = 0; i < count; i++) ret.add(i);
        return ret;
    }

    @Test
    void agreeingHalvesArePerfect() {
        for (var distortion : List.of(NORMAL, WIDE)) {
            var result =
                    CalibrationRepeatability.estimate(
                            snapshots(40),
                            calibration(700, distortion),
                            subset -> calibration(700, distortion));
            assertEquals(0, result.typicalPercent(), 1e-6);
            assertEquals(0, result.edgePercent(), 1e-6);
        }
    }

    @Test
    void reportsTheEffectOnTagPosition() {
        // If the focal length depends on the snapshots by 1%, so does a tag's distance along the
        // camera's axis. Most tags are off to a side, so their total distance changes a bit less
        var result =
                CalibrationRepeatability.estimate(
                        snapshots(40),
                        calibration(900, NORMAL),
                        subset -> calibration(subset.contains(0) ? 900 : 909, NORMAL));
        assertEquals(0.85, result.typicalPercent(), 0.1);
        assertTrue(result.edgePercent() >= result.typicalPercent());
    }

    @Test
    void noticesDriftDuringTheSession() {
        // Random halves of a session that changed gradually look alike; its two ends don't
        var result =
                CalibrationRepeatability.estimate(
                        snapshots(60),
                        calibration(900, NORMAL),
                        subset ->
                                calibration(
                                        Collections.max(subset) < 30
                                                ? 900
                                                : Collections.min(subset) >= 30 ? 918 : 909,
                                        NORMAL));
        assertEquals(1.7, result.typicalPercent(), 0.2);
    }

    @Test
    void unknownWithoutTwoUsableHalves() {
        var full = calibration(900, NORMAL);
        assertNull(CalibrationRepeatability.estimate(snapshots(19), full, subset -> full));
        assertNull(CalibrationRepeatability.estimate(snapshots(40), full, subset -> null));
    }

    @Test
    void isSavedWithTheCalibration() {
        var type = Jsonb.instance().type(CameraCalibrationCoefficients.class);
        var calibration = calibration(900, NORMAL);
        assertNull(type.fromJson(type.toJson(calibration)).repeatability);

        calibration.repeatability = new CalibrationRepeatability(0.5, 1.5);
        assertEquals(
                calibration.repeatability, type.fromJson(type.toJson(calibration)).repeatability);
        assertEquals(
                calibration.repeatability, calibration.cloneWithoutObservations().repeatability);

        // Saved before this existed
        String old =
                type.toJson(calibration(900, NORMAL)).replaceAll(",\"repeatability\":null", "");
        assertNull(type.fromJson(old).repeatability);
    }
}
