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

package org.photonvision.vision.focus;

import static org.junit.jupiter.api.Assertions.*;

import io.avaje.jsonb.Jsonb;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.opencv.core.Core;
import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.Point;
import org.opencv.core.Rect;
import org.opencv.core.Scalar;
import org.opencv.core.Size;
import org.opencv.imgproc.Imgproc;
import org.opencv.objdetect.Objdetect;
import org.photonvision.common.LoadJNI;
import org.photonvision.vision.camera.QuirkyCamera;
import org.photonvision.vision.focus.FocusTracker.State;
import org.photonvision.vision.focus.MarkerEdgeMeter.Marker;
import org.photonvision.vision.focus.MarkerEdgeMeter.Measurement;
import org.photonvision.vision.frame.Frame;
import org.photonvision.vision.frame.FrameStaticProperties;
import org.photonvision.vision.frame.FrameThresholdType;
import org.photonvision.vision.opencv.CVMat;
import org.photonvision.vision.pipeline.FocusPipeline;

class FocusAssistantTest {
    private static final double DIAGONAL = 1000;

    @BeforeAll
    static void init() {
        LoadJNI.loadLibraries();
    }

    /** Slightly rotated markers in the middle of a gray scene. */
    private static Mat scene(int dictionary, int count, int side, double blur) {
        var image = new Mat(480, 640, CvType.CV_8UC1, Scalar.all(200));
        for (int i = 0; i < count; i++) {
            var marker = new Mat();
            Objdetect.generateImageMarker(
                    Objdetect.getPredefinedDictionary(dictionary), i, side, marker, 1);
            Core.add(marker, Scalar.all(30), marker);
            Core.min(marker, Scalar.all(200), marker);
            var target = image.submat(new Rect(120 + i * (side + side / 2), 170, side, side));
            marker.copyTo(target);
            target.release();
            marker.release();
        }
        var rotation = Imgproc.getRotationMatrix2D(new Point(320, 240), 7, 1);
        Imgproc.warpAffine(
                image,
                image,
                rotation,
                image.size(),
                Imgproc.INTER_AREA,
                Core.BORDER_CONSTANT,
                Scalar.all(200));
        rotation.release();
        if (blur > 0) Imgproc.GaussianBlur(image, image, new Size(0, 0), blur);
        return image;
    }

    private static double width(MarkerEdgeMeter meter, Mat image) {
        try {
            return meter.measure(image).edgeWidth();
        } finally {
            image.release();
        }
    }

    @Test
    void widthRisesWithBlur() {
        for (int dictionary : new int[] {Objdetect.DICT_4X4_1000, Objdetect.DICT_APRILTAG_36h11}) {
            var meter = new MarkerEdgeMeter();
            // The meter looks for one other kind of marker per frame
            for (int i = 0; i < 5; i++) width(meter, scene(dictionary, 4, 60, 0));
            double previous = 0;
            for (double blur : new double[] {0.6, 0.9, 1.3, 2, 3}) {
                double width = width(meter, scene(dictionary, 4, 60, blur));
                assertTrue(width > previous * 1.05, blur + " px blur measured " + width);
                previous = width;
            }
        }
    }

    @Test
    void lightingAndNoiseBarelyMatter() {
        var meter = new MarkerEdgeMeter();
        double reference = width(meter, scene(Objdetect.DICT_4X4_1000, 4, 60, 1));

        var dim = scene(Objdetect.DICT_4X4_1000, 4, 60, 1);
        dim.convertTo(dim, -1, 0.4);
        assertEquals(reference, width(meter, dim), 0.05 * reference);

        var noisy = scene(Objdetect.DICT_4X4_1000, 4, 60, 1);
        var noise = new Mat(noisy.size(), CvType.CV_8UC1);
        Core.randn(noise, 20, 5);
        Core.add(noisy, noise, noisy);
        noise.release();
        assertEquals(reference, width(meter, noisy), 0.05 * reference);
    }

    @Test
    void reportsWhatItCannotMeasure() {
        var meter = new MarkerEdgeMeter();
        var blank = new Mat(480, 640, CvType.CV_8UC1, Scalar.all(120));
        assertTrue(meter.measure(blank).markers().isEmpty());
        blank.release();

        var small = scene(Objdetect.DICT_4X4_1000, 4, 20, 0);
        var measurement = meter.measure(small);
        small.release();
        if (!measurement.markers().isEmpty()) assertTrue(Double.isNaN(measurement.edgeWidth()));

        var bright = scene(Objdetect.DICT_4X4_1000, 4, 60, 1);
        bright.convertTo(bright, -1, 1.6);
        assertTrue(meter.measure(bright).tooBright());
        bright.release();
    }

    /** Feeds a tracker frames of a four marker target, 50 ms apart. */
    private static class Session {
        final FocusTracker tracker = new FocusTracker();
        long now = 0;

        FocusTracker.Status show(double seconds, double width, double x) {
            return show(seconds, width, x, 4);
        }

        FocusTracker.Status show(double seconds, double width, double x, int count) {
            var markers = new ArrayList<Marker>();
            for (int i = 0; i < count; i++) markers.add(new Marker(i, x + 80 * i, 200, 50));
            return feed(seconds, new Measurement("4x4 board", markers, width, false));
        }

        FocusTracker.Status cover(double seconds) {
            return feed(seconds, new Measurement(null, List.of(), Double.NaN, false));
        }

        private FocusTracker.Status feed(double seconds, Measurement measurement) {
            FocusTracker.Status status = null;
            for (int i = 0; i < Math.round(seconds * 20); i++) {
                now += 50_000_000L;
                status = tracker.update(measurement, DIAGONAL, now);
            }
            return status;
        }
    }

    @Test
    void readingsWaitForTheHandToLeave() {
        var session = new Session();
        assertEquals(State.SETTLING, session.show(0.8, 3, 100).state());
        var first = session.show(0.5, 3, 100);
        assertEquals(State.READY, first.state());
        assertEquals(3, first.edgeWidth());
        assertTrue(first.atBest());

        // The last reading stays up, unchanged, while the lens is covered
        var covered = session.cover(2);
        assertEquals(State.NO_TARGET, covered.state());
        assertEquals(3, covered.edgeWidth());
        // The first frames afterwards don't count yet
        assertEquals(3, session.show(0.5, 2.5, 103).edgeWidth());

        var sharper = session.show(1, 2.5, 103);
        assertEquals(2.5, sharper.best());
        assertTrue(sharper.atBest());

        session.cover(1);
        var past = session.show(1.5, 2.8, 101);
        assertEquals(State.READY, past.state());
        assertEquals(2.8, past.edgeWidth());
        assertEquals(2.5, past.best());
        assertFalse(past.atBest());
    }

    @Test
    void movingTargetIsNotMeasured() {
        var session = new Session();
        for (int i = 0; i < 60; i++) {
            var status = session.show(0.05, 3, 100 + i);
            assertEquals(i < 40 ? State.SETTLING : State.MOVING, status.state());
            assertNull(status.edgeWidth());
            // Still shows that it's working
            assertEquals(3, status.roughWidth());
        }
        assertEquals(State.READY, session.show(1.2, 3, 200).state());
    }

    @Test
    void misdetectedMarkerIsNotMotion() {
        var session = new Session();
        session.show(0.6, 3, 100);
        var markers = new ArrayList<Marker>();
        for (int i = 0; i < 4; i++) markers.add(new Marker(i, 100 + 80 * i, 200, 50));
        markers.add(new Marker(2, 900, 700, 50));
        session.feed(0.05, new Measurement("4x4 board", markers, 3, false));
        assertEquals(State.READY, session.show(0.5, 3, 100).state());
    }

    @Test
    void reportsHowOldTheReadingIs() {
        var session = new Session();
        assertNull(session.show(0.5, 3, 100).readingAgeMs());
        assertEquals(0.5, session.show(0.05, 3, 100).progress(), 1e-6);
        assertEquals(0, session.show(1, 3, 100).readingAgeMs());
        assertEquals(2000, session.cover(2).readingAgeMs());
    }

    @Test
    void boardReplacesSmallerTagInView() {
        var meter = new MarkerEdgeMeter();
        var image = scene(Objdetect.DICT_APRILTAG_36h11, 1, 50, 0.6);
        for (int i = 0; i < 5; i++) meter.measure(image);
        assertEquals("AprilTag", meter.measure(image).family());

        var board = scene(Objdetect.DICT_4X4_1000, 4, 50, 0.6);
        var lower = image.submat(new Rect(0, 300, 640, 180));
        var markers = board.submat(new Rect(0, 130, 640, 180));
        markers.copyTo(lower);
        for (int i = 0; i < 60; i++) meter.measure(image);
        assertEquals("4x4 board", meter.measure(image).family());
        for (var mat : List.of(markers, lower, board, image)) mat.release();
    }

    @Test
    void bestOnlyAppliesToTheSameView() {
        var session = new Session();
        session.show(1.5, 2, 100);

        // Partly covered: the remaining markers must not replace the reading
        var partly = session.show(2, 1.5, 100, 2);
        assertEquals(State.TARGET_CHANGED, partly.state());
        assertEquals(2, partly.best());
        assertEquals(2, session.show(1.5, 2, 100).best());

        // Moved for good
        assertEquals(State.TARGET_CHANGED, session.show(2, 3, 400).state());
        var moved = session.show(3, 3, 400);
        assertEquals(State.READY, moved.state());
        assertEquals(3, moved.best());

        session.tracker.reset();
        assertEquals(3.5, session.show(1.5, 3.5, 400).best());
    }

    @Test
    void statusReachesTheUi() {
        String json =
                Jsonb.instance()
                        .toJson(
                                new FocusTracker.Status(
                                        State.SETTLING,
                                        0.5,
                                        null,
                                        null,
                                        null,
                                        null,
                                        2.5,
                                        false,
                                        true,
                                        4));
        assertTrue(json.contains("\"state\":\"SETTLING\""), json);
        assertTrue(json.contains("\"best\":2.5"), json);
        assertFalse(json.contains("edgeWidth"), json);
    }

    @Test
    void pipelineMeasuresColorAndMonochromeFrames() {
        try (var pipeline = new FocusPipeline()) {
            for (int type : new int[] {CvType.CV_8UC1, CvType.CV_8UC3}) {
                var image = scene(Objdetect.DICT_4X4_1000, 4, 60, 1);
                if (type == CvType.CV_8UC3) {
                    Imgproc.cvtColor(image, image, Imgproc.COLOR_GRAY2BGR);
                }
                var frame =
                        new Frame(
                                1,
                                new CVMat(image),
                                new CVMat(),
                                FrameThresholdType.NONE,
                                new FrameStaticProperties(640, 480, 67, null));
                try (var result = pipeline.run(frame, QuirkyCamera.DefaultCamera)) {
                    assertEquals(4, result.assistant.markers());
                    assertEquals(State.SETTLING, result.assistant.state());
                }
            }
        }
    }
}
