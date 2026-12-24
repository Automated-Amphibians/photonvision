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

import java.nio.file.Path;
import java.util.List;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.Semaphore;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.Point;
import org.opencv.core.Scalar;
import org.opencv.imgproc.Imgproc;
import org.photonvision.common.LoadJNI;
import org.photonvision.vision.calibration.CalibrationRepeatability;
import org.photonvision.vision.calibration.CameraCalibrationCoefficients;
import org.photonvision.vision.camera.QuirkyCamera;
import org.photonvision.vision.frame.Frame;
import org.photonvision.vision.frame.FrameStaticProperties;
import org.photonvision.vision.frame.FrameThresholdType;
import org.photonvision.vision.opencv.CVMat;
import org.photonvision.vision.pipe.impl.Calibrate3dPipe;
import org.photonvision.vision.pipe.impl.Calibrate3dPipe.CalibrationInput;
import org.photonvision.vision.pipeline.UICalibrationData.BoardType;
import org.photonvision.vision.pipeline.UICalibrationData.TrustPoint;

class GuidedCalibrationPipelineTest {
    @TempDir Path temp;

    @BeforeAll
    static void init() throws Exception {
        LoadJNI.loadLibraries();
    }

    /** A pipeline looking at a synthetic 8x8 chessboard, with a clock the test controls. */
    private static class TestPipeline extends Calibrate3dPipeline {
        long now = 1_000_000_000L;

        TestPipeline(boolean guided) {
            settings.boardType = BoardType.CHESSBOARD;
            settings.boardWidth = 8;
            settings.boardHeight = 8;
            settings.autoCalibrate = guided;
            settings.guidedCapture = guided;
        }

        @Override
        protected long captureTimeNanos() {
            return now;
        }

        /** Runs frames 100 ms apart with the board's left edge at the given pixel. */
        void frames(int count, int left) {
            for (int i = 0; i < count; i++) {
                now += 100_000_000L;
                run(boardImage(left, CvType.CV_8UC3));
            }
        }

        void run(Mat image) {
            var frame =
                    new Frame(
                            1,
                            new CVMat(image),
                            new CVMat(),
                            FrameThresholdType.NONE,
                            new FrameStaticProperties(640, 480, 67, null));
            try (var result = run(frame, QuirkyCamera.DefaultCamera)) {
                assertNotNull(result);
            }
        }

        void collectManually(int count) {
            for (int i = 0; i < count; i++) {
                takeSnapshot();
                frames(1, 100);
            }
            assertEquals(count, foundCornersList.size());
        }
    }

    private static Mat boardImage(int left, int type) {
        var image = new Mat(480, 640, type, Scalar.all(255));
        for (int row = 0; row < 8; row++) {
            for (int col = 0; col < 8; col++) {
                if ((row + col) % 2 != 0) continue;
                Imgproc.rectangle(
                        image,
                        new Point(left + col * 35, 80 + row * 35),
                        new Point(left + 34 + col * 35, 114 + row * 35),
                        Scalar.all(0),
                        Imgproc.FILLED);
            }
        }
        return image;
    }

    @Test
    void guidedCaptureTakesNovelViewsOnly() {
        try (var pipeline = new TestPipeline(true)) {
            pipeline.frames(16, 100);
            assertEquals(1, pipeline.getUIState().count);
            assertTrue(pipeline.getUIState().feedback.contains("Similar view"));

            pipeline.frames(10, 200);
            assertEquals(2, pipeline.getUIState().count);

            // Unlike auto capture, returning to an earlier view must not add a duplicate
            pipeline.frames(16, 100);
            assertEquals(2, pipeline.getUIState().count);
            assertEquals(2, pipeline.getUIState().distinctViews);

            // Switching to manual pauses capture
            pipeline.getSettings().autoCalibrate = false;
            pipeline.frames(10, 300);
            assertEquals(2, pipeline.getUIState().count);
        }
    }

    @Test
    void coverageIsReportedForEveryModeAndFollowsRemoval() {
        try (var pipeline = new TestPipeline(false)) {
            pipeline.collectManually(2);
            // The same view twice only counts once
            assertEquals(1, pipeline.getUIState().distinctViews);

            var retained = pipeline.foundCornersList.get(0);
            int revision = pipeline.getDatasetRevision();
            assertTrue(pipeline.removeSnapshot(0));
            assertNotEquals(revision, pipeline.getDatasetRevision());
            assertTrue(retained.inputImage.empty());
            assertFalse(pipeline.removeSnapshot(-1));
            assertFalse(pipeline.removeSnapshot(20));
            assertNull(pipeline.annotateSnapshot(1));
            var annotated = pipeline.annotateSnapshot(0);
            assertEquals(3, annotated.channels());
            annotated.release();

            pipeline.finishCalibration();
            assertEquals(0, pipeline.getUIState().count);
            assertEquals(0, pipeline.getUIState().distinctViews);
        }
    }

    @Test
    void coverageOverlayWorksWithMonochromeInput() {
        try (var pipeline = new TestPipeline(true)) {
            pipeline.getSettings().showObservationCoverage = true;
            for (int i = 0; i < 6; i++) {
                pipeline.now += 100_000_000L;
                pipeline.run(boardImage(100, CvType.CV_8UC1));
            }
            assertEquals(1, pipeline.getUIState().count);
        }
    }

    /** Estimates report how many snapshots they were given, and wait for permission to finish. */
    private static class TrustPipeline extends TestPipeline {
        final Semaphore finish = new Semaphore(0);
        final AtomicInteger started = new AtomicInteger();
        volatile boolean sawCancel = false;

        TrustPipeline() {
            super(false);
        }

        @Override
        protected CalibrationRepeatability estimateTrust(
                CalibrationInput input,
                Calibrate3dPipe.CalibratePipeParams params,
                BooleanSupplier canceled) {
            started.incrementAndGet();
            assertDoesNotThrow(() -> assertTrue(finish.tryAcquire(5, TimeUnit.SECONDS)));
            sawCancel = canceled.getAsBoolean();
            return sawCancel ? null : new CalibrationRepeatability(1.0 / started.get(), 1);
        }

        void collect(int count) {
            for (int i = 0; i < count; i++) {
                takeSnapshot();
                frames(1, 100);
            }
        }

        void awaitIdle() throws InterruptedException {
            for (int i = 0; i < 500 && getUIState().estimatingTrust; i++) Thread.sleep(10);
            assertFalse(getUIState().estimatingTrust);
            // Skip the pause that keeps slow coprocessors responsive
            Thread.sleep(50);
        }
    }

    @Test
    void accuracyIsEstimatedWhileCollecting() throws Exception {
        try (var pipeline = new TrustPipeline()) {
            pipeline.collect(19);
            assertEquals(0, pipeline.started.get());
            assertEquals(20, pipeline.getUIState().nextTrustAt);

            pipeline.finish.release();
            pipeline.collect(1);
            pipeline.awaitIdle();
            var first = pipeline.getUIState();
            assertEquals(List.of(new TrustPoint(20, 1, 1)), first.trustHistory);
            assertEquals(30, first.nextTrustAt);

            // Capturing continues during an estimate, which only covers what it started with
            pipeline.collect(10);
            assertTrue(pipeline.getUIState().estimatingTrust);
            pipeline.collect(5);
            pipeline.finish.release();
            pipeline.awaitIdle();
            var second = pipeline.getUIState();
            assertEquals(35, second.count);
            assertEquals(new TrustPoint(30, 0.5, 1), second.trustHistory.get(1));
            assertEquals(40, second.nextTrustAt);

            // Removing a snapshot shows its effect right away
            pipeline.finish.release();
            pipeline.removeSnapshot(0);
            pipeline.frames(1, 100);
            pipeline.awaitIdle();
            assertEquals(34, pipeline.getUIState().trustHistory.get(2).snapshots());
        }
    }

    @Test
    void estimateOfAnAbandonedSessionIsDropped() throws Exception {
        try (var pipeline = new TrustPipeline()) {
            pipeline.collect(20);
            assertTrue(pipeline.getUIState().estimatingTrust);
            pipeline.finishCalibration();
            pipeline.finish.release();
            pipeline.awaitIdle();
            assertTrue(pipeline.sawCancel);
            assertTrue(pipeline.getUIState().trustHistory.isEmpty());
        }
    }

    @Test
    void sessionEndingMidSolveKeepsSnapshotsUntilTheSolveReturns() throws Exception {
        var entered = new CountDownLatch(1);
        var finish = new CountDownLatch(1);
        try (var pipeline =
                new TestPipeline(false) {
                    @Override
                    protected CameraCalibrationCoefficients solve(CalibrationInput input) {
                        entered.countDown();
                        try {
                            assertTrue(finish.await(5, TimeUnit.SECONDS));
                        } catch (InterruptedException e) {
                            throw new RuntimeException(e);
                        }
                        return null;
                    }
                }) {
            pipeline.collectManually(2);
            var retained = pipeline.foundCornersList.get(0);
            var solve = CompletableFuture.supplyAsync(() -> pipeline.tryCalibration(temp));
            try {
                assertTrue(entered.await(5, TimeUnit.SECONDS));
                assertFalse(pipeline.removeSnapshot(0));
                assertThrows(IllegalStateException.class, () -> pipeline.tryCalibration(temp));
                pipeline.finishCalibration();
                assertFalse(retained.inputImage.empty());
            } finally {
                finish.countDown();
            }
            assertNull(solve.get(5, TimeUnit.SECONDS));
            assertTrue(retained.inputImage.empty());
            assertEquals(0, pipeline.getUIState().count);
        }
    }

    @Test
    void failedSolveDoesNotLockThePipeline() {
        try (var pipeline =
                new TestPipeline(false) {
                    @Override
                    protected CameraCalibrationCoefficients solve(CalibrationInput input) {
                        throw new RuntimeException("solver failed");
                    }
                }) {
            pipeline.collectManually(1);
            assertThrows(RuntimeException.class, () -> pipeline.tryCalibration(temp));
            assertEquals(1, pipeline.foundCornersList.size());
            pipeline.takeSnapshot();
            pipeline.frames(1, 100);
            assertEquals(2, pipeline.foundCornersList.size());
        }
    }
}
