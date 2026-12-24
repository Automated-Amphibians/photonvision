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

import java.awt.Color;
import java.nio.file.Path;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.concurrent.locks.ReentrantLock;
import java.util.function.BooleanSupplier;
import java.util.stream.DoubleStream;
import org.opencv.core.Core;
import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.MatOfInt;
import org.opencv.core.MatOfPoint2f;
import org.opencv.core.MatOfPoint3f;
import org.opencv.core.Point;
import org.opencv.core.Scalar;
import org.opencv.imgproc.Imgproc;
import org.photonvision.common.dataflow.DataChangeService;
import org.photonvision.common.dataflow.events.OutgoingUIEvent;
import org.photonvision.common.logging.LogGroup;
import org.photonvision.common.logging.Logger;
import org.photonvision.common.util.ColorHelper;
import org.photonvision.common.util.SerializationUtils;
import org.photonvision.vision.calibration.BoardObservation;
import org.photonvision.vision.calibration.CalibrationRepeatability;
import org.photonvision.vision.calibration.CameraCalibrationCoefficients;
import org.photonvision.vision.calibration.GuidedCalibrationCapture;
import org.photonvision.vision.calibration.GuidedCalibrationMetrics;
import org.photonvision.vision.calibration.ShotAdvisor;
import org.photonvision.vision.calibration.ShotAdvisor.Advice;
import org.photonvision.vision.frame.Frame;
import org.photonvision.vision.frame.FrameStaticProperties;
import org.photonvision.vision.frame.FrameThresholdType;
import org.photonvision.vision.opencv.CVMat;
import org.photonvision.vision.opencv.ImageRotationMode;
import org.photonvision.vision.pipe.CVPipe.CVPipeResult;
import org.photonvision.vision.pipe.impl.CalculateFPSPipe;
import org.photonvision.vision.pipe.impl.Calibrate3dPipe;
import org.photonvision.vision.pipe.impl.Calibrate3dPipe.CalibrationInput;
import org.photonvision.vision.pipe.impl.FindBoardCornersPipe;
import org.photonvision.vision.pipe.impl.FindBoardCornersPipe.FindBoardCornersPipeResult;
import org.photonvision.vision.pipeline.UICalibrationData.TrustPoint;
import org.photonvision.vision.pipeline.result.CVPipelineResult;
import org.photonvision.vision.pipeline.result.CalibrationPipelineResult;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.util.Pair;

public class Calibrate3dPipeline
        extends CVPipeline<CVPipelineResult, Calibration3dPipelineSettings> {
    // For logging
    private static final Logger logger = new Logger(Calibrate3dPipeline.class, LogGroup.General);

    // Find board corners decides internally between opencv and mrgingham
    private final FindBoardCornersPipe findBoardCornersPipe = new FindBoardCornersPipe();
    private final Calibrate3dPipe calibrate3dPipe = new Calibrate3dPipe();
    private final CalculateFPSPipe calculateFPSPipe = new CalculateFPSPipe();

    // Getter methods have been set for calibrate and takeSnapshot
    private volatile boolean takeSnapshot = false;

    // Percentage of the image diagonal the board must move before a new snapshot is captured
    private static final double MIN_MOVEMENT_FRACTION = 0.05;

    // Opacity of the red tint drawn over the exclusion zone's interior
    private static final double TINT_ALPHA = 0.3;

    // Percentage of the image diagonal that the board can move for it to be considered stable
    private static final double STABILITY_FRACTION = 0.01;

    // Number of frames used to calculate stability
    private static final int STABILITY_WINDOW = 3;

    private final ArrayDeque<Point> recentCentroids = new ArrayDeque<>();

    private Point lastSnapshotCentroid = null;

    // Progress hint for the UI during auto calibration: null when no board is visible
    private Boolean movedFarEnough = null;

    // Output of the corners
    public final List<FindBoardCornersPipeResult> foundCornersList;

    /// Output of the calibration, getter method is set for this.
    private CVPipeResult<CameraCalibrationCoefficients> calibrationOutput;

    private volatile boolean calibrating = false;

    // Set when a session ends mid-solve; the solver still owns the snapshots until it returns
    private boolean clearAfterSolve = false;

    // Describes every retained snapshot, and selects new ones when guided capture is on. Entries
    // stay parallel to foundCornersList.
    private final GuidedCalibrationCapture capture = new GuidedCalibrationCapture();

    private static final long GUIDED_BROADCAST_NANOS = 200_000_000L;
    private long lastBroadcastNanos = 0;
    private String feedback = "";

    // Incremented whenever the set of snapshots changes
    private int datasetRevision = 0;

    // How the accuracy develops while collecting snapshots, estimated in the background
    private static final int TRUST_INTERVAL = 10;
    // Leave most of a slow coprocessor's time for finding boards
    private static final int TRUST_REST_FACTOR = 2;
    private final List<TrustPoint> trustHistory = new ArrayList<>();
    // Single estimates vary a lot, so judge by the median of the latest ones. Keep in sync with
    // photon-client's lib/CalibrationTrust.ts
    private static final int TRUST_SMOOTHING = 3;
    private int changesSinceTrust = 0;
    private boolean estimatingTrust = false;
    private long trustEarliestNanos = Long.MIN_VALUE;
    // Incremented to make a running estimate give up
    private volatile int trustGeneration = 0;
    private final ReentrantLock solverLock = new ReentrantLock();

    // Which pose to ask for next in guided mode, also worked out in the background
    private static final long ADVICE_INTERVAL_NANOS = 1_000_000_000L;
    private Advice advice = null;
    private boolean advising = false;
    private int advisedRevision = -1;
    private long advisedNanos = 0;
    // Only used by the thread that's currently advising
    private ShotAdvisor shotAdvisor = null;
    private int shotAdvisorGeneration = -1;

    private static final FrameThresholdType PROCESSING_TYPE = FrameThresholdType.NONE;

    public Calibrate3dPipeline() {
        super(PROCESSING_TYPE);
        this.settings = new Calibration3dPipelineSettings();
        this.foundCornersList = new ArrayList<>();
    }

    @Override
    protected void setPipeParamsImpl() {
        findBoardCornersPipe.setParams(
                new FindBoardCornersPipe.FindCornersPipeParams(
                        settings.boardHeight,
                        settings.boardWidth,
                        settings.boardType,
                        settings.tagFamily,
                        settings.gridSize,
                        settings.markerSize,
                        settings.streamingFrameDivisor,
                        settings.useOldPattern));

        calibrate3dPipe.setParams(
                new Calibrate3dPipe.CalibratePipeParams(
                        settings.boardHeight,
                        settings.boardWidth,
                        settings.gridSize,
                        settings.useMrCal));
    }

    @Override
    protected CVPipelineResult process(Frame frame, Calibration3dPipelineSettings settings) {
        Mat inputColorMat = frame.colorImage.getMat();

        if (this.calibrating || inputColorMat.empty()) {
            return new CVPipelineResult(frame.sequenceID, 0, 0, null, frame);
        }

        if (getSettings().inputImageRotationMode != ImageRotationMode.DEG_0) {
            // All this calibration assumes zero rotation. If we want a rotation, it should be
            // applied at the output
            logger.error(
                    "Input image rotation was non-zero! Calibration wasn't designed to deal with this. Attempting to manually change back to zero");
            getSettings().inputImageRotationMode = ImageRotationMode.DEG_0;
            return new CVPipelineResult(frame.sequenceID, 0, 0, List.of(), frame);
        }

        long sumPipeNanosElapsed = 0L;

        // Check if the frame has chessboard corners
        var outputColorCVMat = new CVMat();
        if (inputColorMat.channels() == 1) {
            Imgproc.cvtColor(inputColorMat, outputColorCVMat.getMat(), Imgproc.COLOR_GRAY2BGR);
        } else {
            inputColorMat.copyTo(outputColorCVMat.getMat());
        }

        FindBoardCornersPipeResult findBoardResult =
                findBoardCornersPipe.run(Pair.of(inputColorMat, outputColorCVMat.getMat())).output;

        List<List<Point>> corners;
        synchronized (this) {
            // A solve may have started while we were looking for the board
            if (!calibrating) {
                updateDataset(findBoardResult, inputColorMat, settings);
                startTrustEstimate();
                startAdvising();
            }
            drawOverlays(findBoardResult, outputColorCVMat.getMat(), settings);

            // Only retained detections have an image
            if (findBoardResult != null && findBoardResult.inputImage == null) {
                findBoardResult.release();
            }
            corners = getCornersList();
        }

        var fpsResult = calculateFPSPipe.run(null);
        var fps = fpsResult.output;

        frame.release();

        // Return the drawn chessboard if corners are found, if not, then return the
        // input image.
        return new CalibrationPipelineResult(
                frame.sequenceID,
                sumPipeNanosElapsed,
                fps, // Unused but here in case
                new Frame(
                        frame.sequenceID,
                        new CVMat(),
                        outputColorCVMat,
                        FrameThresholdType.NONE,
                        frame.frameStaticProperties),
                corners);
    }

    /** Retains the current detection if the user or the active capture mode wants it. */
    private void updateDataset(
            FindBoardCornersPipeResult findBoardResult,
            Mat inputColorMat,
            Calibration3dPipelineSettings settings) {
        if (takeSnapshot) {
            // Set snapshot to false even if we don't find a board
            takeSnapshot = false;

            if (findBoardResult != null) {
                captureSnapshot(findBoardResult, inputColorMat);

                if (settings.autoCalibrate) {
                    // Keep auto calibration from immediately re-capturing at this pose
                    lastSnapshotCentroid = computeCentroid(findBoardResult.imagePoints.toList());
                    recentCentroids.clear();
                }
            }
            broadcastState();
        } else if (settings.autoCalibrate && settings.guidedCapture) {
            guidedTakeSnapshot(findBoardResult, inputColorMat);
        } else if (settings.autoCalibrate) {
            // We don't call broadcast state since the function broadcasts user hints
            autoTakeSnapshot(findBoardResult, inputColorMat);
        }
    }

    /** Starts estimating the accuracy of the current dataset if enough of it is new. */
    private void startTrustEstimate() {
        if (estimatingTrust
                || changesSinceTrust < TRUST_INTERVAL
                || foundCornersList.size() < CalibrationRepeatability.MIN_SNAPSHOTS
                || System.nanoTime() < trustEarliestNanos) return;
        estimatingTrust = true;
        changesSinceTrust = 0;
        int generation = trustGeneration;

        // Snapshots can be removed meanwhile, so work with a copy (but not of the images)
        var snapshots = copySnapshots();
        var input = new CalibrationInput(snapshots, frameStaticProperties, null);
        var params = solverParams();
        inBackground(
                "Calibration trust", () -> estimateTrust(input, params, snapshots, generation));
        broadcastState();
    }

    private List<FindBoardCornersPipeResult> copySnapshots() {
        return foundCornersList.stream()
                .map(
                        it ->
                                new FindBoardCornersPipeResult(
                                        it.size,
                                        new MatOfPoint3f(it.objectPoints.toArray()),
                                        new MatOfPoint2f(it.imagePoints.toArray()),
                                        it.level,
                                        it.ids == null ? null : new MatOfInt(it.ids.toArray())))
                .toList();
    }

    private Calibrate3dPipe.CalibratePipeParams solverParams() {
        return new Calibrate3dPipe.CalibratePipeParams(
                settings.boardHeight, settings.boardWidth, settings.gridSize, settings.useMrCal);
    }

    private static void inBackground(String name, Runnable task) {
        var thread = new Thread(task, name);
        thread.setDaemon(true);
        thread.setPriority(Thread.MIN_PRIORITY);
        thread.start();
    }

    /** Updates the advice after each snapshot, and regularly in case it isn't being followed. */
    private void startAdvising() {
        boolean guided = settings.autoCalibrate && settings.guidedCapture;
        long now = captureTimeNanos();
        if (!guided
                || advising
                || foundCornersList.size() < ShotAdvisor.MIN_SNAPSHOTS
                || (datasetRevision == advisedRevision
                        && now - advisedNanos < ADVICE_INTERVAL_NANOS)) return;
        advising = true;
        advisedRevision = datasetRevision;
        advisedNanos = now;
        int generation = trustGeneration;
        var snapshots = copySnapshots();
        var imageProperties = frameStaticProperties;
        var params = solverParams();
        inBackground(
                "Calibration advice",
                () -> updateAdvice(snapshots, imageProperties, params, generation, now));
    }

    private void updateAdvice(
            List<FindBoardCornersPipeResult> snapshots,
            FrameStaticProperties imageProperties,
            Calibrate3dPipe.CalibratePipeParams params,
            int generation,
            long now) {
        Advice result = null;
        try (var pipe = new Calibrate3dPipe()) {
            pipe.setParams(params);
            if (shotAdvisor == null || shotAdvisorGeneration != generation) {
                if (shotAdvisor != null) shotAdvisor.close();
                shotAdvisor =
                        new ShotAdvisor(params.boardWidth, params.boardHeight, params.squareSize);
                shotAdvisorGeneration = generation;
            }
            result =
                    shotAdvisor.update(
                            snapshots,
                            subset -> {
                                // An older rough calibration is good enough, so don't wait
                                if (!solverLock.tryLock()) return null;
                                try {
                                    return pipe.calibrateQuietly(
                                            new CalibrationInput(subset, imageProperties, null));
                                } finally {
                                    solverLock.unlock();
                                }
                            },
                            now);
        } catch (RuntimeException e) {
            logger.error("Could not work out which snapshot to suggest", e);
        } finally {
            snapshots.forEach(FindBoardCornersPipeResult::release);
            synchronized (this) {
                advising = false;
                if (generation == trustGeneration && !Objects.equals(advice, result)) {
                    advice = result;
                    broadcastState();
                }
            }
        }
    }

    private static String describe(Advice advice) {
        String vertical = advice.y() < 0.4 ? "upper " : advice.y() > 0.6 ? "lower " : "";
        String horizontal = advice.x() < 0.4 ? "left" : advice.x() > 0.6 ? "right" : "middle";
        String distance = advice.size() < 0.4 ? "far" : advice.size() > 0.6 ? "close" : "medium";
        String tilt =
                switch (advice.tilt()) {
                    case NONE -> "facing the camera";
                    case TOP_AWAY -> "top edge tilted away from the camera";
                    case BOTTOM_AWAY -> "bottom edge tilted away from the camera";
                    case LEFT_AWAY -> "left edge turned away from the camera";
                    case RIGHT_AWAY -> "right edge turned away from the camera";
                };
        return "Match the outline: " + vertical + horizontal + ", " + distance + ", " + tilt;
    }

    /** Draws where the board should be. The side that's farther away is shorter, and thinner. */
    private static void drawAdvice(Mat image, Advice advice) {
        double diagonal = Math.hypot(image.cols(), image.rows());
        int thin = (int) Math.max(diagonal / 500, 1);
        var color = ColorHelper.colorToScalar(Color.CYAN);
        var corners =
                advice.outline().stream()
                        // May extend slightly beyond the image, but should still be visible
                        .map(
                                p ->
                                        new Point(
                                                Math.clamp(p.x, 0.005, 0.995) * image.cols(),
                                                Math.clamp(p.y, 0.005, 0.995) * image.rows()))
                        .toArray(Point[]::new);
        double longest = 0;
        for (int i = 0; i < 4; i++) {
            longest = Math.max(longest, distance(corners[i], corners[(i + 1) % 4]));
        }
        for (int i = 0; i < 4; i++) {
            var a = corners[i];
            var b = corners[(i + 1) % 4];
            boolean near = distance(a, b) > 0.97 * longest;
            Imgproc.line(image, a, b, color, near ? 3 * thin : thin);
        }
    }

    private void estimateTrust(
            CalibrationInput input,
            Calibrate3dPipe.CalibratePipeParams params,
            List<FindBoardCornersPipeResult> snapshots,
            int generation) {
        long start = System.nanoTime();
        CalibrationRepeatability result = null;
        solverLock.lock();
        try {
            result = estimateTrust(input, params, () -> generation != trustGeneration);
        } finally {
            solverLock.unlock();
            snapshots.forEach(FindBoardCornersPipeResult::release);
            synchronized (this) {
                estimatingTrust = false;
                long end = System.nanoTime();
                trustEarliestNanos = end + TRUST_REST_FACTOR * (end - start);
                if (generation == trustGeneration) {
                    recordTrust(snapshots.size(), result);
                    broadcastState();
                }
            }
        }
    }

    /** Overridable so tests don't need a real solve. */
    protected CalibrationRepeatability estimateTrust(
            CalibrationInput input,
            Calibrate3dPipe.CalibratePipeParams params,
            BooleanSupplier canceled) {
        try (var pipe = new Calibrate3dPipe()) {
            pipe.setParams(params);
            return pipe.estimateRepeatability(input, null, canceled);
        }
    }

    private boolean isTrusted() {
        int size = trustHistory.size();
        if (size == 0) return false;
        var recent = trustHistory.subList(Math.max(0, size - TRUST_SMOOTHING), size);
        return new CalibrationRepeatability(
                        median(recent.stream().mapToDouble(TrustPoint::typicalPercent)),
                        median(recent.stream().mapToDouble(TrustPoint::edgePercent)))
                .good();
    }

    private static double median(DoubleStream values) {
        var sorted = values.sorted().toArray();
        int middle = sorted.length / 2;
        return sorted.length % 2 == 1 ? sorted[middle] : (sorted[middle - 1] + sorted[middle]) / 2;
    }

    private void recordTrust(int snapshots, CalibrationRepeatability trust) {
        if (trust == null) return;
        trustHistory.add(new TrustPoint(snapshots, trust.typicalPercent(), trust.edgePercent()));
    }

    private void drawOverlays(
            FindBoardCornersPipeResult findBoardResult,
            Mat output,
            Calibration3dPipelineSettings settings) {
        if (settings.showExclusionZone) {
            if (lastSnapshotCentroid != null) {
                drawExclusionZone(output);
            }
            if (findBoardResult != null) {
                Point centroid = computeCentroid(findBoardResult.imagePoints.toList());
                drawCurrentCentroid(output, centroid);
            }
        }
        if (settings.showObservationCoverage) {
            drawCoverage(output);
        }
        if (settings.autoCalibrate && settings.guidedCapture && advice != null) {
            drawAdvice(output, advice);
        }
    }

    /**
     * Draws how many distinct views have observed corners in each region of the image. Regions are
     * labeled M(issing), W(eak) or S(ampled) so they don't rely on color alone.
     */
    private void drawCoverage(Mat image) {
        double frameDiagonal = Math.hypot(image.cols(), image.rows());
        int thickness = (int) Math.max(frameDiagonal / 600.0, 1);
        double fontScale = Math.max(frameDiagonal / 1600.0, 0.4);

        int columns = GuidedCalibrationCapture.COLUMNS;
        int rows = GuidedCalibrationCapture.ROWS;
        int[] coverage = capture.coverage();
        for (int row = 0; row < rows; row++) {
            for (int col = 0; col < columns; col++) {
                int count = coverage[row * columns + col];
                boolean sampled = count >= GuidedCalibrationCapture.SAMPLED_VIEWS;
                var color =
                        ColorHelper.colorToScalar(
                                count == 0
                                        ? Color.LIGHT_GRAY
                                        : sampled ? Color.GREEN : Color.ORANGE);
                var topLeft =
                        new Point(
                                col * image.cols() / (double) columns,
                                row * image.rows() / (double) rows);
                var bottomRight =
                        new Point(
                                (col + 1) * image.cols() / (double) columns - 1,
                                (row + 1) * image.rows() / (double) rows - 1);
                Imgproc.rectangle(image, topLeft, bottomRight, color, thickness);
                Imgproc.putText(
                        image,
                        (count == 0 ? "M" : sampled ? "S" : "W") + " " + count,
                        new Point(topLeft.x + 6 * thickness, topLeft.y + 40 * fontScale),
                        Imgproc.FONT_HERSHEY_SIMPLEX,
                        fontScale,
                        color,
                        thickness);
            }
        }
    }

    /**
     * Draws the last snapshot's centroid and the exclusion zone that the next snapshot's centroid
     * must be outside of for auto-calibration to capture it.
     */
    private void drawExclusionZone(Mat image) {
        var imgSz = image.size();
        double frameDiagonal = Math.hypot(imgSz.width, imgSz.height);

        var color = ColorHelper.colorToScalar(Color.RED);
        // Match the thickness/crosshair heuristics used by DrawCalibrationPipe
        int thickness = (int) Math.max(frameDiagonal * 1.0 / 600.0, 1);
        int crosshair = (int) Math.max(frameDiagonal * 4.0 / 750.0, 3);
        int radius = (int) Math.round(MIN_MOVEMENT_FRACTION * frameDiagonal);

        Point center = lastSnapshotCentroid;

        // Tint the zone's interior red so the excluded area is clearly visible
        Mat mask = Mat.zeros(image.size(), CvType.CV_8UC1);
        Mat tint = new Mat(image.size(), image.type(), color);
        Mat blended = new Mat();
        try {
            Imgproc.circle(mask, center, radius, new Scalar(255), Imgproc.FILLED);
            Core.addWeighted(tint, TINT_ALPHA, image, 1.0 - TINT_ALPHA, 0, blended);
            blended.copyTo(image, mask);
        } finally {
            mask.release();
            tint.release();
            blended.release();
        }

        Imgproc.circle(image, center, radius, color, thickness);
        Imgproc.line(
                image,
                new Point(center.x - crosshair, center.y),
                new Point(center.x + crosshair, center.y),
                color,
                thickness);
        Imgproc.line(
                image,
                new Point(center.x, center.y - crosshair),
                new Point(center.x, center.y + crosshair),
                color,
                thickness);
    }

    /**
     * Draws the detected centroid of the board in the current frame as a bright green crosshair.
     */
    private void drawCurrentCentroid(Mat image, Point centroid) {
        double frameDiagonal = Math.hypot(image.size().width, image.size().height);

        var color = ColorHelper.colorToScalar(Color.GREEN);
        int thickness = (int) Math.max(frameDiagonal * 1.0 / 600.0, 1);
        int crosshair = (int) Math.max(frameDiagonal * 4.0 / 750.0, 3);

        Imgproc.line(
                image,
                new Point(centroid.x - crosshair, centroid.y),
                new Point(centroid.x + crosshair, centroid.y),
                color,
                thickness);
        Imgproc.line(
                image,
                new Point(centroid.x, centroid.y - crosshair),
                new Point(centroid.x, centroid.y + crosshair),
                color,
                thickness);
    }

    /** Adds a detected board to the snapshot list and updates the UI. */
    private void captureSnapshot(FindBoardCornersPipeResult findBoardResult, Mat inputColorMat) {
        // Only copy the image into the result when we absolutely must
        findBoardResult.inputImage = inputColorMat.clone();

        foundCornersList.add(findBoardResult);
        datasetRevision++;
        changesSinceTrust++;

        capture.add(
                GuidedCalibrationMetrics.describe(findBoardResult, settings.gridSize),
                snapshotBytes(findBoardResult, inputColorMat),
                (int) findBoardResult.imagePoints.total(),
                captureTimeNanos());
        feedback = "Saved snapshot " + foundCornersList.size();
    }

    private static long snapshotBytes(FindBoardCornersPipeResult result, Mat image) {
        // Each corner is a Point3f, a Point2f and possibly an int id
        return image.total() * image.elemSize() + 24L * result.imagePoints.total();
    }

    /**
     * In guided mode, takes a snapshot if the view is sharp, stable, and adds something the dataset
     * doesn't have yet.
     */
    private void guidedTakeSnapshot(FindBoardCornersPipeResult findBoardResult, Mat inputColorMat) {
        if (findBoardResult == null) {
            capture.resetStability();
            feedback = "No board detected";
        } else {
            var view = GuidedCalibrationMetrics.describe(findBoardResult, settings.gridSize);
            String rejection =
                    capture.evaluate(
                            view,
                            GuidedCalibrationMetrics.quality(inputColorMat, view),
                            captureTimeNanos(),
                            snapshotBytes(findBoardResult, inputColorMat),
                            (int) findBoardResult.imagePoints.total());
            if (rejection == null) {
                captureSnapshot(findBoardResult, inputColorMat);
                // Keep the exclusion zone correct if the user switches modes
                lastSnapshotCentroid = computeCentroid(findBoardResult.imagePoints.toList());
                logger.info("Guided capture took calibration snapshot " + foundCornersList.size());
                broadcastState();
                return;
            }
            feedback = rejection;
        }

        if (captureTimeNanos() - lastBroadcastNanos >= GUIDED_BROADCAST_NANOS) broadcastState();
    }

    /** Overridable so tests can control time. */
    protected long captureTimeNanos() {
        return System.nanoTime();
    }

    /**
     * In auto mode, takes a snapshot if the board has moved far enough from the last snapshot and
     * has been stable over the last {@link #STABILITY_WINDOW} detections. Also updates the UI with
     * a hint for when users ought to move the board.
     */
    private void autoTakeSnapshot(FindBoardCornersPipeResult findBoardResult, Mat inputColorMat) {
        Boolean newMovedFarEnough;
        boolean captured = false;

        if (findBoardResult == null) {
            // No board visible -- don't let stale positions count towards stability
            recentCentroids.clear();
            newMovedFarEnough = null;
        } else {
            Point centroid = computeCentroid(findBoardResult.imagePoints.toList());
            double frameDiagonal =
                    Math.hypot(findBoardResult.size.width, findBoardResult.size.height);

            recentCentroids.addLast(centroid);
            while (recentCentroids.size() > STABILITY_WINDOW) {
                recentCentroids.removeFirst();
            }

            double minMovementPx = MIN_MOVEMENT_FRACTION * frameDiagonal;
            boolean movedEnough =
                    lastSnapshotCentroid == null
                            || distance(centroid, lastSnapshotCentroid) >= minMovementPx;
            if (!movedEnough) {
                newMovedFarEnough = false;
            } else if (!isStable(STABILITY_FRACTION * frameDiagonal)) {
                newMovedFarEnough = true;
            } else {
                newMovedFarEnough = false;
                movedFarEnough = newMovedFarEnough;
                captured = true;

                captureSnapshot(findBoardResult, inputColorMat);
                lastSnapshotCentroid = centroid;
                recentCentroids.clear();

                logger.info("Automatically took calibration snapshot " + foundCornersList.size());
            }
        }

        if (captured) {
            // The snapshot count changed even if the hint didn't
            broadcastState();
        } else if (!Objects.equals(newMovedFarEnough, movedFarEnough)) {
            movedFarEnough = newMovedFarEnough;
            broadcastState();
        }
    }

    /**
     * True if the last {@link #STABILITY_WINDOW} centroids all sit within {@code maxDeviationPx} of
     * their average.
     */
    private boolean isStable(double maxDeviationPx) {
        if (recentCentroids.size() < STABILITY_WINDOW) {
            return false;
        }

        Point mean = new Point(0, 0);
        for (Point p : recentCentroids) {
            mean.x += p.x;
            mean.y += p.y;
        }
        mean.x /= recentCentroids.size();
        mean.y /= recentCentroids.size();

        for (Point p : recentCentroids) {
            if (distance(p, mean) > maxDeviationPx) {
                return false;
            }
        }
        return true;
    }

    private static Point computeCentroid(List<Point> points) {
        Point centroid = new Point(0, 0);
        for (Point p : points) {
            centroid.x += p.x;
            centroid.y += p.y;
        }
        centroid.x /= points.size();
        centroid.y /= points.size();
        return centroid;
    }

    private static double distance(Point a, Point b) {
        return Math.hypot(a.x - b.x, a.y - b.y);
    }

    Boolean getMovedFarEnough() {
        return movedFarEnough;
    }

    synchronized List<List<Point>> getCornersList() {
        return foundCornersList.stream().map(it -> it.imagePoints.toList()).toList();
    }

    public CameraCalibrationCoefficients tryCalibration(Path imageSavePath) {
        CalibrationInput input;
        synchronized (this) {
            if (calibrating) {
                throw new IllegalStateException("A calibration is already being computed");
            }
            this.calibrating = true;
            // The solve below includes an estimate, so don't make it wait for another one
            trustGeneration++;
            capture.resetStability();
            input =
                    new CalibrationInput(
                            List.copyOf(foundCornersList), frameStaticProperties, imageSavePath);
        }

        try {
            /*
             * Pass the board corners to the pipe, which will check again to see if all
             * boards are valid
             * and returns the corresponding image and object points
             */
            solverLock.lock();
            CameraCalibrationCoefficients result;
            try {
                result = solve(input);
            } finally {
                solverLock.unlock();
            }
            if (result != null) {
                synchronized (this) {
                    changesSinceTrust = 0;
                    recordTrust(foundCornersList.size(), result.repeatability);
                }
            }
            return result;
        } finally {
            synchronized (this) {
                this.calibrating = false;
                if (clearAfterSolve) clearDataset();
            }
        }
    }

    /** Overridable so tests don't need a real solve. */
    protected CameraCalibrationCoefficients solve(CalibrationInput input) {
        calibrationOutput = calibrate3dPipe.run(input);
        var result = calibrationOutput.output;
        if (result != null) {
            result.repeatability =
                    calibrate3dPipe.estimateRepeatability(input, result, () -> false);
        }
        return result;
    }

    /** Changes whenever a snapshot is added or removed. */
    public synchronized int getDatasetRevision() {
        return datasetRevision;
    }

    public void takeSnapshot() {
        takeSnapshot = true;
    }

    public List<BoardObservation> perViewErrors() {
        return calibrationOutput.output.observations;
    }

    public synchronized void finishCalibration() {
        if (calibrating) {
            clearAfterSolve = true;
            return;
        }
        clearDataset();
        broadcastState();
    }

    private void clearDataset() {
        clearAfterSolve = false;
        foundCornersList.forEach(it -> it.release());
        foundCornersList.clear();
        datasetRevision++;
        trustGeneration++;
        trustHistory.clear();
        advice = null;
        changesSinceTrust = 0;
        capture.reset();
        takeSnapshot = false;
        feedback = "";

        recentCentroids.clear();
        lastSnapshotCentroid = null;
        movedFarEnough = null;
    }

    synchronized UICalibrationData getUIState() {
        var state =
                new UICalibrationData(
                        foundCornersList.size(),
                        settings.cameraVideoModeIndex,
                        UnitConversions.metersToInches(settings.gridSize),
                        UnitConversions.metersToInches(settings.markerSize),
                        settings.boardWidth,
                        settings.boardHeight,
                        settings.boardType,
                        settings.useOldPattern,
                        settings.tagFamily,
                        settings.autoCalibrate,
                        movedFarEnough);
        state.guidedCapture = settings.guidedCapture;
        state.distinctViews = capture.distinctCount();
        state.sampledCells = capture.sampledCells();
        state.totalCells = GuidedCalibrationCapture.COLUMNS * GuidedCalibrationCapture.ROWS;
        state.scaleBands = capture.scaleBands();
        state.tiltedViews = capture.tiltedViews();
        boolean trusted = isTrusted();
        state.ready = capture.ready() && trusted;
        state.storageLimited = capture.full();
        state.guidance =
                advice != null
                        ? describe(advice)
                        : capture.ready() && !trusted
                                ? "Keep adding different views to improve accuracy"
                                : capture.guidance();
        state.trustHistory = List.copyOf(trustHistory);
        state.nextTrustAt =
                Math.max(
                        CalibrationRepeatability.MIN_SNAPSHOTS,
                        foundCornersList.size() + Math.max(0, TRUST_INTERVAL - changesSinceTrust));
        state.estimatingTrust = estimatingTrust;
        state.feedback = feedback;
        return state;
    }

    public synchronized void broadcastState() {
        lastBroadcastNanos = captureTimeNanos();
        Map<String, Object> state = SerializationUtils.objectToHashMap(getUIState());

        DataChangeService.getInstance()
                .publishEvent(OutgoingUIEvent.wrappedOf("calibrationData", state));
    }

    /** Removes a snapshot. Returns false if it doesn't exist or a solve is using it. */
    public synchronized boolean removeSnapshot(int index) {
        if (calibrating || index < 0 || index >= foundCornersList.size()) {
            logger.error("Could not remove snapshot at index " + index);
            return false;
        }
        foundCornersList.remove(index).release();
        capture.remove(index);
        datasetRevision++;
        // Show what removing it did, and not what a dataset including it was like
        trustGeneration++;
        changesSinceTrust = TRUST_INTERVAL;
        feedback = "Snapshot removed";
        broadcastState();
        return true;
    }

    /** Copies a collected snapshot with its corners drawn on, or null if it doesn't exist. */
    public synchronized Mat annotateSnapshot(int index) {
        if (index < 0 || index >= foundCornersList.size()) return null;
        var observation = foundCornersList.get(index);
        var annotated = new Mat();
        Imgproc.cvtColor(observation.inputImage, annotated, Imgproc.COLOR_GRAY2BGR);
        int radius = Math.max(annotated.cols() / 300, 2);
        for (var point : observation.imagePoints.toArray()) {
            Imgproc.circle(
                    annotated,
                    point,
                    radius,
                    ColorHelper.colorToScalar(Color.GREEN),
                    Imgproc.FILLED);
        }
        return annotated;
    }

    public CameraCalibrationCoefficients cameraCalibrationCoefficients() {
        return calibrationOutput.output;
    }

    @Override
    public void release() {
        synchronized (this) {
            if (calibrating) clearAfterSolve = true;
            else clearDataset();
        }

        findBoardCornersPipe.release();
        calibrate3dPipe.release();
        calculateFPSPipe.release();
        super.release();
    }
}
