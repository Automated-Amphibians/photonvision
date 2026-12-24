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

import org.opencv.core.Mat;
import org.opencv.imgproc.Imgproc;
import org.photonvision.common.util.math.MathUtils;
import org.photonvision.vision.focus.FocusTracker;
import org.photonvision.vision.focus.MarkerEdgeMeter;
import org.photonvision.vision.frame.Frame;
import org.photonvision.vision.frame.FrameThresholdType;
import org.photonvision.vision.opencv.CVMat;
import org.photonvision.vision.pipe.impl.CalculateFPSPipe;
import org.photonvision.vision.pipe.impl.FocusPipe;
import org.photonvision.vision.pipe.impl.ResizeImagePipe;
import org.photonvision.vision.pipeline.result.FocusPipelineResult;

public class FocusPipeline extends CVPipeline<FocusPipelineResult, FocusPipelineSettings> {
    private final FocusPipe focusPipe = new FocusPipe();
    private final CalculateFPSPipe calculateFPSPipe = new CalculateFPSPipe();
    private final ResizeImagePipe resizeImagePipe = new ResizeImagePipe();

    private final MarkerEdgeMeter edgeMeter = new MarkerEdgeMeter();
    private final FocusTracker tracker = new FocusTracker();
    private int lastResetCount = 0;
    private long lastFrameNanos = 0;

    // Without a frame for this long, focus mode was left and entered again
    private static final long SESSION_GAP_NANOS = 2_000_000_000L;

    private static final FrameThresholdType PROCESSING_TYPE = FrameThresholdType.NONE;

    public FocusPipeline() {
        super(PROCESSING_TYPE);
        settings = new FocusPipelineSettings();
    }

    public FocusPipeline(FocusPipelineSettings settings) {
        super(PROCESSING_TYPE);
        this.settings = settings;
    }

    @Override
    protected void setPipeParamsImpl() {
        resizeImagePipe.setParams(
                new ResizeImagePipe.ResizeImageParams(settings.streamingFrameDivisor));
    }

    @Override
    public FocusPipelineResult process(Frame frame, FocusPipelineSettings settings) {
        long totalNanos = 0;

        var inputMat = frame.colorImage.getMat();
        Mat displayMat;
        double variance = 0.0;
        FocusTracker.Status assistant = null;

        if (!inputMat.empty()) {
            // Edge widths are in sensor pixels, so measure before the image is scaled for streaming
            long start = System.nanoTime();
            assistant = updateAssistant(inputMat, settings, start);
            totalNanos += System.nanoTime() - start;

            totalNanos += resizeImagePipe.run(inputMat).nanosElapsed;

            var focusResult = focusPipe.run(inputMat);
            totalNanos += focusResult.nanosElapsed;
            variance = focusResult.output.variance;
            displayMat = focusResult.output.frame;
        } else {
            displayMat = inputMat;
        }

        var fpsResult = calculateFPSPipe.run(null);
        var fps = fpsResult.output;

        var processedCVMat = new CVMat(displayMat);

        // we no longer need the input frame's processed image, and nobody else will release it if
        // we don't
        frame.processedImage.release();

        return new FocusPipelineResult(
                frame.sequenceID,
                MathUtils.nanosToMillis(totalNanos),
                fps,
                new Frame(
                        frame.sequenceID,
                        frame.colorImage,
                        processedCVMat,
                        frame.type,
                        frame.frameStaticProperties),
                variance,
                assistant);
    }

    private FocusTracker.Status updateAssistant(
            Mat image, FocusPipelineSettings settings, long now) {
        if (now - lastFrameNanos > SESSION_GAP_NANOS) tracker.reset();
        lastFrameNanos = now;
        if (settings.focusResetCount != lastResetCount) {
            lastResetCount = settings.focusResetCount;
            tracker.reset();
        }

        double diagonal = Math.hypot(image.cols(), image.rows());
        if (image.channels() == 1) return tracker.update(edgeMeter.measure(image), diagonal, now);

        var gray = new Mat();
        try {
            Imgproc.cvtColor(image, gray, Imgproc.COLOR_BGR2GRAY);
            return tracker.update(edgeMeter.measure(gray), diagonal, now);
        } finally {
            gray.release();
        }
    }

    @Override
    public void release() {
        focusPipe.release();
        calculateFPSPipe.release();
        resizeImagePipe.release();
        super.release();
    }
}
