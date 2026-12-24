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

import java.util.ArrayDeque;
import java.util.List;
import java.util.function.Function;
import org.ejml.simple.SimpleMatrix;
import org.opencv.core.Point;
import org.photonvision.vision.pipe.impl.FindBoardCornersPipe.FindBoardCornersPipeResult;

/**
 * Keeps suggesting where to hold the calibration board throughout a session.
 *
 * <p>A suggestion stays until a snapshot matches it, or the user evidently can't or won't follow
 * it. Snapshots taken on the way there still count, but don't change it. Not thread safe.
 */
public final class ShotAdvisor implements AutoCloseable {
    /** Which edge of the board to move away from the camera. */
    public enum Tilt {
        NONE(0, 0),
        TOP_AWAY(-1, 0),
        BOTTOM_AWAY(1, 0),
        LEFT_AWAY(0, 1),
        RIGHT_AWAY(0, -1);

        final int aboutX;
        final int aboutY;

        Tilt(int aboutX, int aboutY) {
            this.aboutX = aboutX;
            this.aboutY = aboutY;
        }
    }

    /**
     * @param x center of the board, as a fraction of the image's width
     * @param y center of the board, as a fraction of the image's height
     * @param size of the board's longer side, as a fraction of the image's height
     * @param tilt which way to turn the board
     * @param outline where the board's corners would be in the image, as fractions of its size
     */
    public record Advice(double x, double y, double size, Tilt tilt, List<Point> outline) {}

    /** Needs a rough calibration to work with. */
    public static final int MIN_SNAPSHOTS = 8;

    /** After this time without a matching snapshot, suggest something else. */
    public static final long PATIENCE_NANOS = 12_000_000_000L;

    private static final int RECALIBRATION_INTERVAL = 10;
    // Don't ask for the same thing again right away
    private static final int MEMORY = 4;

    private final int columns;
    private final int rows;
    private final double spacing;

    private PoseAdvisor poses;
    private SimpleMatrix known;
    private int calibratedWith;
    private int described;
    private Advice current;
    private long currentSince;
    private final ArrayDeque<Advice> recent = new ArrayDeque<>();

    /**
     * @param columns of corners on the board
     * @param rows of corners on the board
     * @param spacing between corners, in meters
     */
    public ShotAdvisor(int columns, int rows, double spacing) {
        this.columns = columns;
        this.rows = rows;
        this.spacing = spacing;
    }

    @Override
    public void close() {
        if (poses != null) poses.close();
        poses = null;
    }

    /**
     * @param snapshots all snapshots of the session. Must only ever get longer.
     * @param solver calibrates snapshots, returning null if that's not possible at the moment
     * @return the pose to ask for, or null if unknown
     */
    public Advice update(
            List<FindBoardCornersPipeResult> snapshots,
            Function<List<FindBoardCornersPipeResult>, CameraCalibrationCoefficients> solver,
            long now) {
        if (snapshots.size() < MIN_SNAPSHOTS) return null;

        int alreadySeen = described;
        if (poses == null || snapshots.size() - calibratedWith >= RECALIBRATION_INTERVAL) {
            var calibration = solver.apply(snapshots);
            if (calibration != null) {
                close();
                try {
                    poses = new PoseAdvisor(calibration, columns, rows, spacing);
                } finally {
                    calibration.release();
                }
                known = poses.prior();
                calibratedWith = snapshots.size();
                described = 0;
            }
        }
        if (poses == null) return null;

        for (; described < snapshots.size(); described++) {
            var snapshot = snapshots.get(described);
            var view = poses.describe(snapshot.objectPoints, snapshot.imagePoints);
            if (view == null) continue;
            known = known.plus(view.information());
            if (described >= alreadySeen && current != null && PoseAdvisor.matches(current, view))
                dismissCurrent();
        }
        if (current != null && now - currentSince > PATIENCE_NANOS) dismissCurrent();

        if (current == null) {
            current = poses.advise(known, recent);
            currentSince = now;
        }
        return current;
    }

    private void dismissCurrent() {
        recent.addLast(current);
        if (recent.size() > MEMORY) recent.removeFirst();
        current = null;
    }
}
