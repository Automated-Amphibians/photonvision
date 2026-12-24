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

import io.avaje.jsonb.Json;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import org.photonvision.vision.focus.MarkerEdgeMeter.Marker;
import org.photonvision.vision.focus.MarkerEdgeMeter.Measurement;

/**
 * Turns per-frame edge widths into readings a person can compare while turning a lens by hand.
 *
 * <p>A reading only exists once the target has been completely visible and still for a while, so
 * nothing changes while a hand is in front of the camera. The sharpest reading is remembered for as
 * long as the target stays roughly where it is.
 */
public class FocusTracker {
    @Json
    public enum State {
        /** No target in view; it may also be too blurred to recognize. */
        NO_TARGET,
        /** Target is in view, but its edges can't be measured. It's too small or lacks contrast. */
        UNMEASURABLE,
        /** Target only just came into view or stopped moving. */
        SETTLING,
        /** Target won't stay still, so there's only a rough reading. */
        MOVING,
        /** Target isn't where it was when the best reading was taken, or part of it is covered. */
        TARGET_CHANGED,
        /** The reading is current. */
        READY
    }

    /**
     * @param state what the tracker is doing
     * @param progress how much of the time needed for a settled reading has passed, from 0 to 1
     * @param target what is being measured, or null
     * @param roughWidth median edge width over the last moments even if the target is moving, in
     *     pixels, or null. Motion makes edges look wider.
     * @param edgeWidth last settled reading in pixels (lower is sharper), or null
     * @param readingAgeMs time since edgeWidth was last updated, or null
     * @param best sharpest settled reading for this target, or null
     * @param atBest whether the last reading is as good as the best one, within measurement noise
     * @param tooBright whether the image is overexposed, which makes edges look wider
     * @param markers how many fiducials are in view
     */
    @Json
    public record Status(
            State state,
            double progress,
            String target,
            Double roughWidth,
            Double edgeWidth,
            Long readingAgeMs,
            Double best,
            boolean atBest,
            boolean tooBright,
            int markers) {}

    static final long WINDOW_NANOS = 1_000_000_000L;
    static final long NEW_TARGET_NANOS = 3_000_000_000L;
    private static final int MIN_SAMPLES = 5;
    static final long ROUGH_WINDOW_NANOS = 500_000_000L;
    // Long enough to put the target down
    static final long MOVING_NANOS = 2_000_000_000L;
    private static final double MAX_MOTION = 0.001; // of the frame's diagonal

    // Turning a lens nudges the camera and slightly changes its magnification
    private static final double SAME_TARGET_SHIFT = 0.1;
    private static final double SAME_TARGET_SCALE = 0.1;
    private static final double SAME_TARGET_MARKERS = 0.7;

    static final double TOLERANCE = 0.03;

    private record Sample(long time, Measurement measurement) {}

    private final ArrayDeque<Sample> window = new ArrayDeque<>();
    private final ArrayDeque<Sample> recent = new ArrayDeque<>();
    private long visibleSince = -1;
    private long readingTime;
    private Double reading;
    private Double best;
    private List<Marker> bestMarkers;
    private long changedSince = -1;

    /** Forgets all readings, including the frames the next one would have been based on. */
    public void reset() {
        window.clear();
        recent.clear();
        visibleSince = -1;
        reading = null;
        clearBest();
    }

    private void clearBest() {
        best = null;
        bestMarkers = null;
        changedSince = -1;
    }

    /**
     * @param frameDiagonal in pixels
     */
    public Status update(Measurement measurement, double frameDiagonal, long now) {
        if (measurement.markers().isEmpty() || Double.isNaN(measurement.edgeWidth())) {
            window.clear();
            recent.clear();
            visibleSince = -1;
            changedSince = -1;
            return status(
                    measurement.markers().isEmpty() ? State.NO_TARGET : State.UNMEASURABLE,
                    measurement,
                    now);
        }
        if (visibleSince < 0) visibleSince = now;
        recent.addLast(new Sample(now, measurement));
        while (now - recent.peekFirst().time() > ROUGH_WINDOW_NANOS) recent.removeFirst();

        if (!window.isEmpty()) {
            // Readings from while part of the target was covered mustn't count either
            var first = window.peekFirst().measurement().markers();
            if (shift(first, measurement.markers()) > MAX_MOTION * frameDiagonal
                    || mostlyCovered(first, measurement.markers())
                    || mostlyCovered(measurement.markers(), first)) {
                window.clear();
                changedSince = -1;
            }
        }
        window.addLast(new Sample(now, measurement));
        // Keep just enough history to span the window
        while (window.size() > 2 && now - secondTime() >= WINDOW_NANOS) window.removeFirst();
        if (now - window.peekFirst().time() < WINDOW_NANOS || window.size() < MIN_SAMPLES) {
            // A target that held still would have been measured by now
            long waitingSince =
                    reading == null ? visibleSince : Math.max(visibleSince, readingTime);
            boolean moving = now - waitingSince >= MOVING_NANOS;
            return status(moving ? State.MOVING : State.SETTLING, measurement, now);
        }

        if (best != null && !sameTarget(bestMarkers, measurement.markers(), frameDiagonal)) {
            if (changedSince < 0) changedSince = now;
            if (now - changedSince < NEW_TARGET_NANOS) {
                return status(State.TARGET_CHANGED, measurement, now);
            }
            // It's staying there, and readings of different views can't be compared
            clearBest();
        }
        changedSince = -1;

        reading = median(window);
        readingTime = now;
        if (best == null || reading < best) {
            best = reading;
            bestMarkers = measurement.markers();
        }
        return status(State.READY, measurement, now);
    }

    private long secondTime() {
        var iterator = window.iterator();
        iterator.next();
        return iterator.next().time();
    }

    private static double median(ArrayDeque<Sample> samples) {
        return MarkerEdgeMeter.median(
                samples.stream().map(s -> s.measurement().edgeWidth()).toList());
    }

    private Status status(State state, Measurement measurement, long now) {
        double progress =
                window.isEmpty()
                        ? 0
                        : Math.min(1, (now - window.peekFirst().time()) / (double) WINDOW_NANOS);
        return new Status(
                state,
                progress,
                measurement.family(),
                recent.isEmpty() ? null : median(recent),
                reading,
                reading == null ? null : (now - readingTime) / 1_000_000,
                best,
                reading != null && best != null && reading <= best * (1 + TOLERANCE),
                measurement.tooBright(),
                measurement.markers().size());
    }

    private static boolean sameTarget(List<Marker> a, List<Marker> b, double frameDiagonal) {
        if (mostlyCovered(a, b)) return false;
        if (shift(a, b) > SAME_TARGET_SHIFT * frameDiagonal) return false;
        double scale = averageSize(b) / averageSize(a);
        return scale > 1 - SAME_TARGET_SCALE && scale < 1 + SAME_TARGET_SCALE;
    }

    private static boolean mostlyCovered(List<Marker> before, List<Marker> after) {
        return after.size() < SAME_TARGET_MARKERS * before.size();
    }

    private static double averageSize(List<Marker> markers) {
        return markers.stream().mapToDouble(Marker::size).average().orElse(Double.NaN);
    }

    /**
     * How far markers visible in both frames typically moved, or infinity if there are none. Uses
     * the median, since a single misdetected marker can appear to move across the image.
     */
    private static double shift(List<Marker> a, List<Marker> b) {
        var byId = new HashMap<Integer, Marker>();
        for (var marker : a) byId.put(marker.id(), marker);
        var distances = new ArrayList<Double>();
        for (var marker : b) {
            var other = byId.get(marker.id());
            if (other == null) continue;
            distances.add(Math.hypot(marker.x() - other.x(), marker.y() - other.y()));
        }
        return distances.isEmpty() ? Double.POSITIVE_INFINITY : MarkerEdgeMeter.median(distances);
    }
}
