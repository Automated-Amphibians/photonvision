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

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import org.opencv.core.Mat;
import org.opencv.core.Point;
import org.opencv.imgproc.Imgproc;
import org.opencv.objdetect.ArucoDetector;
import org.opencv.objdetect.Objdetect;

/**
 * Measures how sharply a camera images the black/white borders of printed fiducials: ChArUco boards
 * and AprilTags both work, without knowing the board's dimensions.
 *
 * <p>The result is how many pixels an edge would need to go from black to white at its steepest
 * slope. Unlike the variance of the whole image it doesn't depend on what else is in view, and
 * barely depends on brightness, contrast or sensor noise.
 */
public class MarkerEdgeMeter {
    public record Marker(int id, double x, double y, double size) {}

    /**
     * @param family what kind of fiducials were found, or null
     * @param markers fiducials found in the frame
     * @param edgeWidth median edge width in pixels, or NaN if no edge could be measured
     * @param tooBright whether the white areas are clipping, which makes edges look wider
     */
    public record Measurement(
            String family, List<Marker> markers, double edgeWidth, boolean tooBright) {}

    private record Edge(double width, double white) {}

    // A lone match from one of the small dictionaries is easily a false positive, so those need
    // several markers. AprilTags are robust enough (and big enough) to be used on their own.
    private enum Family {
        ARUCO_4X4("4x4 board", Objdetect.DICT_4X4_1000, 3),
        APRILTAG_36H11("AprilTag", Objdetect.DICT_APRILTAG_36h11, 1),
        ARUCO_5X5("5x5 board", Objdetect.DICT_5X5_1000, 3),
        ARUCO_6X6("6x6 board", Objdetect.DICT_6X6_1000, 3),
        ARUCO_7X7("7x7 board", Objdetect.DICT_7X7_1000, 3);

        final String label;
        final int dictionary;
        final int minMarkers;

        Family(String label, int dictionary, int minMarkers) {
            this.label = label;
            this.dictionary = dictionary;
            this.minMarkers = minMarkers;
        }
    }

    // How far to look either side of an edge, as a fraction of the marker's side. Should cover most
    // of the marker's black border (1/8 of an AprilTag 36h11, 1/6 of a 4x4 marker) and the white
    // margin around it, so that the full brightness step is visible even if the image is blurred.
    private static final double REACH = 0.16;
    private static final double MAX_REACH_PX = 14;
    private static final double MIN_REACH_PX = 4;
    private static final double STEP_PX = 0.5;
    private static final double BIN_PX = 0.25;

    private static final double MIN_CONTRAST = 15;
    private static final double CLIPPED_LEVEL = 250;

    private final ArucoDetector[] detectors = new ArucoDetector[Family.values().length];
    private int family = 0;
    private int nextFamily = 1;
    private int framesSinceProbe = 0;

    // While one kind of marker is in view, how often to check whether a bigger target of another
    // kind has appeared
    private static final int PROBE_INTERVAL = 10;
    private static final double SWITCH_AREA_RATIO = 1.5;

    /**
     * @param gray single channel, 8 bit image
     */
    public Measurement measure(Mat gray) {
        var corners = new ArrayList<Mat>();
        var ids = new Mat();
        try {
            boolean found = detect(gray, family, corners, ids);
            // Try at most one alternative per frame to bound the cost
            if (!found || ++framesSinceProbe >= PROBE_INTERVAL) {
                framesSinceProbe = 0;
                if (nextFamily == family) nextFamily = (nextFamily + 1) % detectors.length;
                int candidate = nextFamily;
                nextFamily = (nextFamily + 1) % detectors.length;

                var otherCorners = new ArrayList<Mat>();
                var otherIds = new Mat();
                if (detect(gray, candidate, otherCorners, otherIds)
                        && (!found || area(otherCorners) > SWITCH_AREA_RATIO * area(corners))) {
                    corners.forEach(Mat::release);
                    ids.release();
                    corners = otherCorners;
                    ids = otherIds;
                    family = candidate;
                    found = true;
                } else {
                    otherCorners.forEach(Mat::release);
                    otherIds.release();
                }
            }
            if (!found) return new Measurement(null, List.of(), Double.NaN, false);

            byte[] pixels = new byte[gray.rows() * gray.cols()];
            gray.get(0, 0, pixels);

            var markers = new ArrayList<Marker>();
            var widths = new ArrayList<Double>();
            var whites = new ArrayList<Double>();
            for (int i = 0; i < corners.size(); i++) {
                var quad = new Point[4];
                double x = 0, y = 0, perimeter = 0;
                for (int c = 0; c < 4; c++) {
                    double[] p = corners.get(i).get(0, c);
                    quad[c] = new Point(p[0], p[1]);
                    x += p[0] / 4;
                    y += p[1] / 4;
                }
                for (int c = 0; c < 4; c++) {
                    var a = quad[c];
                    var b = quad[(c + 1) % 4];
                    perimeter += Math.hypot(b.x - a.x, b.y - a.y);
                    var edge = measureEdge(pixels, gray.cols(), gray.rows(), a, b);
                    if (edge != null) {
                        widths.add(edge.width());
                        whites.add(edge.white());
                    }
                }
                markers.add(new Marker((int) ids.get(i, 0)[0], x, y, perimeter / 4));
            }
            return new Measurement(
                    Family.values()[family].label,
                    markers,
                    median(widths),
                    median(whites) >= CLIPPED_LEVEL);
        } finally {
            corners.forEach(Mat::release);
            ids.release();
        }
    }

    private static double area(List<Mat> corners) {
        return corners.stream().mapToDouble(Imgproc::contourArea).sum();
    }

    private boolean detect(Mat gray, int index, List<Mat> corners, Mat ids) {
        corners.forEach(Mat::release);
        corners.clear();
        var wanted = Family.values()[index];
        if (detectors[index] == null) {
            detectors[index] =
                    new ArucoDetector(Objdetect.getPredefinedDictionary(wanted.dictionary));
        }
        detectors[index].detectMarkers(gray, corners, ids);
        return corners.size() >= wanted.minMarkers;
    }

    /**
     * Samples lines across the edge between two marker corners, straightens them out, and combines
     * them into a single finely sampled brightness profile.
     */
    private static Edge measureEdge(byte[] pixels, int width, int height, Point a, Point b) {
        double length = Math.hypot(b.x - a.x, b.y - a.y);
        double reach = Math.min(MAX_REACH_PX, length * REACH);
        if (reach < MIN_REACH_PX) return null;
        double alongX = (b.x - a.x) / length, alongY = (b.y - a.y) / length;

        // Stay away from the corners, where the neighboring edges interfere
        int lines = (int) (0.7 * length);
        int half = (int) (reach / STEP_PX);
        var samples = new double[lines][2 * half + 1];
        var position = new double[lines];
        int valid = 0;
        double sumT = 0, sumP = 0, sumTT = 0, sumTP = 0;
        for (int line = 0; line < lines; line++) {
            double t = 0.15 * length + line;
            for (int i = -half; i <= half; i++) {
                double x = a.x + alongX * t - alongY * i * STEP_PX;
                double y = a.y + alongY * t + alongX * i * STEP_PX;
                if (x < 0 || y < 0 || x >= width - 1 || y >= height - 1) return null;
                samples[line][i + half] = interpolate(pixels, width, x, y);
            }
            position[line] = findStep(samples[line], half);
            if (Double.isNaN(position[line])) continue;
            valid++;
            sumT += line;
            sumP += position[line];
            sumTT += (double) line * line;
            sumTP += line * position[line];
        }
        if (valid < lines / 2 || valid < 8) return null;

        // The detected corners are only approximate, so fit where the edge really is
        double slope = (valid * sumTP - sumT * sumP) / (valid * sumTT - sumT * sumT);
        double offset = (sumP - slope * sumT) / valid;

        int halfBins = (int) ((reach - 1) / BIN_PX);
        var profile = new double[2 * halfBins + 1];
        var count = new int[2 * halfBins + 1];
        for (int line = 0; line < lines; line++) {
            for (int i = -half; i <= half; i++) {
                double distance = i * STEP_PX - (offset + slope * line);
                int bin = (int) Math.round(distance / BIN_PX) + halfBins;
                if (bin < 0 || bin >= profile.length) continue;
                profile[bin] += samples[line][i + half];
                count[bin]++;
            }
        }
        double darkest = Double.POSITIVE_INFINITY, brightest = Double.NEGATIVE_INFINITY;
        for (int i = 0; i < profile.length; i++) {
            if (count[i] == 0) return null;
            profile[i] /= count[i];
            darkest = Math.min(darkest, profile[i]);
            brightest = Math.max(brightest, profile[i]);
        }
        if (brightest - darkest < MIN_CONTRAST) return null;

        // Compare the steepest part of the edge to its brightness step. Looking for where the
        // profile levels off instead would fail with a blurred edge, which never does.
        int span = (int) Math.round(1 / BIN_PX);
        double steepest = 0;
        for (int i = span; i < profile.length; i++) {
            steepest = Math.max(steepest, Math.abs(profile[i] - profile[i - span]));
        }
        return new Edge((brightest - darkest) / steepest, brightest);
    }

    /** Where a line of samples crosses half way between its two ends, in pixels from its center. */
    private static double findStep(double[] line, int half) {
        double start = (line[0] + line[1]) / 2;
        double end = (line[line.length - 1] + line[line.length - 2]) / 2;
        if (Math.abs(end - start) < MIN_CONTRAST) return Double.NaN;
        return (crossing(line, (start + end) / 2, end > start) - half) * STEP_PX;
    }

    /** The interpolated index at which the profile first passes the given level. */
    private static double crossing(double[] profile, double level, boolean rising) {
        for (int i = 1; i < profile.length; i++) {
            if (rising ? profile[i] >= level : profile[i] <= level) {
                double step = profile[i] - profile[i - 1];
                return step == 0 ? i : i - 1 + (level - profile[i - 1]) / step;
            }
        }
        return Double.NaN;
    }

    private static double interpolate(byte[] pixels, int width, double x, double y) {
        int x0 = (int) x, y0 = (int) y;
        double fx = x - x0, fy = y - y0;
        int i = y0 * width + x0;
        return (1 - fy) * ((1 - fx) * (pixels[i] & 0xff) + fx * (pixels[i + 1] & 0xff))
                + fy
                        * ((1 - fx) * (pixels[i + width] & 0xff)
                                + fx * (pixels[i + width + 1] & 0xff));
    }

    static double median(List<Double> values) {
        if (values.isEmpty()) return Double.NaN;
        var sorted = new ArrayList<>(values);
        Collections.sort(sorted);
        int middle = sorted.size() / 2;
        return sorted.size() % 2 == 1
                ? sorted.get(middle)
                : (sorted.get(middle - 1) + sorted.get(middle)) / 2;
    }
}
