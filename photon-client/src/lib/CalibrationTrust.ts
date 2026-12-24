import type { CalibrationRepeatability } from "@/types/SettingTypes";

// Errors are easiest to judge at a distance tags are typically seen from
export const TRUST_DISTANCE_M = 4;

export type TrustGrade = "good" | "fair" | "poor";

// Keep in sync with CalibrationRepeatability.java
export const trustGrade = ({ typicalPercent, edgePercent }: CalibrationRepeatability): TrustGrade => {
  if (typicalPercent >= 1.5 || edgePercent >= 6) return "poor";
  if (typicalPercent >= 0.75 || edgePercent >= 2.5) return "fair";
  return "good";
};

export const trustColor = { good: "success", fair: "warning", poor: "error" } as const;

export const formatTrust = (percent: number): string => {
  const cm = percent * TRUST_DISTANCE_M;
  return cm < 10 ? `${cm.toFixed(1)} cm` : cm < 100 ? `${cm.toFixed(0)} cm` : "over 1 m";
};

// Single estimates vary a lot, so while collecting snapshots use the median of the latest ones.
// Keep in sync with Calibrate3dPipeline.java
const SMOOTHING = 3;
const median = (values: number[]) => {
  const sorted = [...values].sort((a, b) => a - b);
  const middle = Math.floor(sorted.length / 2);
  return sorted.length % 2 ? sorted[middle] : (sorted[middle - 1] + sorted[middle]) / 2;
};
export const smoothTrust = (history: CalibrationRepeatability[]): CalibrationRepeatability | undefined => {
  const recent = history.slice(-SMOOTHING);
  if (!recent.length) return undefined;
  return {
    typicalPercent: median(recent.map((it) => it.typicalPercent)),
    edgePercent: median(recent.map((it) => it.edgePercent))
  };
};

// In simulated sessions, the calibration with the lower estimate really was the better one in about
// 55% of cases with a difference below 1.5x, 75% with one below 3x, and 90% above that
const PROBABLE = 1.5;
const CLEAR = 3;

export type TrustComparison = "clearlyBetter" | "better" | "unclear" | "worse" | "clearlyWorse" | "unknown";

export const compareTrust = (
  current: CalibrationRepeatability | null | undefined,
  previous: CalibrationRepeatability | null | undefined
): TrustComparison => {
  if (!current || !previous) return "unknown";
  const typical = current.typicalPercent / previous.typicalPercent;
  const edge = current.edgePercent / previous.edgePercent;
  // Better in the center but worse near the edges, or the other way round
  if ((typical < 1 && edge > PROBABLE) || (typical > 1 && edge < 1 / PROBABLE)) return "unclear";
  if (typical <= 1 / CLEAR) return "clearlyBetter";
  if (typical <= 1 / PROBABLE) return "better";
  if (typical >= CLEAR) return "clearlyWorse";
  if (typical >= PROBABLE) return "worse";
  return "unclear";
};
