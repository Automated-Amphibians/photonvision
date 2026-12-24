<script setup lang="ts">
import { computed } from "vue";
import { useStateStore } from "@/stores/StateStore";
import { formatTrust, smoothTrust, TRUST_DISTANCE_M, trustColor, trustGrade } from "@/lib/CalibrationTrust";
import { useThemeColor } from "@/lib/ComponentUtils";

const data = computed(() => useStateStore().calibrationData);
const history = computed(() => data.value.trustHistory);
const latest = computed(() => smoothTrust(history.value));
const grade = computed(() => (latest.value ? trustGrade(latest.value) : undefined));

const status = computed(() => {
  if (data.value.estimatingTrust) return "Checking accuracy...";
  const remaining = data.value.nextTrustAt - data.value.imageCount;
  if (remaining <= 0) return "Checking accuracy next";
  return `${latest.value ? "Next" : "First"} accuracy check in ${remaining} ${remaining === 1 ? "snapshot" : "snapshots"}`;
});

const change = computed(() => {
  if (!latest.value || history.value.length < 2) return "";
  const first = history.value[0].typicalPercent;
  return latest.value.typicalPercent < 0.8 * first
    ? `Down from ${formatTrust(first)} at ${history.value[0].snapshots} snapshots`
    : `Started at ${formatTrust(first)}`;
});

// Whether the last few checks brought no real improvement over the best one before them
const RECENT = 3;
const leveledOff = computed(() => {
  if (history.value.length < RECENT + 2) return false;
  const best = (points: typeof history.value) => Math.min(...points.map((it) => it.typicalPercent));
  return best(history.value.slice(-RECENT)) > 0.9 * best(history.value.slice(0, -RECENT));
});
const advice = computed(() => {
  if (!grade.value) return "";
  if (grade.value === "good") {
    return leveledOff.value
      ? "Good, and no longer improving. You can finish."
      : "Good enough to finish, or keep improving it.";
  }
  return leveledOff.value
    ? "Not improving with these views. Try different distances, tilts, or parts of the image."
    : "Keep going.";
});

// Bars show the error, so they shrink as the calibration improves
const bars = computed(() => {
  const shown = history.value.slice(-30);
  const max = Math.max(...shown.map((it) => it.typicalPercent));
  return shown.map((it) => ({
    key: `${it.snapshots}-${it.typicalPercent}`,
    height: `${Math.max(6, (100 * it.typicalPercent) / max)}%`,
    grade: trustGrade(it),
    title: `${it.snapshots} snapshots: ${formatTrust(it.typicalPercent)}`
  }));
});
const { solid: good } = useThemeColor(() => trustColor.good);
const { solid: fair } = useThemeColor(() => trustColor.fair);
const { solid: poor } = useThemeColor(() => trustColor.poor);
const barColor = computed(() => ({ good: good.value, fair: fair.value, poor: poor.value }));
</script>

<template>
  <div class="rounded-lg border border-white/20 p-4">
    <div class="flex flex-wrap items-end justify-between gap-4">
      <div>
        <div class="text-sm tabular-nums">{{ data.imageCount }} snapshots</div>
        <div class="text-sm">Accuracy so far, {{ TRUST_DISTANCE_M }} m away (lower is better)</div>
        <div class="text-3xl font-semibold tabular-nums">
          {{ latest ? formatTrust(latest.typicalPercent) : "--" }}
          <span v-if="grade" class="text-base">{{ grade }}</span>
        </div>
        <div v-if="latest" class="text-sm tabular-nums">Near the edges: {{ formatTrust(latest.edgePercent) }}</div>
      </div>
      <div v-if="bars.length" class="flex h-16 items-end gap-1" aria-hidden="true">
        <div
          v-for="bar in bars"
          :key="bar.key"
          class="w-3 rounded-t"
          :title="bar.title"
          :style="{ height: bar.height, backgroundColor: barColor[bar.grade] }"
        />
      </div>
    </div>
    <div v-if="latest" class="pt-2 text-sm">
      {{ change }}<template v-if="change">. </template><strong>{{ advice }}</strong>
    </div>
    <div class="pt-1 text-sm opacity-75" role="status">{{ status }}</div>
  </div>
</template>
