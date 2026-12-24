<script setup lang="ts">
import { computed } from "vue";
import { formatTrust, TRUST_DISTANCE_M, trustGrade } from "@/lib/CalibrationTrust";
import type { CalibrationRepeatability } from "@/types/SettingTypes";
import IconCheckCircle from "~icons/mdi/check-circle";
import IconAlertCircleOutline from "~icons/mdi/alert-circle-outline";
import IconHelpCircleOutline from "~icons/mdi/help-circle-outline";

const props = defineProps<{ repeatability?: CalibrationRepeatability | null }>();

const trust = computed(() => {
  if (!props.repeatability) {
    return {
      color: "info",
      icon: IconHelpCircleOutline,
      title: "Trust: unknown",
      detail: "Only available for calibrations made here from at least 20 snapshots."
    } as const;
  }
  const { typicalPercent, edgePercent } = props.repeatability;
  const summary =
    `Calibration error should typically move a tag ${TRUST_DISTANCE_M} m away by less than ` +
    `${formatTrust(typicalPercent)}, or ${formatTrust(edgePercent)} near the edges of the image.`;
  const grade = trustGrade(props.repeatability);
  if (grade === "poor") {
    return {
      color: "error",
      icon: IconAlertCircleOutline,
      title: "Trust: poor",
      detail: `${summary} Collect more snapshots${edgePercent > 4 * typicalPercent ? ", especially at the edges and corners" : " with more varied positions, distances and tilts"}.`
    } as const;
  }
  if (grade === "fair") {
    return {
      color: "warning",
      icon: IconAlertCircleOutline,
      title: "Trust: fair",
      detail: `${summary} More varied snapshots would improve it.`
    } as const;
  }
  return { color: "success", icon: IconCheckCircle, title: "Trust: good", detail: summary } as const;
});
</script>

<template>
  <pv-alert :color="trust.color" :icon="trust.icon">
    <div class="text-base font-semibold">{{ trust.title }}</div>
    <div>{{ trust.detail }}</div>
  </pv-alert>
</template>
