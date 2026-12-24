<script setup lang="ts">
import { computed, ref, watch } from "vue";
import { useIntervalFn } from "@vueuse/core";
import { useCameraSettingsStore } from "@/stores/settings/CameraSettingsStore";
import { useStateStore } from "@/stores/StateStore";
import IconHandBackRight from "~icons/mdi/hand-back-right";
import IconCheckerboard from "~icons/mdi/checkerboard";
import IconCheckCircle from "~icons/mdi/check-circle";
import IconArrowULeftTop from "~icons/mdi/arrow-u-left-top";
import IconRestart from "~icons/mdi/restart";

const status = computed(() => useStateStore().currentPipelineResults?.focusAssistant);
const format = (width?: number) => (width === undefined ? "--" : width.toFixed(2) + " px");
const percentOff = computed(() => {
  const { edgeWidth, best } = status.value ?? {};
  return edgeWidth === undefined || best === undefined ? 0 : Math.round((edgeWidth / best - 1) * 100);
});
const reading = computed(() => status.value?.state === "READY");

// Show that images are still being processed, and how old the reading is
const now = ref(Date.now());
const lastImage = ref(Date.now());
watch(
  () => useStateStore().currentPipelineResults?.sequenceID,
  () => (lastImage.value = now.value = Date.now())
);
useIntervalFn(() => (now.value = Date.now()), 250);
const sinceImage = computed(() => Math.max(0, now.value - lastImage.value) / 1000);
const stalled = computed(() => sinceImage.value > 1.5);
const readingAge = computed(() => {
  if (status.value?.readingAgeMs === undefined) return "No reading yet";
  const seconds = status.value.readingAgeMs / 1000 + sinceImage.value;
  return seconds < 1.5 ? "Updating live" : `Updated ${Math.round(seconds)} s ago`;
});

const message = computed(() => {
  if (stalled.value) {
    return {
      color: "error",
      icon: IconCheckerboard,
      title: "Not updating",
      detail: `The last image was processed ${Math.round(sinceImage.value)} s ago. Check the camera connection.`
    } as const;
  }
  switch (status.value?.state) {
    case "UNMEASURABLE":
      return {
        color: "warning",
        icon: IconCheckerboard,
        title: "Move the target closer",
        detail: "Its markers are too small or too faint to measure."
      } as const;
    case "SETTLING":
      return {
        color: "info",
        icon: IconHandBackRight,
        title: "Hold on, measuring",
        detail: "Keep your hand clear and the camera and target still."
      } as const;
    case "MOVING":
      return {
        color: "warning",
        icon: IconHandBackRight,
        title: "The target is moving",
        detail: "Prop it up; a hand-held board isn't steady enough. Until then there's only a rough reading."
      } as const;
    case "TARGET_CHANGED":
      return {
        color: "warning",
        icon: IconHandBackRight,
        title: "The view has changed",
        detail: "Clear anything covering the target. If you moved it on purpose, the best reading starts over."
      } as const;
    case "READY":
      return status.value.atBest
        ? ({
            color: "success",
            icon: IconCheckCircle,
            title: "Sharpest so far",
            detail: "Turn the lens a little further, then take your hand away."
          } as const)
        : ({
            color: "warning",
            icon: IconArrowULeftTop,
            title: `${percentOff.value}% softer than your best`,
            detail: "You've gone past the sharpest point. Turn the lens back a little."
          } as const);
    default:
      return {
        color: "warning",
        icon: IconCheckerboard,
        title: "No target found",
        detail:
          "Show a ChArUco calibration board or a 36h11 AprilTag. If it's in view, turn the lens until it looks roughly sharp."
      } as const;
  }
});

const resetBest = () => {
  const settings = useCameraSettingsStore().currentPipelineSettings as unknown as { focusResetCount?: number };
  useCameraSettingsStore().changeCurrentPipelineSetting(
    { focusResetCount: (settings.focusResetCount ?? 0) + 1 } as object,
    true
  );
};
</script>

<template>
  <div class="flex flex-col gap-3">
    <pv-alert :color="message.color" :icon="message.icon" role="status">
      <div class="text-lg font-semibold">{{ message.title }}</div>
      <div>{{ message.detail }}</div>
    </pv-alert>
    <div class="flex flex-col gap-1 text-sm">
      <div class="flex flex-wrap justify-between gap-x-4">
        <span>
          {{
            status?.markers
              ? `Seeing: ${status.target}, ${status.markers} ${status.markers === 1 ? "marker" : "markers"}`
              : "Seeing: nothing"
          }}
        </span>
        <span class="tabular-nums">Last image: {{ sinceImage.toFixed(1) }} s ago</span>
      </div>
      <div class="h-1.5 w-full overflow-hidden rounded-full bg-black/25" aria-hidden="true">
        <div
          class="bg-pv-primary h-full transition-[width] duration-100"
          :style="{ width: `${stalled ? 0 : (status?.progress ?? 0) * 100}%` }"
        />
      </div>
    </div>
    <pv-alert v-if="status?.tooBright" color="warning">
      The image is overexposed, which makes edges look softer. Lower the exposure or gain.
    </pv-alert>
    <div class="flex flex-wrap items-end gap-8">
      <div :class="{ 'opacity-45': !reading }">
        <div class="text-sm">Edge width now</div>
        <div class="text-3xl font-semibold tabular-nums">{{ format(status?.edgeWidth) }}</div>
        <div class="text-sm tabular-nums">{{ readingAge }}</div>
      </div>
      <div>
        <div class="text-sm">Best (lower is sharper)</div>
        <div class="text-3xl font-semibold tabular-nums">{{ format(status?.best) }}</div>
        <div class="text-sm tabular-nums">Rough, live: {{ format(status?.roughWidth) }}</div>
      </div>
      <pv-button :icon="IconRestart" :disabled="status?.best === undefined" @click="resetBest">Reset Best</pv-button>
    </div>
  </div>
</template>
