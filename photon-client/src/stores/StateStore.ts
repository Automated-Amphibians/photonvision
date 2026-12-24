import { defineStore } from "pinia";
import type { PvColor } from "@/lib/ComponentUtils";
import type { LogMessage, VsmState } from "@/types/SettingTypes";
import type { AutoReconnectingWebsocket } from "@/lib/AutoReconnectingWebsocket";
import type { MultitagResult, PipelineResult } from "@/types/PhotonTrackingTypes";
import { useCameraSettingsStore } from "@/stores/settings/CameraSettingsStore";
import type {
  CalibrationTrustPoint,
  WebsocketCalibrationData,
  WebsocketLogMessage,
  WebsocketNTUpdate,
  WebsocketPipelineResultUpdate
} from "@/types/WebsocketDataTypes";

export interface NTConnectionStatus {
  connected: boolean;
  address?: string;
  clients?: number;
}

interface NetworkUsageEntry {
  time: number;
  usage: number;
}

interface StateStore {
  backendConnected: boolean;
  websocket?: AutoReconnectingWebsocket;
  ntConnectionStatus: NTConnectionStatus;
  showLogModal: boolean;
  sidebarFolded: boolean;
  logMessages: LogMessage[];
  currentCameraUniqueName: string;
  networkUsageHistory: NetworkUsageEntry[];

  // Key is a string, although often used as an index, because we need to reference using the camera unique name at times.
  backendResults: Record<string, PipelineResult>;
  multitagResultBuffer: Record<string, MultitagResult[]>;

  colorPickingMode: boolean;

  calibrationData: {
    imageCount: number;
    videoFormatIndex: number;
    autoCalibrate: boolean;
    // Null when the backend reports no board visible during auto calibration
    movedFarEnough: boolean | null;
    guidedCapture: boolean;
    distinctViews: number;
    sampledCells: number;
    totalCells: number;
    scaleBands: number;
    tiltedViews: number;
    ready: boolean;
    storageLimited: boolean;
    guidance: string;
    feedback: string;
    // Accuracy estimates made while collecting snapshots, oldest first
    trustHistory: CalibrationTrustPoint[];
    nextTrustAt: number;
    estimatingTrust: boolean;
  };

  // UI-only flag to allow calibration with fewer than the recommended number of snapshots
  bypassMinCalibrationImages: boolean;

  snackbarData: {
    show: boolean;
    progressBar: number;
    progressBarColor: PvColor;
    message: string;
    color: PvColor;
    timeout: number;
  };

  vsmState: VsmState;
}

export const useStateStore = defineStore("state", {
  state: (): StateStore => {
    const cameraStore = useCameraSettingsStore();
    return {
      backendConnected: false,
      websocket: undefined,
      ntConnectionStatus: {
        connected: false
      },
      showLogModal: false,
      // Ignored if the display is too small
      sidebarFolded:
        localStorage.getItem("sidebarFolded") === null ? false : localStorage.getItem("sidebarFolded") === "true",
      logMessages: [],
      currentCameraUniqueName: Object.keys(cameraStore.cameras)[0],
      networkUsageHistory: [],

      backendResults: {
        0: {
          classNames: [],
          fps: 1,
          latency: 2,
          sequenceID: 3,
          targets: [],
          multitagResult: undefined
        }
      },
      multitagResultBuffer: {},

      colorPickingMode: false,

      calibrationData: {
        imageCount: 0,
        videoFormatIndex: 0,
        autoCalibrate: false,
        movedFarEnough: null,
        guidedCapture: false,
        distinctViews: 0,
        sampledCells: 0,
        totalCells: 0,
        scaleBands: 0,
        tiltedViews: 0,
        ready: false,
        storageLimited: false,
        guidance: "",
        feedback: "",
        trustHistory: [],
        nextTrustAt: 0,
        estimatingTrust: false
      },

      bypassMinCalibrationImages: false,

      snackbarData: {
        show: false,
        progressBar: -1,
        progressBarColor: "info",
        message: "No Message",
        color: "info",
        timeout: 2000
      },

      vsmState: {
        allConnectedCameras: [],
        completelyBrokenCameraUniquePaths: [],
        disabledConfigs: []
      }
    };
  },
  getters: {
    currentPipelineResults(): PipelineResult | undefined {
      return this.backendResults[this.currentCameraUniqueName.toString()];
    },
    currentMultitagBuffer(): MultitagResult[] | undefined {
      if (!this.multitagResultBuffer[this.currentCameraUniqueName])
        this.multitagResultBuffer[this.currentCameraUniqueName] = [];
      return this.multitagResultBuffer[this.currentCameraUniqueName];
    }
  },
  actions: {
    setSidebarFolded(value: boolean) {
      this.sidebarFolded = value;
      localStorage.setItem("sidebarFolded", Boolean(value).toString());
    },
    addLogFromWebsocket(data: WebsocketLogMessage) {
      this.logMessages.push({
        level: data.logMessage.logLevel,
        message: data.logMessage.logMessage,
        timestamp: new Date()
      });
    },
    updateNTConnectionStatusFromWebsocket(data: WebsocketNTUpdate) {
      this.ntConnectionStatus = {
        connected: data.connected,
        address: data.address,
        clients: data.clients
      };
    },
    updateBackendResultsFromWebsocket(data: WebsocketPipelineResultUpdate) {
      this.backendResults = {
        ...this.backendResults,
        ...data
      };

      for (const key in data) {
        const multitagRes = data[key].multitagResult;

        if (multitagRes) {
          if (!this.multitagResultBuffer[key]) {
            this.multitagResultBuffer[key] = [];
          }

          this.multitagResultBuffer[key].push(multitagRes);
          if (this.multitagResultBuffer[key].length > 100) {
            this.multitagResultBuffer[key].shift();
          }
        }
      }
    },
    updateCalibrationStateValuesFromWebsocket(data: WebsocketCalibrationData) {
      this.calibrationData = {
        imageCount: data.count,
        videoFormatIndex: data.videoModeIndex,
        autoCalibrate: data.autoCalibrate ?? false,
        movedFarEnough: data.movedFarEnough ?? null,
        guidedCapture: data.guidedCapture ?? false,
        distinctViews: data.distinctViews ?? 0,
        sampledCells: data.sampledCells ?? 0,
        totalCells: data.totalCells ?? 0,
        scaleBands: data.scaleBands ?? 0,
        tiltedViews: data.tiltedViews ?? 0,
        ready: data.ready ?? false,
        storageLimited: data.storageLimited ?? false,
        guidance: data.guidance ?? "",
        feedback: data.feedback ?? "",
        trustHistory: data.trustHistory ?? [],
        nextTrustAt: data.nextTrustAt ?? 0,
        estimatingTrust: data.estimatingTrust ?? false
      };
    },
    updateDiscoveredCameras(data: VsmState) {
      this.vsmState = data;
    },
    showSnackbarMessage(data: {
      message: string;
      color: PvColor;
      timeout?: number;
      progressBar?: number;
      progressBarColor?: PvColor;
    }) {
      this.snackbarData = {
        show: true,
        progressBar: data.progressBar || -1,
        message: data.message,
        color: data.color,
        progressBarColor: data.progressBarColor || "primary",
        timeout: data.timeout || 5000
      };
    }
  }
});
