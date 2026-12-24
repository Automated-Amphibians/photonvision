export interface Quaternion {
  X: number;
  Y: number;
  Z: number;
  W: number;
}

export interface Translation3d {
  x: number;
  y: number;
  z: number;
}

export interface Rotation3d {
  quaternion: Quaternion;
}

export interface Pose3d {
  translation: Translation3d;
  rotation: Rotation3d;
}

export interface Transform3d {
  translation: Translation3d;
  rotation: Rotation3d;
}

export interface FieldDimensions {
  length: number;
  width: number;
}

export interface FieldTag {
  ID: number;
  pose: Pose3d;
}

export interface Field {
  "field-dimensions": FieldDimensions;
  "field-tags": FieldTag[] | null;
}

export interface PhotonTarget {
  yaw: number;
  pitch: number;
  skew: number;
  area: number;
  // -1 if not set
  ambiguity: number;
  // -1 if not set
  fiducialId: number;
  confidence: number;
  classId: number;
  // undefined if 3d isn't enabled
  pose?: Transform3d;
}

export interface MultitagResult {
  bestTransform: Transform3d;
  bestReprojectionError: number;
  fiducialIDsUsed: number[];
}

export interface FocusAssistantStatus {
  state: "NO_TARGET" | "UNMEASURABLE" | "SETTLING" | "MOVING" | "TARGET_CHANGED" | "READY";
  // How far along the next reading is, from 0 to 1
  progress: number;
  target?: string;
  // Edge widths in pixels; lower is sharper. Missing until there has been a settled reading.
  edgeWidth?: number;
  readingAgeMs?: number;
  // Updated even while the target moves
  roughWidth?: number;
  best?: number;
  atBest: boolean;
  tooBright: boolean;
  markers: number;
}

export interface PipelineResult {
  sequenceID: number;
  fps: number;
  latency: number;
  // Focus pipeline
  focus?: number;
  focusAssistant?: FocusAssistantStatus;
  targets: PhotonTarget[];
  // undefined if multitag failed or non-tag pipeline
  multitagResult?: MultitagResult;
  // Object detection class names -- empty if not doing object detection
  classNames: string[];
}
