import type {
  CameraSettings,
  CameraSettingLimits,
} from "../generated/msg/auto_battlebot/msg/camera_pb";
import { AntiBanding } from "../generated/msg/auto_battlebot/msg/camera_pb";
import { CameraProfileSchema } from "../generated/msg/auto_battlebot/msg/command/command_pb";
import { CameraProfileAction } from "../generated/msg/auto_battlebot/msg/common_pb";
import { status } from "./status.svelte";

export const DEFAULT_PROFILE = "DEFAULT";

export interface Control {
  key: Exclude<keyof CameraSettingLimits, "antiBanding" | "$typeName" | "$unknown">;
  label: string;
  step: number;
  autoSwitchKey?: "autoExposure" | "autoWhiteBalance";
  format: (v: number) => string;
}

export const CONTROLS: Control[] = [
  {
    key: "exposureUs",
    label: "EXPOSURE TIME",
    step: 100,
    autoSwitchKey: "autoExposure",
    format: (v) => `${(v / 1000).toFixed(2)} ms`,
  },
  {
    key: "analogGainMdb",
    label: "ANALOG GAIN",
    step: 500,
    autoSwitchKey: "autoExposure",
    format: (v) => `${(v / 1000).toFixed(1)} dB`,
  },
  {
    key: "digitalGain",
    label: "DIGITAL GAIN",
    step: 1,
    autoSwitchKey: "autoExposure",
    format: (v) => `${v}×`,
  },
  {
    key: "whiteBalanceK",
    label: "WHITE BALANCE",
    step: 100,
    autoSwitchKey: "autoWhiteBalance",
    format: (v) => `${v} K`,
  },
  { key: "saturation", label: "SATURATION", step: 1, format: (v) => String(v) },
  { key: "gamma", label: "GAMMA", step: 1, format: (v) => String(v) },
  { key: "sharpness", label: "SHARPNESS", step: 1, format: (v) => String(v) },
];

export const ANTI_BANDING = [
  { value: AntiBanding.OFF, label: "OFF" },
  { value: AntiBanding.AUTO, label: "AUTO" },
  { value: AntiBanding.HZ_50, label: "50" },
  { value: AntiBanding.HZ_60, label: "60" },
] as const;

export function summary(s: CameraSettings): string {
  const exposure = s.autoExposure
    ? "AUTO EXP"
    : `${(s.exposureUs / 1000).toFixed(1)} MS · ${(s.analogGainMdb / 1000).toFixed(0)} DB`;
  const wb = s.autoWhiteBalance ? "AUTO WB" : `${s.whiteBalanceK} K`;
  return `${exposure} · ${wb}`;
}

export function motionBlurMm(exposureUs: number, speedMps = 3): number {
  return Math.round((exposureUs / 1e6) * speedMps * 1000);
}

export function cameraProfile(action: CameraProfileAction, name: string) {
  return status.command(CameraProfileSchema, { action, name });
}

export function applyProfile(name: string) {
  return cameraProfile(CameraProfileAction.APPLY, name);
}
