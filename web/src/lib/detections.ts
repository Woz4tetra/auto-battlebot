import { fromBinary } from "@bufbuild/protobuf";
import {
  DetectionsSchema,
  type Detections,
} from "../generated/msg/auto_battlebot/msg/recording_pb";

export type { Detection, Detections } from "../generated/msg/auto_battlebot/msg/recording_pb";

export function decodeDetections(data: Uint8Array): Detections | null {
  try {
    return fromBinary(DetectionsSchema, data);
  } catch {
    return null;
  }
}
