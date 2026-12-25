import { create, fromBinary, toBinary } from "@bufbuild/protobuf";
import { describe, expect, it } from "vitest";
import { FrameMetaSchema } from "../generated/msg/auto_battlebot/msg/recording_pb";
import goldenHex from "../../../tests/fixtures/msg/frame_meta.hex?raw";

const golden = Uint8Array.from(
  goldenHex
    .trim()
    .match(/../g)!
    .map((byte: string) => parseInt(byte, 16)),
);

describe("recording.proto FrameMeta", () => {
  it("encodes the golden bytes", () => {
    const meta = create(FrameMetaSchema, {
      imageStampNs: 1788011445339499712n,
      videoFrameIndex: 42n,
    });
    expect(toBinary(FrameMetaSchema, meta)).toEqual(golden);
  });

  it("decodes the golden bytes", () => {
    const decoded = fromBinary(FrameMetaSchema, golden);
    expect(decoded.imageStampNs).toBe(1788011445339499712n);
    expect(decoded.videoFrameIndex).toBe(42n);
  });
});
