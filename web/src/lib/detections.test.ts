import { describe, expect, it } from "vitest";
import { decodeDetections } from "./detections";
import goldenHex from "../../../tests/fixtures/msg/detections.hex?raw";

const golden = Uint8Array.from(
  goldenHex
    .trim()
    .match(/../g)!
    .map((byte: string) => parseInt(byte, 16)),
);

describe("decodeDetections", () => {
  it("reads the golden bytes", () => {
    const message = decodeDetections(golden);
    expect([message?.w, message?.h]).toEqual([1280, 720]);
    const det = message?.dets[0];
    expect(det?.label).toBe("mr_stabs_mk1");
    expect([det?.x1, det?.y1, det?.x2, det?.y2]).toEqual([10, 20, 110, 120]);
    expect(det?.kps[0].confidence).toBe(0.98);
  });

  it("returns null for truncated bytes", () => {
    expect(decodeDetections(golden.slice(0, -3))).toBeNull();
  });
});
