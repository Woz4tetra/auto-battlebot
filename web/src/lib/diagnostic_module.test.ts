import { create, fromBinary } from "@bufbuild/protobuf";
import { describe, expect, it } from "vitest";
import {
  DiagnosticLevel,
  DiagnosticsSchema,
} from "../generated/msg/auto_battlebot/msg/diagnostics_pb";
import { flatten } from "./diagnostic_module";
import goldenHex from "../../../tests/fixtures/msg/diagnostics.hex?raw";

describe("flatten", () => {
  it("sorts keys, prefixes subsections, keeps types, and reports the worst level", () => {
    const module = flatten(
      "runner",
      create(DiagnosticsSchema, {
        sections: {
          runner: {
            level: DiagnosticLevel.OK,
            values: {
              rate: { kind: { case: "number", value: 59.5 } },
              count: { kind: { case: "integer", value: 3n } },
              mode: { kind: { case: "text", value: "auto" } },
            },
          },
          tick: {
            level: DiagnosticLevel.WARN,
            message: "slow",
            ageMs: 40,
            held: true,
            values: { gap: { kind: { case: "number", value: NaN } } },
          },
        },
      }),
    );
    expect(module.level).toBe(1);
    expect(module.message).toBe("slow");
    expect(module.values).toEqual([
      { key: "count", value: 3, repeatedAgeMs: null },
      { key: "mode", value: "auto", repeatedAgeMs: null },
      { key: "rate", value: 59.5, repeatedAgeMs: null },
      { key: "tick/gap", value: null, repeatedAgeMs: 40 },
    ]);
  });

  it("reads the golden bytes the Python writer produces", () => {
    const bytes = Uint8Array.from(goldenHex.trim().match(/../g)!, (byte) => parseInt(byte, 16));
    expect(flatten("runner", fromBinary(DiagnosticsSchema, bytes))).toEqual({
      id: "runner",
      level: 1,
      message: "slow",
      values: [{ key: "tick/elapsed_ms", value: 12.5, repeatedAgeMs: 40.5 }],
    });
  });
});
