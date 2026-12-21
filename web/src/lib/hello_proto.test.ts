import { create, fromBinary, toBinary } from "@bufbuild/protobuf";
import { describe, expect, it } from "vitest";
import {
  Hello_Kind,
  HelloPointSchema,
  HelloSchema,
} from "../generated/msg/auto_battlebot/msg/hello_pb";
import goldenHex from "../../../tests/fixtures/msg/hello.hex?raw";

const golden = Uint8Array.from(
  goldenHex
    .trim()
    .match(/../g)!
    .map((byte: string) => parseInt(byte, 16)),
);

function goldenMessage() {
  return create(HelloSchema, {
    name: "hello",
    value: 1.5,
    stampNs: 1732838400123456789n,
    samples: [0.25, -2.0],
    kind: Hello_Kind.GREETING,
    maybe: 0.0,
    point: create(HelloPointSchema, { x: 1.0, y: -1.0 }),
  });
}

describe("hello.proto", () => {
  it("encodes the golden bytes", () => {
    expect(toBinary(HelloSchema, goldenMessage())).toEqual(golden);
  });

  it("decodes the golden bytes", () => {
    const decoded = fromBinary(HelloSchema, golden);
    expect(decoded.name).toBe("hello");
    expect(decoded.stampNs).toBe(1732838400123456789n);
    expect(decoded.maybe).toBe(0);
    expect(decoded.point?.y).toBe(-1);
    expect(decoded.kind).toBe(Hello_Kind.GREETING);
  });
});
