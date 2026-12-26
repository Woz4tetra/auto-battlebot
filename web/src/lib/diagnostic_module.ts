import type {
  DiagnosticValue,
  Diagnostics,
} from "../generated/msg/auto_battlebot/msg/diagnostics_pb";

export type Level = 0 | 1 | 2 | 3;
export const LEVEL_NAMES = ["OK", "WARN", "ERROR", "STALE"] as const;

type Value = number | string | null;

export interface DiagValue {
  key: string;
  value: Value;
  repeatedAgeMs: number | null;
}

export interface DiagModule {
  id: string;
  level: Level;
  message: string;
  updatedAt: number;
  values: DiagValue[];
}

const SEVERITY_BY_LEVEL: Record<Level, number> = { 0: 0, 1: 2, 2: 3, 3: 1 };

export function severity(level: Level): number {
  return SEVERITY_BY_LEVEL[level];
}

function scalar({ kind }: DiagnosticValue): Value {
  if (kind.case === "integer") return Number(kind.value);
  if (kind.case === "number") return Number.isFinite(kind.value) ? kind.value : null;
  return kind.value ?? null;
}

function sortedEntries<T>(map: Record<string, T>): [string, T][] {
  return Object.entries(map).sort(([a], [b]) => (a < b ? -1 : 1));
}

export function flatten(id: string, message: Diagnostics): Omit<DiagModule, "updatedAt"> {
  let level: Level = 0;
  let text = "";
  const values: DiagValue[] = [];
  for (const [name, sub] of sortedEntries(message.sections)) {
    const subLevel = Math.max(0, Math.min(3, sub.level - 1)) as Level;
    if (severity(subLevel) > severity(level)) {
      level = subLevel;
      if (sub.message) text = sub.message;
    } else if (!text && sub.message) {
      text = sub.message;
    }
    const prefix = name === id ? "" : `${name}/`;
    const repeatedAgeMs = sub.held ? sub.ageMs : null;
    for (const [key, value] of sortedEntries(sub.values)) {
      values.push({ key: prefix + key, value: scalar(value), repeatedAgeMs });
    }
  }
  return { id, level, message: text, values };
}
