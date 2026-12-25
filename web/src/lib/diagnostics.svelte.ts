import { connection } from "./connection";
import { flatten, severity, type DiagModule } from "./diagnostic_module";
import {
  DiagnosticsSchema,
  type Diagnostics,
} from "../generated/msg/auto_battlebot/msg/diagnostics_pb";

const PREFIX = "/diagnostics/";
const HISTORY_MS = 60_000;
const MODULES_REBUILD_HZ = 4;

class DiagnosticsStore {
  modules = $state.raw<DiagModule[]>([]);
  historyVersion = $state(0);

  #latest = new Map<string, DiagModule>();
  #history = new Map<string, Map<string, { t: number[]; v: number[] }>>();
  #unsubs = new Map<string, () => void>();
  #dirty = false;
  #started = false;

  start(): void {
    if (this.#started) return;
    this.#started = true;
    connection.onChannels((channels) => {
      for (const topic of channels.keys()) {
        if (topic.startsWith(PREFIX) && !this.#unsubs.has(topic)) {
          const id = topic.slice(PREFIX.length);
          this.#unsubs.set(
            topic,
            connection.subscribeTopic(topic, DiagnosticsSchema, (m) => this.#onMessage(id, m)),
          );
        }
      }
    });
    setInterval(() => this.#flush(), 1000 / MODULES_REBUILD_HZ);
  }

  get sorted(): DiagModule[] {
    return [...this.modules].sort(
      (a, b) => severity(b.level) - severity(a.level) || a.id.localeCompare(b.id),
    );
  }

  get(id: string): DiagModule | undefined {
    return this.modules.find((m) => m.id === id);
  }

  history(id: string, key: string): { t: number[]; v: number[] } | undefined {
    return this.#history.get(id)?.get(key);
  }

  #onMessage(id: string, message: Diagnostics): void {
    const now = Date.now();
    const module = { ...flatten(id, message), updatedAt: now };
    this.#latest.set(id, module);
    let perKey = this.#history.get(id);
    if (!perKey) {
      perKey = new Map();
      this.#history.set(id, perKey);
    }
    for (const { key, value, repeatedAgeMs } of module.values) {
      if (repeatedAgeMs !== null) continue;
      if (typeof value !== "number" || !Number.isFinite(value)) continue;
      let series = perKey.get(key);
      if (!series) {
        series = { t: [], v: [] };
        perKey.set(key, series);
      }
      series.t.push(now);
      series.v.push(value);
    }
    this.#dirty = true;
  }

  #flush(): void {
    if (!this.#dirty) return;
    this.#dirty = false;
    const cutoff = Date.now() - HISTORY_MS;
    for (const perKey of this.#history.values()) {
      for (const series of perKey.values()) {
        let drop = 0;
        while (drop < series.t.length && series.t[drop] < cutoff) drop++;
        if (drop > 0) {
          series.t.splice(0, drop);
          series.v.splice(0, drop);
        }
      }
    }
    this.modules = [...this.#latest.values()];
    this.historyVersion += 1;
  }
}

export const diagnostics = new DiagnosticsStore();
