import { connection, type CommandAck, type ConnectionState } from "./connection";
import type { DescMessage } from "@bufbuild/protobuf";
import {
  AppSchema,
  BatterySchema,
  CameraSettingsSchema,
  NetworkSchema,
  ResolvedConfigSchema,
  SticksSchema,
  SystemSchema,
  TracksSchema,
  type App,
  type Battery,
  type CameraSettings,
  type Network,
  type ResolvedConfig,
  type Sticks,
  type System,
  type Tracks,
} from "../generated/msg/auto_battlebot/msg/status/status_pb";
import { commandTopic, type CommandFields } from "./protocol";

export const APP_DOWN_AFTER_MS = 2000;
const HEALTH_PERIOD_MS = 5000;
const NEW_FILE_JUMP_MS = 1000;

export type LinkKind = "cable" | "wifi" | "local";

interface Health {
  app_connected: boolean;
  link: LinkKind;
}

class StatusStore {
  connection = $state<ConnectionState>("closed");
  system = $state.raw<System | null>(null);
  app = $state.raw<App | null>(null);
  config = $state.raw<ResolvedConfig | null>(null);
  sticks = $state.raw<Sticks | null>(null);
  tracks = $state.raw<Tracks | null>(null);
  network = $state.raw<Network | null>(null);
  battery = $state.raw<Battery | null>(null);
  camera = $state.raw<CameraSettings | null>(null);
  health = $state.raw<Health | null>(null);
  notice = $state.raw<{ text: string; ok: boolean; at: number } | null>(null);

  systemAt = $state(0);
  nowMs = $state(Date.now());
  recordingSince = $state<number | null>(null);
  mcapFileSince = $state<number | null>(null);

  appUp = $derived(this.connection === "open" && this.nowMs - this.systemAt < APP_DOWN_AFTER_MS);
  recording = $derived(!!this.system && (this.system.cameraRecording || this.system.mcapRecording));

  #started = false;

  start(): void {
    if (this.#started) return;
    this.#started = true;

    connection.onState((s) => {
      this.connection = s;
    });
    connection.subscribe(SystemSchema, (m) => {
      const recording = m.cameraRecording || m.mcapRecording;
      if (recording && this.recordingSince === null) this.recordingSince = Date.now();
      if (!recording) this.recordingSince = null;
      const since = m.mcapFileS == null ? null : Date.now() - m.mcapFileS * 1000;
      if (
        since === null ||
        this.mcapFileSince === null ||
        Math.abs(since - this.mcapFileSince) > NEW_FILE_JUMP_MS
      ) {
        this.mcapFileSince = since;
      }
      this.system = m;
      this.systemAt = Date.now();
    });
    connection.subscribe(AppSchema, (m) => (this.app = m));
    connection.subscribe(ResolvedConfigSchema, (m) => (this.config = m));
    connection.subscribe(SticksSchema, (m) => (this.sticks = m));
    connection.subscribe(TracksSchema, (m) => (this.tracks = m));
    connection.subscribe(NetworkSchema, (m) => (this.network = m));
    connection.subscribe(BatterySchema, (m) => (this.battery = m));
    connection.subscribe(CameraSettingsSchema, (m) => (this.camera = m));
    connection.start();

    setInterval(() => (this.nowMs = Date.now()), 500);
    void this.#pollHealth();
    setInterval(() => void this.#pollHealth(), HEALTH_PERIOD_MS);
  }

  async command<T extends DescMessage>(
    schema: T,
    fields: CommandFields<T>,
  ): Promise<CommandAck | null> {
    const topic = commandTopic(schema);
    try {
      const ack = await connection.send(schema, fields);
      if (ack.message || !ack.accepted) {
        this.notice = {
          text: ack.message || `${topic} rejected`,
          ok: ack.accepted,
          at: Date.now(),
        };
      }
      return ack;
    } catch (err) {
      const reason = err instanceof Error ? err.message : String(err);
      this.notice = {
        text: `${topic.replace("/command/", "")}: ${reason}`,
        ok: false,
        at: Date.now(),
      };
      return null;
    }
  }

  async #pollHealth(): Promise<void> {
    try {
      const res = await fetch("/healthz", { cache: "no-store" });
      if (!res.ok) throw new Error(String(res.status));
      const body = (await res.json()) as Partial<Health>;
      this.health = {
        app_connected: !!body.app_connected,
        link: body.link === "cable" || body.link === "wifi" ? body.link : "local",
      };
    } catch {
      this.health = null;
    }
  }
}

export const status = new StatusStore();
