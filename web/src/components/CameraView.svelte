<script lang="ts">
  // Camera preview with the field outline (/status/tracks) and /keypoint_detections boxes drawn
  // over it. Each label has one color (lib/robots.ts, from [ui.label_colors]), shared with the
  // top-down view.
  //
  // Source choice: H.264 from /camera/preview_video when WebCodecs exists and the channel is
  // advertised, otherwise JPEG from /camera/preview. The video channel can be advertised and still
  // never send (the encoder failed to open), so no decoded frame within 2 s of subscribing drops
  // back to JPEG until the channel is advertised again or the app comes up again.
  import { onDestroy, untrack } from "svelte";
  import { connection } from "../lib/connection";
  import { decodeCompressed, decodeImage } from "../lib/image";
  import { H264Decoder, videoDecodeSupported } from "../lib/video";
  import { displayLabel, robotColor } from "../lib/robots";
  import { status } from "../lib/status.svelte";
  import { create } from "@bufbuild/protobuf";
  import { ImagePointSchema } from "../generated/msg/auto_battlebot/msg/common_pb";
  import { aimDrag, type AimPoint } from "../lib/aim";

  let { showLabel = true }: { showLabel?: boolean } = $props();

  const JPEG_TOPIC = "/camera/preview";
  const VIDEO_TOPIC = "/camera/preview_video";
  const DET_TOPIC = "/keypoint_detections";
  const VIDEO_TIMEOUT_MS = 2000;
  const STALE_MS = 2000;
  // Off-white, so it never matches a robot color from [ui.label_colors].
  const OUTLINE_COLOR = "rgba(242, 241, 236, 0.75)";
  // The held target. Amber on video in both themes, like --amber in dark mode.
  const HELD_COLOR = "#f5b83d";

  interface Rect {
    x: number;
    y: number;
    w: number;
    h: number;
  }
  const overlapArea = (a: Rect, b: Rect) =>
    Math.max(0, Math.min(a.x + a.w, b.x + b.w) - Math.max(a.x, b.x)) *
    Math.max(0, Math.min(a.y + a.h, b.y + b.h) - Math.max(a.y, b.y));

  interface Detection {
    x1: number;
    y1: number;
    x2: number;
    y2: number;
    conf: number;
    class_id: number;
    label: string;
    kps?: [number, number, number][];
  }
  interface Detections {
    stamp: number;
    w: number;
    h: number;
    dets: Detection[];
  }

  let canvas: HTMLCanvasElement | undefined = $state();
  let source = $state<"video" | "jpeg">("jpeg");
  let lastFrameAt = $state(0);
  let now = $state(Date.now());
  let frameSize = $state<[number, number]>([640, 360]);

  let frame: ImageBitmap | VideoFrame | null = null;
  let detections: Detections | null = null;
  let drawQueued = false;

  // The video channel id that failed, so a re-advertised channel gets another try.
  let videoFailedFor = $state<number | null>(null);
  let videoChannelId = $state<number | null>(null);

  const unsubChannels = connection.onChannels((channels) => {
    videoChannelId = channels.get(VIDEO_TOPIC)?.id ?? null;
  });

  // The relay keeps the channel, and its id, across app restarts. A page that loaded while the app
  // was still starting (the kiosk at boot or after a deploy) gave up on a channel with nothing to
  // send yet, so each time the app comes up the video path gets another try.
  let appWasUp = false;
  $effect(() => {
    const up = status.appUp;
    if (up && !appWasUp) videoFailedFor = null;
    appWasUp = up;
  });
  const clock = setInterval(() => (now = Date.now()), 500);
  const unsubDets = connection.subscribeJson<Detections>(DET_TOPIC, (m) => {
    detections = m;
    queueDraw();
  });

  $effect(() => {
    const id = videoChannelId;
    const useVideo = videoDecodeSupported() && id !== null && id !== videoFailedFor;
    return untrack(() => (useVideo ? startVideo(id) : startJpeg()));
  });

  function setFrame(next: ImageBitmap | VideoFrame) {
    frame?.close();
    frame = next;
    const w = "displayWidth" in next ? next.displayWidth : next.width;
    const h = "displayHeight" in next ? next.displayHeight : next.height;
    if (w !== frameSize[0] || h !== frameSize[1]) frameSize = [w, h];
    lastFrameAt = Date.now();
    queueDraw();
  }

  function startJpeg(): () => void {
    source = "jpeg";
    let decoding = false;
    let closed = false;
    const unsub = connection.subscribeRaw(JPEG_TOPIC, (m) => {
      // One decode in flight at a time; frames that arrive meanwhile are skipped.
      if (decoding) return;
      decoding = true;
      decodeImage(m.channel, m.data)
        .then((bitmap) => (closed ? bitmap.close() : setFrame(bitmap)))
        .catch((err) => console.warn("preview decode failed", err))
        .finally(() => (decoding = false));
    });
    return () => {
      closed = true;
      unsub();
    };
  }

  function startVideo(channelId: number): () => void {
    source = "video";
    let closed = false;
    let decoded = false;
    const giveUp = (why: string) => {
      if (closed) return;
      console.warn(`H.264 preview unavailable (${why}); using JPEG`);
      videoFailedFor = channelId;
    };
    const decoder = new H264Decoder(
      (f) => {
        if (closed) return f.close();
        decoded = true;
        setFrame(f);
      },
      (err) => giveUp(err.message),
    );
    const unsub = connection.subscribeRaw(VIDEO_TOPIC, (m) => {
      try {
        decoder.push(decodeCompressed(m.channel, m.data).data);
      } catch (err) {
        giveUp(err instanceof Error ? err.message : String(err));
      }
    });
    const timer = setTimeout(() => {
      if (!decoded) giveUp(`no frame within ${VIDEO_TIMEOUT_MS} ms`);
    }, VIDEO_TIMEOUT_MS);
    return () => {
      closed = true;
      clearTimeout(timer);
      unsub();
      decoder.close();
    };
  }

  function queueDraw() {
    if (drawQueued) return;
    drawQueued = true;
    requestAnimationFrame(() => {
      drawQueued = false;
      draw();
    });
  }

  function draw() {
    if (!canvas) return;
    const ctx = canvas.getContext("2d");
    if (!ctx) return;
    const [w, h] = frameSize;
    if (canvas.width !== w || canvas.height !== h) {
      canvas.width = w;
      canvas.height = h;
    }
    ctx.fillStyle = "#141518";
    ctx.fillRect(0, 0, w, h);
    if (frame) ctx.drawImage(frame, 0, 0, w, h);
    const px = Math.max(1, w / 320);
    drawOutline(ctx, w, h, px);
    if (!detections || detections.w <= 0 || detections.h <= 0) {
      drawTarget(ctx, w, h, px);
      return;
    }

    const sx = w / detections.w;
    const sy = h / detections.h;
    const boxes = detections.dets.map((d) => ({
      d,
      color: robotColor(d.label),
      rect: { x: d.x1 * sx, y: d.y1 * sy, w: (d.x2 - d.x1) * sx, h: (d.y2 - d.y1) * sy },
    }));

    // Boxes and keypoints first, then every label, so no box stroke runs over a label.
    for (const { d, color, rect } of boxes) {
      ctx.strokeStyle = color;
      ctx.lineWidth = 2 * px;
      ctx.strokeRect(rect.x, rect.y, rect.w, rect.h);
      d.kps?.forEach(([kx, ky, kc], i) => {
        if (kc < 0.3) return;
        ctx.beginPath();
        ctx.arc(kx * sx, ky * sy, 3.5 * px, 0, Math.PI * 2);
        if (i === 0) {
          ctx.fillStyle = color;
          ctx.fill();
        } else {
          ctx.lineWidth = 1.5 * px;
          ctx.stroke();
        }
      });
    }
    drawTarget(ctx, w, h, px);
    drawLabels(ctx, boxes, w, h, px);
  }

  function drawOutline(ctx: CanvasRenderingContext2D, w: number, h: number, px: number) {
    const outline = status.appUp ? status.tracks?.fieldOutline : undefined;
    if (!outline?.length) return;
    ctx.save();
    ctx.strokeStyle = OUTLINE_COLOR;
    ctx.lineWidth = 2 * px;
    ctx.setLineDash([6 * px, 4 * px]);
    ctx.lineJoin = "round";
    for (const { points } of outline) {
      ctx.beginPath();
      points.forEach((p, i) => (i ? ctx.lineTo(p.u * w, p.v * h) : ctx.moveTo(p.u * w, p.v * h)));
      ctx.stroke();
    }
    // The top-down view's camera triangle, at the same spot on the floor.
    const marker = status.appUp ? status.tracks?.cameraMarker : undefined;
    if (marker?.length === 3) {
      ctx.setLineDash([]);
      ctx.fillStyle = OUTLINE_COLOR;
      ctx.beginPath();
      marker.forEach((p, i) => (i ? ctx.lineTo(p.u * w, p.v * h) : ctx.moveTo(p.u * w, p.v * h)));
      ctx.closePath();
      ctx.fill();
    }
    ctx.restore();
  }

  // Navigation's target, as in the top-down view: a white crosshair and a dashed line from where
  // navigation placed our robot. Both come projected into the image in /status/tracks. A dark
  // outline under each stroke keeps it visible on the white mat. A held target (auto tracking
  // off) draws in amber with a diamond instead of a circle.
  function drawTarget(ctx: CanvasRenderingContext2D, w: number, h: number, px: number) {
    const target = status.appUp ? status.tracks?.target : undefined;
    if (!target?.image) return;
    const tx = target.image.u * w;
    const ty = target.image.v * h;
    const r = 12 * px;
    const ink = target.manual ? HELD_COLOR : "#f2f1ec";
    const crosshair = () => {
      ctx.beginPath();
      if (target.manual) {
        ctx.moveTo(tx, ty - r);
        ctx.lineTo(tx + r, ty);
        ctx.lineTo(tx, ty + r);
        ctx.lineTo(tx - r, ty);
        ctx.closePath();
      } else {
        ctx.arc(tx, ty, r, 0, Math.PI * 2);
      }
      for (const [dx, dy] of [
        [1, 0],
        [-1, 0],
        [0, 1],
        [0, -1],
      ]) {
        ctx.moveTo(tx + dx * r * 0.5, ty + dy * r * 0.5);
        ctx.lineTo(tx + dx * r * 1.6, ty + dy * r * 1.6);
      }
    };
    ctx.save();
    ctx.lineCap = "round";
    if (target.fromImage) {
      ctx.setLineDash([6 * px, 5 * px]);
      for (const [color, width] of [
        ["rgba(10, 10, 10, 0.7)", 4],
        [ink, 2],
      ] as const) {
        ctx.strokeStyle = color;
        ctx.lineWidth = width * px;
        ctx.beginPath();
        ctx.moveTo(target.fromImage.u * w, target.fromImage.v * h);
        ctx.lineTo(tx, ty);
        ctx.stroke();
      }
      ctx.setLineDash([]);
    }
    for (const [color, width] of [
      ["rgba(10, 10, 10, 0.7)", 5],
      [ink, 2.5],
    ] as const) {
      ctx.strokeStyle = color;
      ctx.lineWidth = width * px;
      crosshair();
      ctx.stroke();
    }
    ctx.restore();
  }

  // Labels sit outside their box: above, else below, else inside the top edge. Among those, the
  // spot that covers the least of the other boxes and the labels already placed wins, so labels
  // on overlapping boxes step aside instead of hiding the box behind them.
  function drawLabels(
    ctx: CanvasRenderingContext2D,
    boxes: { d: Detection; color: string; rect: Rect }[],
    w: number,
    h: number,
    px: number,
  ) {
    ctx.font = `600 ${Math.round(10 * px)}px "IBM Plex Mono", monospace`;
    ctx.textBaseline = "middle";
    const th = 14 * px;
    // The target crosshair counts as a label already placed, so no label covers it.
    const placed: Rect[] = [];
    const target = status.appUp ? status.tracks?.target?.image : undefined;
    if (target) {
      const r = 12 * px * 1.6;
      placed.push({ x: target.u * w - r, y: target.v * h - r, w: 2 * r, h: 2 * r });
    }
    const order = [...boxes].sort((a, b) => b.d.conf - a.d.conf);
    for (const { d, color, rect } of order) {
      const text = `${displayLabel(d.label)} ${Math.round(d.conf * 100)}%`;
      const tw = ctx.measureText(text).width + 10 * px;
      const clampX = (x: number) => Math.min(Math.max(0, x), Math.max(0, w - tw));
      const candidates: Rect[] = [
        { x: clampX(rect.x), y: rect.y - th - 2 * px, w: tw, h: th },
        { x: clampX(rect.x + rect.w - tw), y: rect.y - th - 2 * px, w: tw, h: th },
        { x: clampX(rect.x), y: rect.y + rect.h + 2 * px, w: tw, h: th },
        { x: clampX(rect.x + rect.w - tw), y: rect.y + rect.h + 2 * px, w: tw, h: th },
        { x: clampX(rect.x), y: rect.y + 2 * px, w: tw, h: th },
      ].filter((c) => c.y >= 0 && c.y + c.h <= h);
      if (!candidates.length) candidates.push({ x: clampX(rect.x), y: 0, w: tw, h: th });
      const cost = (c: Rect) =>
        placed.reduce((sum, p) => sum + overlapArea(c, p) * 4, 0) +
        boxes.reduce((sum, b) => (b.rect === rect ? sum : sum + overlapArea(c, b.rect)), 0);
      // Ties keep the earlier candidate, so an unobstructed label always sits above-left.
      let best = candidates[0];
      let bestCost = cost(best);
      for (const c of candidates.slice(1)) {
        const cc = cost(c);
        if (cc < bestCost) {
          best = c;
          bestCost = cc;
        }
      }
      placed.push(best);
      // Dark translucent plate with a color bar: the frame behind stays readable.
      ctx.fillStyle = "rgba(10, 10, 10, 0.72)";
      ctx.fillRect(best.x, best.y, best.w, best.h);
      ctx.fillStyle = color;
      ctx.fillRect(best.x, best.y, 3 * px, best.h);
      ctx.fillText(text, best.x + 6 * px, best.y + best.h / 2 + 0.5 * px);
    }
  }

  $effect(() => {
    if (canvas) queueDraw();
  });

  onDestroy(() => {
    unsubChannels();
    unsubDets();
    clearInterval(clock);
    frame?.close();
    frame = null;
  });

  const stale = $derived(now - lastFrameAt > STALE_MS);

  // A tap or drag places the held target while auto tracking is off. The canvas draws the frame
  // with object-fit: contain, so the touch is mapped through the letterbox to a frame fraction.
  const aiming = $derived(status.appUp && status.system?.autoTracking === false);
  function toImage(e: PointerEvent): AimPoint | null {
    if (!canvas) return null;
    const rect = canvas.getBoundingClientRect();
    const [fw, fh] = frameSize;
    const scale = Math.min(rect.width / fw, rect.height / fh);
    const dw = fw * scale;
    const dh = fh * scale;
    const u = (e.clientX - rect.left - (rect.width - dw) / 2) / dw;
    const v = (e.clientY - rect.top - (rect.height - dh) / 2) / dh;
    if (u < 0 || u > 1 || v < 0 || v > 1) return null;
    return { case: "image", value: create(ImagePointSchema, { u, v }) };
  }
</script>

<div class="camera">
  <canvas
    bind:this={canvas}
    class:aiming
    aria-label="Camera preview with detections"
    use:aimDrag={{ enabled: aiming, point: toImage }}
  ></canvas>
  {#if showLabel}<span class="tag">CAMERA</span>{/if}
  {#if stale}
    <span class="nosignal mono">NO PREVIEW</span>
  {/if}
  <span class="src mono">{source === "video" ? "H.264" : "JPEG"}</span>
</div>

<style>
  .camera {
    position: relative;
    width: 100%;
    aspect-ratio: 16 / 9;
    border: 2px solid var(--ink);
    background: var(--video-bg);
    overflow: hidden;
  }
  canvas {
    display: block;
    width: 100%;
    height: 100%;
    object-fit: contain;
  }
  canvas.aiming {
    cursor: crosshair;
    touch-action: none;
  }
  .tag {
    position: absolute;
    left: 0;
    top: 0;
    padding: 5px 9px;
    background: var(--ink);
    color: var(--bg);
    font-weight: 700;
    font-size: 11px;
    letter-spacing: 0.1em;
  }
  .nosignal {
    position: absolute;
    inset: 0;
    display: flex;
    align-items: center;
    justify-content: center;
    color: #8a8a85;
    font-size: 13px;
    letter-spacing: 0.1em;
  }
  .src {
    position: absolute;
    right: 6px;
    bottom: 4px;
    color: #8a8a85;
    font-size: 10px;
  }
</style>
