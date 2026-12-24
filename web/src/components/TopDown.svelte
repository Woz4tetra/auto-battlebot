<script lang="ts">
  // /status/tracks on the field outline: every tracked robot and navigation's target, the same
  // things the camera view overlays, without the text labels. Field frame: origin at the field
  // center, meters.
  // Drawn with +x to the right and +y up (away from the camera marker at the bottom).
  import { create } from "@bufbuild/protobuf";
  import { FieldPointSchema } from "../generated/msg/auto_battlebot/msg/common_pb";
  import { aimDrag, type AimPoint } from "../lib/aim";
  import { trackColor } from "../lib/robots";
  import { status } from "../lib/status.svelte";

  let { showLabel = true }: { showLabel?: boolean } = $props();

  const VIEW = 240;
  const MARGIN = 24;
  const BOX = VIEW - 2 * MARGIN;

  const tracks = $derived(status.appUp ? status.tracks : null);
  const hasField = $derived(!!tracks && tracks.fieldX > 0 && tracks.fieldY > 0);
  const scale = $derived(hasField ? BOX / Math.max(tracks!.fieldX, tracks!.fieldY) : 1);
  const fieldW = $derived(hasField ? tracks!.fieldX * scale : BOX);
  const fieldH = $derived(hasField ? tracks!.fieldY * scale : BOX);
  const left = $derived((VIEW - fieldW) / 2);
  const top = $derived(MARGIN + (BOX - fieldH) / 2);

  const toX = (x: number) => VIEW / 2 + x * scale;
  const toY = (y: number) => MARGIN + BOX / 2 - y * scale;
  const deg = (rad: number) => (-rad * 180) / Math.PI;

  const quarters = [0.25, 0.5, 0.75];

  // Same color per robot as the camera view.
  const target = $derived(tracks?.target ?? null);

  // A tap or drag places the held target while auto tracking is off. The SVG fills a square box,
  // so a touch maps straight to view units and then to field meters.
  const aiming = $derived(hasField && status.system?.autoTracking === false);
  let svg: SVGSVGElement | undefined = $state();
  function toField(e: PointerEvent): AimPoint | null {
    if (!svg || !tracks) return null;
    const rect = svg.getBoundingClientRect();
    const vx = ((e.clientX - rect.left) / rect.width) * VIEW;
    const vy = ((e.clientY - rect.top) / rect.height) * VIEW;
    const hx = tracks.fieldX / 2;
    const hy = tracks.fieldY / 2;
    const x = Math.max(-hx, Math.min(hx, (vx - VIEW / 2) / scale));
    const y = Math.max(-hy, Math.min(hy, (MARGIN + BOX / 2 - vy) / scale));
    return { case: "field", value: create(FieldPointSchema, { x, y }) };
  }

  const robots = $derived(
    (tracks?.robots ?? []).map((r, _i, all) => ({
      ...r,
      color: trackColor(r, all),
    })),
  );
</script>

<div class="topdown">
  <svg
    bind:this={svg}
    class:aiming
    viewBox="0 0 {VIEW} {VIEW}"
    role="img"
    aria-label="Top-down field view with robot tracks"
    use:aimDrag={{ enabled: aiming, point: toField }}
  >
    <rect class="field" x={left} y={top} width={fieldW} height={fieldH} />
    {#each quarters as q (q)}
      <line class="grid" x1={left + fieldW * q} y1={top} x2={left + fieldW * q} y2={top + fieldH} />
      <line class="grid" x1={left} y1={top + fieldH * q} x2={left + fieldW} y2={top + fieldH * q} />
    {/each}

    {#each robots as robot (robot.id)}
      {#if robot.ours}
        <g
          class="ours"
          style="--c: {robot.color}"
          transform="translate({toX(robot.x)} {toY(robot.y)}) rotate({deg(robot.yaw)})"
        >
          <rect x="-12" y="-9" width="24" height="18" />
          <line x1="10" y1="-9" x2="10" y2="9" />
        </g>
      {:else}
        <g class="opp" style="--c: {robot.color}">
          <circle cx={toX(robot.x)} cy={toY(robot.y)} r="11" />
          <circle class="core" cx={toX(robot.x)} cy={toY(robot.y)} r="2.5" />
        </g>
      {/if}
    {/each}

    {#if target}
      <line
        class="path"
        class:held={target.manual}
        x1={toX(target.fromX)}
        y1={toY(target.fromY)}
        x2={toX(target.x)}
        y2={toY(target.y)}
      />
      <!-- White (ink) in both views, so it never reads as one of the robot colors. A held target
           is amber with a diamond. -->
      <g
        class="target"
        class:held={target.manual}
        transform="translate({toX(target.x)} {toY(target.y)})"
      >
        {#if target.manual}
          <path d="M 0 -16 L 16 0 L 0 16 L -16 0 Z" />
        {:else}
          <circle r="16" />
        {/if}
        <line x1="-22" y1="0" x2="-10" y2="0" />
        <line x1="10" y1="0" x2="22" y2="0" />
        <line x1="0" y1="-22" x2="0" y2="-10" />
        <line x1="0" y1="10" x2="0" y2="22" />
      </g>
    {/if}

    <!-- Kept in step with project_camera_marker in src/remote/field_projection.cpp. -->
    <path class="cam" d="M 120 236 L 112 228 L 128 228 Z" />
  </svg>
  {#if showLabel}<span class="tag">TOP DOWN</span>{/if}
  {#if !hasField}<span class="empty mono">NO FIELD</span>{/if}
  <span class="caption mono">▲ cam</span>
</div>

<style>
  .topdown {
    position: relative;
    width: 100%;
    aspect-ratio: 1;
    border: 2px solid var(--ink);
    background: var(--bg);
  }
  svg {
    display: block;
    width: 100%;
    height: 100%;
  }
  .field {
    fill: none;
    stroke: var(--ink);
    stroke-width: 1.5;
  }
  .grid {
    stroke: var(--grid);
    stroke-width: 1;
  }
  .ours rect {
    fill: var(--c);
    stroke: var(--ink);
    stroke-width: 1;
  }
  .ours line {
    stroke: var(--ink);
    stroke-width: 3;
  }
  .opp circle {
    fill: none;
    stroke: var(--c);
    stroke-width: 3;
  }
  .opp .core {
    fill: var(--c);
    stroke: none;
  }
  .path {
    stroke: var(--ink);
    stroke-width: 1.5;
    stroke-dasharray: 4 3;
  }
  .target circle,
  .target line,
  .target path {
    fill: none;
    stroke: var(--ink);
    stroke-width: 2.5;
  }
  .target.held path,
  .target.held line,
  .path.held {
    stroke: var(--amber);
  }
  svg.aiming {
    cursor: crosshair;
    touch-action: none;
  }
  .cam {
    fill: var(--ink);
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
  .empty {
    position: absolute;
    inset: 0;
    display: flex;
    align-items: center;
    justify-content: center;
    color: var(--muted);
    font-size: 13px;
    letter-spacing: 0.1em;
  }
  .caption {
    position: absolute;
    right: 6px;
    bottom: 4px;
    font-size: 10px;
    color: var(--muted);
  }
</style>
