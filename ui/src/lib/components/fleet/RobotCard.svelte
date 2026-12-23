<script lang="ts">
  import { House, Plane, ScanSearch, SlidersHorizontal, Video, TriangleAlert, X } from 'lucide-svelte';
  import Card from '../ui/Card.svelte';
  import DroneFlightPanel from './DroneFlightPanel.svelte';
  import Badge from '../ui/Badge.svelte';
  import BatteryIndicator from '../ui/BatteryIndicator.svelte';
  import StatusDot from '../ui/StatusDot.svelte';
  import { fleet } from '$lib/stores/fleet.svelte';
  import { actions } from '$lib/api/connection';
  import { session } from '$lib/stores/session.svelte';
  import { participantMode } from '$lib/stores/station';
  import { robotDisplayName } from '$lib/robotDisplayName';
  import type { RobotState } from '$lib/types/protocol';
  import { explorationLabel, navigationFailureTooltip, robotExplorationControl } from './navigationStatus';

  let { robot, unattendedThreshold = 45 }: { robot: RobotState; unattendedThreshold?: number } =
    $props();

  let bodyModalOpen = $state(false);
  let targetHeight = $state(0.0);

  const color = $derived(fleet.colorOf(robot.robot_id));
  const selected = $derived(fleet.isSelected(robot.robot_id));
  const isCamera = $derived(fleet.activeCamera === robot.robot_id);
  const stale = $derived(robot.unattended_s > unattendedThreshold);
  const canReturnHome = $derived(Boolean(robot.home_pose) || fleet.can(robot.robot_id, 'plan_objective'));
  const detectionCount = $derived(
    session.detections.filter((detection) => detection.robot_id === robot.robot_id).length
  );

  const statusTone = $derived(
    !robot.online
      ? 'danger'
      : robot.mode === 'estop'
        ? 'danger'
        : robot.nav_status === 'failed'
          ? 'warn'
          : (robot.nav_status === 'active' || robot.mode === 'explore')
            ? 'ok'
            : 'idle'
  );

  // `recover` outranks the nav_status it follows: the goal has already failed,
  // and what the operator needs to see is that the robot is moving right now.
  const modeLabel = $derived(
    robot.mode === 'estop'
      ? 'E-STOP'
      : robot.exploration_status === 'paused_teleop'
        ? explorationLabel(robot.exploration_status)
      : robot.mode === 'explore' && robot.exploration_goal
        ? 'EXPLORING TO GOAL'
      : robot.mode === 'explore'
        ? explorationLabel(robot.exploration_status)
        : robot.mode === 'recover'
          ? 'BACKING OFF'
          : robot.nav_status === 'active'
            ? 'NAVIGATING'
            : robot.nav_status === 'failed'
              ? 'NAV FAILED'
              : robot.fleet_exploration_status === 'complete'
                ? 'EXPLORATION DONE'
                : robot.exploration_status === 'locally_exhausted'
                  ? 'LOCAL AREA DONE'
                  : robot.exploration_status === 'complete'
                    ? 'EXPLORED'
                    : robot.exploration_status === 'blocked'
                      ? 'EXPLORE BLOCKED'
                      : robot.mode.toUpperCase()
  );

  const shortName = $derived(robotDisplayName(robot.robot_id));
  const exploreControl = $derived(robotExplorationControl(robot));
  const failureTooltip = $derived(
    robot.mode === 'explore' || robot.exploration_status === 'blocked'
      ? robot.exploration_reason ?? navigationFailureTooltip(robot.nav_status, robot.nav_failure_reason)
      : navigationFailureTooltip(robot.nav_status, robot.nav_failure_reason)
  );

  function chooseRobot(event: MouseEvent | KeyboardEvent) {
    if (event.shiftKey) fleet.select(robot.robot_id, true);
    else fleet.focus(robot.robot_id);
    actions.selectRobots(fleet.selected);
    if (fleet.can(robot.robot_id, 'camera')) actions.switchCamera(robot.robot_id);
  }
</script>

<Card
  interactive
  {selected}
  accent={color}
  onclick={chooseRobot}
  class="pl-3.5 pr-3 py-2.5"
>
  <div class="flex items-start justify-between gap-2">
    <div class="min-w-0">
      <div class="flex items-center gap-1.5">
        <StatusDot tone={statusTone as never} pulse={robot.nav_status === 'active' || robot.mode === 'explore'} />
        <span class="truncate text-[12.5px] font-semibold tracking-tight" style="color:{color}">
          {#if robot.capabilities.includes('flight')}<Plane class="mr-0.5 inline h-3 w-3" />{/if}
          {shortName}
        </span>
        {#if !participantMode}
        <span
          class="inline-flex h-4.5 shrink-0 items-center gap-1 rounded-full bg-surface-3 px-1.5
                 text-[8.5px] font-semibold tabular text-fg-muted"
          title="{detectionCount} detection{detectionCount === 1 ? '' : 's'} from {shortName}"
          aria-label="{detectionCount} detection{detectionCount === 1 ? '' : 's'}"
        >
          <ScanSearch class="h-2.5 w-2.5" />
          {detectionCount}
        </span>
        {/if}
        {#if robot.robot_type !== 'diffdrive'}
          <span class="truncate text-[9.5px] font-medium tracking-wide text-fg-dim">
            {robot.robot_type}
          </span>
        {/if}
      </div>
      <div class="mt-0.5 text-[9.5px] tabular text-fg-dim">
        {robot.pose.x.toFixed(1)}, {robot.pose.y.toFixed(1)} m
      </div>
    </div>

    <div class="flex shrink-0 items-center gap-1.5">
      <BatteryIndicator value={robot.battery} />
      {#if stale}
        <span title="Unattended {Math.round(robot.unattended_s)}s">
          <TriangleAlert class="h-3.5 w-3.5 text-warn" />
        </span>
      {/if}
      {#if isCamera}
        <Video class="h-3.5 w-3.5 text-accent" />
      {/if}
    </div>
  </div>

  <div class="mt-1.5 flex items-center justify-between gap-2">
    <div class="flex items-center gap-1.5">
      <span title={failureTooltip ?? undefined} aria-label={failureTooltip ?? undefined}>
        <Badge
          tone={robot.mode === 'estop'
            ? 'danger'
            : robot.mode === 'recover'
              ? 'warn'
              : (robot.nav_status === 'active' || robot.mode === 'explore')
                ? 'accent'
                : robot.nav_status === 'failed'
                  ? 'warn'
                  : 'neutral'}
        >
          {modeLabel}
        </Badge>
      </span>
      {#if fleet.can(robot.robot_id, 'navigate')}
        <button
          class="inline-flex h-7 items-center gap-1 rounded-full bg-surface-3 px-2 text-[10px] font-semibold text-fg-muted hover:bg-surface-4 disabled:opacity-40"
          disabled={!robot.online || !canReturnHome}
          title={canReturnHome ? 'Navigate to the recorded starting position' : 'Waiting for a recorded starting position'}
          onclick={(e) => { e.stopPropagation(); actions.returnHome(robot.robot_id); }}
        ><House class="h-3 w-3" />Return home</button>
      {/if}
      {#if fleet.can(robot.robot_id, 'explore')}
        <button
          class="inline-flex h-7 items-center gap-1 rounded-full bg-surface-3 px-2 text-[10px] font-semibold text-fg-muted hover:bg-surface-4 disabled:opacity-40"
          disabled={exploreControl.disabled}
          title={exploreControl.title}
          onclick={(e) => { e.stopPropagation(); actions.exploreRobot(robot.robot_id, exploreControl.start); }}
        ><ScanSearch class="h-3 w-3" />{exploreControl.label}</button>
      {/if}
      {#if !robot.online}
        <Badge tone="danger">OFFLINE</Badge>
        {#if !participantMode}
        <button
          class="inline-flex h-5 items-center gap-1 rounded-full bg-surface-3 px-2 text-[9px] font-semibold text-fg-dim transition-colors hover:bg-danger/15 hover:text-danger active:scale-95"
          title="Dismiss {shortName} from dashboard (reappears automatically when reconnected)"
          onclick={(e) => {
            e.stopPropagation();
            actions.discardRobot(robot.robot_id);
          }}
        >
          <X class="h-2.5 w-2.5" />
          Dismiss
        </button>
        {/if}
      {/if}
      {#if !participantMode && fleet.can(robot.robot_id, 'body')}
        <button
          class="inline-flex h-5 items-center gap-1 rounded-full bg-surface-3 px-2 text-[9px] font-semibold text-fg-muted transition-colors hover:bg-surface-4 hover:text-fg active:scale-95"
          title="Open {shortName} body actions"
          onclick={(e) => {
            e.stopPropagation();
            bodyModalOpen = true;
          }}
        >
          <SlidersHorizontal class="h-2.5 w-2.5" />
          Actions
        </button>
      {/if}
    </div>
  </div>
  {#if !participantMode && robot.flight}
    <DroneFlightPanel {robot} />
  {/if}
</Card>

{#if bodyModalOpen}
  <div
    class="fixed inset-0 z-50 flex items-center justify-center bg-black/45 p-4 backdrop-blur-sm"
    role="presentation"
    onclick={(e) => {
      e.stopPropagation();
      if (e.target === e.currentTarget) bodyModalOpen = false;
    }}
  >
    <div
      class="panel-glow w-full max-w-xs flex flex-col overflow-hidden rounded-[--radius-dialog] border border-border/80 bg-surface shadow-2xl"
      role="dialog"
      tabindex="-1"
      aria-modal="true"
      aria-labelledby="body-dialog-title"
      onkeydown={(e) => {
        if (e.key === 'Escape') bodyModalOpen = false;
      }}
      onclick={(e) => e.stopPropagation()}
    >
      <header class="flex h-12 shrink-0 items-center justify-between border-b border-border/70 px-4">
        <div class="flex items-center gap-2">
          <span class="h-2 w-2 rounded-full {robot.online ? 'bg-ok' : 'bg-danger'}"></span>
          <h3 id="body-dialog-title" class="text-xs font-semibold text-fg">
            {shortName} Actions
          </h3>
        </div>
        <button
          class="grid h-8 w-8 place-items-center rounded-full text-fg-muted hover:bg-surface-2 hover:text-fg"
          onclick={() => (bodyModalOpen = false)}
        >
          <X class="h-4 w-4" />
        </button>
      </header>

      <div class="p-4 flex flex-col gap-3">
        {#if robot.robot_type === 'unitree_g1' || robot.robot_id.startsWith('asimov')}
          <div class="text-[11px] text-fg-dim">
            Direct humanoid commands backed by Asimov's native G1 bridge for <strong class="text-fg">{shortName}</strong>.
          </div>

          <div class="grid grid-cols-2 gap-2 mt-0.5">
            <button
              class="inline-flex h-10 touch-target items-center justify-center rounded-full bg-surface-3 px-3 text-xs font-semibold text-fg-muted transition-[background,transform] hover:bg-border active:scale-[0.98] disabled:opacity-40"
              disabled={!robot.online}
              onclick={() => {
                actions.bodyCommand(robot.robot_id, 'damping');
                bodyModalOpen = false;
              }}
            >
              Damping
            </button>
            <button
              class="inline-flex h-10 touch-target items-center justify-center rounded-full bg-accent-container px-3 text-xs font-semibold text-accent-container-fg transition-[background,transform] hover:brightness-95 active:scale-[0.98] disabled:opacity-40"
              disabled={!robot.online}
              onclick={() => {
                actions.bodyCommand(robot.robot_id, 'lie_to_stand');
                bodyModalOpen = false;
              }}
            >
              Lie &rarr; Stand
            </button>
            <button
              class="inline-flex h-10 touch-target items-center justify-center rounded-full bg-surface-3 px-3 text-xs font-semibold text-fg-muted transition-[background,transform] hover:bg-border active:scale-[0.98] disabled:opacity-40"
              disabled={!robot.online}
              onclick={() => {
                actions.bodyCommand(robot.robot_id, 'sit');
                bodyModalOpen = false;
              }}
            >
              Sit
            </button>
            <button
              class="inline-flex h-10 touch-target items-center justify-center rounded-full bg-surface-3 px-3 text-xs font-semibold text-fg-muted transition-[background,transform] hover:bg-border active:scale-[0.98] disabled:opacity-40"
              disabled={!robot.online}
              onclick={() => {
                actions.bodyCommand(robot.robot_id, 'lock_stand');
                bodyModalOpen = false;
              }}
            >
              Lock Stand
            </button>
            <button
              class="col-span-2 inline-flex h-10 touch-target items-center justify-center rounded-full bg-accent-container px-3 text-xs font-semibold text-accent-container-fg transition-[background,transform] hover:brightness-95 active:scale-[0.98] disabled:opacity-40"
              disabled={!robot.online}
              onclick={() => {
                actions.bodyCommand(robot.robot_id, 'stand');
                bodyModalOpen = false;
              }}
            >
              Start / Walk
            </button>
          </div>
        {:else}
          <div class="text-[11px] text-fg-dim">
            Direct quadruped posture and control commands for <strong class="text-fg">{shortName}</strong>.
          </div>

          <div class="grid grid-cols-2 gap-2 mt-0.5">
            <button
              class="inline-flex h-10 touch-target items-center justify-center rounded-full bg-accent-container px-3 text-xs font-semibold text-accent-container-fg transition-[background,transform] hover:brightness-95 active:scale-[0.98] disabled:opacity-40"
              disabled={!robot.online}
              onclick={() => {
                actions.bodyCommand(robot.robot_id, 'claim');
                bodyModalOpen = false;
              }}
            >
              Claim
            </button>
            <button
              class="inline-flex h-10 touch-target items-center justify-center rounded-full bg-surface-3 px-3 text-xs font-semibold text-fg-muted transition-[background,transform] hover:bg-border active:scale-[0.98] disabled:opacity-40"
              disabled={!robot.online}
              onclick={() => {
                actions.bodyCommand(robot.robot_id, 'release');
                bodyModalOpen = false;
              }}
            >
              Release
            </button>
            <button
              class="inline-flex h-10 touch-target items-center justify-center rounded-full bg-surface-3 px-3 text-xs font-semibold text-fg-muted transition-[background,transform] hover:bg-border active:scale-[0.98] disabled:opacity-40"
              disabled={!robot.online}
              onclick={() => {
                actions.bodyCommand(robot.robot_id, 'sit');
                bodyModalOpen = false;
              }}
            >
              Sit
            </button>
            <button
              class="inline-flex h-10 touch-target items-center justify-center rounded-full bg-surface-3 px-3 text-xs font-semibold text-fg-muted transition-[background,transform] hover:bg-border active:scale-[0.98] disabled:opacity-40"
              disabled={!robot.online}
              onclick={() => {
                actions.bodyCommand(robot.robot_id, 'stand');
                bodyModalOpen = false;
              }}
            >
              Stand
            </button>
          </div>

          <div class="border-t border-border/70 pt-3 mt-1 flex flex-col gap-2">
            <div class="flex items-center justify-between">
              <span class="text-[10px] font-semibold uppercase tracking-[0.06em] text-fg-muted">
                Stand Height
              </span>
              <span class="tabular text-[11px] font-semibold text-fg">
                {targetHeight > 0 ? '+' : ''}{targetHeight.toFixed(2)} m
              </span>
            </div>

            <input
              type="range"
              min="-0.15"
              max="0.15"
              step="0.01"
              bind:value={targetHeight}
              disabled={!robot.online}
              aria-label="Stand height in metres relative to default"
              class="w-full h-7 accent-accent"
              oninput={() => {
                actions.bodyCommand(robot.robot_id, 'set_height', targetHeight);
              }}
            />
            <div class="flex justify-between text-[8px] text-fg-dim">
              <span>-0.15m (Crouch)</span>
              <span>0.00m (Default)</span>
              <span>+0.15m (Tiptoes)</span>
            </div>

            <div class="grid grid-cols-3 gap-1.5 mt-1">
              <button
                class="inline-flex h-8 items-center justify-center rounded-lg bg-surface-3 px-2 text-[10px] font-medium text-fg-muted hover:bg-border active:scale-[0.98] disabled:opacity-40"
                disabled={!robot.online}
                onclick={() => {
                  targetHeight = -0.15;
                  actions.bodyCommand(robot.robot_id, 'set_height', -0.15);
                }}
              >
                Crouch
              </button>
              <button
                class="inline-flex h-8 items-center justify-center rounded-lg bg-surface-3 px-2 text-[10px] font-medium text-fg-muted hover:bg-border active:scale-[0.98] disabled:opacity-40"
                disabled={!robot.online}
                onclick={() => {
                  targetHeight = 0.0;
                  actions.bodyCommand(robot.robot_id, 'set_height', 0.0);
                }}
              >
                Default
              </button>
              <button
                class="inline-flex h-8 items-center justify-center rounded-lg bg-surface-3 px-2 text-[10px] font-medium text-fg-muted hover:bg-border active:scale-[0.98] disabled:opacity-40"
                disabled={!robot.online}
                onclick={() => {
                  targetHeight = 0.15;
                  actions.bodyCommand(robot.robot_id, 'set_height', 0.15);
                }}
              >
                Tiptoes
              </button>
            </div>
          </div>
        {/if}
      </div>
    </div>
  </div>
{/if}
