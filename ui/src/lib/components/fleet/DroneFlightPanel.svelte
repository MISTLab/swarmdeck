<script lang="ts">
  import { BatteryCharging, Crosshair, Plane, PlaneLanding, PlaneTakeoff, ScanSearch } from 'lucide-svelte';
  import { actions } from '$lib/api/connection';
  import { fleet } from '$lib/stores/fleet.svelte';
  import { navigation } from '$lib/stores/navigation.svelte';
  import type { RobotState } from '$lib/types/protocol';
  import {
    flightStateLabel,
    formatDuration,
    heightLabel,
    landControl,
    marginTone,
    rechargeLabel,
    takeoffControl
  } from './flightStatus';

  let { robot }: { robot: RobotState } = $props();

  const flight = $derived(robot.flight!);
  const takeoff = $derived(takeoffControl(robot));
  const land = $derived(landControl(robot));
  const tone = $derived(marginTone(flight));
  const recharge = $derived(rechargeLabel(flight));
  const height = $derived(heightLabel(flight.height_m));
  // "Explore here": the next goal click on the map sends this drone to explore there.
  const canExploreHere = $derived(robot.online && flight.state === 'flying' && !flight.operator_task);
  const armed = $derived(navigation.goalMode && navigation.exploreHereRobot === robot.robot_id);
  const button =
    'inline-flex h-6 items-center gap-1 rounded-full bg-surface-3 px-2 text-[9.5px] font-semibold text-fg-muted hover:bg-surface-4 disabled:opacity-40';
</script>

<div class="mt-1.5 flex flex-col gap-1 rounded-md bg-surface-2 px-2 py-1.5 text-[9.5px] tabular text-fg-muted">
  <div class="flex items-center justify-between gap-2">
    <span class="inline-flex items-center gap-1 font-semibold text-fg">
      <Plane class="h-3 w-3" />
      {flightStateLabel(flight)}{#if height}&nbsp;· {height}{/if}
    </span>
    <span
      class={tone === 'danger' ? 'font-semibold text-danger' : tone === 'warn' ? 'font-semibold text-warn' : ''}
      title="Battery; flight time left at cruise; time needed to get home and land, reserve included"
    >
      {flight.battery_pct.toFixed(0)}% · {formatDuration(flight.remaining_s)} left · home {formatDuration(flight.needed_home_s)}
    </span>
  </div>
  <div class="flex flex-wrap items-center gap-1.5">
    <button
      class={button}
      disabled={!takeoff.enabled}
      title={takeoff.title}
      onclick={(e) => {
        e.stopPropagation();
        actions.takeoff(robot.robot_id);
      }}
    ><PlaneTakeoff class="h-3 w-3" />Take off</button>
    <button
      class={button}
      disabled={!land.enabled}
      title={land.title}
      onclick={(e) => {
        e.stopPropagation();
        actions.land(robot.robot_id);
      }}
    ><PlaneLanding class="h-3 w-3" />Land</button>
    {#if flight.operator_task}
      <button
        class={button}
        title="End the operator task and go back to scouting with the fleet"
        onclick={(e) => {
          e.stopPropagation();
          actions.resumeScouting(robot.robot_id);
        }}
      ><ScanSearch class="h-3 w-3" />Resume scouting</button>
    {/if}
    {#if recharge}
      <span class="inline-flex items-center gap-1"><BatteryCharging class="h-3 w-3" />{recharge}</span>
    {/if}
    {#if flight.auto_relaunch}
      <span title="Takes off again by itself once recharged">auto relaunch</span>
    {/if}
    <button
      class={button}
      disabled={!canExploreHere && !armed}
      aria-pressed={armed}
      title="Click a point on the map: the drone flies there and explores around it, then scouts again"
      onclick={(e) => {
        e.stopPropagation();
        if (armed) {
          navigation.cancelGoalMode();
          return;
        }
        fleet.focus(robot.robot_id);
        actions.selectRobots(fleet.selected);
        navigation.armExploreHere(robot.robot_id);
      }}
    ><Crosshair class="h-3 w-3" />{armed ? 'Click a point on the map' : 'Explore here'}</button>
  </div>
</div>
