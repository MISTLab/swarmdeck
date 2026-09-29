import { mount, tick, unmount } from 'svelte';
import DroneFlightPanel from '../../src/lib/components/fleet/DroneFlightPanel.svelte';
import { actions } from '../../src/lib/api/connection';
import { fleet } from '../../src/lib/stores/fleet.svelte';
import { navigation } from '../../src/lib/stores/navigation.svelte';
import { session } from '../../src/lib/stores/session.svelte';
import type { FlightState, RobotState } from '../../src/lib/types/protocol';

// Capture only the external command boundary; the panel, the navigation
// store and fleet selection are the production implementations.
const selections: string[][] = [];
actions.selectRobots = (ids: string[]) => { selections.push([...ids]); };
const robot = (id: string, state: FlightState | null, operatorTask: string | null = null): RobotState => ({
  type: 'robot_state', robot_id: id, robot_type: state ? 'drone' : 'diffdrive',
  t_wall: 0, t_mono: 0, t_sess: 0, pose: { x: 0, y: 0, yaw: 0 },
  battery: 0.9, mode: 'idle', nav_status: 'idle', goal: null,
  planned_path: [], capabilities: state ? ['navigate', 'flight'] : ['navigate'],
  unattended_s: 0, online: true,
  flight: state
    ? {
        state, battery_pct: 90, remaining_s: 900, needed_home_s: 100, margin_s: 800,
        margin_warning: false, recharge_remaining_s: null, auto_relaunch: false,
        operator_task: operatorTask, height_m: 1.2, alerts: []
      }
    : null
});
function equal(actual: unknown, expected: unknown) {
  if (JSON.stringify(actual) !== JSON.stringify(expected)) {
    throw new Error(`Expected ${JSON.stringify(expected)}, got ${JSON.stringify(actual)}`);
  }
}
const exploreButton = () =>
  [...document.querySelectorAll('button')].find((button) =>
    /Explore here|Click a point on the map/.test(button.textContent ?? '')) as HTMLButtonElement;
const results: { name: string; error?: string }[] = [];
const settle = () => new Promise((resolve) => setTimeout(resolve, 0)).then(() => tick());
async function scenario(name: string, state: FlightState, run: () => Promise<void>, operatorTask: string | null = null) {
  let component: ReturnType<typeof mount> | undefined;
  try {
    navigation.cancelGoalMode();
    session.setConnection('live');
    fleet.apply(robot('ground', null));
    fleet.apply(robot('drone', state, operatorTask));
    fleet.focus('ground');
    selections.length = 0;
    component = mount(DroneFlightPanel, {
      target: document.querySelector('main')!,
      props: { robot: fleet.get('drone')! }
    });
    await tick();
    await run();
    results.push({ name });
  } catch (error) {
    results.push({ name, error: String(error) });
  } finally {
    if (component) await unmount(component);
  }
}

await scenario('Explore here focuses the drone and arms the next map click', 'flying', async () => {
  exploreButton().click();
  await tick();
  equal([navigation.goalMode, navigation.exploreHereRobot], [true, 'drone']);
  equal(fleet.selected, ['drone']);
  equal(selections, [['drone']]);
  equal(exploreButton().textContent?.trim(), 'Click a point on the map');
  equal(exploreButton().getAttribute('aria-pressed'), 'true');
});
await scenario('pressing it again cancels the Explore here', 'flying', async () => {
  exploreButton().click();
  await tick();
  exploreButton().click();
  await tick();
  equal([navigation.goalMode, navigation.exploreHereRobot], [false, null]);
  equal(exploreButton().textContent?.trim(), 'Explore here');
});
await scenario('leaving goal mode any way disarms it', 'flying', async () => {
  exploreButton().click();
  navigation.finishGoal({ x: 1, y: 2 });
  equal([navigation.goalMode, navigation.exploreHereRobot], [false, null]);
  exploreButton().click();
  navigation.toggleGoalMode();
  equal([navigation.goalMode, navigation.exploreHereRobot], [false, null]);
  exploreButton().click();
  navigation.cancelGoalMode();
  equal([navigation.goalMode, navigation.exploreHereRobot], [false, null]);
});
await scenario('an ordinary goal mode is not an Explore here', 'flying', async () => {
  navigation.toggleGoalMode();
  await tick();
  equal([navigation.goalMode, navigation.exploreHereRobot], [true, null]);
  equal(exploreButton().textContent?.trim(), 'Explore here');
});
for (const state of ['landed', 'taking_off', 'returning', 'landing'] as const) {
  await scenario(`a drone that is ${state} cannot be sent to explore here`, state, async () => {
    equal(exploreButton().disabled, true);
  });
}
await scenario('a drone already on an operator task cannot be sent again', 'flying', async () => {
  equal(exploreButton().disabled, true);
}, 'explore_region');
// Central invalidation: every transition starts from an armed Explore here.
async function armed() {
  exploreButton().click();
  await settle();
  equal([navigation.goalMode, navigation.exploreHereRobot], [true, 'drone']);
}
async function disarmed() {
  await settle();
  equal([navigation.goalMode, navigation.exploreHereRobot], [false, null]);
}
await scenario('selecting another robot disarms it', 'flying', async () => {
  await armed();
  fleet.focus('ground');
  await disarmed();
});
await scenario('adding a robot to the selection disarms it', 'flying', async () => {
  await armed();
  fleet.select('ground', true);
  await disarmed();
});
await scenario('a dropped connection disarms it', 'flying', async () => {
  await armed();
  session.setConnection('lost');
  await disarmed();
});
await scenario('the drone going offline disarms it', 'flying', async () => {
  await armed();
  fleet.apply({ ...robot('drone', 'flying'), online: false });
  await disarmed();
});
for (const state of ['returning', 'landing', 'emergency_landing', 'landed'] as const) {
  await scenario(`the drone ${state} disarms it`, 'flying', async () => {
    await armed();
    fleet.apply(robot('drone', state));
    await disarmed();
  });
}
await scenario('the drone taking an operator task disarms it', 'flying', async () => {
  await armed();
  fleet.apply(robot('drone', 'flying', 'explore_region'));
  await disarmed();
});
await scenario('telemetry that changes nothing keeps it armed', 'flying', async () => {
  await armed();
  fleet.apply({ ...robot('drone', 'flying'), battery: 0.8 });
  await settle();
  equal([navigation.goalMode, navigation.exploreHereRobot], [true, 'drone']);
});
document.querySelector('#results')!.textContent = encodeURIComponent(JSON.stringify(results));
