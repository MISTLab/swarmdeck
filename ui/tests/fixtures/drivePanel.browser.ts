import { mount, tick, unmount } from 'svelte';
import DrivePanel from '../../src/lib/components/controls/DrivePanel.svelte';
import { actions } from '../../src/lib/api/connection';
import { fleet } from '../../src/lib/stores/fleet.svelte';
import type { RobotState } from '../../src/lib/types/protocol';

type Command = [string, number, number, number?];
const commands: Command[] = [];
// Capture only the external command boundary; input handling, timers, Svelte
// effects and fleet selection are the production implementations.
actions.drive = (...args: Command) => { commands.push(args); };
const robot = (id: string, flies: boolean): RobotState => ({
  type: 'robot_state', robot_id: id, robot_type: flies ? 'drone' : 'diffdrive',
  t_wall: 0, t_mono: 0, t_sess: 0, pose: { x: 0, y: 0, yaw: 0 },
  battery: 0.9, mode: 'teleop', nav_status: 'idle', goal: null,
  planned_path: [], capabilities: flies ? ['navigate', 'flight'] : ['navigate'],
  unattended_s: 0, online: true
});
fleet.apply(robot('drone', true));
fleet.apply(robot('ground', false));
const pause = () => new Promise((resolve) => setTimeout(resolve, 150));
function equal(actual: unknown, expected: unknown) {
  if (JSON.stringify(actual) !== JSON.stringify(expected)) {
    throw new Error(`Expected ${JSON.stringify(expected)}, got ${JSON.stringify(actual)}`);
  }
}
function key(type: string, key: string, options: KeyboardEventInit = {}, target: EventTarget = window) {
  const event = new KeyboardEvent(type, { key, bubbles: true, cancelable: true, ...options });
  target.dispatchEvent(event);
  return event;
}
async function stopped(id = 'drone') {
  equal(commands.at(-1), id === 'drone' ? [id, 0, 0, 0] : [id, 0, 0]);
  const count = commands.length;
  await pause();
  equal(commands.length, count);
}
const results: { name: string; error?: string }[] = [];
async function scenario(name: string, run: () => Promise<void>, id = 'drone') {
  let component: ReturnType<typeof mount> | undefined;
  try {
    fleet.focus(id);
    component = mount(DrivePanel, { target: document.querySelector('main')! });
    await tick();
    commands.length = 0;
    await run();
    results.push({ name });
  } catch (error) {
    results.push({ name, error: String(error) });
  } finally {
    if (component) await unmount(component);
    document.querySelectorAll('input[data-test]').forEach((input) => input.remove());
  }
}

await scenario('release sends an explicit vertical zero and stops repeats', async () => {
  key('keydown', 'r');
  equal(commands.at(-1), ['drone', 0, 0, 0.5]);
  await pause();
  equal(commands.length, 2);
  key('keyup', 'r');
  await stopped();
});
for (const modifiers of [{ ctrlKey: true }, { altKey: true }, { metaKey: true }]) {
  await scenario(`a held climb releases despite ${Object.keys(modifiers)[0]}`, async () => {
    key('keydown', 'r');
    key('keyup', 'r', modifiers);
    await stopped();
  });
}
await scenario('a held descent releases after focus enters a text input', async () => {
  key('keydown', 'f');
  const input = document.createElement('input');
  input.dataset.test = 'focus';
  document.body.append(input);
  input.focus();
  key('keyup', 'f', {}, input);
  await stopped();
});
await scenario('typing and browser combinations never start vertical movement', async () => {
  const input = document.createElement('input');
  input.dataset.test = 'typing';
  document.body.append(input);
  key('keydown', 'r', {}, input);
  key('keyup', 'r', {}, input);
  key('keydown', 'r', { ctrlKey: true });
  key('keyup', 'r', { ctrlKey: true });
  equal(commands, []);
});
await scenario('selection cleanup stops the old drone, not the new ground robot', async () => {
  key('keydown', 'PageUp');
  fleet.focus('ground');
  await tick();
  await stopped();
  equal(document.querySelector('[aria-label="Move up"]'), null);
});
await scenario('window blur stops a held climb', async () => {
  key('keydown', 'r');
  window.dispatchEvent(new Event('blur'));
  await stopped();
});
await scenario('hiding the document stops a held climb', async () => {
  key('keydown', 'r');
  Object.defineProperty(document, 'hidden', { configurable: true, value: true });
  try {
    document.dispatchEvent(new Event('visibilitychange'));
    await stopped();
  } finally {
    delete (document as unknown as { hidden?: boolean }).hidden;
  }
});
await scenario('ground R/F/Page keys cause no commands even while driving', async () => {
  equal(document.querySelector('[aria-label="Move up"]'), null);
  key('keydown', 'w');
  equal(commands.at(-1), ['ground', 0.5, 0, undefined]);
  const count = commands.length;
  for (const name of ['r', 'f', 'PageUp', 'PageDown']) {
    equal(key('keydown', name).defaultPrevented, false);
    key('keyup', name);
  }
  equal(commands.length, count);
  key('keyup', 'w');
  await stopped('ground');
}, 'ground');
await scenario('releasing climb while moving forward preserves horizontal drive', async () => {
  key('keydown', 'w');
  key('keydown', 'r');
  equal(commands.at(-1), ['drone', 0.5, 0, 0.5]);
  key('keyup', 'r');
  equal(commands.at(-1), ['drone', 0.5, 0, 0]);
  key('keyup', 'w');
  await stopped();
});
await scenario('Move up and Move down cancel; releasing one resumes the other', async () => {
  key('keydown', 'r');
  key('keydown', 'f');
  await stopped();
  key('keyup', 'r');
  equal(commands.at(-1), ['drone', 0, 0, -0.5]);
  key('keyup', 'f');
  await stopped();
});
document.querySelector('#results')!.textContent = encodeURIComponent(JSON.stringify(results));
