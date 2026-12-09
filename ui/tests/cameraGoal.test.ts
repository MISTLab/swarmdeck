import { test } from 'node:test';
import assert from 'node:assert/strict';
import {
  CameraGoalRefusal,
  cameraGoalClick,
  cameraTakesGoalClicks,
  offersTakeoff,
  postCameraGoal,
  videoFramePoint,
  videoFrameRect,
  type CameraGoalHost,
  type VideoFramePoint
} from '../src/lib/components/video/cameraGoal.ts';

test('a wide element letterboxes the video left and right', () => {
  // 4:3 video in a 400 x 150 element: drawn 200 px wide, centred.
  assert.deepEqual(videoFrameRect(400, 150, 320, 240), { left: 100, top: 0, width: 200, height: 150 });
});

test('a tall element letterboxes the video above and below', () => {
  assert.deepEqual(videoFrameRect(320, 400, 320, 240), { left: 0, top: 80, width: 320, height: 240 });
});

test('an unknown video or element size has no frame yet', () => {
  assert.equal(videoFrameRect(400, 150, 0, 0), null);
  assert.equal(videoFrameRect(0, 150, 320, 240), null);
});

test('a click is normalized to the video frame, not the element', () => {
  const frame = videoFrameRect(400, 150, 320, 240)!;
  assert.deepEqual(videoFramePoint({ x: 100, y: 0 }, frame), { u: 0, v: 0 });
  assert.deepEqual(videoFramePoint({ x: 250, y: 112.5 }, frame), { u: 0.75, v: 0.75 });
  assert.deepEqual(videoFramePoint({ x: 300, y: 150 }, frame), { u: 1, v: 1 });
});

test('a click in the letterbox is not a point of the video', () => {
  const frame = videoFrameRect(400, 150, 320, 240)!;
  assert.equal(videoFramePoint({ x: 99, y: 75 }, frame), null);
  assert.equal(videoFramePoint({ x: 301, y: 75 }, frame), null);
  const tall = videoFrameRect(320, 400, 320, 240)!;
  assert.equal(videoFramePoint({ x: 160, y: 79 }, tall), null);
});

function harness({ goalMode = true, robotId = 'r0' as string | null, capable = true, refuse = null as Error | null } = {}) {
  const calls: string[] = [];
  const host: CameraGoalHost = {
    goalMode: () => goalMode,
    robotId: () => robotId,
    canCameraGoal: () => capable,
    sendGoal: async (id: string, point: VideoFramePoint) => {
      calls.push(`goal ${id} ${point.u},${point.v}`);
      if (refuse) throw refuse;
    },
    goalRefused: (id, reason) => calls.push(`refused ${id} ${(reason as Error).message}`),
    cancelGoalMode: () => calls.push('end goal mode')
  };
  return { calls, host };
}

const settle = () => new Promise((resolve) => setImmediate(resolve));

test('in goal mode a click sends the shown robot and ends goal mode', async () => {
  const { calls, host } = harness();
  assert.equal(cameraGoalClick(host, { u: 0.25, v: 0.5 }), true);
  await settle();
  assert.deepEqual(calls, ['goal r0 0.25,0.5', 'end goal mode']);
});

test('a refused camera goal is reported for that robot', async () => {
  const { calls, host } = harness({ refuse: new Error('No depth at that point') });
  cameraGoalClick(host, { u: 0.5, v: 0.5 });
  await settle();
  assert.deepEqual(calls, ['goal r0 0.5,0.5', 'end goal mode', 'refused r0 No depth at that point']);
});

test('a click does nothing outside goal mode, in the letterbox, or for a robot that cannot project', async () => {
  for (const { options, point } of [
    { options: { goalMode: false }, point: { u: 0.5, v: 0.5 } },
    { options: {}, point: null },
    { options: { capable: false }, point: { u: 0.5, v: 0.5 } },
    { options: { robotId: null }, point: { u: 0.5, v: 0.5 } }
  ]) {
    const { calls, host } = harness(options);
    assert.equal(cameraGoalClick(host, point), false);
    await settle();
    assert.deepEqual(calls, []);
  }
});

test('the camera goal is posted as the normalized click with the explore option', async () => {
  const calls: { url: string; body: unknown }[] = [];
  const fetchImpl = (async (url: string, init?: RequestInit) => {
    calls.push({ url, body: JSON.parse(String(init?.body)) });
    return new Response(JSON.stringify({ ok: true }), { status: 200 });
  }) as typeof fetch;
  await postCameraGoal('robot_0', { u: 0.25, v: 0.75 }, true, fetchImpl);
  assert.deepEqual(calls, [
    { url: '/api/robot/robot_0/camera_goal', body: { u: 0.25, v: 0.75, explore_if_unknown: true } }
  ]);
});

test('a refused camera goal carries the server reason', async () => {
  const fetchImpl = (async () =>
    new Response(JSON.stringify({ error: 'No depth at that point' }), { status: 422 })) as unknown as typeof fetch;
  await assert.rejects(postCameraGoal('robot_0', { u: 0.5, v: 0.5 }, false, fetchImpl), /No depth at that point/);
  const bare = (async () => new Response('gateway', { status: 504 })) as unknown as typeof fetch;
  await assert.rejects(postCameraGoal('robot_0', { u: 0.5, v: 0.5 }, false, bare), /camera goal 504/);
});

test("a drone's refused camera goal says why, with the server's reason", async () => {
  for (const [reason, error] of [
    ['no_height', 'No height at the click'],
    ['too_close', 'Too close to what you clicked'],
    ['no_safe_height', 'No safe height there'],
    ['not_flying', 'Landed: take off first'],
    ['busy', 'The drone is taking off']
  ]) {
    const fetchImpl = (async () =>
      new Response(JSON.stringify({ error, reason }), { status: 422 })) as unknown as typeof fetch;
    const refused = await postCameraGoal('robot_4', { u: 0.5, v: 0.5 }, false, fetchImpl).then(
      () => null,
      (caught: unknown) => caught
    );
    assert.ok(refused instanceof CameraGoalRefusal);
    assert.equal(refused.message, error);
    assert.equal(refused.reason, reason);
  }
});

test('only a landed drone refusal offers a take-off', () => {
  assert.equal(offersTakeoff(new CameraGoalRefusal('Landed: take off first', 'not_flying')), true);
  assert.equal(offersTakeoff(new CameraGoalRefusal('The drone is landing', 'busy')), false);
  assert.equal(offersTakeoff(new CameraGoalRefusal('No safe height there', 'no_safe_height')), false);
  assert.equal(offersTakeoff(new Error('Landed: take off first')), false);
  assert.equal(offersTakeoff(null), false);
});

test('the camera takes no goal click while an Explore here waits for a map click', () => {
  assert.equal(cameraTakesGoalClicks(true, null), true);
  assert.equal(cameraTakesGoalClicks(true, 'robot_4'), false);
  assert.equal(cameraTakesGoalClicks(false, null), false);
});
