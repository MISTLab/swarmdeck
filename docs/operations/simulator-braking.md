# Simulator braking measurements

`tools.sim_braking_sandbox` prepares a separate flat-floor ARGoS scene using the existing platform generator and unchanged Jolt dynamics. It does not start simulation unless `--run` is supplied. It creates only a ROS bridge and ARGoS, in separate network-none, device-free containers sharing a private Unix-socket directory. No server, hardware adapter, planner, MPPI, or production motion fence is started or reconfigured.

From the repository root, prepare a case with immutable cached image IDs:

```sh
python -m tools.sim_braking_sandbox \
  --output /tmp/p1-brake-bunker-forward \
  --project p1-brake-bunker-forward \
  --platform bunker --direction forward \
  --sim-image-id sha256:SIM_IMAGE_ID \
  --argos-image-id sha256:ARGOS_IMAGE_ID
```

Review `config.json`, `compose.json`, `session.argos`, and `provenance.json`. To run, use the same arguments with a **fresh output directory/project** and `--run`. Run bunker, scout_mini and spot separately, in both directions; every case starts from a new scene. Coordinate the simulator slot before launch.

The collector requires the exact reviewed images, simulator-only labels, matching private socket mount, localhost-only ROS, fresh clock/ground truth, and sole ownership of the robot's cmd_vel topic. After half a simulated second at rest, it commands the platform limit (.6m/s forward or-.15m/s reverse) for four simulated seconds, then zero for three seconds. Travel is bounded to3m and the collector to35 wall seconds; failure or cancellation sends zero for one additional wall second. The launcher always archives logs and tears down its own project.

`measurement/raw.jsonl` preserves all native received ground-truth samples, signed published velocities and the collector’s own cmd_vel subscriber observations, stop stamp and aborts. `measurement.json` fails if the requested signed speed was not reached and held, timestamps have gaps/reversals, zero is missing/delayed, motion restarts, or sustained rest is absent. `sampled_stop_distance_m` is the sum of XY chords from the last pre-stop sample through confirmed rest. Including the preceding sample does **not** prove an upper bound on continuous curved travel between samples. The report preserves the interval endpoints, stop-bracketing sample timestamps and preceding-sample time uncertainty. `first_observed_speed_drop_delay_s` measures when reduced speed first appears in sampled ground truth; it is not actuator acceptance latency. Deceleration is an observed interval average, not a guaranteed braking bound; reverse stopping inside one sample interval can underestimate the instantaneous deceleration.

The `topic_command_observation` event is receipt by the collector’s subscriber on the published cmd_vel topic. It confirms only local ROS topic delivery, **not** acceptance by the simulator bridge, actuator application, or an actuator acknowledgement. Missing topic delivery still invalidates a run. An actual command-application timestamp requires separate simulator bridge/actuator instrumentation before claiming end-to-end braking latency.

These are **actuator bootstrap measurements**, never `qualification.json`. They do not prove motion-fence invalidation latency, MPPI20Hz/CPU qualification, or physical Botman/Aslan braking. The production unqualified speed cap remains unchanged. After valid raw measurements establish candidate bounds, the actual controller/fence stop path needs a separate measured test; no platform is marked qualified by either tool.

The simulator ground-truth pose is world-frame and its twist is already body-frame. Signed forward speed is therefore `twist.linear.x`; it must not be projected through world yaw again.

## Actual controller and fence sandbox

`python -m tools.sim_controller_chain` prepares a separate pinned-image stack with the real MGG objective/executor, Nav2 MPPI, velocity smoother and production local motion fence. Supply `--runtime`, a fresh `--output` starting with `p1-brake-`, the reviewed `--trace-image` and `--trace-bridge`. The default prepares only; `--run` starts the bounded case. The simulator has no network access, host devices or published ports; its services share only its private namespace. `--case stop` sends the real HTTP Stop, `invalidation` injects a newer-revision withdrawal for the executing lineage, and `expiry` pauses only this stack's planner so the unchanged commitment fence must brake without extensions. The launcher resumes that planner before teardown. All cases retain the unqualified 0.3 m/s cap.

The first current-lineage injection used an equal revision and was correctly ignored; that failed run is retained. The corrected newer-revision injection stopped, then a fresh certified path resumed motion. Its generic sustained-rest assertion failed because it did not distinguish authorized re-admission from continuing the invalidated path. Do not erase this failed harness outcome or interpret it as evidence that invalidation was ignored.

Measured Bunker evidence is under `_lanes/p1-qualification-20261007/braking-sandbox/`: Stop applied zero 88.76 ms after the trigger and 100 Hz truth reached the 0.005 m/s rest threshold after 128.71 ms; sampled stop travel was 0.03144 m, including the preceding sample 1.26 ms before the trigger. Corrected withdrawal had similar 88.94/128.82 ms timings and 0.03144 m sampled travel; fresh path acceptance occurred 0.219 s after withdrawal. Missing extensions reduced speed within the unchanged 1.2 m commitment, with final feedback progress 1.14956 m. The expiry result uses a 0.005 m/s threshold and observed dwell; it does not prove exact zero or rule out smaller residual creep. These are individual x86 simulator checks, not Orin controller CPU qualification, required-limit braking bounds, or hardware qualification.

## Exact controller action evidence

Future replay-enabled `sim_trial` launches explicitly set `SWARMDECK_RECORD_CONTROLLER_GOALS=1`. Compose forwards this opt-in to the simulation adapter; ordinary runtime defaults to off. The recorder includes `/<robot>/controller_goal_evidence`. Each transport attempt records the exact FollowPath request, including header, nanosecond stamp, poses and controller/checker IDs, alongside the captured local-path lineage and a per-process submission ID. Response records retain that ID and accepted/rejected goal UUID; synchronous submission and asynchronous response errors are explicit. Dispatch and cancellation behavior are unchanged.

ROS history is reliable/transient-local with depth 100. Missing submission IDs, unmatched responses or capture-error warnings mean incomplete evidence; the topic is not a lossless audit by assertion. A late recorder cannot assume it received the beginning of the stream. `--attach` does not retrofit the running adapter's environment. Existing completed archives are unchanged. Exact action requests complement full-rate odometry, TF, scan/proximity inputs, costmaps and unsmoothed controller commands; the passive common19 supplement alone does not provide all those action requests or an all-platform qualification workload.
