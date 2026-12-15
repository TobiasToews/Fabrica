# TODO: repeated robot states in the LeRobot recordings

Status: open. Found 2026-12-13 while writing the data-quality part of R4. **Cause stage found on the robot on
2026-12-15: franka-interface (stage 1)**, see "Test result". Not fixed yet.

## What it is

In about 2 % of the frames (1.3–6 % per episode, median 2.1 %) the recorded robot state is bit-identical to the
previous frame: all 35 arm values (joints, ee pose, ee twist, ee wrench, external joint torques; everything except
`gripper.pos`) are exactly equal. Found by `lerobot_franka/evaluate/analyze.py`
(results: `evaluate/results/20261126_231211/`).

A still or pushing arm does not explain this. In three episodes (gamepad R3 172259, human 171104,
socket v0_front 182208) there are over 12 000 frames with the arm standing still that hold a fresh state, and
in none of them are even the 13 wrench/torque values equal to the previous frame. The values are float32. The
typical frame-to-frame change is 400× (joints) to 10^5× (wrench, torques) the float32 step. Joints are never
bit-identical without the whole state being bit-identical.

Two kinds of run:

| | Long runs | Single frames |
|---|---|---|
| Length | 5–9 frames (0.17–0.3 s) | 1 frame |
| Frequency | about 5–7 per minute | about 7 per minute |
| Where | 97–100 % at a skill switch (action held, then a new command) | no link to skill switches or gripper commands |
| Arm | nearly still | sometimes moving (24 of 105 in the three episodes with state and action both moving > 0.05 rad/s) |
| Jump in the next frame | 0.2–1.6 mm | up to 18 mm at 0.3 m/s, matching the missed motion (median ratio 0.92) |

The long runs are known and harmless: between skills franka-interface does not refresh the state. The **single
frames during motion are the critical case**. There the state is one frame (33 ms) older than the image and the
action, and the next frame contains the missed motion in one step.

## Where it can come from (resolved down to stage 1, see "Test result")

The state passes four unsynchronised stages before it reaches the dataset:

1. franka-interface IO thread writes the state to shared memory (100 Hz, `try_lock`).
2. `robot_state_publisher` publishes what is in the shared memory at 100 Hz. If it cannot lock the memory it re-sends
   its last state with `is_fresh = false`; if it can lock it but nothing new was written, it sends the same state
   again with `is_fresh = true` (no check of `robot_time`).
3. `bridge/franka_bridge.py` polls the `get_current_robot_state` service at 100 Hz and publishes it over ZMQ. It
   does not check freshness (`franka_bridge.py:204-270`, `read()`).
4. The LeRobot robot plugin keeps the newest message from a ZMQ SUB socket (CONFLATE) in a background thread and
   returns that cached copy at each 30 Hz tick (`bridge_client.py:52-73`). The teleop (action) reads through its
   own socket (`lerobot_teleoperator_fabrica/fabrica.py:28`).

Each stage only passes on the last value it has. `robot_time` is in every bridge message
(`franka_bridge.py:261`), but the plugin does not record it (`lerobot_robot_franka/franka.py:216-220`). The dataset
`timestamp` is frame_index / 30, so the recording itself cannot show which stage caused a gap.

The data cannot tell these two causes apart:
- **(a) Stale before the bridge:** the bridge sends a new message with an old arm state (stage 1–3).
- **(b) Late in LeRobot:** the bridge message is fresh, but the robot plugin's receive thread picks it up after the
  tick, e.g. under GIL or CPU load from cameras and video encoding in the same process.

The 52 frozen frames with a changing gripper width (which would point to (a)) lie almost all at gripper actions
with the arm still. Only one lies in a single-frame freeze during motion, so they do not decide this.

## How to test it

On the robot, record `robot_time` at three points while the arm follows a path. Fabrica, a replayed plan or the
bridge control mode will do, ideally with several skill switches and an insertion:

1. ROS topic `/robot_state_publisher_node_1/robot_state`: log `robot_time` and the receive time (small rospy logger).
2. Bridge output: log `robot_time` and `t` of every published ZMQ message (`scripts/watch_bridge.py` already reports
   STALE; extend it to log all messages).
3. LeRobot plugin: per recorded tick, log the `robot_time` of the state it used and when that message was received.

A gap larger than 33 ms first appearing at:
- point 1 means franka-interface (stage 1/2);
- point 2 means the service poll (stage 3);
- point 3 only means LeRobot (stage 4).

Done when: `analyze.py` and the `robot_time` log agree on which frames are stale, and the cause stage is known.

Built as described: `lerobot_franka`, branch `frozen-state-test`, instructions and commands in
`TEST_FROZEN_STATE.md` there. Analysis: `evaluate/frozen_timing.py`.

## Test result (2026-12-15)

**Run 0, without robot** (`bridge/mock_bridge.py`, every state new, `lerobot-record` with the front camera, 180 s):
0 of 5387 ticks stale. LeRobot with camera and image writing does not reuse old states by itself: (b) ruled out.
The analysis was checked with injected faults (all 14 stale ticks found and named correctly).

**Run A, on the robot** (gamepad R3 plan, front camera, 7532 frames / 251.7 s,
`~/tobi/frozen_state_test/run_A2` on the Panda PC): 209 frames (2.8 %) stale. These are exactly the 209
bit-identical frames in the dataset (none more, none fewer).

| Cause (first stage where the state is old) | Ticks |
|---|---|
| franka-interface did not update: the topic carried no newer `robot_time` either | 189 |
| franka-interface re-sent its last state (`is_fresh = 0` on the topic) | 18 |
| LeRobot: newer state in transit (< 2 ms, normal latency) | 2 |
| bridge / state service | 0 |

11 stale single frames lie in motion: 10 with the cause "franka-interface did not update", 1 "in transit". The 29
runs of 2+ frames all lie with the arm still.

On the topic itself (before the bridge):
- 14.7 % of the messages repeat the previous `robot_time`.
- `is_fresh = 0` in 0.27 %.
- During motion, 10 288 new states with 43 gaps over 15 ms, 27 over 25 ms and 11 over 40 ms (max 60 ms). Across
  each of these gaps `robot_time` advanced by as much as the gap itself (median 30 ms, max 60 ms): the robot kept
  running, the new states just did not arrive.
- With the arm still: gaps up to 330 ms (between skills).

The bridge adds nothing: its service call takes 0.6 ms (max 4.8 ms) and it repeats exactly the topic's stale states.

## The problem: the hand-over through the shared memory is not built to be gap-free

How franka-interface (branch `fabrica-ics`, commit `4e8c68d`) passes the robot state on to ROS:

```
libfranka (1 kHz) ─► state inside franka-interface ─► writer thread ─► shared memory ─► publisher node ─► ROS topic ─► bridge ─► LeRobot
                     (new every ms while a skill runs)  (about 100 Hz)                    (100 Hz)
```

franka-interface is built for control. The state on the ROS topic is "the newest one that happens to be there", not
a guaranteed stream of 100 new states per second. Four properties of the code cause this:

1. **Writer and reader run independently of each other.** The writer thread sleeps 10 ms and then writes. The
   publisher reads every 10 ms, independently of it. If the publisher reads twice before the next write, it sends
   the same state twice (`franka-interface/src/run_loop.cpp:356-367`,
   `catkin_ws/src/franka_ros_interface/src/robot_state_publisher.cpp:13-33`).
2. **On a collision both simply give up (`try_lock`).**
   - If the shared memory is locked at that moment, the writer thread writes nothing in this pass and tries again
     only 10 ms later (`franka-interface/src/save_robot_state_data_to_shared_memory_buffer.cpp:5`).
   - The publisher then re-sends its last state, with `is_fresh = false`. That was 18 of our ticks.
3. **The publisher does not check whether the state is new.** `is_fresh = true` only means "I got the lock", not
   "the content is new". It does not compare `robot_time` and sends an old state as fresh as well. That was the
   other 189 ticks.
4. **Between two skills the state is hardly updated.**
   - While a skill runs, the control loop holds the lock on the robot and copies the state every millisecond
     (`log_robot_state`, `skills/impedance_control_skill.cpp:110-113`,
     `skills/joint_position_continuous_skill.cpp:89-92`).
   - When a skill has finished, the main loop keeps holding the lock and sleeps 10 ms at a time
     (`franka-interface/src/run_loop.cpp:492-505`).
   - The helper thread that is meant to read the state between skills only gets its turn now and then, through
     `try_lock` (`franka-interface/src/run_loop.cpp:331`).

   Hence the long repeats with the arm still, up to 330 ms.

**Not explained yet:** during motion there were 27 gaps of 30–60 ms, i.e. 3–6 missed writes in a row. Points 1 and
2 only explain 20 ms. Whether these gaps lie at skill switches in the middle of a motion or come from threads woken
late is open. franka-interface itself stays unchanged (no debug log there); a cheaper check is to log Fabrica's
skill goals next to the topic.

For Fabrica this does not matter: its control runs inside franka-interface at 1 kHz on fresh data. Only whoever
reads the state through ROS is affected, i.e. our recording.

## Potential solutions

In order of effort:

1. **Record `robot_time`** as a state feature (or extra column) and mark frames where it does not advance. This is
   needed in any case to prove the fix and to filter old data.
2. **Fix the existing 30 episodes offline.** Detect frozen frames (all 35 arm values bit-identical), interpolate
   the joints between the neighbouring fresh frames, recompute ee pose from FK, interpolate twist, wrench and
   torques, and add a flag column. The values are then reconstructed, not measured, which has to be stated. The
   originals on the drive stay unchanged.
3. **Bridge subscribes instead of polling:** subscribe to the `robot_state` topic and publish each fresh message
   (drop `is_fresh == false`). This removes stage 3.
4. **Raise rates in franka-interface** (branch `fabrica-ics`): IO thread and publisher above 100 Hz, and keep
   reading the state between skills instead of every 100 ms. This also shortens the long runs at skill switches.
5. **Buffer and interpolate in the plugin:** keep states with `robot_time` in a ring buffer and, for each frame,
   interpolate to the camera frame's capture time (RealSense timestamp), recording with a fixed delay of about
   50 ms. Every frame then holds a fresh state even if single updates arrive late. This is the most robust fix and
   gives 0 % by construction.
6. **If (b):** move the ZMQ receive into its own process, or read the socket at the tick instead of relying on a
   background thread.

Minimum for 0 % on new recordings: 1 and 5. Do 3, 4 or 6 depending on the test result.

After the test (2026-12-15):
- 6 is not needed: LeRobot is not the cause.
- 3 does not help: the states are already old on the topic, and the bridge adds no delay of its own.
- 4 is ruled out: franka-interface stays as it is (decision 2026-12-15). Its behaviour is handled on our side.
- 5 is therefore the fix for new recordings: it gives 0 % independently of the source.
- 1 is done as a separate log (`--robot.timing_log`, branch `frozen-state-test`), not yet as a dataset feature.
- 2 is still needed for the existing episodes.

## Thesis

R4, Data quality mentions the finding without a cause and says it still has to be checked. With the test of
2026-12-15 it can now name the cause: franka-interface hands its state to ROS through a shared memory that is
written and read in two independent 100 Hz loops, so it sends the same state again; the bridge and LeRobot add
none. Future Work:
"check whether the repeated robot states are missed updates and, if so, either interpolate them or read the
state differently (e.g. as a stream instead of polling) so that every frame holds a fresh state".

Analysis scripts used on 2026-12-13 (in a temporary scratchpad, may be gone):
`frozen_runs.py`, `run_context.py`, `short_runs.py`.
