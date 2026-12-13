# TODO: repeated robot states in the LeRobot recordings

Status: open, found 2026-12-13 while writing the data-quality part of R4. Not yet verified on the robot.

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

## Where it can come from (not resolved)

The state passes four unsynchronised stages before it reaches the dataset:

1. franka-interface IO thread writes the state to shared memory (100 Hz, `try_lock`).
2. `robot_state_publisher` re-publishes the last state (100 Hz, no freshness check).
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

## Thesis

R4, Data quality mentions the finding without a cause and says it still has to be checked. Future Work:
"check whether the repeated robot states are missed updates and, if so, either interpolate them or read the
state differently (e.g. as a stream instead of polling) so that every frame holds a fresh state".

Analysis scripts used on 2026-12-13 (in a temporary scratchpad, may be gone):
`frozen_runs.py`, `run_context.py`, `short_runs.py`.
