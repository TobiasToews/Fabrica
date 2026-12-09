# Why car scores higher than in the paper: the plug/socket pairs differ

**Summary.** Our car results (AS 92.9 %, AG 95.7 % / 88.3 %) beat the paper (70.1 % / 60.6 %) because our simulation
solves an easier task, not because the policies are better. Since commit `96d3e43` (2026-08-17) the socket of each
training pair is the part the hold arm grips, not the part the plug is mounted on. For 4 of the 5 car pairs the wheel
is inserted without the body it actually goes into.

## Why the socket matters

The FixPlug env simulates only two objects per env: the plug (fixed in the move gripper) and the socket (fixed in
space). Parts assembled earlier are not there. The simulation shows the real insertion only if the socket is the
plug's mating partner.

- **Paper (official release):** socket = predecessor in the precedence graph = the part the plug is mounted on.
- **Ours:** socket = `part_hold` from the optimized sequence = the part the hold arm grips.

On car the hold arm grips the chassis (2) in every step; the wheels touch only the body (1) (`contact.pkl`):

| Plug | Socket (paper) | Socket (ours) | Plug touches |
|---|---|---|---|
| wheels 0, 3, 4, 5 | body 1 | **chassis 2** | body 1 only |
| body 1 | chassis 2 | chassis 2 | same |

Without the body the wheel moves through free space next to the chassis: nothing can jam. Success only needs the
plug within 5 mm of the goal once per episode, so following the planned path is enough.

## Evidence

- **Same checkpoint, only the socket differs.** `____replicate_exp_car_car_09-14-27-40`: **14.0 %** with socket = body
  (old eval, `runs/_replication/evaluation_shell_log.txt`), **92.9 %** with socket = chassis
  (`runs/specialist_checking_with_if_eval/`). The car plan (paths, arm poses) has not changed since 2026-08-09.
- **Rough estimate:** if the wheels reach about 100 % without the body, the body pair reaches about 64 %, and the wheels
  with the body only about 1–2 %. The paper's open-loop result for car is 2.3 %.
- **Deviation from the path:** 35 % / 63 % / 14 % for the three car specialists; under 1 % for most other assemblies.
  Without a counterpart, leaving the path costs nothing.
- **Other causes ruled out:** meshes, task code and configs are identical to the release; car path lengths are
  normal; seed spread (92.8 / 76.9 / 82.4 %) does not explain +23 to +35 points.

## Affected assemblies

| Assembly | Pairs with a different socket | Effect |
|---|---|---|
| car | 4 / 5 | wheel without body; results inflated, specialist and generalist |
| duct | 6 / 7 | part 0 instead of 1; part 0 is also a contact partner, effect unclear |
| human_normal | 1 / 6 | part 4: socket 0 instead of 3 |
| beam, plumbers_block, gamepad, cooling_manifold, stool_circular, socket_set | 0 | same as paper |

## Where the code changed (commit `96d3e43`)

[prepare_isaac_pair_yaml.py](../learning/preprocessing/prepare_isaac_pair_yaml.py#L50-L58) writes `fabrica_pairs.yaml`:

```python
# old (release): one pair per precedence edge (a, b) = "a before b"; a is the mating partner
for ei, edge in enumerate(G_preced.edges):
    pair_info[subdir_name][ei] = {'plug': edge[1], 'socket': edge[0]}

# new: pairs from the optimized sequence, socket = held part
seq_optimizer = SequenceOptimizer(G_preced, grasps)
sequence, _ = seq_optimizer.get_sequence(tree)
for ei, (part_move, part_hold) in enumerate(sequence):
    pair_info[subdir_name][ei] = {'plug': part_move, 'socket': part_hold}
```

[prepare_isaac_plan_info.py](../learning/preprocessing/prepare_isaac_plan_info.py#L74-L80) writes the plan info.
The loop over the optimized sequence was already in the release; only the key changed:

```python
# old (release)
parts_preced = list(G_preced.predecessors(part_move))
assert len(parts_preced) == 1
plan_info[(part_move, parts_preced[0])] = {...}

# new
plan_info[(part_move, part_hold)] = {...}
```

Paths and arm poses are the same in both versions; only the socket they are stored under changed.
The assert failed on human_normal (part 3 has two predecessors, 1 and 2), which is why the change was made.
[generate_franka_urdf_from_plan.py](../learning/preprocessing/generate_franka_urdf_from_plan.py#L219-L224) is
unchanged but names the URDFs after the plan-info keys (`car_0_2.urdf` instead of `car_0_1.urdf`). Pair YAML and plan
info must stay consistent, otherwise the task raises a `ValueError`.

## Side notes

- `task.env.if_eval` is not read anywhere in the code. The "with / without if_eval" differences come from other
  changes (for car: the pairing). Gamepad's drop from 86.1 % to 71.9 % is not explained by the pairing (its pairs are
  identical); not examined.

## Fix (not implemented)

Use the precedence predecessor as socket when there is exactly one; with several predecessors, fall back to the held
part (or the predecessor that is held). Change both files the same way, then retrain car (and duct). The current
policies have never seen the body.
