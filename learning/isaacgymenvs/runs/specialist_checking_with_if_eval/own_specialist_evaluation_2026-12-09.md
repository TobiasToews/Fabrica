# Own specialist policies, evaluation with `if_eval`, SDF 512 (2026-12-09)

Re-evaluation of the two own specialist policies on the ICS Panda PC (Isaac Gym, PyTorch 1.13.1, rl_games 1.6.1,
RTX 2060 SUPER, 1024 environments, seed 42, stochastic policy). The first lines of each log give the exact command,
commit and setup.

## Valid results (same plan, Franka URDFs and config as on 2026-09-11)

| Assembly | Run | Insertion success | 2026-09-11 log (`own_specialist_SDF_512_evaulation_logs.txt`) | Log |
|---|---|---|---|---|
| socket_set | `_15-15-21-07` | 49.3 % (505 / 1024) | 96.5 % | `socket_set_SDF512_if_eval_2026-12-09.log` |
| human_normal | `_16-22-20-04` | 59.9 % (613 / 1024) | 81.9 % | `human_normal_SDF512_if_eval_2026-12-09.log` |

Setup of these runs:

```bash
# plan: socket_set: logs/old_exp_socket (= logs/exp_socket of 2026-09-11, only renamed);
#       human_normal: the plan of 2026-09-11 (git archive d0a30fb logs/exp_human_normal -> logs/sep11_exp_human_normal)
# FabricaEnv.yaml: only the evaluated assembly
FRANKA_Z=-0.00495 bash learning/preprocessing/prepare_isaac.sh old_exp_socket   # or sep11_exp_human_normal
cd learning/isaacgymenvs
python train.py task=FabricaFixPlugTaskAssemble task.env.assemblies=["socket_set"] task.env.numEnvs=1024 \
    max_iterations=1 headless=True test=True task.env.if_eval=True task.env.franka_friction=1 \
    checkpoint="runs/_own_assemblies/exp_socket_15-15-21-07/nn/exp_socket.pth" "task.env.franka_pos=[0.454,0.1975,-0.00495]"
```

The Franka URDFs made this way equal those of commit `d0a30fb` (2026-09-11) up to rounding in the last digit.

## Why the first runs were wrong (fact)

1. **Checkpoints did not load.** Both were saved from a `torch.compile`d model (PyTorch 2.4.1 on the other machine);
   every weight is named `_orig_mod.<name>`. `train.py` now removes the prefix when loading; the weights are
   unchanged. Log: `socket_set_..._load_error.log`.
2. **Robot height in the Franka URDFs.** `generate_franka_urdf_from_plan.py` places the part in the hand from the
   robot base height in `FabricaBase.yaml`. Since `10b5fc8` (2026-10-16) that is -0.04195 m (flat pipeline); the
   plans of the original pipeline need -0.00495 m. With the wrong height the part in the hand sits 3.65 cm off
   (socket_set: part 1 at z 0.0977 instead of 0.1342 m in the hand frame) and is thrown off at reset: 0.0 %, also
   open loop. Fix: `prepare_isaac.sh` passes `FRANKA_Z` to the new option `--franka-z`, and the simulation runs with
   the same `task.env.franka_pos`. Logs: `*_urdf_franka_z_flat*.log`.
3. **human_normal plan was replaced on 2026-10-16** (`10b5fc8`: new grasps, precedence and tree in
   `logs/exp_human_normal`), after the policy had been trained. Evaluating with that plan gives other grasps and
   pairs (88.3 % with the wrong robot height, 55.9 % with the right one). Logs: `human_normal_..._urdf_franka_z_flat*.log`,
   `human_normal_..._plan_oct16_franka_z_october.log`.
4. **The 2026-09-11 log ran with SDF 200**, not 512: it shows `Loaded/Cooked SDF triangle mesh ... resolution=200`.
   A comparison run of socket_set with SDF 200 gives 49.8 % (`socket_set_SDF200_if_eval_2026-12-09_comparison.log`),
   so the SDF resolution does not explain the gap.

## Open

The remaining gap (49 vs 96.5 %, 60 vs 81.9 %) is not explained. Plan, Franka URDFs, part meshes, task config and task
code are as on 2026-09-11. What differs: machine and GPU, PyTorch 1.13.1 vs 2.4.1, the rl_games version, loading of a
`torch.compile`d checkpoint into an uncompiled model.
