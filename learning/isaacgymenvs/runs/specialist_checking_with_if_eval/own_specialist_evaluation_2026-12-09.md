# Own specialist policies, evaluation with `if_eval`, SDF 512 (2026-12-09)

Re-evaluation of the two own specialist policies of October on the ICS Panda PC (Isaac Gym, PyTorch 1.13.1,
rl_games 1.6.1, 1024 environments, seed 42, stochastic policy).

| Assembly | Run | Plan (Isaac inputs) | franka_pos z | Insertion success | Log |
|---|---|---|---|---|---|
| human_normal | `_16-22-20-04` | `logs/old_exp_human_normal` | -0.04195 (current) | 88.3 % (904 / 1024) | `human_normal_SDF512_if_eval_2026-12-09.log` |
| human_normal | `_16-22-20-04` | `logs/old_exp_human_normal` | -0.00495 (October) | 88.3 % (904 / 1024) | `human_normal_SDF512_if_eval_2026-12-09_franka_z_october.log` |
| socket_set | `_15-15-21-07` | `logs/old_exp_socket` | -0.00495 (October) | 0.0 % | `socket_set_SDF512_if_eval_2026-12-09.log` |
| socket_set | `_15-15-21-07` | `logs/old_exp_socket` | -0.04195 (current) | 0.0 % | `socket_set_SDF512_if_eval_2026-12-09_franka_z_flat.log` |

Commands: as in `own_specialist_evaluation_with_if_eval.md`; the first lines of each log give the exact command,
commit and setup. Before each assembly: `FabricaEnv.yaml` lists only that assembly, then
`bash learning/preprocessing/prepare_isaac.sh old_exp_socket` (or `old_exp_human_normal`).

## Notes (fact)

- **Loading the checkpoints:** both were saved from a `torch.compile`d model (October machine: PyTorch 2.4.1); every
  weight is named `_orig_mod.<name>`. The first run failed to load (`socket_set_..._load_error.log`). `train.py` now
  removes the prefix when loading; the weights are unchanged.
- **Plans:** `logs/exp_socket` and `logs/exp_human_normal` are now `logs/old_exp_socket` and
  `logs/old_exp_human_normal`. The regenerated socket_set Franka URDFs equal the committed ones up to the last digit
  of one number (same grasp).
- **SDF resolution:** the October log in `own_specialist_SDF_512_evaulation_logs.txt` shows
  `Loaded/Cooked SDF triangle mesh ... resolution=200`, so that evaluation ran with SDF 200, not 512. Today's logs
  show `resolution=512`.
- **franka_pos z** (changed for the flat pipeline in `10b5fc8`) does not change the result of either assembly.
- **socket_set fails in the environment, not in the policy:** an open-loop run (`task.env.residual_action=False
  task.env.openloop=True`, plug moved straight along the planned path) also gives 0.0 %, keypoint distance 3.1 cm
  (insertion paths are 2.0 to 3.0 cm long), deviation 1.0 at both robot heights. Cause not found yet.
