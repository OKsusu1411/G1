# AGENTS.md — rules for coding agents

Onboard controller for the Unitree G1 23-DoF (type 10 in the Explore app; LowState reports `mode_machine` 4, which every LowCmd sends back), C++17. Start with `README.md`; details in `docs/`.

## Hard boundaries
- **Agents never run the hardware path.** Never start `g1_ctrl` unless its configuration file says `mode: sim`: check it before every start. Never set `mode: hw` in a file that a program reads. Never give `g1_diagnostics` anything but `sim`. This holds on loopback and in copies too. Never touch the robot network, the motion service or the Jetson. People do all hardware steps.
- Simulation uses DDS domain **1** on **`lo`**, compiled in. Do not weaken the check of `mode` or the confirmation of hardware mode.
- Run programs under `timeout -k 5 <s>`, one controller at a time. Stop only processes you started. No `sudo`. Ask before installing, downloading or pushing.

## Design rules
- One control loop, 100 Hz, one thread. Do not add a policy thread, decimation or a target buffer. If timing is not met, report it.
- All safety decisions are in `fsm.cpp`. `g1_diagnostics` links `g1_base` only and must stay free of code that sends commands.
- Gains, default pose, joint order and scales in `config/g1_23dof.yaml` are those of the training. Do not tune them. Nothing compares them with the training any more (researcher's decision): check changes in simulation.
- No new clamp, torque limit or changed threshold without evidence and an independent review.
- Never relax a test limit to make a test pass. Report what was not run as NOT RUN.

## Not for this public repository
Recorded training samples, raw robot logs, unpublished results, credentials, personal paths.

Trained policies are published: they go in `checkpoint/` and are tracked (the researchers' decision). The deployed one is
the file that `policy_path` in `config/g1_23dof.yaml` names (now `checkpoint/walk_policy.onnx`).
