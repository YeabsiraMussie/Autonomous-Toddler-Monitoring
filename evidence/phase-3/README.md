# Phase 3 experimental evidence

Each attempt has a loopback preflight, client and Gazebo launch logs,
and, when capture started, a per-trial JSON report and compressed JSON
Lines capture. The latter records monotonically timed events plus ROS
simulation time, stamped velocity input, supervisor status transitions,
actual Gazebo model pose and twist, actual Gazebo leg states and raw
estimated odometry. Body model messages carry no header, so their
simulation timestamps represent receipt. Joint states and estimated
odometry retain the publisher stamps. Exit code zero in a runner manifest
means the client finished measuring the case. It does not establish a
successful stop.

- `repeat-a`, `repeat-b` and `repeat-c` contain the planned series. They
  ran against separate ROS and Gazebo ports on the same four-core VM.
- `recovery`, `disconnect-retry-*`, `clock-*` and `validation-*` preserve
  repeat attempts after failures. Recovery also includes the stale stamp
  and limits probe.
- `smoke` records three unavailable-port preflights before an experiment
  started. `pilot` records three launches blocked by Gazebo's inability to
  create its per-port log directory. The repeated batches ran with scoped
  permission for this directory.
- `startup-race` contains the initial measured failure. Its first stance
  command ran before the Gazebo joint publishers connected. The supervisor
  was revised to wait for transport and actual stance feedback before motion.
- `lidar` preserves the interrupted first scan regression attempt.
  `lidar-retry` contains the completed scan-timestamp and geometry check.

The six original forward and backward attempts in the repeat series exposed
an early client clock-selection bug. Later clients wait for the simulation
setting before initialization. The supervisor's reset and authorization
checks gained a fresh standing-feedback requirement. The fault probe made
the rollback clock epoch explicit. The 0.8 s gait, 0.5 s timeout and physical
stop criterion were constant across the repeat series and retests.

Regenerate the machine summary from the package directory.

```zsh
scripts/summarize_phase3.py evidence/phase-3/{repeat-a,repeat-b,repeat-c,recovery,disconnect-retry-03,disconnect-retry-05,clock-retry,clock-epoch,validation-lateral-retry,validation-combined-retry,validation-combined-epoch,validation-combined-final}
```

The machine summary counts every attempt in those directories. The
commissioning and LiDAR attempts are preserved separately. Odometry fit and
validation statistics require a usable command profile through the requested
stop. Incomplete or prematurely stopped profiles are enumerated, with any
available raw data retained. Short profiles were used for the fit and fresh,
longer profiles were held out. Gazebo ground truth is reference data.

Editing the runner while the concurrent batches were active caused a
shell parse error at exit. The repeat-a and repeat-c manifests contain
their planned trials. Repeat-b captured an incomplete final combined validation
trial and exited before writing its last manifest entry. That case ran again
in `validation-combined-final`. The final runner passes a Zsh syntax check.
