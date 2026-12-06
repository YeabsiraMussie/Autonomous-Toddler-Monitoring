# Phase 3 operating envelope and odometry evidence

This directory contains 46 simulation attempts, including acquisition
failures and retries. The original Phase 3 and Phase 2R captures
remain in their existing directories. The archived 25-trial baseline
is referenced in the new envelope analysis without changing its
measurements or qualification definitions.

| Task | Evidence and conclusion |
| --- | --- |
| A | [Operating envelope](OPERATING_ENVELOPE.md) gives phase, workload, contact and speed screening, repeats, and the independent frozen test. No general operating envelope met the gates. |
| B | [Guarded restart](RECOVERY.md) gives both fault injectors, in-place recovery failures, and the completed guarded restarts. The procedure requires a new verified hold. |
| C | [Odometry alternatives](ODOMETRY.md) compares the replay methods, hardware, software and costs. Raw plus gyro improves yaw under the short conditions. Scan replay is viable as an independent observer, with no translation advantage on these traces. |
| D | Keep Phase 3 open. Qualify short pulse operation and recovery availability at the intended pose/workload before a supervised navigation qualification. Preserve the production odometry and TF authority. |

Each trial folder keeps its exact planned arguments, exit manifest,
launch/client logs, and available compressed raw JSON Lines. The
[envelope CSV](analysis/envelope.csv) includes signed endpoints, path,
response, stop measures, RTF and the phase proxy. The
[trajectory statistics](trajectory/group-statistics.csv) give sample
counts, medians, variability and extrema. Individual CSVs and SVG
graphs are under trajectory and scan-heldout. The contact-slip CSVs
retain raw derived contact-point estimates. [Forward time screen](analysis/forward-stop_sim_s.svg) ·
[Forward path screen](analysis/forward-stop_path_m.svg) ·
[Rotation time screen](analysis/rotate-stop_sim_s.svg)

The held-out launch set is independent of parameter selection.
The alternative backward heading was recorded only after the original
startup denial and is reported separately. Invalid runs retain their
denominator. Capture callbacks timestamp headerless body and target
messages at receipt. The SciPy registration, gyro replay and guard
were evaluated offline and have no TF publisher.

To reproduce the CSV exports without rerunning Gazebo, use Zsh from
the package directory.

```zsh
evidence=evidence/phase-3-envelope
groups=("$evidence"/*/planned.txt(N))
python3 scripts/analyze_envelope.py "$evidence/analysis" evidence/phase-3-resumed/{entrance-baseline,baseline-retry-lateral-3} "${groups[@]:h}"
python3 scripts/replay_scan_odometry.py "$evidence/scan-heldout" "$evidence"/{heldout,heading-reference}/*.jsonl.gz
```
