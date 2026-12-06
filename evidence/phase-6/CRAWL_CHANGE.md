# Targeted DWA revision before crawl qualification

Initial stationary tests at the clear starts produced pure angular commands on forward goals. At 8 Hz a 0.045 m/s² x acceleration can sample only 5.625 mm/s from rest. The 2 s trajectory projects at most 11.25 mm, below the 50 mm grid cell size. The observed non-translating commands motivated one refined configuration.

The crawl profile uses a 4 Hz controller and a 4 s horizon, allowing up to 45 mm of initial projection at the same acceleration limit. It rejects samples below the 5 mm/s translation floor unless angular speed reaches 0.09 rad/s, which is outside the first dynamic window from standstill. It also penalizes angular rate in the path-following objective and samples the rollout at 10 mm and 0.04 rad granularity. Explicit final heading uses the separate stop-and-rotate path in DWA. The command ceilings, footprint, unknown-space policy, observation deadline and motion supervisor settings remain in place. The original runs are retained and the same provisional performance and isolation limits apply to the new trials.

The first two crawl-labelled invocations kept the 8 Hz, 2 s profile because
the nested launch used its default instead of forwarding the parent flag.
Their launch logs and output remain in the evidence. The corrected
include forwards the flag and the runner records and checks the actual
controller rate and rollout horizon. Only the verified cases use the
revised profile in comparisons.
