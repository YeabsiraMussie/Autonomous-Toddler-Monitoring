# Physical locomotion investigation

The Phase 2R integration trial and the personal captures show measurable
physical cross-track and yaw oscillation. The phase-dependent native gait
produces desired joint angles, while the stock estimator integrates command
parameters on nominal ticks and therefore does not observe these deviations.
Capture time is stamped at receipt for headerless Gazebo body, link and
joint target messages. Measured joints and experimental gyro retain their
message stamps.

The instrumented runs record actual body motion, desired leg commands,
measured joint angles and tibia link poses. The contact run additionally
reports actual tibia-slab collisions. From the contact and neighboring
link samples, the analysis estimates the planar velocity of a tibia
material point near the simulated contact. This is a slip indicator. It is
sensitive to contact-patch changes and asynchronous samples. Contact points
establish that the tibias were in contact with the slab. They do not, on
their own, identify slip as the sole cause of trajectory error.

In the captured contact probe the median tangential indicator was
0.0000135 m/s before the command, 0.0405 m/s during the command, and
0.0299 m/s in available post-cancel samples. The client timed out before
its full stop observation, so this attempt contributes contact measurements
and no stop qualification result. The pre-command maximum contains startup
transients. See the CSV and raw streams for the full distributions.

The realistic slab and simple floor declare the same coefficients (100
and 50), with the vendor tibia friction settings retained. Both
worlds use the same 0.01 s ODE step and 100 Hz update target. No floor
friction or physics parameter was tuned. World comparisons therefore do
not establish a friction effect. Unmeasured factors include true contact
patch velocity and the contribution of controller dynamics independent
of the gait targets. Command/measurement joint errors are receipt-aligned
and include sample lag.

The sole requested physical intervention tested here is the optional
30 mm lift against the original 40 mm. The original configuration remains
the default. Trials hold the supervisor limits and gait period fixed and
compare matched motion duration, initial pose and heading. The body
trajectory and the stop window are independent outcomes. The candidate
estimator and contact instrumentation are disabled for the lift comparison.

| Matched duration | 40 → 30 mm net forward (mm) | 40 → 30 mm peak cross-track (mm) | 40 → 30 mm physical stop (sim s) | 40 → 30 mm stopping path (mm) |
| --- | ---: | ---: | ---: | ---: |
| 0.7 s | 21.3 → 29.3 | 11.1 → 12.2 | 1.29 → 1.12 | 18.7 → 23.1 |
| 1.4 s | 50.7 → 49.3 | 29.2 → 19.1 | 2.62 → 2.24 | 58.5 → 50.2 |
| 2.0 s | 53.7 → 65.7 | 14.4 → 16.3 | 1.48 → 1.76 | 30.0 → 37.0 |

The lower lift improved some forward outcomes but increased cross-track
excursion at two durations and increased stopping distance at two durations.
Each pair has one independent run per setting. The comparisons do not
establish a robust physical improvement. Command-window joint tracking
medians in the two early matched cases were 0.066 and 0.057 rad at baseline,
and 0.050 and 0.049 rad at lower lift. Lower joint tracking error was
insufficient to meet the physical stop gate. Keep the 40 mm default.
