# Focused refinement gates

Keep the .025 m/s planar and .12 rad/s yaw ceilings strict, with finite planar-only commands and no reverse. A denied prerequisite must yield zero on the diagnostic-only output. Inspect command, scan and pose wall freshness, stamped scan and localization age, planner lifecycle, unknown/occupied raster and marked obstacle cells. Require zero commands after a cancellation or synthetic inhibition and within 0.8 s of scan loss. A path passes only with positive conservative swept clearance. Evaluate surveyed collision shapes separately.

Compare the fixed Phase 6 restricted and holonomic crawl settings at matched poses in both rooms. A third comparison keeps the holonomic sampler and rejects lateral-dominant output with a fixed lateral-to-forward ratio of 0.5. Do not retune based on held-out results. Require a positive forward component for the forward probe to call direction selection functional.

Use the existing simple-room fixture for the longer fault and goal sequence. The alternative room and heading probes are independent launches. Retain failures and distinguish a hold probe, virtual movement, and JetHexa gait execution. Treat synthetic obstacle inputs as reference fixtures, with historical Gazebo data used to corroborate sensing limitations.
