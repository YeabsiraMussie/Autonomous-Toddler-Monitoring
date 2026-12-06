cmake_minimum_required(VERSION 3.0.2)
project(toddler_sim)
find_package(catkin REQUIRED)
catkin_package()

install(PROGRAMS scripts/sim_gait.py scripts/motion_supervisor.py scripts/reference_odom.py scripts/mapping_odometry.py
                 scripts/mapping_trial.py scripts/evaluate_mapping.py
                 scripts/measure_motion.py scripts/qualify_motion.py scripts/summarize_phase3.py
                 scripts/stance_odometry.py scripts/evaluate_qualification.py
                 scripts/replay_scan_odometry.py scripts/analyze_envelope.py scripts/check_scan.py scripts/check_ports.py scripts/monitor_experiment.py
        DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(FILES scripts/experiment_plots.py scripts/qualification_metrics.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch config worlds urdf rviz models DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
