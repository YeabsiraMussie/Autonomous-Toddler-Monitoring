cmake_minimum_required(VERSION 3.0.2)
project(toddler_sim)
find_package(catkin REQUIRED COMPONENTS geometry_msgs message_generation roscpp sensor_msgs std_msgs)
add_message_files(FILES ActorFrame.msg TargetObservation.msg FollowingPermit.msg RecognizedSpeech.msg SpeechIntent.msg MonitoringEvent.msg InteractionRequest.msg SpeechPlayback.msg CaregiverEvent.msg SpeechFile.msg PerceptionHealth.msg CaregiverSnapshot.msg CaregiverAcknowledgement.msg)
generate_messages(DEPENDENCIES geometry_msgs sensor_msgs std_msgs)
catkin_package(CATKIN_DEPENDS geometry_msgs message_runtime roscpp sensor_msgs std_msgs)

find_package(gazebo REQUIRED)
add_library(animated_toddler_plugin SHARED src/animated_toddler_plugin.cpp)
target_compile_features(animated_toddler_plugin PRIVATE cxx_std_14)
target_include_directories(animated_toddler_plugin SYSTEM PRIVATE ${GAZEBO_INCLUDE_DIRS} ${catkin_INCLUDE_DIRS})
target_link_libraries(animated_toddler_plugin ${GAZEBO_LIBRARIES} ${catkin_LIBRARIES})
add_dependencies(animated_toddler_plugin ${${PROJECT_NAME}_EXPORTED_TARGETS})
install(TARGETS animated_toddler_plugin LIBRARY DESTINATION ${CATKIN_GLOBAL_LIB_DESTINATION})
install(PROGRAMS scripts/animated_toddler.py scripts/interactive_visuals.py scripts/interactive_keyboard.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(PROGRAMS scripts/phase9a_adapter.py scripts/phase9a_console.py scripts/hri_asr.py scripts/hri_manager.py scripts/hri_tts.py scripts/hri_recorder.py scripts/following.py scripts/synthetic_target.py scripts/sim_gait.py scripts/motion_supervisor.py scripts/reference_odom.py scripts/mapping_odometry.py
                 scripts/mapping_trial.py scripts/evaluate_mapping.py scripts/localization_trial.py scripts/navigation_scan.py scripts/navigation_guard.py
                 scripts/evaluate_navigation.py scripts/measure_footprint.py scripts/navigation_map.py scripts/navigation_trial.py scripts/navigation_reference.py scripts/localization_scan_mask.py scripts/evaluate_localization.py
                 scripts/measure_motion.py scripts/qualify_motion.py scripts/summarize_phase3.py
                 scripts/stance_odometry.py scripts/evaluate_qualification.py
                 scripts/replay_scan_odometry.py scripts/analyze_envelope.py scripts/check_scan.py scripts/check_ports.py scripts/monitor_experiment.py
        DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(FILES scripts/hri_audio.py scripts/following_geometry.py scripts/swept_path.py scripts/navigation_geometry.py scripts/experiment_plots.py scripts/qualification_metrics.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch config worlds urdf rviz models dashboard DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

foreach(map simple-raw-2 realistic-raw-1)
  install(FILES evidence/phase-4/${map}/final.yaml evidence/phase-4/${map}/final.pgm
          DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/evidence/phase-4/${map})
endforeach()
