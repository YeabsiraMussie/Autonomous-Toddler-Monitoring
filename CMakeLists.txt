cmake_minimum_required(VERSION 3.0.2)
project(toddler_sim)
find_package(catkin REQUIRED)
catkin_package()

install(PROGRAMS scripts/sim_gait.py scripts/reference_odom.py
                 scripts/measure_motion.py scripts/check_scan.py scripts/check_ports.py
        DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch worlds urdf rviz DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
