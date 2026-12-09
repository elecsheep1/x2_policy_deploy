cmake_minimum_required(VERSION 3.8)
project(x2_sysid)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(aimdk_msgs REQUIRED)
find_package(Threads REQUIRED)

add_executable(record_states src/record_states.cpp)

target_compile_features(record_states PRIVATE cxx_std_17)
target_compile_options(record_states PRIVATE -Wall -Wextra -Wpedantic)

ament_target_dependencies(
    record_states
    rclcpp
    sensor_msgs
    aimdk_msgs
)

target_link_libraries(record_states Threads::Threads)

install(
    TARGETS record_states
    DESTINATION lib/${PROJECT_NAME}
)


add_executable(joint_probe src/joint_probe.cpp)
target_compile_features(joint_probe PRIVATE cxx_std_17)
target_compile_options(joint_probe PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(joint_probe PRIVATE include)
ament_target_dependencies(joint_probe rclcpp sensor_msgs aimdk_msgs)
target_link_libraries(joint_probe Threads::Threads)
install(TARGETS joint_probe DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/analyze.py scripts/make_config.py scripts/run_trial.py scripts/diagnose_receive.py scripts/preview_mc_elbow.py scripts/check_mc_baseline.py scripts/trial_mc_elbow_small.py scripts/trial_mc_elbow_small_v3.py scripts/trial_mc_elbow_small_v4.py scripts/trial_mc_elbow_small_v5.py scripts/trial_mc_elbow_extend_v6.py DESTINATION lib/${PROJECT_NAME})

ament_package()
