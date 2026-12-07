cmake_minimum_required(VERSION 3.5)
project(traffic_light_mcu)

find_package(example_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(traffic_light_names REQUIRED)
find_package(traffic_light_mcu_interfaces REQUIRED)
find_package(traffic_light_playback_interfaces REQUIRED)

include_directories(include)

add_executable(sound_file_playback src/sound_file_playback.cpp)
ament_target_dependencies(sound_file_playback
    rclcpp
    rclcpp_action
    traffic_light_names
    traffic_light_playback_interfaces
)
target_link_libraries(sound_file_playback sfml-audio sfml-system)

add_executable(mcu_instructor src/mcu_instructor.cpp)
ament_target_dependencies(mcu_instructor
    example_interfaces
    rclcpp
    std_msgs
    traffic_light_names
    traffic_light_mcu_interfaces
    traffic_light_playback_interfaces
)

install(
    DIRECTORY include/
    DESTINATION include
)

install(
    TARGETS sound_file_playback mcu_instructor
    RUNTIME DESTINATION lib/${PROJECT_NAME}
    INCLUDES DESTINATION include
)

install(
    DIRECTORY launch
    DESTINATION share/${PROJECT_NAME}
)

ament_package()
