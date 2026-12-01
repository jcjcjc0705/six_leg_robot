cmake_minimum_required(VERSION 3.8)
project(six_leg_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/mirror_commands.py scripts/state_monitor.py scripts/stack_info.py scripts/driver_port.py
        DESTINATION lib/${PROJECT_NAME})
# A terminal console for every motor, through ros2_control: ros2 run six_leg_bringup joint_tui
install(PROGRAMS scripts/joint_tui.py DESTINATION lib/${PROJECT_NAME} RENAME joint_tui)
# Every device's state, to start, stop or release it: `devices` in the stack's shell (bin/ is on PATH)
install(PROGRAMS scripts/device_tui.py DESTINATION lib/${PROJECT_NAME} RENAME device_tui)
install(PROGRAMS scripts/devices DESTINATION bin)

ament_package()
