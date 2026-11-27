cmake_minimum_required(VERSION 3.8)
project(sen0581_tof)
find_package(ament_cmake REQUIRED)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
# a010_node.py imports a010.py from its own folder
install(PROGRAMS scripts/a010_node.py tools/a010.py DESTINATION lib/${PROJECT_NAME})
ament_package()
