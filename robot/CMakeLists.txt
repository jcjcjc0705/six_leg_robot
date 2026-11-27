cmake_minimum_required(VERSION 3.8)
project(six_leg_description)

find_package(ament_cmake REQUIRED)

# meshes/ is absent in the robot image (see .dockerignore); install whatever is present.
install(DIRECTORY urdf config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY meshes DESTINATION share/${PROJECT_NAME} OPTIONAL)

ament_package()
