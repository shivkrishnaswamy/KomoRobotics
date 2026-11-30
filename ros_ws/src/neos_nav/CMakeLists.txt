cmake_minimum_required(VERSION 3.8)

project(neos_nav)                  # Must match <name> in package.xml
find_package(ament_cmake REQUIRED)

# Copy the config, launch and behavior tree folders into DEST
install(
  DIRECTORY config launch behavior_trees
  DESTINATION share/${PROJECT_NAME}
)

ament_package()