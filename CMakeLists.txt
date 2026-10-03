cmake_minimum_required(VERSION 3.0.2)
project(crazyflie_server)

find_package(catkin REQUIRED COMPONENTS
  std_msgs
  geometry_msgs
  std_srvs
)

catkin_package(
  CATKIN_DEPENDS std_msgs geometry_msgs std_srvs
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

catkin_install_python(PROGRAMS
  scripts/crazyflie_server.py
  scripts/crazyflie_copilot.py
  scripts/flight_diagnostics.py
  scripts/controllers.py
  scripts/crazyflie_xbox.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY launch config docs
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
