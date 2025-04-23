cmake_minimum_required(VERSION 3.0.2)
project(arm_control)

## Compile as C++11, supported in ROS Kinetic and newer
add_compile_options(-std=c++11)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  std_msgs
  message_generation
  message_runtime
)


add_message_files(
  FILES
  JointControl.msg 
  JointInformation.msg 
  PosCmd.msg
  ChassisCtrl.msg
  MagicCmd.msg
	RobotCmd.msg
	RobotStatus.msg
)

add_service_files(
  FILES
	Infer.srv
)


generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
)


###################################
## catkin specific configuration ##
###################################
## The catkin_package macro generates cmake config files for your package
## Declare things to be passed to dependent projects
## INCLUDE_DIRS: uncomment this if your package contains header files
## LIBRARIES: libraries you create in this project that dependent projects also need
## CATKIN_DEPENDS: catkin_packages dependent projects also need
## DEPENDS: system dependencies of this project that dependent projects also need
catkin_package(
  CATKIN_DEPENDS  geometry_msgs std_msgs
)

