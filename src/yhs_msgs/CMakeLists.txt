cmake_minimum_required(VERSION 3.0.2)
project(yhs_msgs)

add_compile_options(-std=c++14)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  message_generation
  sensor_msgs
  std_msgs
  nav_msgs
  tf
)

## FW Chassis Cmd
add_message_files(
  DIRECTORY msg/Chassis/FW/Cmd
  FILES
    FwCtrlCmd.msg
    FwIoCmd.msg
    FwMotorCmd.msg
    FwSteeringCtrlCmd.msg
)

## FW Chassis Feedback
add_message_files(
  DIRECTORY msg/Chassis/FW/Feedback
  FILES
    FwBmsFb.msg
    FwBmsFlagFb.msg
    FwCtrlFb.msg
    FwDriveMotorCurFb.msg
    FwFrontAngleFb.msg
    FwIoFb.msg
    FwMotorFb.msg
    FwSteeringMotorCurFb.msg
    FwSteeringCtrlFb.msg
    FwChassisInfoFb.msg
)

## FR Chassis Cmd
add_message_files(
  DIRECTORY msg/Chassis/FR/Cmd
  FILES
    FrCtrlCmd.msg
    FrIoCmd.msg
    FrAutoTorqueCtrlCmd.msg
    FrRemoteTorqueCtrlCmd.msg
)

## FR Chassis Feedback
add_message_files(
  DIRECTORY msg/Chassis/FR/Feedback
  FILES
    FrBmsFlagInfoFb.msg
    FrBmsInfoFb.msg
    FrCtrlFb.msg
    FrDriveMcuFb.msg
    FrIoFb.msg
    FrLrWheelFb.msg
    FrRrWheelFb.msg
    FrVehDiagFb.msg
    FrEboxDiag.msg
    FrEboxStateFb.msg
    FrOdoFb.msg
    FrChassisInfoFb.msg
)

## DT Chassis Cmd
add_message_files(
  DIRECTORY msg/Chassis/DT/Cmd
  FILES
    DgtCtrlCmd.msg
    DgtIoCmd.msg
)

## DT Chassis Feedback
add_message_files(
  DIRECTORY msg/Chassis/DT/Feedback
  FILES
    DgtBmsFb.msg
    DgtBmsFlagFb.msg
    DgtCtrlFb.msg
    DgtIoFb.msg
    DgtChassisInfoFb.msg
)

## MK Chassis Cmd
add_message_files(
  DIRECTORY msg/Chassis/MK/Cmd
  FILES
    MkCtrlCmd.msg
    MkIoCmd.msg
)

## MK Chassis Feedback
add_message_files(
  DIRECTORY msg/Chassis/MK/Feedback
  FILES
    MkBmsFlagInfoFb.msg
    MkBmsInfoFb.msg
    MkCtrlFb.msg
    MkIoFb.msg
    MkVehDiagFb.msg
    MkChassisInfoFb.msg
)

## Robot Status
add_message_files(
  DIRECTORY msg/RobotStatus
  FILES
    RobotPosition.msg
    RobotHardwreStatus.msg
    Version.msg
)

## App Set
add_message_files(
  DIRECTORY msg/AppSet
  FILES
    SetCostmaps.msg
    DynamicParams.msg
    SetRegion.msg
)

## Sensor
add_message_files(
  DIRECTORY msg/Sensor
  FILES
    Ultrasonic.msg
    Gps.msg
)

## Service
add_service_files(
  FILES
    InitialPose.srv
    Pause.srv
    Goal.srv
    Cancel.srv
    PathIsValid.srv
    Recharge.srv
    DisRecharge.srv
    MoveWithParams.srv
 )
 
## Generate actions in the 'action' folder
# add_action_files(
#   FILES
#   Action1.action
#   Action2.action
# )

generate_messages(
  DEPENDENCIES
  geometry_msgs sensor_msgs std_msgs nav_msgs
)

catkin_package(
  CATKIN_DEPENDS geometry_msgs message_generation move_base_msgs nav_msgs pcl_msgs sensor_msgs std_msgs tf
)
