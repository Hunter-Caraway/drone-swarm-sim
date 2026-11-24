cmake_minimum_required(VERSION 3.8)
project(swarm_interfaces)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(action_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

set(MSGS
  msg/Meta.msg
  msg/LinkState.msg
  msg/DroneStatus.msg
  msg/SwarmState.msg
  msg/Heartbeat.msg
  msg/MissionIntent.msg
  msg/TaskAssignment.msg
  msg/ContingencyPlan.msg
  msg/EvidenceUpdate.msg
  msg/VolumeStatus.msg
  msg/LeaderAdmissibleSpace.msg
  msg/MapDelta.msg
  msg/ObservationReport.msg
  msg/LocalizationState.msg
  msg/LinkQuality.msg
  msg/OperatorRequest.msg
  msg/OperatorAck.msg
  msg/VoteRequest.msg
  msg/VoteReply.msg
  msg/LeaseRenew.msg
  msg/SafetyEvent.msg
  msg/Setpoint.msg
  msg/VehicleCommand.msg
  msg/VehicleCommandAck.msg
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${MSGS}
  srv/ObservationAction.srv
  action/NavigateTo.action
  DEPENDENCIES builtin_interfaces geometry_msgs action_msgs
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_interfaces_py test/test_interfaces.py)

  # C++ compile test: instantiates generated types; run under ctest.
  rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
  add_executable(test_interfaces_cpp test/test_interfaces.cpp)
  target_link_libraries(test_interfaces_cpp "${cpp_typesupport_target}")
  add_test(NAME test_interfaces_cpp COMMAND test_interfaces_cpp)
endif()

ament_package()
