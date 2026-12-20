# Included by the copied S10 workspace for this integration test only.
if(NOT S10_PRECISION_GAIT OR S10_PRECISION_POLICY_UNITS)
  message(FATAL_ERROR "The fixture checks the opt-in UserCommand path")
endif()
add_executable(s10_fixture fixture.cpp)
target_compile_definitions(s10_fixture PRIVATE S10_PRECISION_GAIT=1)
ament_target_dependencies(s10_fixture rclcpp std_msgs drdds)
target_link_libraries(s10_fixture interface onnxruntime -lpthread -lm -lrt -ldl -lstdc++)
