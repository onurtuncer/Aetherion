# src/FlightDynamics/TwoStageRocket/CMakeLists.txt
#
# NASA TM-2015-218675 Atmospheric Scenario 17 vehicle model: stage model and the simulator's explicit instantiation.
# They are part of Aetherion::Dynamics (ADR-0001) because the TwoStageRocket plant FMU, the example executable and the
# tests all build on them; none of them depends on the examples or the simulation framework.

target_sources(AetherionDynamics PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/RocketStageModel.cpp)

# The simulator steps with the implicit integrator (ADR-0007).
if(AETHERION_WITH_AD)
  target_sources(AetherionDynamics PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/TwoStageRocketSimulator.cpp)
endif()
