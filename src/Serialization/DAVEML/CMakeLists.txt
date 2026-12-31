# src/Serialization/DAVEML/CMakeLists.txt
#
# Minimal DAVE-ML reader — variableDef initial values + simple MathML arithmetic. Uses pugixml (vendored via Janus
# ThirdParty, MIT license).

set(PUGIXML_DIR "${PROJECT_SOURCE_DIR}/vendor/Janus/ThirdParty/pugixml")

target_sources(
  AetherionDynamics
  PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/DAVEMLReader.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/LoadInertiaFromDAVEML.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/DAVEMLAeroModel.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/DAVEMLCheckRunner.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/DAVEMLControlModel.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/DAVEMLImport.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/DAVEMLPlan.cpp
          ${PUGIXML_DIR}/pugixml.cpp # compile pugixml into Aetherion::Dynamics
)

target_include_directories(AetherionDynamics PRIVATE ${PUGIXML_DIR})
