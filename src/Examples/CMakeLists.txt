# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------

# Forwards to module subdirectories to build example executables. Each subdirectory contains one or more examples.

add_subdirectory(EkfReplay)

# These step with the implicit Radau IIA integrator, which needs automatic differentiation (ADR-0007).
if(AETHERION_WITH_AD)
  add_subdirectory(DraglessSphere)
  add_subdirectory(SphereWithAtmosphericDrag)
  add_subdirectory(TumblingBrickNoDamping)
  add_subdirectory(TumblingBrickWithDamping)
  add_subdirectory(EastwardCannonball)
  add_subdirectory(NorthwardCannonball)
  add_subdirectory(DroppedSphereSteadyWind)
  add_subdirectory(DroppedSphere2DWindShear)
  add_subdirectory(F16SteadyFlight)
  add_subdirectory(F16SupersonicTrim)
  add_subdirectory(F16AltitudeChange)
  add_subdirectory(F16AirspeedChange)
  add_subdirectory(F16HeadingChange)
  add_subdirectory(F16LateralSideStep)
  add_subdirectory(CircleNorthPole)
  add_subdirectory(CircleEquatorDateLine)
  add_subdirectory(TwoStageRocket)
  add_subdirectory(RocketAscentEkf)
  add_subdirectory(IssOrbit)
endif()
