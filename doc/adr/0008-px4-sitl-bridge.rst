.. SPDX-License-Identifier: MIT
.. _adr-0008:

ADR-0008: PX4 SITL bridge with Hemerion sensors
===============================================

:Status: Accepted, partly implemented (see :ref:`adr-0008-status`)
:Date: 2026-12-24
:Depends on: :ref:`adr-0001`, :ref:`adr-0002`, :ref:`adr-0006`
:Companion: Hemerion ADR-0001, "Decoded sensor outputs for the PX4 bridge"
:Interface baseline: PX4-Autopilot v1.18.0, module ``simulator_mavlink``

Context
-------

Aetherion has verified truth plants, but no way to fly them with a
third-party flight stack. PX4 software-in-the-loop (SITL) accepts an
external simulator over the Simulator MAVLink API, the route its JSBSim
bridge uses. A bridge lets unmodified PX4 estimation, control and
navigation code close the loop around an Aetherion plant.

The PX4 side of the interface was read from the v1.18.0 sources. The
facts that shape this decision are:

* **PX4 is the TCP client.** It connects to the simulator on port
  4560 + instance. ``PX4_SIM_HOSTNAME`` or ``PX4_SIM_HOST_ADDR`` redirects
  it to another host.
* **The simulator owns time.** ``HIL_SENSOR`` with ``id = 0`` sets the PX4
  clock from ``time_usec`` and advances lockstep. PX4 sends
  ``HIL_ACTUATOR_CONTROLS`` only once its output module has published, so
  the first sensor messages get no reply.
* **Disarmed means zero.** All 16 controls are zero until PX4 is armed.
  Bit 7 of ``mode`` carries the armed state.
* **Stale data is rejected.** PX4's sensor validator flags a sensor whose
  value repeats, to within 1e-6, for more than 100 consecutive counts.
* **Velocity fields are narrow.** ``HIL_GPS`` and
  ``HIL_STATE_QUATERNION`` carry NED velocity as ``int16`` in cm/s, so no
  component can exceed 327.67 m/s. The primary accelerometer has a range
  of 16 g.
* **Autostart ID 0 selects PX4's internal simulator.** An external
  simulator therefore needs an airframe file with a nonzero ID.

On the Aetherion side:

* ``F16Plant`` is the only shipped plant with control inputs.
  ``TwoStageRocket`` has none, and its speed exceeds the velocity fields.
* ``F16Plant`` starts trimmed in flight. There is no landing gear or
  ground contact model.
* Sensor models belong to Hemerion. Aetherion must not depend on Hemerion
  or hold stand-ins for its sensor models (ADR-0001 and
  ``TODO-sensor-fusion.md``). PX4 nevertheless needs a complete sensor
  message.
* Hemerion's sensor FMUs imitate the parts at register and protocol level.
  Measurements leave them as bytes on a simulated SPI or I2C bus or as UBX
  over UDP, not as FMI outputs. Hemerion has no airspeed sensor.
* There is no magnetic field model in Aetherion. Hemerion has the World
  Magnetic Model, under GPL-3.0-only.

Decision
--------

Add an optional host application, ``aetherion_px4_bridge``, under
``tools/px4_bridge``. It runs beside stock PX4. No PX4 source is modified,
vendored or linked.

The primary configuration, built from the start, is Aetherion's plant,
Hemerion's sensors and PX4 together: realistic measurements, with PX4's
estimator and Hemerion's invariant EKF running on the same samples. The
bridge still builds, tests and runs without Hemerion.

.. graphviz::

   digraph px4_bridge {
       rankdir=LR;
       node [shape=box];
       plant [label="Plant FMU\n(F16Plant)"];
       hold [label="Hold controller FMU\n(F16Autopilot)"];
       sensors [label="Sensor FMUs + decoder FMU\n(Hemerion, supplied at run time)"];
       bridge [label="aetherion_px4_bridge\nclock, mapping, MAVLink"];
       px4 [label="PX4 SITL\n(unmodified)"];
       plant -> bridge [label="out.*"];
       bridge -> plant [label="ctrl.*"];
       bridge -> hold [dir=both];
       bridge -> sensors [dir=both];
       bridge -> px4 [label="HIL_SENSOR, HIL_GPS,\nHIL_STATE_QUATERNION"];
       px4 -> bridge [label="HIL_ACTUATOR_CONTROLS"];
   }

Build and dependencies
~~~~~~~~~~~~~~~~~~~~~~

* ``option(AETHERION_BUILD_PX4_BRIDGE ... OFF)``. It requires
  ``AETHERION_BUILD_FMUS=ON`` and ``AETHERION_WITH_AD=ON`` (ADR-0007: the plant
  FMUs need tapes). The default build and the installed package
  are unchanged.
* MAVLink enters as the generated C headers only, pinned to a commit under
  ``vendor/mavlink``. The generated code is MIT licensed.
* FMUs are loaded with the ecos version already pinned for the tests. The
  bridge option also configures ecos when tests are off.
* The bridge may link Math, Environment, ecos and MAVLink. It must not link
  Dynamics, Estimation or the aggregate, and no component may link the
  bridge or see a MAVLink header.
* It builds on GCC/Linux and MSVC/Windows, with one small socket wrapper as
  the only platform-specific code.

Plant interface
~~~~~~~~~~~~~~~

The bridge drives plants as FMUs through the port contract in
:doc:`../fmus`. It does not instantiate vehicle classes. A vehicle profile
(JSON) names the FMU, its parameters, the port mapping, the actuator map
and the PX4 airframe ID. Startup fails if a required port is missing or if
the FMU ``version`` is below the floor stated in the profile.

``F16Plant`` publishes attitude as Euler angles only, which is acceptable
for the F-16. A vehicle that flies near ±90° pitch, such as a tail-sitter,
must publish a quaternion. Adding ``out.q_{w,x,y,z}`` to its port contract
is a precondition for that profile.

Time and lockstep
~~~~~~~~~~~~~~~~~

* The bridge is the FMI master. The step is 4 ms (250 Hz), matching PX4's
  default ``IMU_INTEG_RATE`` for this simulator route. Time is an integer
  step count; ``time_usec`` is computed from it and never accumulated in
  floating point.
* 250 Hz becomes the only IMU and filter-propagation rate in both
  repositories, replacing the 100 Hz baseline. Hemerion's ADR-0001 records
  the decision. Here it means a 4 ms co-simulation step for filter runs, and
  replay baselines and golden vectors recorded again at 250 Hz. The
  continuous-time noise densities and the filter mathematics do not change.
* Each step advances the plant to :math:`t_k`, samples it, sends messages
  stamped :math:`t_k`, waits for the controls, then holds them over the next
  step. This gives a fixed, documented one-step delay.
* Until the first ``HIL_ACTUATOR_CONTROLS`` arrives the bridge sends without
  waiting, paced to wall-clock time. After that it always waits. A
  configurable wall-clock timeout ends the run with an error; the plant is
  never stepped on missing controls.
* Speed is limited to real time by default and can be unlimited. A run that
  falls behind real time stays in lockstep and reports the achieved factor.

Airborne start and handover
~~~~~~~~~~~~~~~~~~~~~~~~~~~

Because disarmed controls are zero and the plant starts in flight, the
bridge has two explicit control modes:

HOLD
  The profile's hold controller flies the plant. For the F-16 this is the
  existing ``F16Autopilot`` FMU. PX4 receives sensor data and initialises
  its estimator, but its outputs are ignored.

PX4
  Entered when the armed bit is set. PX4 controls drive the plant through
  the actuator map. Disarming returns to HOLD.

The mode and every transition are logged. The plant keeps integrating in
HOLD; freezing the state would present PX4 with sensor data that
contradict each other.

Actuator map
~~~~~~~~~~~~

PX4 sends motors in [0, 1] and other outputs in [-1, 1]. Each profile entry
gives the channel, target port, scale, offset, sign and limits. The offset
of a control surface is its trim deflection, so a neutral PX4 output means
trim. Actuator dynamics, if wanted, belong in the plant.

Sensor data
~~~~~~~~~~~

The sensor source is selected in the profile:

``fmu`` (primary)
  One or more sensor FMUs and a decoder FMU, supplied by path at run time.
  The decoder publishes measurements on the port contract below. Aetherion
  does not fetch, ship, name in its build or test against any Hemerion FMU,
  so ADR-0001 is preserved. Required for any performance or robustness
  claim.

``ideal`` (regression, and channels the decoder does not supply yet)
  A units-and-frames projection of truth onto the HIL messages, with no
  bias, lag, misalignment or noise model. A seeded dither, just large
  enough to pass PX4's stale-data check, is added and recorded in the log.
  It is not a sensor model and must not be presented as one.

The profile states the source of every channel, and the log records it.

The ideal projection is fixed as follows. All conversions happen once, in
one encoder (ADR-0002).

.. list-table::
   :header-rows: 1
   :widths: 24 34 42

   * - HIL quantity
     - Source
     - Convention
   * - Accelerometer
     - ``out.specificForce_*``
     - Specific force at the CG, body forward/right/down, m/s². No gravity
       term is added.
   * - Gyro
     - ``out.{p,q,r}_rad_s``
     - Body rate relative to ECI, as a strapdown gyro senses it.
   * - Static pressure
     - ``out.P_Pa``
     - Pa to hPa.
   * - Differential pressure
     - ``out.qbar_Pa``
     - Pa to hPa. PX4 inverts it with the incompressible formula, so this
       yields equivalent airspeed. A real pitot senses impact pressure,
       about 7 % higher at Mach 0.53; that effect belongs to a sensor model.
   * - Magnetic field
     - World Magnetic Model, rotated to body axes
     - Gauss. New truth model in Environment (see below).
   * - GNSS position
     - ``out.{lat,lon}_deg``, ``out.alt_m``
     - PX4 v1.18.0 copies the single altitude field to both its MSL and
       ellipsoidal altitudes. The bridge sends WGS-84 height and declares
       zero geoid separation.
   * - GNSS velocity
     - ``out.v_{north,east,down}_m_s``
     - Earth-relative NED, m/s to cm/s.
   * - Ground truth
     - ``HIL_STATE_QUATERNION``
     - Quaternion order w, x, y, z, body to NED. For logging only.

A value that does not fit its message field stops the run with an error
naming the field. It is never saturated or wrapped. The Mach 2 F-16 case
and the rocket are therefore outside the scope of this interface.

The magnetic field is an environment truth, like gravity, and not a sensor.
The World Magnetic Model goes into ``Aetherion/Environment`` as a separate
change, checked against the NOAA test values. It is ported from Hemerion,
whose copyright holder agreed on 2026-12-24 to release that code under MIT.

Measurement port contract
~~~~~~~~~~~~~~~~~~~~~~~~~

This contract is the only interface between the two repositories for this
work. Aetherion owns it; the full definition is
:doc:`../px4_measurement_contract`. Version 1 is:

.. list-table::
   :header-rows: 1
   :widths: 16 84

   * - Channel
     - Outputs
   * - (all)
     - ``meas_contract_version`` (integer, 1)
   * - IMU
     - ``imu_count``, ``imu_t_s``, ``imu_f_{x,y,z}_m_s2``,
       ``imu_{p,q,r}_rad_s``
   * - Barometer
     - ``baro_count``, ``baro_t_s``, ``baro_p_pa``, ``baro_temp_c``
   * - GNSS
     - ``gnss_count``, ``gnss_t_s``, ``gnss_fix_type``,
       ``gnss_{lat,lon}_deg``, ``gnss_alt_m``,
       ``gnss_v_{north,east,down}_m_s``, ``gnss_{h,v}_acc_m``,
       ``gnss_s_acc_m_s``
   * - Magnetometer
     - ``mag_count``, ``mag_t_s``, ``mag_{x,y,z}_ut``
   * - Airspeed
     - ``diffp_count``, ``diffp_t_s``, ``diffp_pa``

* Frames and units are those of the ideal projection above, before
  conversion to HIL units. GNSS altitude is WGS-84 height.
* ``*_count`` increases by one per new sample and ``*_t_s`` is the validity
  time in simulation time. The bridge sends a channel only when its count
  changed. The IMU count must increase by exactly one per step; anything
  else ends the run.
* A channel is present with all of its ports or absent. The bridge rejects a
  partial channel or an unknown version at startup.

HIL messages carry no validity time for GNSS: PX4 stamps a fix on arrival.
The bridge therefore forwards a fix when the decoder delivers it, and the
launch script sets PX4's GNSS delay to the modelled latency through the
environment, because PX4's start-up script overrides the airframe file's
default. PX4
reads the HIL accuracy fields as centimetres, although MAVLink describes them
as dilution of precision; the bridge follows PX4.

Within one step the order is fixed and sequential: plant, sensor FMUs,
decoder FMU, then the HIL messages. Truth at :math:`t_k` must produce a
sample stamped :math:`t_k`.

Versioning
~~~~~~~~~~

The two repositories are locked to each other through the contract, not
through each other's source.

* The contract is a file, ``interfaces/px4_measurement_v1.json``. A published
  version never changes: its SHA-256 is recorded and CI checks it. A change
  makes version 2.
* Hemerion pins the contract version, its SHA-256 and the lowest Aetherion
  version that provides it. Its build refuses an Aetherion installation that
  does not match.
* At run time the bridge reads ``meas_contract_version`` from the decoder FMU
  and refuses any version it does not implement. The FMU ``version``
  attribute is logged with the run.
* Aetherion names no Hemerion version, in keeping with ADR-0001. The table of
  combinations tested together is kept in Hemerion, which runs the three-way
  test.
* Within 0.x, a contract version may be dropped only in a minor release, and
  the change is announced in the contract page.

Realistic noise and wind
~~~~~~~~~~~~~~~~~~~~~~~~

Realistic runs are a requirement, not an option added later. Wind acts on
the plant and noise acts on the measurements; neither is ever applied to the
other's side. The bridge adds no wind and no noise of its own beyond the
``ideal`` dither.

*Wind, in Aetherion.* The profile passes the plant's existing parameters
through: steady wind, Dryden turbulence (linear and rotational gusts) with a
seed, and temperature and pressure offsets. Aerodynamics, thrust, angle of
attack and dynamic pressure all see the same moving air, so PX4's airspeed
and wind estimates are tested consistently. Three additions to the plant
are needed, each a separate change and off by default:

* mean wind that varies with height, since the plant FMU has uniform wind
  only;
* turbulence intensity and scale that follow altitude during the run. The
  MIL-F-8785C low-altitude rules exist in ``DrydenTurbulence.h``. The
  intensities above 2000 ft are the values JSBSim tabulates from Figure 7 of
  the specification (``FGWinds.cpp``, seven exceedance probabilities by
  twelve altitudes), interpolated linearly in altitude. The numbers are
  entered as data with their source named; no JSBSim code is copied. At the
  F-16 trim altitude of 10 013 ft they give an RMS gust of 1.8, 2.9 and
  7.0 m/s for exceedance probabilities 1e-2, 1e-3 and 1e-5. Comparing the
  table with the original figure (reprinted in AFWAL-TR-81-3109, DTIC
  ADA119421) is a later check and does not block the work;
* a discrete 1-cosine gust, for repeatable upset tests.

*Noise, in Hemerion.* The sensor FMUs already model white noise, bias and
bias random walk, scale factor and misalignment (IMU), correlated error and
latency (GNSS), pressure and temperature noise and bias (barometer), and
hard iron, soft iron and noise (magnetometer). Two additions are needed: an
airspeed sensor and magnetometer decoding. Until they exist those channels
are ``ideal``, and a run that uses them is not labelled realistic.

Each profile selects a named scenario. Turbulence is named by its exceedance
probability, such as ``1e-3``, because sources disagree on whether "light"
means 10\ :sup:`-1` or 10\ :sup:`-2`. A scenario fixes the wind, turbulence
and sensor error parameters and all seeds, which are written to the log. Noise values
come from a datasheet or a measurement and cite it. PX4's noise parameters
are set from the same source and are not tuned to hide a mismatch.

Tie to Hemerion
~~~~~~~~~~~~~~~

The bridge and its port contract live here; everything that touches a
sensor or a driver stays in Hemerion. Hemerion's sensor FMUs cannot be bound
directly, because their outputs are bus traffic. Its ``hemerion_gnc_fmu``
already masters the IMU, barometer and GNSS links with the real drivers, so
it is the decoder: Hemerion's ADR-0001 adds the outputs above to it. There is
one reader per bus, because a second would consume samples from the first.

.. graphviz::

   digraph hemerion_tie {
       rankdir=LR;
       node [shape=box];
       subgraph cluster_a { label="Aetherion (MIT)";
           plant [label="Plant FMU"]; bridge [label="aetherion_px4_bridge"]; }
       subgraph cluster_h { label="Hemerion (GPL-3.0-only)";
           sens [label="Sensor FMUs"]; gnc [label="GNC FMU\ndrivers + invariant EKF"]; }
       px4 [label="PX4 SITL"];
       plant -> bridge [label="truth"];
       bridge -> sens [label="truth"];
       sens -> gnc [label="SPI, I2C, UBX"];
       gnc -> bridge [label="decoded samples,\nestimate"];
       bridge -> px4 [label="HIL messages"];
       px4 -> bridge [label="controls"];
       bridge -> plant [label="controls"];
   }

With this arrangement PX4 flies the plant while Hemerion's filter runs in
shadow on the same samples, so both estimators can be compared with the same
truth. PX4 is a test peer for Hemerion, not a component of it.

The comparison must state one asymmetry: Hemerion's filter is handed the true
initial state, since it has no alignment yet, while PX4 aligns itself. Scores
are taken after both have converged, and heading is reported separately.

Neither repository publishes a package that combines the bridge with
Hemerion's GPL-3.0-only FMUs. The user supplies them.

Launch and network
~~~~~~~~~~~~~~~~~~

* The repository carries a PX4 airframe file per profile, in
  ``tools/px4_bridge/airframes``. A launch script
  copies PX4's built ``etc`` tree to a run directory, adds the airframe file
  there and starts PX4 on it, so the PX4 checkout stays clean.
* Supported PX4 versions are listed explicitly, starting with v1.18.x.
* The simulator link has no authentication. The bridge listens on loopback
  by default; any other address needs an explicit ``--bind``. With PX4 in
  WSL2 and the bridge on Windows, PX4 dials out through
  ``PX4_SIM_HOST_ADDR``.
* Ground stations, RC input and offboard control connect to PX4 directly
  and are not relayed.

Alternatives and consequences
-----------------------------

*Link Dynamics and build the plant in process.* Removes the FMI layer and
eases debugging. However, F-16 trim, turbulence, output frames and state
handling live in the FMU adapter, so the bridge would need a second copy of
them. Rejected in favour of one authoritative plant.

*Separate repository, as for the JSBSim bridge.* Keeps MAVLink out of
Aetherion but adds version coordination with the port contract while both
are still changing. Revisit if the bridge is proposed for inclusion in PX4.

*Put the bridge in Hemerion.* Hemerion owns the sensor models and a
co-simulation host. But the bridge would then be GPL-3.0-only, and running
PX4 against an MIT-licensed plant would require the firmware repository.

*Native PX4 module over uORB.* Removes the socket but requires a PX4 fork
and ties Aetherion to PX4's build. Rejected.

*Full noisy sensor models in the bridge.* This is what the JSBSim bridge
does and is the shortest path to realistic data. It would duplicate
Hemerion's models and break the ownership rule. Rejected.

Consequences:

* Easier: an independent flight stack exercises the plants; PX4 estimates
  can be compared with Aetherion truth; a new vehicle needs an FMU, a
  profile and an airframe file rather than new bridge code.
* Harder: PX4 changes this interface between releases, so each supported
  version must be retested. The F-16 needs its own PX4 gains. Two
  repositories must agree on the port contract, so its version is checked at
  startup.
* Not covered: take-off, landing, ground contact, hardware-in-the-loop,
  multiple vehicles and supersonic flight.
* Airborne arming was the main risk. A probe has shown that it works without
  force and without modifying PX4 (see Evidence).
* Remaining risk: run speed. The handover, which climbed by up to 290 m, now
  keeps its altitude (see :ref:`adr-0008-status`). The
  documented ``F16Plant`` cost is 3.3--4.0 ms for a 10 ms step on one
  laptop. The cost of a 4 ms step has not been measured; if it is similar,
  that machine would run at about real time with no margin.

Implementation sequence
-----------------------

Each step is a separate change. Step 3 decides whether to continue.

1. Contract and protocol core, here: the port contract, encoder, lockstep
   state machine, a scripted fake PX4 peer and a test-double decoder FMU.
   Needs neither PX4 nor Hemerion.
2. In Hemerion, the switch to 250 Hz, then decoded IMU, barometer and GNSS
   outputs. The matching replay baselines and golden vectors are recorded
   here. Can proceed in parallel once the contract is merged.
3. All three together: ``F16Plant`` with Hemerion's sensors against stock PX4,
   with an ``ideal`` magnetometer channel from the World Magnetic Model. The
   probe has flown on Hemerion's IMU, barometer and GNSS samples, with a
   constant field in place of the World Magnetic Model. Reduce the climb at handover,
   and measure the step cost. If this fails, amend this ADR before further
   work.
4. Closed loop: airframe file and gains; altitude, airspeed and heading hold
   with steady wind and Dryden turbulence.
5. Magnetometer decoding and the airspeed sensor, in Hemerion.
6. Wind that varies with height, altitude-scheduled turbulence and discrete
   gusts, then seeded multi-run campaigns.
7. Further vehicles, starting with a tail-sitter once its plant FMU exists.

Acceptance and enforcement
--------------------------

* Encoder tests cover every field: units, sign, frame, quaternion order and
  limits, with values computed independently of the encoder. A negative
  test shows that an out-of-range velocity stops the run.
* Lockstep tests against the fake peer cover startup without replies, late
  replies, disconnection, arm, disarm and timeout. Time stamps are exact
  after 10\ :sup:`6` steps.
* The test-double decoder covers every contract rule: missing port, partial
  channel, wrong version, repeated and skipped IMU count, late GNSS fix.
* CI here never needs Hemerion. The three-way run is a scheduled job in
  Hemerion, which pins the Aetherion commit and the PX4 version.
* Two runs with the same profile, seed and recorded control sequence give
  bitwise-identical plant output for the same build.
* In HOLD, the bridge reproduces a direct ``F16Plant`` + ``F16Autopilot``
  co-simulation at the same step, bit for bit.
* A scheduled job here, not a pull-request gate, runs stock PX4 at the pinned
  version with ``ideal`` channels: the estimator converges, the vehicle arms,
  and altitude, airspeed and heading stay for 120 s within tolerances fixed
  in step 4. The log and versions are kept as evidence (ADR-0006).
* Wind: with steady wind, the mean difference between ground and air velocity
  equals the set wind. Gust variance and spectra from the plant FMU match
  the Dryden theory at the 4 ms step.
* Noise, checked in Hemerion: Allan deviation of the decoded IMU stream, and variance and
  correlation time of the GNSS and barometer errors, match the configured
  values.
* Robustness results use at least 20 seeds per scenario and report every
  seed, including failures, with estimator error, NIS and tracking error.
* ``tools/architecture`` classifies ``tools/px4_bridge`` and rejects MAVLink
  or ecos includes from any component. ``aetherion_check_component_graph``
  gains the matching link rules, with negative fixtures.
* The default configuration does not search for, download or build anything
  for the bridge.

Confirmed by the maintainer
---------------------------

On 2026-12-30:

* The ``ideal`` projection and its dither are acceptable under the "no sensor
  models in Aetherion" rule. It is not the primary source; regression runs and
  missing channels use it.
* The F-16 is the first vehicle. It is the only shipped plant with control
  inputs.

.. _adr-0008-status:

Implementation status
---------------------

2026-12-30, ``tools/px4_bridge`` (:doc:`../px4_bridge`). Step 1 of the sequence is
done, and with ideal sensors step 3, and step 4 at one flight condition:

* The contract, the encoder, the lockstep, the ideal projection, the profile and
  the program, with a scripted PX4 peer and a test-double decoder FMU. The tests
  run in pull requests and need neither PX4 nor Hemerion.
* In HOLD the bridge reproduces the direct ``F16Plant`` and ``F16Autopilot``
  co-simulation bit for bit, in turbulence.
* A reply counts only for the step whose time it carries. PX4 v1.18 stamps it
  with the time of the last ``HIL_SENSOR`` (``SimulatorMavlink.cpp``,
  ``drv_hrt.cpp``), so a late reply cannot be taken for the current one.
* ``HIL_GPS`` declares the number of satellites as unknown, because the contract
  has no such port.
* Only the five MAVLink messages in use are vendored, as unmodified files.

Flown with stock PX4 v1.18.0, the airframe file tuned as below and ideal sensors
(GCC 13 Release, 200 s, armed without force at 66 s). Each run is one seed; the
values are the largest deviations from 75 s after arming to 200 s, as the median
over the seeds and the worst seed:

.. list-table::
   :header-rows: 1
   :widths: 28 10 12 16 18 16

   * -
     - Limit
     - Calm, 1 run
     - 1e-2, 4 seeds
     - 1e-3, 20 seeds
     - 1e-5, 3 seeds
   * - Altitude [m]
     - 60
     - 0.0
     - 4.0, 6.9
     - 7.1, 11.4
     - 13.1, 26.7
   * - True airspeed [m/s]
     - 10
     - 0.1
     - 4.3, 4.5
     - 7.0, 9.2
     - **16.3, 25.6**
   * - Bank [deg]
     - 10
     - 0.3
     - 2.7, 2.8
     - 3.8, 5.6
     - 9.3, **13.3**
   * - Within all limits
     -
     - 1 of 1
     - 4 of 4
     - 20 of 20
     - 0 of 3

From 30 s after arming, 2 of the 20 seeds at 1e-3 exceed a limit for less than
1 s: 11.9 deg of bank and 10.1 m/s of airspeed. In a fourth run at 1e-5 PX4 found
no reliable attitude in the air and did not arm. The airspeed includes the gust,
whose RMS is 1.8, 2.9 and 7.0 m/s, so no controller removes that part.

With PX4's default gains one seed at 1e-3 reached 74.7 m, 11.4 m/s and 9.6 deg,
and each run climbed by 265 m at the handover. The causes, and what the airframe
file and ``fly.py`` now do:

* **Handover.** TECS integrates pitch while its altitude reference catches up from
  0 m. It took over with 20 deg of nose-up demand, after 3 s with neither pitch nor
  throttle. Its integrator is now off until PX4 arms, the target follows 0.3 s after
  arming, and the pitch at trim is a parameter. The altitude changes by about 2 m.
* **Rate loops.** The vehicle followed 43 % of the pitch rate asked for. The gains
  now come from the plant's response to small steps at trim.
* **Energy.** PX4 took full throttle for 15 m/s of climb; the thrust tables give
  136 m/s at trim speed. The throttle was about 9 times too sensitive.
* **Airspeed by throttle, altitude by pitch.** By default TECS lets pitch follow
  airspeed as much as altitude. Each gust then drove the vehicle off its altitude.
* **Heading at the start.** The magnetometer's field strength check held it back
  for 1 to 2 s after GNSS fusion had started, and the heading started up to 160 deg
  wrong. In 2 of 20 runs at 1e-3 PX4 did not recover and refused to arm. The check
  is off.

``F16Plant`` has no actuator lag, so the rate gains are not proven for an aircraft
that has one. Only level flight at 3052 m and 172 m/s has been flown.

The 1e-2 case ran 2.2 times faster than real time on a two-core virtual
machine: 1.8 ms for a 4 ms step, PX4 included. That settles the open question of
the step cost for this machine.

**Hemerion's sensors.** With its IMU, barometer, GNSS and magnetometer FMUs and its
drivers in the loop, and an ideal airspeed sensor, 5 of 5 seeds at 1e-3 stay within
the limits; the worst are 11.0 m, 8.6 m/s and 4.7 deg, about as on ideal sensors.
The run is 1.4 times faster than real time with one flight at a time (7.9 times since
:ref:`adr-0025`). For this the
profile gained inputs in other units, inputs set once, sensor FMUs slower than the
run, and the magnetic field as a source. The launcher is in Hemerion
(``examples/f16_px4/fly_bridge.py``).

Not done: an airspeed sensor in Hemerion, manoeuvres and other flight
conditions, steady wind, the 1-cosine gust, wind that varies with height,
scheduled turbulence and further vehicles. The bridge has not been run with PX4
from Windows.

Evidence
--------

Interface facts come from reading the PX4
v1.18.0 sources (``SimulatorMavlink.cpp``, ``PWMSim.cpp``,
``DataValidator.cpp``, ``airspeed.cpp`` and the ``init.d-posix`` scripts)
and the MAVLink common message headers.

Probe of 2026-12-24
~~~~~~~~~~~~~~~~~~~

``tools/px4_bridge/probe/px4_probe.py`` flies the ``F16Plant`` FMU with stock
PX4 v1.18.0 at 250 Hz. ``F16Autopilot`` flies until PX4 arms. Measurements are
truth plus small white noise in these two runs, and the gains are PX4's
defaults. One seed each, GCC 13 Release build:

.. list-table::
   :header-rows: 1
   :widths: 46 27 27

   * - Largest deviation, 75 s after arming to 200 s
     - Calm
     - Dryden, 1.8 m/s RMS
   * - Altitude, from 3052 m
     - 3.6 m
     - 25.8 m
   * - True airspeed, from 172.4 m/s
     - 0.2 m/s
     - 6.4 m/s
   * - Bank
     - 0.2°
     - 5.7°
   * - Highest altitude during handover
     - 3344 m
     - 3313 m

PX4 armed without force in both runs. Three findings made this possible:

* **PX4 limits each estimated velocity component to 100 m/s by default**
  (``EKF2_VEL_LIM``). The trim point has 122 m/s north and east. With the
  limit, heading drifted by up to 18° and arming was refused. The airframe
  file raises it to 400 m/s.
* **A magnetometer is needed.** Without one PX4 finds no heading before it is
  armed.
* **PX4's altitude reference starts at 0 m** when the aircraft starts in the
  air, and then rises no faster than the climb-rate parameters allow. PX4
  follows it down. The probe sets a high climb rate until just before arming,
  so that the reference has caught up, and then restores normal values. The
  launch script of the bridge does the same.

PX4 also ignores its default Hold mode here, because it still believed it had
landed when it armed. It needs an explicit target after take-off is detected.

The land detector's "at rest" state while disarmed, suspected at first, turned
out not to matter.

The same probe with a decoder FMU
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The probe takes its measurements through the ports of the measurement
contract, so another source can replace the ideal one. On 2026-12-24 Hemerion's
sensor FMUs and drivers supplied the IMU, barometer and GNSS samples. The
magnetometer and the airspeed sensor stayed ideal. Three seeds with 1.8 m/s
turbulence:

.. list-table::
   :header-rows: 1
   :widths: 46 18 18 18

   * - Largest deviation, 75 s after arming to 200 s
     - Seed 1
     - Seed 2
     - Seed 3
   * - Altitude
     - 24.3 m
     - 12.8 m
     - 16.9 m
   * - True airspeed
     - 6.1 m/s
     - 5.1 m/s
     - 6.3 m/s
   * - Bank
     - 6.1°
     - 3.3°
     - 4.7°
   * - Highest altitude during handover
     - 3265 m
     - 3306 m
     - 3300 m

PX4 armed without force every time. The script and the comparison of the two
navigation filters are in Hemerion (``examples/f16_px4``).

Related documents
-----------------

* :doc:`../px4_sitl`
* :doc:`../px4_measurement_contract`
* :doc:`../howto/add_px4_airframe`
* :doc:`../fmus`
* :doc:`../sensor_fusion`
* `PX4 simulation documentation <https://docs.px4.io/v1.18/en/simulation/>`_
