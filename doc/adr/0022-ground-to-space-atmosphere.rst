.. SPDX-License-Identifier: MIT
.. _adr-0022:

ADR-0022: One atmosphere from the ground to space
=================================================

:Status: Accepted, implemented
:Date: 2027-01-01
:Depends on: :ref:`adr-0002`, :ref:`adr-0018`, :ref:`adr-0020`

Context
-------

Launch and reentry pass from the US Standard Atmosphere 1976 to the thermosphere. ``US1976Atmosphere``
ends at 84.852 km and goes on with an exponential of constant temperature: its density is 12 % too
low at 110 km, 38 % at 120 km and almost zero at 200 km. ``MarshallThermosphere`` starts at 90 km
and throws below. A run had to stop and change its atmosphere.

What NASA does
--------------

* **Earth-GRAM** is NASA's atmosphere for launch and reentry. It has a middle atmosphere up to 120 km
  and the Marshall Engineering Thermosphere from 90 km. From 90 to 120 km it mixes the two
  (NASA/TM-20230014404, section 2.11.4):

  .. math::

     C = f A + (1 - f) B, \qquad f = \cos^2\!\left(\frac{\pi}{2}\,\frac{z - 90}{30}\right)

  A is the lower model and B the upper. The squared cosine is used because its slope is zero at both ends.
  Pressure, density and temperature are mixed (NASA/TM-1999-209630).
* **The NESC check cases** use the US Standard Atmosphere 1976 for flight in the air, to 1000 km, and
  the Marshall model for orbits. They do not join them.

Decision
--------

``Environment::GroundToSpaceAtmosphere`` is the join of Earth-GRAM: the same thermosphere, the
same range, the same formula, the same three quantities.

**The lower model is the US Standard Atmosphere 1976**, not the climate data of Earth-GRAM. It is the one of
the check cases, needs no data files and has a formula everywhere. What is lost is the month and the place
below 90 km.

**The standard is complete up to 120 km.** Above 86 km it is defined by differential equations for
five gases. ``tests/Environment/data/us1976_upper.py`` integrates them; the code has 13 nodes of the
result, cubic between them with equal slopes. Against the printed tables the density and pressure are
good to 3e-4.

**No branches.** Every layer adds its part of the logarithm of the pressure for an altitude that is
clamped to the layer. A tape recorded in orbit is right on the ground.

**Quantities are mixed as they are.** The reports say that logarithms are mixed for the concentrations
of the gases and do not say so for the three quantities. The two models differ by 7 % at
most, so it makes less than 0.1 %.

**Speed of sound** is :math:`\sqrt{1.4\,p/\rho}` at every altitude. It keeps the Mach number defined in
aerodynamic tables. In orbit it has no meaning.

**US1976Atmosphere stays as it is.** The pressure altitude of the navigation filter is its exact inverse,
and the golden vectors of the firmware contain it.

Alternatives
------------

* *Change at one altitude.* At 90 km the density jumps by 1.4 % and its slope too. An
  integrator of order 8 sees it, and the gradient is wrong there.
* *The standard atmosphere up to 1000 km.* One model, and it is for a single solar activity.
* *NRLMSIS.* One model from the ground up, and another one than that of the check cases
  (:ref:`adr-0020`).

Consequences
------------

* The standard itself has kinks in the temperature at the feet of its layers (11, 20, 32, 47, 51,
  71 and 86 km geopotential or geometric). Value and gradient are right on both sides; a second derivative
  jumps there.
* A mixture of two atmospheres in equilibrium is not in equilibrium itself. On the equator the
  pressure and the weight of the air differ by up to 2 % between 90 and 120 km, and by less than
  0.03 % above.
* ``MarshallThermosphere`` gives the pressure too, from the number of its particles.
* ``ThermosphereDragPolicy`` and the new ``GroundToSpaceDragPolicy`` are the same template.
* Winds are not in this model. Days that are not standard are, in the lower one: ``AtmosphereOffsets``
  as for ``US1976Atmosphere``, fading out with it from 90 to 120 km.
* The two-stage rocket flies in it, in the example and in the FMU (:doc:`../examples/two_stage_rocket`). Its end
  moves by 85 m. The published filter study keeps its old air.
* On a tape the thermosphere doubles the time of an implicit step of the rocket. An explicit
  integrator has no tape and does not notice.

Evidence
--------

* Up to 84.5 km equal to ``US1976Atmosphere`` to 1e-5; above, the tables of the standard to 2e-4.
* From 120 km equal to ``MarshallThermosphere`` bit for bit.
* One tape, recorded at 300 km, gives value and gradient of density, pressure, temperature and
  speed of sound at 23 altitudes from 50 m to 600 km, both ends of the join included.
* A capsule from 250 km to the ground: the implicit integrator keeps one tape all the way and ends
  within 0.1 m of the explicit one, falling at the terminal speed of the air there.
* One evaluation takes 0.18 µs below 90 km and 0.75 µs above.
