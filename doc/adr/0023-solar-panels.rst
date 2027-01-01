.. SPDX-License-Identifier: MIT
.. _adr-0023:

ADR-0023: Solar panels with their own attitude
==============================================

:Status: Accepted, implemented
:Date: 2027-01-01
:Depends on: :ref:`adr-0020`, :ref:`adr-0021`, :ref:`adr-0022`

Context
-------

Drag and sunlight act on a sphere at one fixed point (:ref:`adr-0020`, :ref:`adr-0021`). On many
satellites most of the area is in the solar panels. They turn to the Sun while the body points to
the Earth, so their drag changes by a factor of 15 during a revolution, and they are far enough from
the centre of mass to turn the satellite.

What NASA does
--------------

JEOD divides a satellite into flat plates, each with an area, a centre and a normal. Light is
absorbed, reflected as from a mirror, and scattered. Drag is that of a plate in free-molecular flow. Both
are textbook models. They are written here from the theory; the code of JEOD has a licence of its own.

Decision
--------

**Policy.** ``WithSolarPanels<Base, Air>`` wraps the policy of the body, as
``WithSolarRadiation`` does. The vector field keeps its four policies.

**Turning.** A panel has one hinge. It turns so that it faces the Sun as well as the hinge allows, or stays
at a fixed angle. The normal is the direction of the Sun without its part along the hinge. There is no
angle to wrap and no branch. With the Sun on the hinge every angle is as good, and the panel takes its
angle zero.

**Light** on a plate with normal :math:`\mathbf n` and the Sun in the direction :math:`\mathbf s`, with
:math:`c = \mathbf n\cdot\mathbf s`:

.. math::

   \mathbf F = -P A \left[ (1-\rho_s)\,|c|\,\mathbf s
       + 2\left(\rho_s |c| + \tfrac{1}{3}\rho_d\right) c\,\mathbf n \right]

**Drag** is the theory of Schaaf and Chambré. With the speed :math:`\mathbf S` in units of
:math:`\sqrt{2p/\rho}`, :math:`x = \mathbf n\cdot\mathbf S` and both sides added:

.. math::

   \mathbf F = -pA \Big\{ &\mathbf n \Big[ (1+\varepsilon)\Big(\tfrac{2}{\sqrt\pi}\,x e^{-x^2}
       + (1+2x^2)\,\mathrm{erf}\,x\Big) + (1-\varepsilon)\sqrt{\pi T_w/T}\;x \Big] \\
     &+ (\mathbf S - x\mathbf n)\,(1-\varepsilon)\Big(\tfrac{2}{\sqrt\pi}\,e^{-x^2} + 2x\,\mathrm{erf}\,x\Big) \Big\}

Nothing in it is divided by the speed or the angle, so it is smooth at every attitude and there is no case
for the back of the plate. It needs the pressure of the air, which the thermosphere gives since
:ref:`adr-0022`.

**One evaluation of the air and the light** for all panels, at the body origin. Over 10 m the
density changes by 0.02 %.

Alternatives
------------

* *A drag coefficient on the projected area.* It gives a panel with its edge to the flow no drag. The
  friction there is 7 % of the drag of the same panel face on.
* *The hinge angle as a state.* Needed to study the drive or its reaction. It changes the equations of
  motion, and a panel follows the Sun at 0.06 degrees per second.
* *A box for the body, from plates.* Possible now: a plate that does not turn. The sphere stays the
  simple choice.

Limits
------

* A panel follows the Sun at once, also in the shadow. Its motion has no reaction on the body, and
  the inertia of the satellite is constant.
* Only the Earth casts a shadow. The body does not shade a panel, from the light or from the air.
* Both sides reflect alike.
* The drag holds above about 150 km, where molecules rarely meet.

Evidence
--------

* Six plates from edge on to face on, at 300 and 7600 m/s, agree to 1e-10 with the momentum of the
  molecules, integrated over their distribution
  (``tests/Environment/data/plate_in_air_reference.py``).
* A sphere made of plates has the known coefficients in light: 1 if it is black or a mirror, 13/9 if it is
  white.
* The derivative by the attitude agrees with differences, with a panel edge on to the flow too.
* A revolution at 500 km and a little more, 1000 kg with 20 m\ :sup:`2` of panels: the implicit integrator keeps one
  tape and ends 0.1 mm from the explicit one. The panels move the end by 26 m.
* Two panels take 1.1 µs, of which 0.75 µs are the thermosphere (GCC 13 ``-O2``).
