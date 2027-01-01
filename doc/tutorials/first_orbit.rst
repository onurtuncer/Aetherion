.. SPDX-License-Identifier: MIT

.. _tutorial_first_orbit:

Tutorial: your first orbit
==========================

In this tutorial you fly the International Space Station for eight hours, four times.
Each time one more effect is added, and you read from the output what it changes. You need the build from :doc:`first_simulation`.

The station starts where NASA's orbital check cases start it, on 20 November 2007 at
0 h UTC.

1. Build
--------

From the repository root:

.. code-block:: bash

   cmake --build build --target IssOrbit --parallel
   cd "$(dirname "$(find build -name IssOrbit -type f | head -n 1)")"

2. A point-mass Earth
---------------------

.. code-block:: bash

   ./IssOrbit central

.. code-block:: text

    time_h    radius_km  incline_deg   node_deg           x_m           y_m           z_m
       0.0     6764.038      51.6433    99.8120    -4292653.4      955168.5     5139356.6
       1.0     6758.870      51.6433    99.8120     2410970.5     4847652.7    -4045962.0
       ...
       8.0     6756.104      51.6433    99.8120    -1024266.1    -6151091.3     2599979.1

Look at the columns ``incline_deg`` and ``node_deg``. They say how the plane of the orbit
lies in space: its tilt to the equator, and where it crosses the equator going north.
Neither moves. Around a point mass the plane of an orbit is fixed for ever.

3. The real field of the Earth
------------------------------

.. code-block:: bash

   ./IssOrbit field

.. code-block:: text

       0.0     6764.038      51.6433    99.8120    -4292653.4      955168.5     5139356.6
       ...
       8.0     6761.371      51.6714    98.0973    -1255261.2    -6089429.2     2656936.0

Now ``node_deg`` falls in every row, by 1.71 degrees in eight hours or 5.1 degrees a day.
The Earth is wider at the equator, and the pull of that bulge turns the plane of the orbit
to the west. Compare the last row with that of the first run: the station is 246 km from
where the point mass put it.

4. The Sun and the Moon
-----------------------

.. code-block:: bash

   ./IssOrbit all

.. code-block:: text

       8.0     6761.371      51.6714    98.0972    -1255255.0    -6089440.5     2656913.0

The plane is the same to the fourth digit. Subtract the positions: the Sun and the Moon
have moved the station by 26 m. In a low orbit they matter ten thousand times less than the
bulge.

5. The air
----------

There is still some air at 390 km, 300 billion times thinner than on the ground.

.. code-block:: bash

   ./IssOrbit drag

.. code-block:: text

       8.0     6761.335      51.6714    98.0972    -1254552.0    -6089894.9     2656111.6

Compare ``radius_km`` with the last run: the station is 36 m lower. Now subtract the
positions. They are 1160 m apart, and the station is *ahead* of where it was without the air.
Drag takes energy from the orbit, the orbit shrinks, and on a smaller orbit it goes round
faster. In eight hours this has become 40 times the effect of the Sun and the Moon.

What you have done
------------------

You composed four models from the same parts and saw the size of each effect. The program is
short: open ``src/Examples/IssOrbit/IssOrbit.cpp`` and find ``field()``, ``all()`` and
``drag()``, which are the only difference between the runs.

To use the parts in your own program, go to :doc:`../howto/use_gravity_field` and
:doc:`../howto/add_drag_in_orbit`. For why the numbers are what they are, read :doc:`../space_environment`.
