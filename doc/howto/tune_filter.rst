.. SPDX-License-Identifier: MIT

How to tune the reference filter
================================

You need a batch of Hemerion logs: one set for each case and seed, as its workflow
``step7-log-batch.yml`` uploads them. What the statistics mean is in
:ref:`sensor-fusion-tuning`.

Check the sensors first
-----------------------

Before any tuning, the measurements are checked against the truth log
directly, without the filter. A sensor's residual against truth shows its
noise level, its whiteness and its time alignment far more sharply than a
NIS does, and a fault found there is a fault in the log, not something for
:math:`Q` or :math:`R` to absorb.

Make the table at the default tuning
------------------------------------

.. code-block:: bash

   python scripts/step7_replay_batch.py --exe <EkfReplay> --root <batch> \
       --out <dir> --label default

It replays every case and seed in both error conventions and writes ``default_runs.csv`` and
``default.md``, with the mean over the seeds of the second half of each run.

Change one thing and make the table again
-----------------------------------------

Options after ``--`` go to ``EkfReplay`` unchanged:

.. code-block:: bash

   python scripts/step7_replay_batch.py --exe <EkfReplay> --root <batch> \
       --out <dir> --label baro034 -- --baro-sigma 0.34

Judge the result by these rules
-------------------------------

1. **A table before any change.** The logs are first replayed at default
   tuning. Every later figure is compared with that table, not with memory.
2. **Over seeds, never one realisation.** One run's time-averaged NEES is
   close to a single :math:`\chi^2` draw
   (:ref:`sensor-fusion-consistency`), so a change is judged on the mean
   over the twenty seeds.
3. **Every change on every case.** A setting that repairs one case is
   replayed on the other four, so it cannot cost them unseen.
4. **One command per table.** A tuning is the option list after ``--`` on
   the batch script's command line, and the table prints it.

The batch of 2026
-----------------

The data are Hemerion's co-simulation logs of cases 11, 12, 13.1, 13.3 and
13.4, twenty seeds each, with MIL-F-8785C turbulence at
:math:`W_{20} = 8` m/s. A seed fixes every random draw: sensor noise,
turn-on biases and the gust sequence. Each log set is replayed by
``EkfReplay`` in both error conventions, and
``scripts/step7_replay_batch.py`` gathers the second-half statistics over
seeds.
