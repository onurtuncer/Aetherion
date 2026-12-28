# Scripts Folder

This directory contains utility scripts for preprocessing and unit normalization of aerospace simulation data.

The primary purpose of these scripts is to convert mixed Imperial-unit simulation exports into strict SI units for use in flight-dynamics, control and  validation workflows.

---

# convert_to_si.py

## Purpose

`convert_to_si.py` converts the file:

    Atmos_01_sim_01.csv

from Imperial / mixed aerospace units to fully consistent SI units.

The converted file is saved automatically as:

    Atmos_01_sim_01_si_units.csv

The script is tailored specifically to the structure of `Atmos_01_sim_01.csv`.

---

## Units Converted

The following conversions are performed:

### Length & Position
- ft → m

### Velocity
- ft/s → m/s
- ft/min → m/s
- nmi/h (knots) → m/s

### Acceleration
- ft/s² → m/s²

### Density
- slug/ft³ → kg/m³

### Pressure
- lbf/ft² → Pa

### Forces
- lbf → N

### Moments
- ft·lbf → N·m

### Temperature
- °Rankine → K

### Angles
- deg → rad
- deg/s → rad/s

All converted columns are renamed to reflect their SI units.

---

## Requirements

See `requirements.txt` at the root folder.

Minimal dependencies:

    pandas
    numpy

Install using pip:

    pip install -r requirements.txt

Or with conda:

    conda install pandas numpy

---

## Usage

From inside the `scripts/` directory:

    python convert_to_si.py

The output file will be generated automatically:

    Atmos_01_sim_01_si_units.csv

---

## Notes

- The script assumes the input CSV file is located in the same directory.
- No automatic unit detection is performed; conversions are explicitly defined.
- Designed for reproducible aerospace simulation workflows.
- Intended for SI-consistent flight dynamics and atmospheric modeling pipelines.

---

## Future Extensions (Optional)

Possible improvements include:

- CLI argument support (input/output file specification)
- Automated dimensional validation checks
- ISA atmosphere cross-validation
- Unit tests for regression safety

---

End of file.

---

# checkpoint_tables.py

## Purpose

Prints the per-checkpoint validation tables of `doc/examples.rst` for one NASA
TM-2015-218675 scenario from a fresh Aetherion run, in the layout of the table
in the documentation and against the reference run the documentation names
(sim_01 plus the closest run for 8-10; sim 05, or sim 02 where the doc says so,
for the F-16 cases; sim 06 for 17). The plot scripts write figures and
`error_summary.csv` files but never print values at the checkpoint times, so
this is the step that lets a table be re-verified after a change without
reading numbers off a plot. It prints; it does not edit `doc/`.

## Usage

    python scripts/checkpoint_tables.py <scenario> <aetherion.csv>

    scenario: 8 9 10 11 12 13.1 13.2 13.3 13.4 15 16 17

Run `<aetherion.csv>` with the parameters `doc/examples.rst` states for that
scenario. Peak errors use the plot scripts' alignment (time rounded to 4
decimals, inner join), so the figures quoted in the doc reproduce; checkpoint
rows take the nearest sample, Scenario 17 interpolates (its rows include the
37.4 s and 131.8 s phase events).

---

# iekf_convention_mc.py

## Purpose

Monte Carlo prototype comparing the left- and right-invariant EKF on
SE2(3) x R^7 for the open error-convention decision of the sensor fusion work
(`TODO-sensor-fusion.md`, `doc/sensor_fusion.rst`). One filter with the
convention as a switch; both conventions see the same truth, sensor samples
and initial error (paired runs). NumPy only; matplotlib optional for the plot.

Model: launch-centred inertial frame, point-mass gravity with gradient, MEMS
IMU with random-walk biases, GNSS position and velocity, barometric height
with random-walk bias. Scenarios: nominal, large and huge initial heading
error, GNSS outage, far from the origin with weak yaw (float64 and float32
covariance), nominal in float32.

## Usage

    python scripts/iekf_convention_mc.py                       # all scenarios, 20 runs
    python scripts/iekf_convention_mc.py --runs 50 --scenarios large_heading outage
    python scripts/iekf_convention_mc.py --out results/iekf_mc --no-plots

Prints a table per scenario and convention (ANEES, final yaw and position
RMS, heading convergence time, failed runs) and writes
`iekf_convention_mc.png` (yaw RMS and ANEES against time) to `--out`.

---

# iekf_reset_mc.py

## Purpose

Evidence for ADR-0009. Runs the square-root filter of `iekf_sqrt_f32.py` on
the scenarios of `iekf_convention_mc.py` with and without the covariance reset
after updates, and with a second-order transition matrix, an exact one, or the
one the C++ filter uses (`--phi=step`). The truth of `iekf_convention_mc.py` jumps in attitude within single
steps, which the second-order left-invariant transition matrix cannot follow;
read any LI/RI comparison on these scenarios with that in mind.

## Usage

    python scripts/iekf_reset_mc.py 20 nominal large_heading huge_heading outage far_weak_yaw ascent
    python scripts/iekf_reset_mc.py 20 --float64 far_weak_yaw
    python scripts/iekf_reset_mc.py 20 --phi=step ascent
    python scripts/iekf_reset_mc.py 4 --equivalence far_weak_yaw

Prints failures, yaw and tilt RMS and NEES per scenario, transition matrix,
reset and convention. About 12 s of CPU per seed, scenario and variant.

---

# plot_rocket_ascent_ekf.py

## Purpose

Draws the figure of `doc/examples/rocket_ascent_ekf.rst` from the CSVs that the
`RocketAscentEkf` example writes.

## Usage

    RocketAscentEkf --seeds 100 --output ascent
    python scripts/plot_rocket_ascent_ekf.py ascent doc/_static/sensor_fusion/rocket_ascent_ekf.png

---

# step7_replay_batch.py

## Purpose

Replays a step-7 log batch (`TODO-sensor-fusion.md`, step 7) with `EkfReplay`
in both error conventions and tabulates it over seeds: per case and
convention, the second-half ANEES of the nav core, its three parts and each
bias block, NIS per measurement and the RMS errors, as mean, median and
maximum, with the number of seeds above 2. A tuning is the options after
`--`, so the command is the record of how a table was made.

## Usage

    python scripts/step7_replay_batch.py --exe <EkfReplay> --root <logs> \
        --out <dir> --label <name> [--cases 11,12,13.1,13.3,13.4] \
        [--conventions ri,li] [--jobs 6] -- [EkfReplay options]

`<logs>` holds `case<case>/seed-<n>/` directories as Hemerion's
`step7-log-batch.yml` uploads them. Writes `<label>_runs.csv` and
`<label>.md` to `<dir>` and prints the Markdown.
