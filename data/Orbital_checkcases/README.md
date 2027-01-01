# NASA orbital check cases

Results of NASA's simulations A to D for the 26 orbital check cases of NASA/TM-2015-218675.
`tests/Validation/Orbital` compares Aetherion with them.

| File | Contents |
| --- | --- |
| `states.csv` | Each case and simulation at every full hour: position and velocity of the centre of mass in J2000, rate of the body against inertial space in body axes, attitude against J2000 as roll, pitch and yaw (3-2-1). 11 digits. |
| `atmosphere.csv` | Density and temperature of simulation B every 60 s, for the cases with the MET atmosphere. 9 digits. |

Case `11` is the one that NASA calls FULL.

## Where the data are from

NASA publishes the full histories, one sample every 60 s, as
[`Orbital_checkcases.zip`](https://nescacademy.nasa.gov/flightsim/2015). These files are **an extract of an extract**:
the project [digital-orrery](https://github.com/Zyzzbarth333/digital-orrery) (MIT licence, Isaac Johan Ziebarth)
downloaded that archive and kept the hourly states in `packages/physics/src/fixtures/nesc_orbital.json`, commit
`845408e322c8adccb078e332c91fc66053f385b5`. `extract.py` checks the digest of that file and writes the two tables.

The initial states agree with NASA's case pages. The archive itself has not been compared yet; when it is at hand, it
should replace these files.

## Known faults in NASA's data

- Case 5B of simulation A is all zeros.
- Case 6A of simulation D has no drag: it ends where case 5 ends.
- Simulation D writes a rate of zero at t = 0 in the cases where the body turns.
