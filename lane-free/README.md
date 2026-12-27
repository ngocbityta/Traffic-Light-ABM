# First come, first served at permitted left turns: simulator, data and scripts

Code and data behind the article *First come, first served at permitted left turns: A trajectory-based rule and lane-free microsimulation of a motorcycle-dominated intersection* (Tran, Dang, Nguyen, Dao, Nguyen).

The simulator moves motorcycles, cars and heavy vehicles freely in the plane, without lanes. Who goes first at a crossing is decided by the order of arrival, with coefficients estimated from vehicle trajectories. The case study is the intersection of Le Van Luong and Hoang Dao Thuy in Hanoi, filmed on 10 December 2026.

## Contents

| Folder | Content |
|---|---|
| `simulator/` | `loi/luon.c`: the simulator (C). `mo_phong.py`: builds the scenario of a video clip and calls it. `parameters.csv`: all 195 parameters with their values, units and the way in which each was set. `du_lieu/`: signals and vehicles of the seven clips (`dau_vao_*.json`), 8,783 reference paths from hour 1 (`thu_vien.npz`), calibrated parameters (`tham_so.json`) |
| `run/` | `chay_lo.py`: runs a batch and measures every run. `batches/`: the batches behind the article. `checks/`: patches for the two numerical checks. `kiem_tra.py`: checks for contact between bodies, runs with 25 % more vehicles. `khoa_Z4.json`: calibrated parameters, variants of the experiment and hashes of the code |
| `analysis/` | `reproduce.py`: the tables of the article from the files in `results/`. The other files compute the measures from trajectories, the logit model of the order of crossing, the 31 criteria, the tables and the figures |
| `sumo/` | The baseline in SUMO 1.29: same signals, same vehicles; `parameter_sets/sumo.json` is the calibrated set, `s1.json` to `s8.json` are the eight variations |
| `results/encounters/` | The encounters behind Table 2, one row per pair of a turning vehicle and an opposing through vehicle. `pairs_met_and_never_met.csv.gz`: lead and order of vehicles that met in the simulator and of pairs that never met, in the simulator and in the video (Section 4.2) |
| `results/cycles/` | Measures of the video, the model and SUMO for every signal cycle (Section 6.6) |
| `results/` (other folders) | One JSON file per run (gzip), with flows, traversal times, encounters, braking and vehicles in the box: `calibrated/`, `experiment/`, `robustness/`, `capacity/`, `checks/`, `sumo/`, and the same measures of the video in `video/` |

Comments in the code and most names inside the files are in Vietnamese; the table above and the one below name the entry points.

## Reproduce the tables

Python 3 with numpy, pandas and scipy.

```bash
python analysis/reproduce.py            # all of it, about a minute
python analysis/reproduce.py rule       # Table 2 from the encounters
python analysis/reproduce.py check      # Table 4 from the stored runs
python analysis/reproduce.py strict     # Table 5 and Section 7.2
python analysis/reproduce.py series     # Sections 7.3, 7.4 and 7.6
python analysis/reproduce.py variants   # Table S7: criteria met by the variants
python analysis/reproduce.py cycles     # Section 6.6, cycle by cycle
python analysis/reproduce.py never_met  # Section 4.2, pairs that never met
```

## Run the simulator

This needs a C compiler as well (gcc or clang).

```bash
gcc -O3 -march=native -ffast-math -shared -fPIC -o luon.so simulator/loi/luon.c -lm
python run/chay_lo.py run/batches/example.json      # one clip, about 20 s
```

`example.json` runs the calibrated model on the last clip with seed 101 and writes to `results_new/`. The file to compare with is in `results/example/`; on another processor, small differences from rounding are possible. The other batches produce all runs of the article:

| Batch | Runs |
|---|---|
| `calibrated.json` | calibrated model, two hours, seeds 101 to 104 |
| `experiment.json` | variants of Section 7.2 and 7.5 (`strict`, `noweave`, `nogroup`, `nokeep`, `noclear`, `nowave`) and the series on the lead (`um05`, `u00`, `u15`, `u25`); `u00`, without the constant, also runs hour 2 |
| `capacity.json` | 1.5, 2 and 2.5 times as many left turners from Le Van Luong, order of arrival (`full`) and strict priority (`strict`) |
| `robustness.json` | random parameter sets, order of arrival and strict priority |
| `check_reverse.json`, `check_halfstep.json` | vehicles moved in the reverse order; steps of 0.05 s |

Paths in the batches are relative to this folder. Within a clip and seed, all variants receive the same vehicles, signals and random numbers. The two checks need their own library:

```bash
patch -o luon_reverse.c simulator/loi/luon.c run/checks/reverse_order.patch
gcc -O3 -march=native -ffast-math -shared -fPIC -o luon_reverse.so luon_reverse.c -lm
patch -o luon_halfstep.c simulator/loi/luon.c run/checks/half_step.patch
gcc -O3 -march=native -ffast-math -shared -fPIC -o luon_halfstep.so luon_halfstep.c -lm
```

In `robustness/` (strict priority only) and `capacity/`, the encounters were not stored, to save time. A file whose name ends in `.ket.json.gz` belongs to a run that locked.

## Encounters

| Column | Meaning |
|---|---|
| `t_turning_s`, `t_through_s` | time at which each vehicle passes the crossing point, seconds after the start of the clip |
| `dist_*`, `speed_*` | distance to the crossing point and speed 3.5 s before the first of the two passes it (empty: not in the picture yet) |
| `eta_*`, `lead_s` | time still needed if there were nobody else, and the difference of the two |
| `group_*` | 1 if another vehicle of the same stream is about to pass right ahead |
| `turning_first` | 1 if the turning vehicle went first |

## Units and names

Metres, seconds, m/s. Arms: NE and SW (Le Van Luong), NW and SE (Hoang Dao Thuy). Classes: `MC` motorcycle, `CAR`, `HV` heavy vehicle. Movements: `L`, `T`, `R`, `U`. Clips are named after their clock times, such as `12h30_12h50`; hour 1 consists of the first three, hour 2 of the other four.

## Not included

The video is not shared, to protect the privacy of road users. The trajectories are not included either; the scripts in `analysis/` that start from trajectories need them.

## License and citation

To be added by the authors before publication: a license (for example MIT for the code and CC BY 4.0 for the data) and the DOI of this repository.
