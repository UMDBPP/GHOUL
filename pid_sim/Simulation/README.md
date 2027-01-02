An ASD-STE100 Simplified Technical English version of this document is in [README_STE.md](README_STE.md).

I got bored. I've been thinking about solutions to autonomous venting so I finally broke down and tried to simulate what I think might be a solution.

This folder contains a C file that runs the simulation, a Python file that graphs the results, and Python scripts that sweep and plot payload, fill rate, valve size, and controller deadband. You can run the whole thing with the simple one-liner below.

```
gcc sim.c -o sim.out -lm && ./sim.out && python3 test.py
```

For repeatable runs, pass an integer seed: `./sim.out 42`. `python3 check_sim.py` runs the regression checks for the simulator, filter, and tools.

# The Control System

The control has an altitude outer loop and an ascent-rate inner loop. The altitude loop divides altitude error by `ALTITUDE_CONTROL_TIME_S` (1000 s) to get a desired ascent rate, which is zero at and above the target. The inner loop vents when the filtered ascent rate exceeds the desired rate by at least 25 mm/s and is also above a deadband. Commands are 0/1; a pulse-density accumulator spaces 0.5 s vent pulses according to the rate error, up to a 50% duty cycle at 1200 mm/s of error.

The deadband is what keeps the balloon from venting too much early on. It is 1600 mm/s well below the target, then shrinks linearly to 50 mm/s over 500 m, starting 200 m below the target. A balloon that is above the target and still climbing is therefore vented instead of being left to drift up. The same settings are used for every target altitude.

`ControlSystem_Init()` and `ControlSystem_Update()` are the key functions for the control system.

The controller still uses the original 1000x integer units (altitude in millimetres, ascent rate in millimetres per second) so the same code can be dropped into the flight software. Everything below the controller interface is now in SI units. The control loop runs at 2 Hz so the vent can be commanded in 0.5 s steps. The ascent-rate IIR coefficient is derived from a 60 s time constant (`IIR_FILTER_TAU_S`), which gives 992 at 0.5 s. The filter keeps 16 fractional bits of state: the earlier whole-number version truncated every update and settled up to 100 mm/s low at a coefficient of 990.

# The Simulation

The simulation integrates at `SIM_DT_S = 0.5` s until it reaches `SIMULATION_TIME_MAX`. It starts with the helium mass that produces `INITIAL_ASCENT_RATE`, then integrates the balloon's vertical motion. The plant is a physical model of a helium-filled latex balloon rather than a random walk on an "ascent rate" variable.

The controller updates once per simulation step. A nonzero command opens the valve for that step, so the minimum vent pulse is 0.5 s and the plant integrates the resulting mass flow over `SIM_DT_S`.

## TX 1600 configuration

The default plant is the Kaymont/Totex TX 1600:

| Spec | Value | Simulator setting |
| --- | --- | --- |
| Envelope mass | 1600 g | `BALLOON_MASS_KG 1.6` |
| Burst diameter | 31.8 ft = 9.693 m | `BALLOON_BURST_VOLUME_M3 476.7875` |
| Rated ascent rate | 350 m/min = 5.833 m/s | `INITIAL_ASCENT_RATE 5833` |
| Payload | 14 lb nominal (10–16 lb sweep) | `PAYLOAD_MASS_KG 6.35029318` |
| Neck diameter | 3.0 cm | not the same as the effective vent, see below |
| Burst altitude | 105,000–115,000 ft (manufacturer) | not enforced directly; burst is volume-based. With the valve effectively sealed, the nominal fill bursts at 28.4–28.5 km after 107–111 min (seeds 1, 2, and 42), well below the manufacturer's figure. |

The vent model uses an *effective* throat diameter, not the raw neck. With the Mooney-Rivlin envelope the superpressure at float is lower (about 240–255 Pa) than in the earlier plateau model, so the default effective throat is 32 mm with `VENT_VALVE_CD = 0.70`. That is slightly wider than the 30 mm TX 1600 neck, so treat it as a calibration value rather than a physical size. The controller is not sensitive to the difference: 28–40 mm all float near 22–23 km in the valve sweep below.

### Payload, fill, controller, and condition sweeps

`sweep_grid.py` recompiles variants of `sim.c` in a temporary directory, runs them with fixed seeds, and writes one CSV row per run. Payload, initial fill (as launch ascent rate), target altitude, maximum wind, effective vent diameter, and each controller setting are independent axes.

```
# Full payload/fill grid at the default valve (10-16 lb, 4-7 m/s, 10 seeds)
python3 sweep_grid.py --runs 10 --csv payload_fill.csv

# Valve-diameter sweep at the nominal 14 lb / 5.8 m/s point
python3 sweep_grid.py --payload-lb 14 --ascent-mps 5.8 \
    --valve-mm 16:40:2 --runs 3 --csv valve_sweep.csv

# Minimum-deadband sweep at one balloon configuration
python3 sweep_grid.py --payload-lb 14 --ascent-mps 5.8 \
    --wind-max-mps 0,0.5,1,1.5 --min-deadband 25,50,100,200,400,600 \
    --runs 10 --csv min_deadband.csv

# 2-D valve/payload map at one fill rate
python3 sweep_grid.py --payload-lb 10:16:1 --ascent-mps 5.8 \
    --valve-mm 16,20,24,28,32,36 --runs 1 --csv valve_payload.csv

# Check stable holds across targets and wind (2,400 runs)
python3 sweep_grid.py --target-km 18,20,23,25,27 --wind-max-mps 0,0.5,1,1.5 \
    --payload-lb 10,12,14,16 --ascent-mps 4.5,5.8,7 \
    --runs 10 --seed-base 1001 --csv stable_hold.csv

# Limit parallelism (default: one worker per CPU)
python3 sweep_grid.py --runs 2 --jobs 4 --csv payload_fill.csv
```

Each axis accepts `lo:hi:step` or a comma list. The target and wind axes default to the values in `sim.c`. `--deadband` sets the deadband well below the target, `--min-deadband` the value it shrinks to, and `--taper-lead-m` and `--taper-m` where and over what distance it shrinks. `--wind-max-mps` changes the maximum absolute wind target; it does not change wind hold times or the wind time constant. `--filter-tau-s` changes the ascent-rate IIR filter time constant. `--vent-rate-error-full-duty-mms` sets the rate error that produces the maximum 50% vent duty cycle; lower values increase venting. The CSV reports the actual initial helium fill, target time, 2 h and 3 h altitude, the minimum, maximum, and mean altitude over the final 30 minutes, total vent seconds, whether the balloon burst, and a `stable_hold` flag. A stable hold means the target was reached without a burst, the final-30-minute mean was within 0.5 km of target, and the altitude range in that window was no more than 1 km. The summary prints stable-hold counts by swept axis. `--no-csv-metrics` skips the window calculation and reports stable counts as `n/a`.

Cases run in parallel: each case compiles once, then executes its seeds in a subprocess, and the default worker count is `os.cpu_count()`. Rows are sorted before writing, so output is byte-identical to a sequential run regardless of completion order. The committed `payload_fill.csv` contains 10 seeds (4,030 rows) at the 23 km target and ±1.5 m/s wind, the hardest wind setting in the tuning range.

The full grid with the default 32 mm valve shows the sensitivity to fill rate (13 payloads × 31 fill rates × 10 seeds):

| Initial ascent | Target reached | Stable holds | 3 h altitude range | Total vent |
| --- | --- | --- | --- | --- |
| 4.0–4.9 m/s | 1263/1300 | 1247/1300 | 21.9–23.3 km | 145–327 s |
| 5.0–5.9 m/s | 1292/1300 | 1118/1300 | 21.5–23.2 km | 268–478 s |
| 6.0–6.9 m/s | 1297/1300 | 786/1300 | 21.3–23.2 km | 388–664 s |
| 7.0 m/s | 130/130 | 71/130 | 21.4–23.1 km | 519–680 s |

Overall, 3,982 of 4,030 runs reached 23 km, 3,222 (80%) were stable holds, and none burst. Fill rate matters more than payload: stable holds fall from 96% at 4.0–4.9 m/s to 60% at 6.0–6.9 m/s, while the 10–11.5 lb, 12–13.5 lb, and 14–16 lb groups hold 75%, 79%, and 85% of the time. Failed holds are almost all low. A fast launch arrives early, so it spends longer at float and has more time to be carried down by wind it cannot recover from.

At 14 lb and 5.8 m/s, the 0.5 s actuator responds across this valve range (seeds 1–3):

| Effective vent | Target reached | Stable holds | 3 h altitude | Total vent |
| --- | --- | --- | --- | --- |
| 16 mm | 3/3 | 0/3 | 26.3–27.2 km | 1676–1778 s |
| 18 mm | 3/3 | 0/3 | 25.0–25.3 km | 1420–1511 s |
| 20 mm | 3/3 | 0/3 | 23.3–24.0 km | 1186–1212 s |
| 22 mm | 3/3 | 3/3 | 22.4–22.7 km | 942–974 s |
| 24 mm | 3/3 | 2/3 | 22.2–22.6 km | 783–826 s |
| 26 mm | 3/3 | 2/3 | 21.8–22.5 km | 630–679 s |
| 28 mm | 3/3 | 3/3 | 22.4–22.9 km | 548–583 s |
| 30 mm | 3/3 | 3/3 | 22.7–23.0 km | 474–490 s |
| 32 mm (default) | 3/3 | 2/3 | 22.1–22.6 km | 414–430 s |
| 34 mm | 3/3 | 1/3 | 22.1–22.4 km | 372–388 s |
| 36 mm | 3/3 | 3/3 | 22.5–23.1 km | 314–328 s |
| 38 mm | 3/3 | 3/3 | 22.5–22.7 km | 282–290 s |
| 40 mm | 3/3 | 2/3 | 22.0–23.0 km | 256–266 s |

Throats of 22 mm and wider all float near 22–23 km; a smaller throat cannot remove helium fast enough and overshoots. The differences between neighbouring sizes come from only three seeds and are mostly wind noise. Over the full set of conditions below, a 30 mm throat holds about as often as the 32 mm default.

### Stable holds

A stable hold means the run reached the target, did not burst, and over the final 30 minutes of the 3 h flight had a mean altitude within 0.5 km of the target and a total range of no more than 1 km.

The controller was tuned by random search and local refinement over 18–27 km targets, 10–16 lb payloads, 4.5–7 m/s fill rates, and wind limits from 0 to ±1.5 m/s, scoring stable holds at 3, 4, and 5 h. The results below use 10 seeds (1001–1010) that were not used for tuning:

| Wind limit | Stable holds | Target reached |
| --- | ---: | ---: |
| 0 m/s | 600/600 | 600/600 |
| ±0.5 m/s | 600/600 | 600/600 |
| ±1 m/s | 573/600 | 600/600 |
| ±1.5 m/s | 436/600 | 593/600 |

| Target | Stable holds | Target reached |
| --- | ---: | ---: |
| 18 km | 401/480 | 477/480 |
| 20 km | 428/480 | 480/480 |
| 23 km | 449/480 | 480/480 |
| 25 km | 465/480 | 480/480 |
| 27 km | 466/480 | 476/480 |

In total 2,209 of 2,400 runs (92%) were stable holds, with no bursts. The previous controller (a fixed 600 or 800 mm/s deadband) managed 273 of 1,200 (23%) on seeds 1001–1005 of the same conditions. It stopped venting as soon as the climb rate fell below the deadband, even above the target, so in calm air the balloon drifted 2–4 km too high.

What these results do not cover:

- **Longer flights.** Holds decay after 3 h because venting cannot add lift back after a downdraft. At ±1.5 m/s wind, 31% of runs still met the criterion at 5 h; in calm air, 94% did.
- **30 km targets.** Only 62 of 192 runs reached 30 km and 136 burst. Treat it as outside the operating range.
- **Strong vertical wind.** At ±3 m/s, 3% of runs held.
- **Model error.** Changing drag by ±20% or halving or doubling the thermal time constants lowered the 3 h hold rate to 81–89%.

### Minimum deadband

`--min-deadband` sets how fast the balloon may still climb once it is above the target, and has the clearest effect of the controller settings. At 14 lb and 5.8 m/s, 10 seeds at each of the four wind limits:

| Minimum deadband | Stable holds | Mean 3 h altitude |
| --- | --- | --- |
| 25 mm/s | 37/40 | 22.98 km |
| 50 mm/s (default) | 39/40 | 23.01 km |
| 100 mm/s | 38/40 | 23.00 km |
| 200 mm/s | 27/40 | 23.13 km |
| 400 mm/s | 20/40 | 23.53 km |
| 600 mm/s | 14/40 | 24.02 km |

The older `sweep_payload.py` remains as a payload-only helper; `sweep_grid.py` is the general tool.

## Plotting relationships

Two plotting tools read the CSVs and save figures without needing a display:

```
# Automatic dashboard for a sweep
python3 plot_sweep.py --csv payload_fill.csv --outdir plots

# Arbitrary relationship with optional grouping and fit
python3 plot_xy.py --csv payload_fill.csv \
    --x initial_ascent_mps --y h3_km --color payload_lb --agg mean --fit
```

`plot_sweep.py` auto-detects which sweep axes vary. A sweep over several targets is plotted as altitude error, so results for different targets are not averaged together. It writes:

- `*_curves.png`: each response against each swept axis, with individual runs, mean, and min-max band,
- `*_heatmaps.png`: mean response surfaces for every pair of swept axes,
- `*_relationships.png`: scatter matrix with correlation coefficients,
- `*_correlation.png`: annotated Pearson correlation heatmap.

`plot_xy.py` plots any two columns, optionally colored or sized by a third, with `--agg mean/median` for repeated x values and `--fit` for a least-squares line and R². Numeric `--color` columns work with `--agg`: a few discrete levels (for example payload masses) are grouped and mapped through a colormap with a colorbar, and a continuous color column is averaged per x and shown as colored points.

The main `test.py` view also has a relationship figure for a single run: ascent rate vs helium mass, volume vs altitude, vent flow vs superpressure, and gas temperature vs altitude, with points colored by flight time.

## Why the old model was replaced

The old `TestSystem_Update()` applied a random negative delta to an internal ascent-rate value for every second the vent was open:

```c
inner_ascent_rate = inner_ascent_rate + delta;
```

That makes the ascent-rate change roughly linear in vent time and independent of altitude, balloon size, and how much helium is left. Real latex balloons behave differently: venting removes helium mass, the mass flow depends on the pressure difference across the valve, and the balloon's ascent rate responds non-linearly to the resulting change in lift.

## What is modeled now

**Helium mass is the state that venting changes.** The simulation tracks `m_He` in kilograms. Venting removes mass; there is no way to add lift back.

**Balloon volume** comes from the ideal gas law plus the elastic pressure of the latex envelope:

```
p_internal = p_ambient + p_super(V)
p_internal * V = m_He * R_He * T
```

`p_super(V)` comes from a thin-walled spherical incompressible Mooney-Rivlin membrane model. With stretch ratio `lambda = (V / V0)^(1/3)`, uninflated radius `R0`, and wall thickness `H0` derived from the envelope mass and natural latex density, the elastic superpressure is:

```
p_super(lambda) = 4 * (H0 / R0) *
    [ C1 * (lambda^-1 - lambda^-7) + C2 * (lambda - lambda^-5) ]
```

The envelope is treated as unstressed below its uninflated volume, where the superpressure is zero. For the default TX 1600 constants the pressure peaks early at about 550 Pa near 1.4 m³ (lambda ≈ 1.4), falls to about 243 Pa near 200 m³, and is about 255 Pa at burst (476.8 m³). This early-peak shape is standard latex behavior: the rubber tension is highest while the envelope is stretching most, not near burst, so the superpressure does not force neutral float before the balloon can reach burst volume. The volume equation is solved by fixed-point iteration every simulation step.

**The vent is a compressible orifice.** Mass flow is computed from the internal/ambient pressure ratio:

- subsonic flow when the pressure ratio is moderate,
- choked flow when the internal pressure is more than `((gamma + 1) / 2)^(gamma / (gamma - 1))` ≈ 2.05× ambient (critical pressure ratio ≈ 0.488 for helium).

This makes a given vent time remove less helium at high altitude, where the internal pressure and helium density are lower. Over the float regime the Mooney-Rivlin superpressure stays near 240–255 Pa, so for a fixed altitude and throat the mass flow is nearly constant while the valve is open; the buoyancy response is still nonlinear because the net lift is small and drag depends on velocity and radius. Below roughly 50 m³ the superpressure rises toward its early peak.

**Vertical motion** is integrated from buoyancy, weight, and quadratic drag:

```
m_eff * dv/dt = rho_air * V * g  -  m_total * g  -  0.5 * rho_air * Cd * A * v * |v|
```

`m_eff` includes an added-mass term (`0.5 * rho_air * V`) so the balloon does not respond to a lift change instantly. The balloon is treated as a sphere for cross-sectional area.

**Drag is now Reynolds-dependent.** A constant drag coefficient misses the drag crisis and substantially underestimates the drag of a real balloon near float. This simulation uses the reference curve from Gallice et al. (2011), Eq. (6):

```
Cd = 4.808e-2 (ln Re)^2 - 1.406 ln Re + 10.490
Re = rho_air * R * v / mu
```

where `R` is the radius of the volume-equivalent sphere and `mu` is the dynamic viscosity of air from Sutherland's law. The curve was fitted to ten nighttime soundings of TX1200 latex balloons and includes the roughly threefold higher drag of a real balloon compared with a smooth sphere. Because the polynomial is only fitted over the Reynolds numbers seen in those flights (about 6e4 to 9e5), the result is clamped to a physically plausible range at very low speed and near burst. Set `USE_GALLICE_DRAG` to 0 to fall back to the constant `BALLOON_DRAG_COEFF`.

**The lifting gas has its own temperature.** Gallice et al. (2011) show that adiabatic expansion and heat transfer from the ambient air are both needed to reproduce the observed ascent-rate profile. Their model solves the radial heat-diffusion equation inside the envelope; this simulation uses a lumped approximation of the same physics:

- the gas cools adiabatically as the ambient pressure falls, `T_b ~ p^((gamma-1)/gamma)`,
- the mean gas temperature then relaxes toward the ambient air temperature with the diffusion time constant from their Appendix A (about 900 s at the ground and 300 s at 30 km).

This reproduces the characteristic dip in ascent rate near the tropopause, where the ambient temperature stops falling but the balloon is still colder than its surroundings. Set `USE_THERMAL_MODEL` to 0 to hold the helium at ambient temperature.

**Wind/updrafts** are now a separate low-pass-filtered field, not a random walk added directly to the ascent rate. A new target wind is drawn uniformly from `[-WIND_MAX_MPS, +WIND_MAX_MPS]` (no clamping) every 30–300 s and the wind relaxes toward it with a 20 s time constant. All random draws use a portable SplitMix64 generator: a given seed produces the same sequence of wind targets and vent-flow jitter on macOS/BSD and glibc systems, instead of depending on the implementation-defined C library `rand()` sequence. The flight computer sees ground-relative ascent rate (balloon velocity plus wind), while drag acts on the balloon's air-relative velocity. This keeps the atmospheric disturbance physically separate from the balloon's buoyancy.

**Burst** is detected when the balloon reaches `BALLOON_BURST_VOLUME_M3` (476.8 m³). The simulation prints a message and stops instead of continuing after the envelope fails. With the Mooney-Rivlin curve the burst volume is physically reachable: with the vent effectively sealed (`VENT_VALVE_DIAMETER_M` set to 1 µm), the nominal 14 lb / 5.833 m/s fill bursts at 28.4–28.5 km after 107–111 min, and a 16 lb / 7 m/s fill at 27.0–27.2 km after 82–84 min (seeds 1, 2, and 42). In the controlled sweep the valve vents before burst, so `payload_fill.csv` has 0 bursts in 4,030 rows.

## What this changes about venting behavior

- Venting is irreversible: it removes helium, not "ascent rate".
- A fixed vent time removes a different amount of mass at different altitudes.
- The same mass loss produces a larger ascent-rate change when the balloon is close to float, because the net lift is small and the drag is low.
- The vent response has a natural time history: mass flow depends on pressure and temperature, while the vertical velocity has inertia.
- The superpressure peaks early and is nearly flat through float, so vent flow is not strongly coupled to how close the balloon is to burst.
- Random wind can still make the controller vent when the balloon is not actually gaining lift, which is part of what the simulation is meant to expose.

## Parameters to tune

All of the plant parameters are `#define`s near the top of `sim.c`.

| Define | Meaning |
| --- | --- |
| `SIM_DT_S` | Simulation/control timestep and vent pulse quantum (default 0.5 s) |
| `IIR_FILTER_TAU_S` | Real-time ascent-rate filter time constant (60 s) |
| `BALLOON_MASS_KG`, `PAYLOAD_MASS_KG` | Dry mass of the balloon and payload |
| `USE_GALLICE_DRAG` | Use the Reynolds-dependent drag curve from Gallice et al. (2011) |
| `BALLOON_DRAG_COEFF` | Fallback constant drag coefficient when `USE_GALLICE_DRAG` is 0 |
| `DRAG_CURVE_SCALE` | Multiplier on the published drag curve for other balloon types |
| `ADDED_MASS_COEFF` | Added-mass coefficient (0.5 for a sphere) |
| `USE_THERMAL_MODEL` | Enable adiabatic cooling and heat relaxation of the lifting gas |
| `THERMAL_TAU_GROUND_S`, `THERMAL_TAU_30KM_S` | Lumped thermal relaxation time at the ground and at 30 km |
| `LATEX_DENSITY_KG_M3` | Natural latex density used to derive wall thickness from envelope mass |
| `BALLOON_UNINFLATED_RADIUS_M` | Equivalent uninflated spherical radius for the membrane model |
| `LATEX_MOONEY_RIVLIN_C1_PA`, `LATEX_MOONEY_RIVLIN_C2_PA` | Effective Mooney-Rivlin membrane constants |
| `BALLOON_BURST_VOLUME_M3` | Envelope burst volume |
| `VENT_VALVE_DIAMETER_M` | Effective vent throat diameter; the main calibration knob |
| `VENT_VALVE_CD` | Valve discharge coefficient and flow losses |
| `WIND_MAX_MPS` | Maximum wind/updraft magnitude (uniform on ±this value) |
| `FLOAT_ASCENT_RATE_DEADBAND` | Deadband well below the target (1600 mm/s) |
| `FLOAT_ASCENT_RATE_MIN_DEADBAND` | Deadband at the end of the taper (50 mm/s) |
| `FLOAT_TAPER_LEAD_M`, `FLOAT_TAPER_M` | Distance below the target where the deadband starts to shrink (200 m), and the span over which it does (500 m) |
| `ALTITUDE_CONTROL_TIME_S` | Altitude error divided by this gives the desired ascent rate (1000 s) |
| `VENT_RATE_ERROR_FULL_DUTY_MMS` | Rate error that requests the maximum 50% vent duty (1200 mm/s) |
| `VENT_RATE_ERROR_MIN_MMS` | Smallest rate error that vents (25 mm/s) |

`VENT_VALVE_DIAMETER_M` is the effective throat diameter, not necessarily the physical neck. The actual flow area is reduced by `VENT_VALVE_CD`, which folds in the discharge coefficient and losses through the valve and tubing. If you have flight data, compare the measured ascent-rate change for a known vent duration at a known altitude and adjust this value first.

The default `VENT_VALVE_DIAMETER_M` is 32 mm effective. Retune it together with the controller if you change the valve hardware.

The real NS-120 vent flight data in `GHOUL Paper Docs/NS120 Graphs` is still a useful qualitative check: the balloon vents repeatedly between roughly 19 km and 25 km, and the ascent-rate change grows as it approaches float. The default plant is now a larger TX 1600 with a 14 lb payload, so do not expect a one-to-one match with the NS-120 traces.

The drag curve is published for TX1200 balloons launched at night, with a stated uncertainty of about ±0.04 in `Cd`. A TX 1600 is larger and may sit on a slightly different part of the curve, so treat `DRAG_CURVE_SCALE` as a calibration parameter. The thermal model is also a lumped approximation, so its time constants are calibration parameters rather than exact physical constants. The Mooney-Rivlin constants are effective calibration values for the simplified spherical membrane and should be tuned if envelope stress-strain data are available.

For repeatable runs, pass an integer seed: `./sim.out 42`. The simulation uses a portable SplitMix64 PRNG, so the same seed gives the same wind and vent-jitter sequence on macOS/BSD and glibc systems. The sweep script uses this to compare payloads under the same wind history.

## Controller note

The controller settings are tuned for this plant model, not for flight data. `sweep_grid.py` can sweep all of them except `VENT_RATE_ERROR_MIN_MMS`; check any change with seeds that were not used to choose it, and include calm air, because wind noise can hide a controller that vents too little.

The remaining altitude excursion is mostly wind: the controller only sees the filtered ground-relative ascent rate, so a sustained updraft or downdraft can make it vent or hold off when the balloon's air-relative motion does not warrant it. Retune the deadbands, `SIM_DT_S`, and `VENT_VALVE_DIAMETER_M` together if you change the balloon train or actuator.

Because venting is irreversible, it is usually better to start with slightly too much lift and vent down than to over-vent and end up below the target. If the simulation settles low, raise the minimum deadband or reduce `FLOAT_TAPER_LEAD_M`; if it settles high, do the opposite.

## Limitations

This is still a lumped model, not a high-fidelity balloon simulation. The main simplifications are:

- the latex pressure-volume curve is a thin-walled spherical incompressible Mooney-Rivlin membrane with effective calibration constants, not a finite-element envelope model; real balloons are non-spherical, have seams and a nozzle, are viscoelastic, and have temperature-dependent rubber properties,
- the lifting-gas temperature is a single lumped value; Gallice et al. (2011) solve the full radial diffusion equation and pin the gas temperature at the envelope surface to ambient,
- the thermal model ignores solar radiation, so it represents a nighttime ascent,
- the drag curve is the published TX1200 nighttime reference curve, not a curve measured for this envelope, and the sealed-valve burst altitude (about 28.5 km) is 3.5–6.6 km below the manufacturer's quoted 32.0–35.1 km,
- the simulated ascent is slower than real flights: with the valve sealed it slows from about 5.3 m/s near 2 km to 4.1 m/s near 20 km, while the NS-114 to NS-122 flights held roughly 5–8 m/s through 18 km,
- the flight computer's altitude measurement is perfect; GPS and pressure noise are not modelled,
- the valve is treated as an ideal orifice with an effective area; servo travel, tube pinch-off, and seal behaviour are not modelled,
- the balloon is treated as a sphere for area and drag, without the shape oscillations and near-burst surface wrinkles that raise drag further,
- air is assumed to stay outside the envelope (no air ingress or helium/air mixing).

These are reasonable for testing the vent controller, but the effective valve diameter, drag scale, thermal time constants, and Mooney-Rivlin constants should be calibrated if the simulation is used to predict a real flight.

## Output

`sim_output.csv` contains the original control/altitude/ascent-rate columns plus the plant's internal state. The committed file is generated by `./sim.out 42` with the default 32 mm valve and 14 lb payload (21,601 data rows; `Time (s)` is a float because rows are written at the 0.5 s simulation timestep):

```
Time (s),Altitude (mm),Controller Output,Ascent Rate (mm/s),
Filtered Ascent Rate (mm/s),Helium Mass (kg),Balloon Volume (m3),
Superpressure (Pa),Balloon Temp (K),Vent Mass Flow (kg/s),Wind (m/s)
```

`test.py` plots the original vent/altitude/ascent-rate view, a second figure showing helium mass, balloon volume, and gas temperature over time, and the relationship figure described above.

## References

Gallice, A., Wienhold, F. G., Hoyle, C. R., Immler, F., and Peter, T.: Modeling the ascent of sounding balloons: derivation of the vertical air motion, Atmos. Meas. Tech., 4, 2235–2253, https://doi.org/10.5194/amt-4-2235-2011, 2011.
