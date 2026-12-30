An ASD-STE100 Simplified Technical English version of this document is in [README_STE.md](README_STE.md).

I got bored. I've been thinking about solutions to autonomous venting so I finally broke down and tried to simulate what I think might be a solution.

This folder contains a C file that runs the simulation, a Python file that graphs the results, and Python scripts that sweep and plot payload, fill rate, valve size, and controller deadband. You can run the whole thing with the simple one-liner below.

```
gcc sim.c -o sim.out -lm && ./sim.out && python3 test.py
```

For repeatable runs, pass an integer seed: `./sim.out 42`.

# The Control System

The control is actually very simple. It is two P controllers, an altitude outer loop and an ascent rate inner loop. The altitude loop accepts the desired altitude as the setpoint and provides a control single to the ascent rate loop. This loop then outputs a control signal that it used to open the vent. The control signal is gated as either a 1 or a 0 so that the loop is essentially always updating the status of the vent.

`ControlSystem_Init()` and `ControlSystem_Update()` are the key functions for the control system.

The controller still uses the original 1000x integer units (altitude in millimetres, ascent rate in millimetres per second) so the same code can be dropped into the flight software. Everything below the controller interface is now in SI units. The control loop runs at 2 Hz so the vent can be commanded in 0.5 s steps. The ascent-rate IIR coefficient is derived from a 50 s time constant (`IIR_FILTER_TAU_S`), which gives 990 at 0.5 s instead of the old 980 at 1 s.

# The Simulation

The simulation integrates at `SIM_DT_S = 0.5` s until it reaches `SIMULATION_TIME_MAX`. It starts with the helium mass that produces `INITIAL_ASCENT_RATE`, then integrates the balloon's vertical motion. The plant is a physical model of a helium-filled latex balloon rather than a random walk on an "ascent rate" variable.

The controller commands the vent once per simulation step. A nonzero command opens the valve for that step, so the minimum vent pulse is 0.5 s and the plant integrates the resulting mass flow over `SIM_DT_S`.

## TX 1600 configuration

The default plant is the Kaymont/Totex TX 1600:

| Spec | Value | Simulator setting |
| --- | --- | --- |
| Envelope mass | 1600 g | `BALLOON_MASS_KG 1.6` |
| Burst diameter | 31.8 ft = 9.693 m | `BALLOON_BURST_VOLUME_M3 476.7875` |
| Rated ascent rate | 350 m/min = 5.833 m/s | `INITIAL_ASCENT_RATE 5833` |
| Payload | 14 lb nominal (10–16 lb sweep) | `PAYLOAD_MASS_KG 6.35029318` |
| Neck diameter | 3.0 cm | not the same as the effective vent, see below |
| Burst altitude | 105,000–115,000 ft (manufacturer) | not enforced directly; burst is volume-based. With the valve effectively sealed, the nominal fill bursts near 28.5 km after 112 min. |

The vent model uses an *effective* throat diameter, not the raw neck. With the Mooney-Rivlin envelope the superpressure at float is lower (about 240–255 Pa) than in the earlier plateau model, so the default effective throat is 32 mm with `VENT_VALVE_CD = 0.70`. At 14 lb and 5.8 m/s this keeps the 14 lb case near 23 km (seeds 1–3: 22.4–23.1 km at 3 h, mean 22.8 km) with the original 800 mm/s deadband. A 30 mm throat floats higher (mean 23.6 km), and at 40 mm the balloon settles near 22.3 km. The TX 1600 neck is 30 mm, but the effective diameter folds in discharge losses and the actual valve orifice; measure the valve path if it is a separate orifice and use the valve sweep below to choose a controller deadband or pulse width that works with it.

### Payload, fill, and valve sweeps

`sweep_grid.py` recompiles variants of `sim.c` in a temporary directory, runs them with fixed seeds, and writes one CSV row per run. Payload, initial fill (as launch ascent rate), effective vent diameter, and controller deadband are independent axes:

```
# Full payload/fill grid at the default valve (10-16 lb, 4-7 m/s, 10 seeds)
python3 sweep_grid.py --runs 10 --csv payload_fill.csv

# Valve-diameter sweep at the nominal 14 lb / 5.8 m/s point
python3 sweep_grid.py --payload-lb 14 --ascent-mps 5.8 \
    --valve-mm 16:40:2 --runs 3 --csv valve_sweep.csv

# Controller deadband sweep at one balloon configuration
python3 sweep_grid.py --payload-lb 14 --ascent-mps 5.8 --valve-mm 32 \
    --deadband 200:1600:200 --runs 3 --csv deadband_sweep.csv

# 2-D valve/payload map at one fill rate
python3 sweep_grid.py --payload-lb 10:16:1 --ascent-mps 5.8 \
    --valve-mm 16,20,24,28,32,36 --runs 1 --csv valve_payload.csv

# Limit parallelism (default: one worker per CPU)
python3 sweep_grid.py --runs 2 --jobs 4 --csv payload_fill.csv
```

Each axis accepts `lo:hi:step` or a comma list. The CSV reports the actual initial helium fill, target time, 2 h and 3 h altitude, the altitude range over the final 30 minutes, total vent seconds, and whether the balloon burst.

Cases run in parallel: each case compiles once, then executes its seeds in a subprocess, and the default worker count is `os.cpu_count()`. Rows are sorted before writing, so output is byte-identical to a sequential run regardless of completion order. On an 8-core machine the one-seed full grid (403 cases) drops from about 110 s to about 27 s. The committed `payload_fill.csv` contains all 10 seeds (4,030 rows); the table below uses seeds 1–2 (806 rows) to stay readable.

A two-seed full grid with the default 32 mm valve shows the controller's fill-rate sensitivity (seeds 1–2, 13 payloads × 31 fill rates):

| Initial ascent | Target reached | 3 h altitude range | Total vent |
| --- | --- | --- | --- |
| 4.0–4.9 m/s | 203/260 | 21.9–23.9 km | 170–336 s |
| 5.0–5.9 m/s | 246/260 | 21.9–24.3 km | 290–488 s |
| 6.0–6.9 m/s | 260/260 | 21.7–25.6 km | 438–732 s |
| 7.0 m/s | 26/26 | 23.0–25.4 km | 624–746 s |

At 6.0 m/s and above the controller reaches 23 km in 260/260 seed 1–2 runs, and in 1,428/1,430 runs across all 10 seeds (99.9%). Reliability falls gradually below that: over all seeds, 1,924/1,950 runs at 5.6 m/s and above and 1,680/1,690 at 5.8 m/s and above reached the target. Misses at 5.6–6.0 m/s occur across the payload range, so payload mass is still a second-order effect compared with fill rate. At 4.0–4.9 m/s only 203/260 seed 1–2 runs reached 23 km, and the balloon settles in the low 22–23 km range. No run in the full grid burst.

At 14 lb and 5.8 m/s, the 0.5 s actuator responds across this valve range (seeds 1–3):

| Effective vent | Target reached | 3 h altitude | Total vent |
| --- | --- | --- | --- |
| 16 mm | 3/3 | 28.8–29.2 km | 1452–1478 s |
| 18 mm | 3/3 | 27.6–28.0 km | 1280–1292 s |
| 20 mm | 3/3 | 26.4–26.9 km | 1088–1118 s |
| 22 mm | 3/3 | 25.7–26.5 km | 901–912 s |
| 24 mm | 3/3 | 24.5–25.5 km | 776–842 s |
| 26 mm | 3/3 | 23.9–24.8 km | 657–691 s |
| 28 mm | 3/3 | 23.6–24.0 km | 550–586 s |
| 30 mm | 3/3 | 23.3–24.0 km | 497–504 s |
| 32 mm (default) | 3/3 | 22.4–23.1 km | 444–464 s |
| 34 mm | 3/3 | 22.4–23.4 km | 393–410 s |
| 36 mm | 3/3 | 21.8–23.9 km | 342–363 s |
| 38 mm | 1/3 | 22.1–23.0 km | 308–313 s |
| 40 mm | 3/3 | 22.1–22.6 km | 288–305 s |

The 0.5 s pulse halves the impulse of each individual vent event, but a very large valve still over-vents the 14 lb balloon. With the Mooney-Rivlin envelope, smaller throats let the balloon drift much higher (16 mm reaches about 29 km) while large throats give less altitude and much less venting. The response is not perfectly monotonic between adjacent diameters because wind shifts when vent pulses occur (for example, 34 mm has a slightly higher mean 3 h altitude than 32 mm, and at 38 mm only 1/3 runs reached the target within 3 h). The controller deadband, not the valve, is the next thing to tune for those cases.

### Controller deadband

`--deadband` replaces `FLOAT_ASCENT_RATE_DEADBAND`, so the same grid can be used to see how the controller responds without editing `sim.c`. At 14 lb, 5.8 m/s, 32 mm effective vent, seeds 1–3:

| Deadband | Target reached | 3 h altitude | Total vent |
| --- | --- | --- | --- |
| 200 mm/s | 2/3 | 21.5–22.2 km | 455–477 s |
| 400 mm/s | 2/3 | 22.0–22.3 km | 461–473 s |
| 600 mm/s | 3/3 | 22.3–22.6 km | 452–464 s |
| 800 mm/s (default) | 3/3 | 22.4–23.1 km | 444–464 s |
| 1000 mm/s | 3/3 | 23.7–24.4 km | 406–441 s |
| 1200 mm/s | 3/3 | 24.6–25.1 km | 405–413 s |
| 1400 mm/s | 3/3 | 24.5–25.8 km | 382–414 s |
| 1600 mm/s | 3/3 | 25.5–26.6 km | 364–382 s |

Raising the deadband reduces venting and moves the float up, so 1000–1200 mm/s is a better starting point *for this particular 14 lb / 32 mm / 5.8 m/s case* (mean 3 h altitude 24.1 and 24.8 km, respectively). It also helps low-fill cases: at 4.0 m/s with the 32 mm valve, a small check across 10/14/16 lb payloads and seeds 1–2 found that all 6 runs per deadband reached the target at some point, and raising the deadband from 800 to 1200 mm/s lifted the mean 3 h altitude from 23.10 to 23.78 km (ranges 22.84–23.43 and 23.34–24.09 km). This is a small sample compared with the full grid, but it shows that low-fill behavior depends on the fill and wind history rather than being simply unreachable.

The checked-in default remains 800 mm/s so the original controller algorithm is unchanged; use the sweep before changing it.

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

`plot_sweep.py` auto-detects which payload/fill/valve/deadband axes vary and writes:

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

**Burst** is detected when the balloon reaches `BALLOON_BURST_VOLUME_M3` (476.8 m³). The simulation prints a message and stops instead of continuing after the envelope fails. With the Mooney-Rivlin curve the burst volume is physically reachable: with the vent effectively sealed (`VENT_VALVE_DIAMETER_M` set to 1 µm), the nominal 14 lb / 5.833 m/s fill bursts at about 28.5 km after 112 min, and a 16 lb / 7 m/s fill bursts at about 27.1 km after 84 min. In the controlled sweep the valve vents before burst, so `payload_fill.csv` has 0 bursts in 4,030 rows.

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
| `IIR_FILTER_TAU_S` | Real-time ascent-rate filter time constant (50 s) |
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
| `FLOAT_ASCENT_RATE_DEADBAND` | Controller stops venting below this filtered ascent rate |

`VENT_VALVE_DIAMETER_M` is the effective throat diameter, not necessarily the physical neck. The actual flow area is reduced by `VENT_VALVE_CD`, which folds in the discharge coefficient and losses through the valve and tubing. If you have flight data, compare the measured ascent-rate change for a known vent duration at a known altitude and adjust this value first.

The default `VENT_VALVE_DIAMETER_M` is 32 mm effective. The TX 1600 neck is 30 mm, but with the lower float superpressure of the Mooney-Rivlin envelope, 32 mm keeps the 14 lb nominal case near 23 km at the original 800 mm/s deadband (seeds 1–3: 22.4–23.1 km at 3 h). The valve sweep shows the sensitivity: 16 mm lets the balloon float near 29 km, 30 mm gives a mean of 23.6 km, and 40 mm settles near 22.3 km. Retune this together with the controller if you change the valve hardware.

The real NS-120 vent flight data in `GHOUL Paper Docs/NS120 Graphs` is still a useful qualitative check: the balloon vents repeatedly between roughly 19 km and 25 km, and the ascent-rate change grows as it approaches float. The default plant is now a larger TX 1600 with a 14 lb payload, so do not expect a one-to-one match with the NS-120 traces.

The drag curve is published for TX1200 balloons launched at night, with a stated uncertainty of about ±0.04 in `Cd`. A TX 1600 is larger and may sit on a slightly different part of the curve, so treat `DRAG_CURVE_SCALE` as a calibration parameter. The thermal model is also a lumped approximation, so its time constants are calibration parameters rather than exact physical constants. The Mooney-Rivlin constants are effective calibration values for the simplified spherical membrane and should be tuned if envelope stress-strain data are available.

For repeatable runs, pass an integer seed: `./sim.out 42`. The simulation uses a portable SplitMix64 PRNG, so the same seed gives the same wind and vent-jitter sequence on macOS/BSD and glibc systems. The sweep script uses this to compare payloads under the same wind history.

## Controller note

The physical plant has a different gain than the old linear model. The default 32 mm effective valve and `FLOAT_ASCENT_RATE_DEADBAND` of 800 mm/s keep a well-filled 14 lb TX 1600 near the target with the Gallice drag curve and thermal model active (at 5.8 m/s, seeds 1–3: 22.4–23.1 km at 3 h and 444–464 s total vent). The full grid shows that **fill rate dominates payload mass**: across all 10 seeds, 1,428/1,430 runs at 6.0 m/s and above reached 23 km (1,924/1,950 at 5.6 m/s and above), while at 4.0–4.9 m/s only 203/260 seed 1–2 runs reached the target and the balloon settles in the low 22–23 km range. Raising the deadband to 1000–1200 mm/s lifts the float and helps marginal cases; small low-fill checks at 4.0 m/s also show target capture in all 6 runs per deadband, with higher 3 h altitude at 1200 mm/s. That is the first thing to tune if low-fill flights matter.

The remaining altitude excursion is mostly wind: the controller only sees the filtered ground-relative ascent rate, so a sustained updraft or downdraft can make it vent or hold off when the balloon's air-relative motion does not warrant it. Retune the deadband, `SIM_DT_S`, and `VENT_VALVE_DIAMETER_M` together if you change the balloon train or actuator.

Because venting is irreversible, it is usually better to start with slightly too much lift and vent down than to over-vent and end up below the target. If the simulation settles low, reduce `VENT_VALVE_DIAMETER_M` or raise the deadband; if it settles high, do the opposite.

## Limitations

This is still a lumped model, not a high-fidelity balloon simulation. The main simplifications are:

- the latex pressure-volume curve is a thin-walled spherical incompressible Mooney-Rivlin membrane with effective calibration constants, not a finite-element envelope model; real balloons are non-spherical, have seams and a nozzle, are viscoelastic, and have temperature-dependent rubber properties,
- the lifting-gas temperature is a single lumped value; Gallice et al. (2011) solve the full radial diffusion equation and pin the gas temperature at the envelope surface to ambient,
- the thermal model ignores solar radiation, so it represents a nighttime ascent,
- the drag curve is the published TX1200 nighttime reference curve, not a curve measured for this envelope, and the spherical drag model does not reproduce the manufacturer's quoted burst altitude exactly,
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
