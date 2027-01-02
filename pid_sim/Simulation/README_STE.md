# Balloon Vent Controller Simulation

This document is the ASD-STE100 Simplified Technical English version. A full prose version with more detail is in [README.md](README.md).

## Purpose

This folder contains:

- a C simulation program, `sim.c`
- a Python plotting program, `test.py`
- Python tools that sweep the simulation inputs
- Python tools that plot the sweep results

The simulation models a helium-filled latex balloon. It tests an automatic vent controller.

## Run the simulation

1. Compile the program.

   ```
   gcc sim.c -o sim.out -lm
   ```

2. Run the program.

   ```
   ./sim.out
   ```

3. Plot the results.

   ```
   python3 test.py
   ```

To repeat a run, add an integer seed:

```
./sim.out 42
```

To run the regression checks:

```
python3 check_sim.py
```

## Control system

The control system has two P controllers:

- an altitude outer loop
- an ascent rate inner loop

The altitude loop receives the target altitude. It gives a setpoint to the ascent-rate loop. The ascent-rate loop gives a vent command. The command is 1 (valve open) or 0 (valve closed).
The controller uses pulse density to space the 0.5 s vent pulses.
The maximum duty cycle is 50%.
The controller opens the valve when two conditions are true:

- The filtered ascent rate is at least 25 mm/s more than the desired ascent rate.
- The filtered ascent rate is more than the deadband.

The deadband is 1600 mm/s when the balloon is far below the target.
It starts to decrease 200 m below the target.
It decreases to 50 mm/s across 500 m.
Thus, the controller vents a balloon that is above the target and continues to climb.
The same settings apply to all target altitudes.

`ControlSystem_Init()` and `ControlSystem_Update()` are the control interface.

The controller keeps the original 1000x integer interface. Altitude is in millimetres. Ascent rate is in millimetres per second. All plant values below the interface use SI units.

The control loop runs at 2 Hz. Thus, the minimum vent pulse is 0.5 s.

The ascent-rate filter uses a 60 s time constant (`IIR_FILTER_TAU_S`). At 0.5 s, the IIR coefficient is 992. The filter state has 16 fractional bits. The earlier filter used whole numbers. Its output was up to 100 mm/s too low at a coefficient of 990.

## Simulation model

The simulation uses a 0.5 s timestep (`SIM_DT_S`). It stops at `SIMULATION_TIME_MAX`. It starts with the helium mass that gives `INITIAL_ASCENT_RATE`.

The plant is a physical model of a helium-filled latex balloon. It is not a random walk on an ascent-rate value.

The controller sends one vent command for each timestep. A nonzero command opens the valve for one timestep. The plant integrates the mass flow over `SIM_DT_S`.

### TX 1600 configuration

The default plant is the Kaymont/Totex TX 1600.

| Specification | Value | Simulator setting |
| --- | --- | --- |
| Envelope mass | 1600 g | `BALLOON_MASS_KG 1.6` |
| Burst diameter | 31.8 ft = 9.693 m | `BALLOON_BURST_VOLUME_M3 476.7875` |
| Rated ascent rate | 350 m/min = 5.833 m/s | `INITIAL_ASCENT_RATE 5833` |
| Payload | 14 lb nominal (10–16 lb sweep) | `PAYLOAD_MASS_KG 6.35029318` |
| Neck diameter | 3.0 cm | Not the effective vent diameter. See the note that follows. |
| Burst altitude | 105,000–115,000 ft (manufacturer) | Not enforced directly. Burst uses the volume. With the valve effectively sealed, the nominal fill bursts at 28.4–28.5 km after 107–111 min (seeds 1, 2, and 42). |

The vent model uses an effective throat diameter. The effective diameter is not the physical neck diameter. With the Mooney-Rivlin envelope, the superpressure at float is lower (approximately 240–255 Pa) than in the earlier plateau model. Thus, the default effective throat is 32 mm with `VENT_VALVE_CD = 0.70`. This is slightly more than the 30 mm TX 1600 neck. Thus, this value is a calibration value, not a physical size. The controller is not sensitive to this difference. In Table 2, all diameters from 28 mm to 40 mm float near 22–23 km.

The TX 1600 neck is 30 mm. The effective diameter includes the discharge losses and the actual valve orifice. If the valve is a separate orifice, measure the bore. Use the valve sweep that follows to select a deadband or pulse width that agrees with the valve.

### Payload, fill, controller, and condition sweeps

`sweep_grid.py` compiles a modified copy of `sim.c` in a temporary directory. It runs each case with fixed seeds. It writes one CSV row for each run.

You can change these axes independently:

- payload mass
- initial fill (launch ascent rate)
- target altitude
- maximum wind target
- effective vent diameter
- controller deadband and minimum deadband
- deadband taper start and span
- altitude-control time
- ascent-rate filter time
- pulse-density scale

```
# Full payload/fill grid at the default valve (10-16 lb, 4-7 m/s, 10 seeds)
python3 sweep_grid.py --runs 10 --csv payload_fill.csv

# Valve diameter sweep at the nominal 14 lb / 5.8 m/s point
python3 sweep_grid.py --payload-lb 14 --ascent-mps 5.8 \
    --valve-mm 16:40:2 --runs 3 --csv valve_sweep.csv

# Minimum-deadband sweep at one balloon configuration
python3 sweep_grid.py --payload-lb 14 --ascent-mps 5.8 \
    --wind-max-mps 0,0.5,1,1.5 --min-deadband 25,50,100,200,400,600 \
    --runs 10 --csv min_deadband.csv

# Two-axis valve/payload map at one fill rate
python3 sweep_grid.py --payload-lb 10:16:1 --ascent-mps 5.8 \
    --valve-mm 16,20,24,28,32,36 --runs 1 --csv valve_payload.csv

# Check stable holds across targets and wind (2,400 runs)
python3 sweep_grid.py --target-km 18,20,23,25,27 --wind-max-mps 0,0.5,1,1.5 \
    --payload-lb 10,12,14,16 --ascent-mps 4.5,5.8,7 \
    --runs 10 --seed-base 1001 --csv stable_hold.csv

# Limit the number of workers (default: one worker for each CPU)
python3 sweep_grid.py --runs 2 --jobs 4 --csv payload_fill.csv
```

Each axis accepts `lo:hi:step` or a comma list.
The target and wind axes use the values in `sim.c` by default.
`--wind-max-mps` changes the maximum absolute wind target.
It does not change wind hold times or the wind time constant.
The altitude-control time sets how altitude error changes the desired ascent rate.
The default is 1000 s.
`--filter-tau-s` changes the ascent-rate filter time.
`--vent-rate-error-full-duty-mms` sets the rate error for maximum vent duty.
Lower values increase venting.
`--deadband` sets the deadband far below the target.
`--min-deadband` sets the value at the end of the taper.
`--taper-lead-m` and `--taper-m` set the start and the span of the taper.

The CSV contains:

- the actual initial helium fill
- the time to target
- the altitude at 2 h and 3 h
- the minimum, maximum, and mean altitude for the last 30 minutes
- the total vent time
- the burst status
- a `stable_hold` value

A stable hold means the run reached the target and did not burst.
The mean altitude in the last 30 minutes must be within 0.5 km of the target.
The altitude range in that period must be no more than 1 km.
The summary prints stable-hold counts for each swept value.
`--no-csv-metrics` skips the calculation and reports `n/a`.

Cases run in parallel. The script compiles each case one time. Then it runs the seeds in a subprocess. The default number of workers is `os.cpu_count()`. Use `--jobs N` to set the number of workers.

The script sorts the rows before it writes the CSV. Thus, the output is the same as a sequential run.

The committed `payload_fill.csv` contains 10 seeds (4,030 rows). The target is 23 km and the wind limit is ±1.5 m/s. This is the most difficult wind in the tuning range.

Table 1 gives the controller response to fill rate. The data uses the default 32 mm valve, 13 payloads, 31 fill rates, and 10 seeds.

| Initial ascent | Target reached | Stable holds | 3 h altitude range | Total vent time |
| --- | --- | --- | --- | --- |
| 4.0–4.9 m/s | 1263/1300 | 1247/1300 | 21.9–23.3 km | 145–327 s |
| 5.0–5.9 m/s | 1292/1300 | 1118/1300 | 21.5–23.2 km | 268–478 s |
| 6.0–6.9 m/s | 1297/1300 | 786/1300 | 21.3–23.2 km | 388–664 s |
| 7.0 m/s | 130/130 | 71/130 | 21.4–23.1 km | 519–680 s |

In total, 3,982 of 4,030 runs reached 23 km. 3,222 runs (80%) were stable holds. No run burst.
The fill rate has a larger effect than the payload mass.
At 4.0–4.9 m/s, 96% of the runs were stable holds. At 6.0–6.9 m/s, 60% were stable holds.
A fast balloon arrives early. Thus, it stays at float for a longer time, and the wind has more time to move it down.

Table 2 gives the valve range. The data uses 14 lb, 5.8 m/s, and seeds 1–3.

| Effective vent | Target reached | Stable holds | 3 h altitude | Total vent time |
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

Diameters of 22 mm and more float near 22–23 km.
A smaller throat does not remove helium quickly enough, and the balloon goes too high.
The table uses only three seeds. Small differences between adjacent diameters are mostly wind noise.

### Stable holds

The tuning used targets from 18 to 27 km, payloads from 10 to 16 lb, fill rates from 4.5 to 7 m/s, and wind limits from 0 to ±1.5 m/s.
It counted stable holds at 3, 4, and 5 h.
Tables 3 and 4 use 10 different seeds (1001–1010). The tuning did not use these seeds.

Table 3 gives the results for each wind limit.

| Wind limit | Stable holds | Target reached |
| --- | ---: | ---: |
| 0 m/s | 600/600 | 600/600 |
| ±0.5 m/s | 600/600 | 600/600 |
| ±1 m/s | 573/600 | 600/600 |
| ±1.5 m/s | 436/600 | 593/600 |

Table 4 gives the results for each target.

| Target | Stable holds | Target reached |
| --- | ---: | ---: |
| 18 km | 401/480 | 477/480 |
| 20 km | 428/480 | 480/480 |
| 23 km | 449/480 | 480/480 |
| 25 km | 465/480 | 480/480 |
| 27 km | 466/480 | 476/480 |

In total, 2,209 of 2,400 runs (92%) were stable holds. No run burst.
The previous controller had 273 stable holds in 1,200 runs (23%) with seeds 1001–1005.
It stopped venting when the climb rate was less than a fixed deadband, even above the target.
Thus, in calm air, the balloon went 2–4 km too high.

These results have limits:

- Stable holds decrease after 3 h. The controller cannot add lift after a downdraft. At ±1.5 m/s wind, 31% of the runs were stable at 5 h. In calm air, 94% were stable.
- At a 30 km target, 62 of 192 runs reached the target and 136 burst. Do not use this target.
- At ±3 m/s wind, 3% of the runs were stable.
- A drag change of ±20%, or thermal time constants of one half or two times the default, decreased the 3 h result to 81–89%.

### Minimum deadband

`--min-deadband` sets the permitted climb rate above the target.
Table 5 uses 14 lb, 5.8 m/s, four wind limits, and 10 seeds for each limit.

| Minimum deadband | Stable holds | Mean 3 h altitude |
| --- | --- | --- |
| 25 mm/s | 37/40 | 22.98 km |
| 50 mm/s (default) | 39/40 | 23.01 km |
| 100 mm/s | 38/40 | 23.00 km |
| 200 mm/s | 27/40 | 23.13 km |
| 400 mm/s | 20/40 | 23.53 km |
| 600 mm/s | 14/40 | 24.02 km |

`sweep_payload.py` is an older helper for payload sweeps only. Use `sweep_grid.py` for general sweeps.

## Plot relationships

The plotting tools read the CSV files. They save figures. They do not need a display.

```
# Automatic dashboard for a sweep
python3 plot_sweep.py --csv payload_fill.csv --outdir plots

# Arbitrary relationship with optional grouping and fit
python3 plot_xy.py --csv payload_fill.csv \
    --x initial_ascent_mps --y h3_km --color payload_lb --agg mean --fit
```

`plot_sweep.py` finds the axes that change. If the sweep has more than one target, the plots show altitude error. It writes these files:

- `*_curves.png`: each response against each swept axis. The plot shows the runs, the mean, and the minimum and maximum band.
- `*_heatmaps.png`: the mean response surfaces for each pair of swept axes.
- `*_relationships.png`: a scatter matrix with correlation coefficients.
- `*_correlation.png`: an annotated Pearson correlation heatmap.

`plot_xy.py` plots two columns. You can add a third column for color or marker size. Use `--agg mean` or `--agg median` for repeated x values. Use `--fit` for a least-squares line and R². Numeric `--color` columns work with `--agg`. A few discrete levels (for example payload masses) become groups with a colormap and a colorbar. A continuous color column is averaged for each x and shown as colored points.

`test.py` also writes a relationship figure for one run. The figure shows:

- ascent rate against helium mass
- balloon volume against altitude
- vent flow against superpressure
- gas temperature against altitude

The points use color for the flight time.

## Why the old model was replaced

The old `TestSystem_Update()` added a random negative delta to an internal ascent-rate value. It did this for each second that the valve was open.

```c
inner_ascent_rate = inner_ascent_rate + delta;
```

This gives an ascent-rate change that is almost linear in vent time. The change does not agree with altitude, balloon size, or remaining helium.

Real latex balloons are different. Venting removes helium mass. The mass flow depends on the pressure difference across the valve. The ascent rate then changes in a nonlinear way.

## Current model

**Helium mass is the state that venting changes.** The simulation tracks `m_He` in kilograms. Venting removes mass. You cannot add lift again.

**Balloon volume** comes from the ideal gas law and the elastic pressure of the latex envelope.

```
p_internal = p_ambient + p_super(V)
p_internal * V = m_He * R_He * T
```

`p_super(V)` comes from a thin-wall spherical incompressible Mooney-Rivlin membrane model. The stretch ratio is `lambda = (V / V0)^(1/3)`. The initial radius is `R0`. The initial wall thickness `H0` comes from the envelope mass and the natural latex density. The elastic superpressure is:

```
p_super(lambda) = 4 * (H0 / R0) *
    [ C1 * (lambda^-1 - lambda^-7) + C2 * (lambda - lambda^-5) ]
```

The simulation treats the envelope as unstressed below its uninflated volume. The superpressure is zero there. For the default TX 1600 constants, the pressure has an early peak of approximately 550 Pa near 1.4 m³ (lambda approximately 1.4). It decreases to approximately 243 Pa near 200 m³. It is approximately 255 Pa at burst (476.8 m³). This is the standard latex shape. The rubber tension is highest when the envelope stretches most. The tension is not highest near burst. Thus, the superpressure does not force neutral float before the balloon can reach burst volume. The simulation solves the volume equation by fixed-point iteration at each timestep.

**The vent is a compressible orifice.** The simulation calculates the mass flow from the internal and ambient pressure ratio.

- The flow is subsonic if the pressure ratio is moderate.
- The flow is choked if the internal pressure is more than `((gamma + 1) / 2)^(gamma / (gamma - 1))`, approximately 2.05 times ambient (critical pressure ratio approximately 0.488 for helium).

Thus, a fixed vent time removes less helium at high altitude. The internal pressure and helium density are lower at high altitude. In the float regime, the Mooney-Rivlin superpressure stays near 240–255 Pa. Thus, for a fixed altitude and throat, the mass flow is almost constant while the valve is open. The buoyancy response is still nonlinear because the net lift is small and drag depends on velocity and radius. Below approximately 50 m³, the superpressure increases toward its early peak.

**Vertical motion** is integrated from buoyancy, weight, and quadratic drag.

```
m_eff * dv/dt = rho_air * V * g  -  m_total * g  -  0.5 * rho_air * Cd * A * v * |v|
```

`m_eff` includes an added-mass term (`0.5 * rho_air * V`). Thus, the balloon does not respond immediately to a lift change. The simulation uses a sphere for the cross-sectional area.

**Drag depends on the Reynolds number.** A constant drag coefficient misses the drag crisis. It also estimates too little drag near the float altitude. The simulation uses the curve from Gallice et al. (2011), Eq. (6).

```
Cd = 4.808e-2 (ln Re)^2 - 1.406 ln Re + 10.490
Re = rho_air * R * v / mu
```

`R` is the radius of the volume-equivalent sphere. `mu` is the dynamic viscosity of air from Sutherland's law. The curve was fitted to ten nighttime soundings of TX1200 latex balloons. It includes the approximately three times higher drag of a real balloon compared with a smooth sphere.

The polynomial is fitted only for the Reynolds numbers in those flights (approximately 6e4 to 9e5). The simulation limits the result to a physical range at very low speed and near burst. Set `USE_GALLICE_DRAG` to 0 to use `BALLOON_DRAG_COEFF`.

**The lifting gas has its own temperature.** Gallice et al. (2011) show that adiabatic expansion and heat transfer from the ambient air are necessary to reproduce the measured ascent-rate profile. Their model solves the radial heat-diffusion equation. This simulation uses a lumped approximation of the same physics.

- The gas cools adiabatically when the ambient pressure decreases: `T_b ~ p^((gamma-1)/gamma)`.
- The mean gas temperature then moves toward the ambient air temperature. The diffusion time constant is from their Appendix A: approximately 900 s at the ground and 300 s at 30 km.

This reproduces the typical decrease in ascent rate near the tropopause. At that altitude, the ambient temperature stops decreasing, but the balloon is still colder than the air. Set `USE_THERMAL_MODEL` to 0 to keep the helium at ambient temperature.

**Wind and updrafts** are a separate low-pass-filtered field. They are not a random walk added to the ascent rate. The simulation selects a new target wind each 30–300 s. The target is uniform from `-WIND_MAX_MPS` to `+WIND_MAX_MPS`. The simulation does not clamp it. The wind moves toward the target with a 20 s time constant. All random draws use a portable SplitMix64 generator. Thus, one seed gives the same wind targets and vent-flow jitter on macOS/BSD and glibc systems. The result does not depend on the C library `rand()` sequence. The flight computer sees the ground-relative ascent rate. This value is the balloon velocity plus the wind. Drag acts on the air-relative velocity. Thus, the atmospheric disturbance stays separate from the balloon buoyancy.

**Burst** occurs when the balloon reaches `BALLOON_BURST_VOLUME_M3` (476.8 m³). The simulation prints a message and stops. With the Mooney-Rivlin curve, the burst volume is physically reachable. If the vent is effectively sealed (`VENT_VALVE_DIAMETER_M` set to 1 µm), the nominal 14 lb / 5.833 m/s fill bursts at 28.4–28.5 km after 107–111 min. A 16 lb / 7 m/s fill bursts at 27.0–27.2 km after 82–84 min. These values are for seeds 1, 2, and 42. In the controlled sweep, the valve vents before burst. Thus, `payload_fill.csv` has 0 bursts in 4,030 rows.

## Venting behavior

- Venting is irreversible. It removes helium. It does not remove "ascent rate".
- A fixed vent time removes a different helium mass at different altitudes.
- The same mass loss gives a larger ascent-rate change near the float altitude. The net lift is small, and the drag is low.
- The vent response has a time history. The mass flow depends on pressure and temperature. The vertical velocity has inertia.
- The superpressure has an early peak and is almost flat through float. Thus, the vent flow does not change much with proximity to burst.
- Wind can make the controller open the valve when the balloon does not gain lift. The simulation shows this condition.

## Parameters to tune

All plant parameters are `#define` values near the top of `sim.c`.

| Define | Meaning |
| --- | --- |
| `SIM_DT_S` | Simulation and control timestep, and vent pulse quantum (default 0.5 s) |
| `IIR_FILTER_TAU_S` | Ascent-rate filter time constant in real time (60 s) |
| `BALLOON_MASS_KG`, `PAYLOAD_MASS_KG` | Dry mass of the balloon and payload |
| `USE_GALLICE_DRAG` | Use the Reynolds-dependent drag curve from Gallice et al. (2011) |
| `BALLOON_DRAG_COEFF` | Constant drag coefficient when `USE_GALLICE_DRAG` is 0 |
| `DRAG_CURVE_SCALE` | Multiplier on the published drag curve for other balloon types |
| `ADDED_MASS_COEFF` | Added-mass coefficient (0.5 for a sphere) |
| `USE_THERMAL_MODEL` | Enable adiabatic cooling and heat relaxation of the lifting gas |
| `THERMAL_TAU_GROUND_S`, `THERMAL_TAU_30KM_S` | Lumped thermal relaxation time at the ground and at 30 km |
| `LATEX_DENSITY_KG_M3` | Natural latex density for the wall thickness calculation |
| `BALLOON_UNINFLATED_RADIUS_M` | Equivalent uninflated spherical radius |
| `LATEX_MOONEY_RIVLIN_C1_PA`, `LATEX_MOONEY_RIVLIN_C2_PA` | Effective Mooney-Rivlin membrane constants |
| `BALLOON_BURST_VOLUME_M3` | Envelope burst volume |
| `VENT_VALVE_DIAMETER_M` | Effective vent throat diameter, the main calibration value |
| `VENT_VALVE_CD` | Valve discharge coefficient and flow losses |
| `WIND_MAX_MPS` | Maximum wind or updraft magnitude (uniform on ±this value) |
| `FLOAT_ASCENT_RATE_DEADBAND` | Deadband far below the target (1600 mm/s) |
| `FLOAT_ASCENT_RATE_MIN_DEADBAND` | Deadband at the end of the taper (50 mm/s) |
| `FLOAT_TAPER_LEAD_M`, `FLOAT_TAPER_M` | Start of the taper below the target (200 m), and span of the taper (500 m) |
| `ALTITUDE_CONTROL_TIME_S` | Altitude error divided by this value gives the desired ascent rate (1000 s) |
| `VENT_RATE_ERROR_FULL_DUTY_MMS` | Rate error for maximum 50% vent duty (1200 mm/s) |
| `VENT_RATE_ERROR_MIN_MMS` | Minimum rate error that opens the valve (25 mm/s) |

`VENT_VALVE_DIAMETER_M` is the effective throat diameter. It is not always the physical neck diameter. `VENT_VALVE_CD` decreases the flow area. This value includes the discharge coefficient and the losses in the valve and tubing.

If you have flight data, compare the measured ascent-rate change for a known vent duration and altitude. Adjust `VENT_VALVE_DIAMETER_M` first.

The default `VENT_VALVE_DIAMETER_M` is 32 mm effective. If you change the valve hardware, tune this value and the controller together.

The NS-120 vent flight data in `GHOUL Paper Docs/NS120 Graphs` is a qualitative check. The balloon vents many times between approximately 19 km and 25 km. The ascent-rate change increases near the float altitude. The default plant is a larger TX 1600 with a 14 lb payload. Do not expect a one-to-one match with the NS-120 data.

The drag curve is for TX1200 balloons launched at night. The stated uncertainty is approximately ±0.04 in `Cd`. A TX 1600 is larger. It can be on a different part of the curve. Thus, `DRAG_CURVE_SCALE` is a calibration parameter. The thermal model is also a lumped approximation. Its time constants are calibration parameters, not exact physical constants. The Mooney-Rivlin constants are effective calibration values for the simplified spherical membrane. Tune them if you have envelope stress-strain data.

To repeat a run, add an integer seed:

```
./sim.out 42
```

The simulation uses a portable SplitMix64 PRNG. Thus, one seed gives the same wind and vent-jitter sequence on macOS/BSD and glibc systems. The sweep script uses the seed to compare payloads with the same wind history.

## Controller note

The controller settings are for this plant model. They do not come from flight data. Use `sweep_grid.py` to test a change. Use seeds that you did not use to select the change. Include calm air in the test. Wind noise can hide a controller that vents too little.

Most remaining altitude variation comes from wind. The controller sees only the filtered ground-relative ascent rate. A long updraft or downdraft can make the controller open the valve when the air-relative motion does not need it. If you change the balloon train or actuator, tune the deadbands, `SIM_DT_S`, and `VENT_VALVE_DIAMETER_M` together.

Venting is irreversible. Thus, start with slightly too much lift and remove it by venting. Do not vent too much helium and stay below the target. If the simulation settles low, increase the minimum deadband or decrease `FLOAT_TAPER_LEAD_M`. If it settles high, do the opposite.

## Limits

This is a lumped model. It is not a high-fidelity balloon simulation. The main simplifications are:

- The latex pressure-volume curve is a thin-wall spherical incompressible Mooney-Rivlin membrane with effective calibration constants. It is not a finite-element envelope model. Real balloons are not spherical. They have seams and a nozzle. They are viscoelastic. Their rubber properties change with temperature.
- The lifting-gas temperature is one lumped value. Gallice et al. (2011) solve the full radial diffusion equation and set the gas temperature at the envelope surface to ambient.
- The thermal model ignores solar radiation. Thus, it represents a nighttime ascent.
- The drag curve is the published TX1200 nighttime curve. It is not a curve measured for this envelope. With the valve sealed, the burst altitude (approximately 28.5 km) is 3.5–6.6 km below the manufacturer's value (32.0–35.1 km).
- The simulated ascent is slower than the real flights. With the valve sealed, the ascent rate decreases from approximately 5.3 m/s near 2 km to 4.1 m/s near 20 km. The NS-114 to NS-122 flights had approximately 5–8 m/s through 18 km.
- The altitude measurement is perfect. The model does not include GPS or pressure noise.
- The valve is an ideal orifice with an effective area. The model does not include servo travel, tube pinch-off, or seal behavior.
- The balloon is a sphere for area and drag. The model does not include shape oscillations or near-burst surface wrinkles that increase drag.
- The model assumes that air stays outside the envelope. There is no air ingress and no helium and air mixing.

These simplifications are sufficient to test the vent controller. Calibrate the effective valve diameter, drag scale, thermal time constants, and Mooney-Rivlin constants before you use the simulation to predict a real flight.

## Output

`sim_output.csv` contains the original control, altitude, and ascent-rate columns. It also contains the plant internal state. The committed file is generated by `./sim.out 42` with the default 32 mm valve and 14 lb payload (21,601 data rows). The simulation writes rows at each timestep (0.5 s). Thus, `Time (s)` is a float.

```
Time (s),Altitude (mm),Controller Output,Ascent Rate (mm/s),
Filtered Ascent Rate (mm/s),Helium Mass (kg),Balloon Volume (m3),
Superpressure (Pa),Balloon Temp (K),Vent Mass Flow (kg/s),Wind (m/s)
```

`test.py` plots the original vent, altitude, and ascent-rate view. It also plots a second figure with helium mass, balloon volume, and gas temperature against time. It also plots the relationship figure described above.

## References

Gallice, A., Wienhold, F. G., Hoyle, C. R., Immler, F., and Peter, T.: Modeling the ascent of sounding balloons: derivation of the vertical air motion, Atmos. Meas. Tech., 4, 2235–2253, https://doi.org/10.5194/amt-4-2235-2011, 2011.
