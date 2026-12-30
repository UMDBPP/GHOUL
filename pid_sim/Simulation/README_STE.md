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

## Control system

The control system has two P controllers:

- an altitude outer loop
- an ascent rate inner loop

The altitude loop receives the target altitude. It gives a setpoint to the ascent-rate loop. The ascent-rate loop gives a vent command. The command is 1 (valve open) or 0 (valve closed).

`ControlSystem_Init()` and `ControlSystem_Update()` are the control interface.

The controller keeps the original 1000x integer interface. Altitude is in millimetres. Ascent rate is in millimetres per second. All plant values below the interface use SI units.

The control loop runs at 2 Hz. Thus, the minimum vent pulse is 0.5 s.

The ascent-rate filter uses a 50 s time constant (`IIR_FILTER_TAU_S`). At 0.5 s, the IIR coefficient is 990. The old coefficient was 980 at 1 s.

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
| Burst altitude | 105,000–115,000 ft (manufacturer) | Not enforced directly. Burst uses the volume. With the valve effectively sealed, the nominal fill bursts near 28.5 km after 112 min. |

The vent model uses an effective throat diameter. The effective diameter is not the physical neck diameter. With the Mooney-Rivlin envelope, the superpressure at float is lower (approximately 240–255 Pa) than in the earlier plateau model. Thus, the default effective throat is 32 mm with `VENT_VALVE_CD = 0.70`. At 14 lb and 5.8 m/s, this keeps the 14 lb case near 23 km (seeds 1–3: 22.4–23.1 km at 3 h, mean 22.8 km) with the original 800 mm/s deadband. A 30 mm throat floats higher (mean 23.6 km). At 40 mm, the balloon settles near 22.3 km.

The TX 1600 neck is 30 mm. The effective diameter includes the discharge losses and the actual valve orifice. If the valve is a separate orifice, measure the bore. Use the valve sweep that follows to select a deadband or pulse width that agrees with the valve.

### Payload, fill, and valve sweeps

`sweep_grid.py` compiles a modified copy of `sim.c` in a temporary directory. It runs each case with fixed seeds. It writes one CSV row for each run.

You can change these axes independently:

- payload mass
- initial fill (launch ascent rate)
- effective vent diameter
- controller deadband

```
# Full payload/fill grid at the default valve (10-16 lb, 4-7 m/s, 10 seeds)
python3 sweep_grid.py --runs 10 --csv payload_fill.csv

# Valve diameter sweep at the nominal 14 lb / 5.8 m/s point
python3 sweep_grid.py --payload-lb 14 --ascent-mps 5.8 \
    --valve-mm 16:40:2 --runs 3 --csv valve_sweep.csv

# Controller deadband sweep at one balloon configuration
python3 sweep_grid.py --payload-lb 14 --ascent-mps 5.8 --valve-mm 32 \
    --deadband 200:1600:200 --runs 3 --csv deadband_sweep.csv

# Two-axis valve/payload map at one fill rate
python3 sweep_grid.py --payload-lb 10:16:1 --ascent-mps 5.8 \
    --valve-mm 16,20,24,28,32,36 --runs 1 --csv valve_payload.csv

# Limit the number of workers (default: one worker for each CPU)
python3 sweep_grid.py --runs 2 --jobs 4 --csv payload_fill.csv
```

Each axis accepts `lo:hi:step` or a comma list.

The CSV contains:

- the actual initial helium fill
- the time to target
- the altitude at 2 h and 3 h
- the altitude range for the last 30 minutes
- the total vent time
- the burst status

Cases run in parallel. The script compiles each case one time. Then it runs the seeds in a subprocess. The default number of workers is `os.cpu_count()`. Use `--jobs N` to set the number of workers.

The script sorts the rows before it writes the CSV. Thus, the output is the same as a sequential run.

On an 8-core computer, the full grid with one seed (403 cases) decreases from approximately 110 s to approximately 27 s.

The committed `payload_fill.csv` contains all 10 seeds (4,030 rows). Table 1 uses seeds 1–2 (806 rows).

Table 1 gives the controller response to fill rate. The data uses two seeds, the default 32 mm valve, 13 payloads, and 31 fill rates.

| Initial ascent | Target reached | 3 h altitude range | Total vent time |
| --- | --- | --- | --- |
| 4.0–4.9 m/s | 203/260 | 21.9–23.9 km | 170–336 s |
| 5.0–5.9 m/s | 246/260 | 21.9–24.3 km | 290–488 s |
| 6.0–6.9 m/s | 260/260 | 21.7–25.6 km | 438–732 s |
| 7.0 m/s | 26/26 | 23.0–25.4 km | 624–746 s |

At 6.0 m/s and above, the controller reaches 23 km in 260/260 seed 1–2 runs. It also reaches 23 km in 1,428/1,430 runs across all 10 seeds (99.9%). Reliability decreases below that value. Over all seeds, 1,924/1,950 runs at 5.6 m/s and above and 1,680/1,690 at 5.8 m/s and above reached the target. Misses at 5.6–6.0 m/s occur across the payload range. Thus, payload mass has a smaller effect than fill rate. At 4.0–4.9 m/s, only 203/260 seed 1–2 runs reached 23 km. The balloon settles near 22–23 km. No run in the full grid burst.

Table 2 gives the valve range. The data uses 14 lb, 5.8 m/s, and seeds 1–3.

| Effective vent | Target reached | 3 h altitude | Total vent time |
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

A 0.5 s pulse has half the impulse of a 1 s pulse. A very large valve still vents too much helium from the 14 lb balloon. With the Mooney-Rivlin envelope, smaller throats let the balloon float much higher (16 mm reaches approximately 29 km). Large throats give less altitude and much less venting. The response is not perfectly monotonic between adjacent diameters because wind changes when vent pulses occur. For example, 34 mm has a slightly higher mean 3 h altitude than 32 mm. At 38 mm, only 1/3 runs reached the target within 3 h. For these cases, tune the controller deadband first. Do not tune the valve first.

### Controller deadband

`--deadband` sets `FLOAT_ASCENT_RATE_DEADBAND`. You can then test the controller response without a change to `sim.c`.

Table 3 gives the deadband response. The data uses 14 lb, 5.8 m/s, a 32 mm effective vent, and seeds 1–3.

| Deadband | Target reached | 3 h altitude | Total vent time |
| --- | --- | --- | --- |
| 200 mm/s | 2/3 | 21.5–22.2 km | 455–477 s |
| 400 mm/s | 2/3 | 22.0–22.3 km | 461–473 s |
| 600 mm/s | 3/3 | 22.3–22.6 km | 452–464 s |
| 800 mm/s (default) | 3/3 | 22.4–23.1 km | 444–464 s |
| 1000 mm/s | 3/3 | 23.7–24.4 km | 406–441 s |
| 1200 mm/s | 3/3 | 24.6–25.1 km | 405–413 s |
| 1400 mm/s | 3/3 | 24.5–25.8 km | 382–414 s |
| 1600 mm/s | 3/3 | 25.5–26.6 km | 364–382 s |

If you increase the deadband, the controller vents less helium. The float altitude then increases. For this case, 1000–1200 mm/s is a better start value (mean 3 h altitude 24.1 and 24.8 km).

A higher deadband also helps the cases with low fill. At 4.0 m/s with the 32 mm valve, a small check used payloads of 10, 14, and 16 lb and seeds 1–2. All 6 runs per deadband reached the target at some point. Increasing the deadband from 800 to 1200 mm/s increased the mean 3 h altitude from 23.10 to 23.78 km (ranges 22.84–23.43 and 23.34–24.09 km). This sample is smaller than the full grid. Thus, low-fill behavior depends on the fill and wind history. Low fill is not simply unreachable.

The default value is 800 mm/s. The original controller algorithm does not change. Do a sweep before you change the default.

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

`plot_sweep.py` finds the axes that change. It writes these files:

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

**Burst** occurs when the balloon reaches `BALLOON_BURST_VOLUME_M3` (476.8 m³). The simulation prints a message and stops. With the Mooney-Rivlin curve, the burst volume is physically reachable. If the vent is effectively sealed (`VENT_VALVE_DIAMETER_M` set to 1 µm), the nominal 14 lb / 5.833 m/s fill bursts at approximately 28.5 km after 112 min. A 16 lb / 7 m/s fill bursts at approximately 27.1 km after 84 min. In the controlled sweep, the valve vents before burst. Thus, `payload_fill.csv` has 0 bursts in 4,030 rows.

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
| `IIR_FILTER_TAU_S` | Ascent-rate filter time constant in real time (50 s) |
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
| `FLOAT_ASCENT_RATE_DEADBAND` | The controller stops venting below this filtered ascent rate |

`VENT_VALVE_DIAMETER_M` is the effective throat diameter. It is not always the physical neck diameter. `VENT_VALVE_CD` decreases the flow area. This value includes the discharge coefficient and the losses in the valve and tubing.

If you have flight data, compare the measured ascent-rate change for a known vent duration and altitude. Adjust `VENT_VALVE_DIAMETER_M` first.

The default `VENT_VALVE_DIAMETER_M` is 32 mm effective. The TX 1600 neck is 30 mm. With the lower float superpressure of the Mooney-Rivlin envelope, 32 mm keeps the 14 lb nominal case near 23 km at the original 800 mm/s deadband (seeds 1–3: 22.4–23.1 km at 3 h). The valve sweep shows the sensitivity. A 16 mm throat lets the balloon float near 29 km. A 30 mm throat gives a mean of 23.6 km. A 40 mm throat settles near 22.3 km. If you change the valve hardware, tune this value and the controller together.

The NS-120 vent flight data in `GHOUL Paper Docs/NS120 Graphs` is a qualitative check. The balloon vents many times between approximately 19 km and 25 km. The ascent-rate change increases near the float altitude. The default plant is a larger TX 1600 with a 14 lb payload. Do not expect a one-to-one match with the NS-120 data.

The drag curve is for TX1200 balloons launched at night. The stated uncertainty is approximately ±0.04 in `Cd`. A TX 1600 is larger. It can be on a different part of the curve. Thus, `DRAG_CURVE_SCALE` is a calibration parameter. The thermal model is also a lumped approximation. Its time constants are calibration parameters, not exact physical constants. The Mooney-Rivlin constants are effective calibration values for the simplified spherical membrane. Tune them if you have envelope stress-strain data.

To repeat a run, add an integer seed:

```
./sim.out 42
```

The simulation uses a portable SplitMix64 PRNG. Thus, one seed gives the same wind and vent-jitter sequence on macOS/BSD and glibc systems. The sweep script uses the seed to compare payloads with the same wind history.

## Controller note

The physical plant has a different gain than the old linear model. The default 32 mm effective valve and the 800 mm/s `FLOAT_ASCENT_RATE_DEADBAND` keep a well-filled 14 lb TX 1600 near the target. The Gallice drag curve and the thermal model are active. At 5.8 m/s and seeds 1–3, the 3 h altitude is 22.4–23.1 km and the total vent time is 444–464 s.

The full grid shows that the fill rate has a larger effect than the payload mass. Across all 10 seeds, 1,428/1,430 runs at 6.0 m/s and above reached 23 km. At 5.6 m/s and above, 1,924/1,950 runs reached 23 km. At 4.0–4.9 m/s, only 203/260 seed 1–2 runs reached the target. The balloon settles near 22–23 km. An increase of the deadband to 1000–1200 mm/s increases the float altitude and helps marginal cases. Small low-fill checks at 4.0 m/s also show target capture in all 6 runs per deadband, with a higher 3 h altitude at 1200 mm/s. Tune this condition first if flights with low fill are important.

Most remaining altitude variation comes from wind. The controller sees only the filtered ground-relative ascent rate. A long updraft or downdraft can make the controller open the valve when the air-relative motion does not need it. If you change the balloon train or actuator, tune the deadband, `SIM_DT_S`, and `VENT_VALVE_DIAMETER_M` together.

Venting is irreversible. Thus, start with slightly too much lift and remove it by venting. Do not vent too much helium and stay below the target. If the simulation settles low, decrease `VENT_VALVE_DIAMETER_M` or increase the deadband. If it settles high, do the opposite.

## Limits

This is a lumped model. It is not a high-fidelity balloon simulation. The main simplifications are:

- The latex pressure-volume curve is a thin-wall spherical incompressible Mooney-Rivlin membrane with effective calibration constants. It is not a finite-element envelope model. Real balloons are not spherical. They have seams and a nozzle. They are viscoelastic. Their rubber properties change with temperature.
- The lifting-gas temperature is one lumped value. Gallice et al. (2011) solve the full radial diffusion equation and set the gas temperature at the envelope surface to ambient.
- The thermal model ignores solar radiation. Thus, it represents a nighttime ascent.
- The drag curve is the published TX1200 nighttime curve. It is not a curve measured for this envelope. The spherical drag model does not reproduce the manufacturer's quoted burst altitude exactly.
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
