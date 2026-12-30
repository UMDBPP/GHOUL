# Balloon Vent Controller Simulation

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
| Burst altitude | 105,000–115,000 ft | Not enforced directly. Burst uses the volume. |

The vent model uses an effective throat diameter. The effective diameter is not the physical neck diameter. A 30 mm throat vents too much helium from the 14 lb TX 1600 near the float altitude. The balloon then settles near 22 km and can miss 23 km. A 20 mm effective throat is a good value for the nominal case.

If the valve is a separate orifice, measure the bore. If you vent through the full 30 mm neck, use the valve sweep that follows. Select a deadband or pulse width that agrees with the neck.

### Payload, fill, and valve sweeps

`sweep_grid.py` compiles a modified copy of `sim.c` in a temporary directory. It runs each case with fixed seeds. It writes one CSV row for each run.

You can change these axes independently:

- payload mass
- initial fill (launch ascent rate)
- effective vent diameter
- controller deadband

```
# Full payload/fill grid at the default valve (10-16 lb, 4-7 m/s)
python3 sweep_grid.py --runs 1 --csv payload_fill.csv

# Valve diameter sweep at the nominal 14 lb / 5.8 m/s point
python3 sweep_grid.py --payload-lb 14 --ascent-mps 5.8 \
    --valve-mm 10:30:1 --runs 3 --csv valve_sweep.csv

# Controller deadband sweep at one balloon configuration
python3 sweep_grid.py --payload-lb 14 --ascent-mps 5.8 --valve-mm 20 \
    --deadband 400,600,800,1000,1200 --runs 3 --csv deadband_sweep.csv

# Two-axis valve/payload map at one fill rate
python3 sweep_grid.py --payload-lb 10:16:1 --ascent-mps 5.8 \
    --valve-mm 14,18,22,26,30 --runs 1 --csv valve_payload.csv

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

Table 1 gives the controller response to fill rate. The data uses two seeds, the default 20 mm valve, 13 payloads, and 31 fill rates.

| Initial ascent | Target reached | 3 h altitude range | Total vent time |
| --- | --- | --- | --- |
| 4.0–4.9 m/s | 112/260 | 21.8–23.4 km | 90–421 s |
| 5.0–5.9 m/s | 240/260 | 21.7–24.3 km | 353–666 s |
| 6.0–6.9 m/s | 260/260 | 22.2–24.6 km | 493–952 s |
| 7.0 m/s | 26/26 | 22.8–24.5 km | 726–1032 s |

If the initial ascent rate is more than approximately 5.6 m/s, all payloads from 10 lb to 16 lb reach 23 km. If the rate is lower, the controller usually vents too much of the small lift margin. The balloon then settles near 22 km. The fill rate has a larger effect than the payload mass.

Table 2 gives the valve range. The data uses 14 lb, 5.8 m/s, and seeds 1–3.

| Effective vent | Target reached | 3 h altitude | Total vent time |
| --- | --- | --- | --- |
| 10 mm | 3/3 | 24.8–24.9 km | 784–857 s |
| 12 mm | 3/3 | 24.1–24.7 km | 738–965 s |
| 14 mm | 3/3 | 23.9–24.4 km | 736–811 s |
| 16 mm | 3/3 | 23.4–23.7 km | 743–775 s |
| 18 mm | 3/3 | 23.1–23.3 km | 638–652 s |
| 20 mm | 3/3 | 22.8–23.1 km | 534–564 s |
| 22 mm | 3/3 | 22.1–22.4 km | 497–516 s |
| 24 mm | 2/3 | 22.0–22.2 km | 410–432 s |
| 26 mm | 3/3 | 21.9–22.2 km | 351–376 s |
| 28 mm | 1/3 | 22.2–22.5 km | 299–310 s |
| 30 mm | 0/3 | 21.8–22.1 km | 263–273 s |

A 0.5 s pulse has half the impulse of a 1 s pulse. A very large valve still vents too much helium from the 14 lb balloon. For these cases, tune the controller deadband first. Do not tune the valve first.

### Controller deadband

`--deadband` sets `FLOAT_ASCENT_RATE_DEADBAND`. You can then test the controller response without a change to `sim.c`.

Table 3 gives the deadband response. The data uses 14 lb, 5.8 m/s, a 20 mm effective vent, and seeds 1–3.

| Deadband | 3 h altitude | Total vent time |
| --- | --- | --- |
| 200 mm/s | 22.2 km | 603–627 s |
| 400 mm/s | 22.4 km | 618–630 s |
| 600 mm/s | 22.7 km | 610–633 s |
| 800 mm/s (default) | 23.0 km | 534–564 s |
| 1000 mm/s | 23.3 km | 445–531 s |
| 1200 mm/s | 23.6 km | 452–456 s |
| 1400 mm/s | 23.8 km | 363–422 s |
| 1600 mm/s | 24.2 km | 305–378 s |

If you increase the deadband, the controller vents less helium. The float altitude then increases. For this case, 1000–1200 mm/s is a better start value.

A higher deadband also helps the cases with low fill. It cannot help a balloon with a natural float altitude below 23 km. Example: at 4.0 m/s, only 2 of 12 runs reached the target. These runs used payloads of 10, 14, and 16 lb and deadbands of 800 or 1200 mm/s.

The default value is 800 mm/s. The original controller algorithm does not change. Do a sweep before you change the default.

`sweep_payload.py` is an older helper for payload sweeps only. Use `sweep_grid.py` for general sweeps.

## Plot relationships

The plotting tools read the CSV files. They save figures. They do not need a display.

```
# Automatic dashboard for a sweep
python3 plot_sweep.py --csv payload_fill.csv --outdir plots

# Arbitrary relationship with optional grouping and fit
python3 plot_xy.py --csv payload_fill.csv \
    --x initial_ascent_mps --y h3_km --color payload_lb --fit
```

`plot_sweep.py` finds the axes that change. It writes these files:

- `*_curves.png`: each response against each swept axis. The plot shows the runs, the mean, and the minimum and maximum band.
- `*_heatmaps.png`: the mean response surfaces for each pair of swept axes.
- `*_relationships.png`: a scatter matrix with correlation coefficients.
- `*_correlation.png`: an annotated Pearson correlation heatmap.

`plot_xy.py` plots two columns. You can add a third column for color or marker size. Use `--agg mean` or `--agg median` for repeated x values. Use `--fit` for a least-squares line and R².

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

`p_super(V)` is a simple latex pressure-volume curve. It has a flat region for most of the inflation range. It increases quickly near burst. Thus, a balloon with more inflation vents faster for the same valve opening. The simulation solves the volume equation by fixed-point iteration at each timestep.

**The vent is a compressible orifice.** The simulation calculates the mass flow from the internal and ambient pressure ratio.

- The flow is subsonic if the pressure ratio is moderate.
- The flow is choked if the internal pressure is more than approximately 1.9 times ambient.

Thus, a fixed vent time removes less helium at high altitude. The helium density is lower at high altitude. The same vent time removes more helium if the balloon has a higher superpressure. As helium leaves, the balloon becomes smaller. The elastic superpressure decreases. The flow then decreases. This is the main reason that venting is not linear in vent time.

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

**Wind and updrafts** are a separate low-pass-filtered field. They are not a random walk added to the ascent rate. The simulation selects a new target wind each 30–300 s. The wind then moves toward the target. The flight computer sees the ground-relative ascent rate. This value is the balloon velocity plus the wind. Drag acts on the air-relative velocity. Thus, the atmospheric disturbance stays separate from the balloon buoyancy.

**Burst** occurs when the balloon reaches `BALLOON_BURST_VOLUME_M3`. The simulation prints a message and stops.

## Venting behavior

- Venting is irreversible. It removes helium. It does not remove "ascent rate".
- A fixed vent time removes a different helium mass at different altitudes.
- The same mass loss gives a larger ascent-rate change near the float altitude. The net lift is small, and the drag is low.
- The vent response has a time history. The mass flow decreases when the balloon becomes smaller. The vertical velocity has inertia.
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
| `SUPERPRESSURE_PLATEAU_PA` | Latex superpressure for most of the inflation range |
| `SUPERPRESSURE_BURST_RISE_PA` | Extra superpressure near burst |
| `BALLOON_BURST_VOLUME_M3` | Envelope burst volume |
| `VENT_VALVE_DIAMETER_M` | Effective vent throat diameter, the main calibration value |
| `VENT_VALVE_CD` | Valve discharge coefficient and flow losses |
| `WIND_MAX_MPS` | Maximum wind or updraft magnitude |
| `FLOAT_ASCENT_RATE_DEADBAND` | The controller stops venting below this filtered ascent rate |

`VENT_VALVE_DIAMETER_M` is the effective throat diameter. It is not always the physical neck diameter. `VENT_VALVE_CD` decreases the flow area. This value includes the discharge coefficient and the losses in the valve and tubing.

If you have flight data, compare the measured ascent-rate change for a known vent duration and altitude. Adjust `VENT_VALVE_DIAMETER_M` first.

The default `VENT_VALVE_DIAMETER_M` is 20 mm effective. The TX 1600 neck is 30 mm. With a 30 mm throat, the controller vents too much helium and settles near 22 km. An 18 mm effective throat floats approximately 0.5–1 km higher. A 20 mm throat puts the 14 lb case near the setpoint. If you change the valve hardware, tune this value and the controller together.

The NS-120 vent flight data in `GHOUL Paper Docs/NS120 Graphs` is a qualitative check. The balloon vents many times between approximately 19 km and 25 km. The ascent-rate change increases near the float altitude. The default plant is a larger TX 1600 with a 14 lb payload. Do not expect a one-to-one match with the NS-120 data.

The drag curve is for TX1200 balloons launched at night. The stated uncertainty is approximately ±0.04 in `Cd`. A TX 1600 is larger. It can be on a different part of the curve. Thus, `DRAG_CURVE_SCALE` is a calibration parameter. The thermal model is also a lumped approximation. Its time constants are calibration parameters, not exact physical constants.

To repeat a run, add an integer seed:

```
./sim.out 42
```

The sweep script uses the seed to compare payloads with the same wind history.

## Controller note

The physical plant has a different gain than the old linear model. The default 20 mm effective valve and the 800 mm/s `FLOAT_ASCENT_RATE_DEADBAND` keep a well-filled 14 lb TX 1600 near the target. The Gallice drag curve and the thermal model are active.

The full grid shows that the fill rate has a larger effect than the payload mass. At 5.6 m/s or more, the controller reaches 23 km for all payloads from 10 lb to 16 lb. Below approximately 5.0 m/s, the controller usually vents too much of the small lift margin. The balloon then settles near 22 km. Tune this condition first if flights with low fill are important.

Most remaining altitude variation comes from wind. The controller sees only the filtered ground-relative ascent rate. A long updraft or downdraft can make the controller open the valve when the air-relative motion does not need it. If you change the balloon train or actuator, tune the deadband, `SIM_DT_S`, and `VENT_VALVE_DIAMETER_M` together.

Venting is irreversible. Thus, start with slightly too much lift and remove it by venting. Do not vent too much helium and stay below the target. If the simulation settles low, decrease `VENT_VALVE_DIAMETER_M` or increase the deadband. If it settles high, do the opposite.

## Limits

This is a lumped model. It is not a high-fidelity balloon simulation. The main simplifications are:

- The latex pressure-volume curve is a flat region plus a power-law increase. It is not a Mooney-Rivlin rubber model.
- The lifting-gas temperature is one lumped value. Gallice et al. (2011) solve the full radial diffusion equation and set the gas temperature at the envelope surface to ambient.
- The thermal model ignores solar radiation. Thus, it represents a nighttime ascent.
- The drag curve is the published TX1200 nighttime curve. It is not a curve measured for this envelope.
- The valve is an ideal orifice with an effective area. The model does not include servo travel, tube pinch-off, or seal behavior.
- The balloon is a sphere for area and drag. The model does not include shape oscillations or near-burst surface wrinkles that increase drag.
- The model assumes that air stays outside the envelope. There is no air ingress and no helium and air mixing.

These simplifications are sufficient to test the vent controller. Calibrate the effective valve diameter, drag scale, thermal time constants, and superpressure flat value before you use the simulation to predict a real flight.

## Output

`sim_output.csv` contains the original control, altitude, and ascent-rate columns. It also contains the plant internal state. The simulation writes rows at each timestep (0.5 s). Thus, `Time (s)` is a float.

```
Time (s),Altitude (mm),Controller Output,Ascent Rate (mm/s),
Filtered Ascent Rate (mm/s),Helium Mass (kg),Balloon Volume (m3),
Superpressure (Pa),Balloon Temp (K),Vent Mass Flow (kg/s),Wind (m/s)
```

`test.py` plots the original vent, altitude, and ascent-rate view. It also plots a second figure with helium mass, balloon volume, and gas temperature against time.

## References

Gallice, A., Wienhold, F. G., Hoyle, C. R., Immler, F., and Peter, T.: Modeling the ascent of sounding balloons: derivation of the vertical air motion, Atmos. Meas. Tech., 4, 2235–2253, https://doi.org/10.5194/amt-4-2235-2011, 2011.
