#include <limits.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

#include "IIRFirstOrder.h"

/* Maximum run-time of simulation in seconds */
#define SIMULATION_TIME_MAX (3 * 60 * 60)
/* Simulation timestep.  The controller and plant both run at this rate, so a
 * vent command is quantized to 0.5 s instead of the original 1 s. */
#define SIM_DT_S 0.5
#define SIM_STEPS_PER_SECOND ((int)(1.0 / SIM_DT_S))
/* Real-time time constant for the controller's ascent-rate filter.  The IIR
 * coefficient is derived from this and SIM_DT_S so the same filtering is
 * preserved when the timestep changes. */
#define IIR_FILTER_TAU_S 60.0
/* Kaymont/Totex TX 1600 rated ascent rate: 350 m/min = 5.833 m/s */
#define INITIAL_ASCENT_RATE 5833

/* -------------------------------------------------------------------------
 * Physical constants
 * ---------------------------------------------------------------------- */
#define GRAVITY 9.80665      /* m/s^2 */
#define R_AIR 287.05         /* J/(kg K), dry air */
#define R_HE 2077.0          /* J/(kg K), helium */
#define GAMMA_HE 1.66        /* ratio of specific heats for helium */
#define SEA_LEVEL_PRESSURE 101325.0 /* Pa */
#define SEA_LEVEL_TEMP 288.15       /* K */
#define LAPSE_RATE 0.0065           /* K/m, troposphere */
#define PI 3.14159265358979323846

/* -------------------------------------------------------------------------
 * Balloon / payload configuration
 *
 * These are the knobs to change when simulating a different balloon train.
 * They are deliberately in SI units.  The control system still uses the
 * original 1000x integer units at its interface.
 * ---------------------------------------------------------------------- */
#define BALLOON_MASS_KG 1.6    /* Kaymont/Totex TX 1600 latex balloon */
#define PAYLOAD_MASS_KG 6.35029318 /* 14 lb nominal; swept 10-16 lb */
#define DRY_MASS_KG (BALLOON_MASS_KG + PAYLOAD_MASS_KG)

/* Drag model.
 *
 * With USE_GALLICE_DRAG the simulation uses the reference drag curve of
 * Gallice et al. (2011), Eq. (6), derived from ten nighttime soundings of
 * TX1200 latex balloons:
 *
 *   cD = 4.808e-2 (ln Re)^2 - 1.406 ln Re + 10.490
 *
 * where Re = rho_air * R * v / mu and R is the radius of the
 * volume-equivalent sphere.  Unlike a constant cD, this curve captures the
 * drag crisis and the roughly threefold higher drag of a real balloon
 * compared with a smooth sphere.  Set USE_GALLICE_DRAG to 0 to fall back to
 * the constant BALLOON_DRAG_COEFF below.
 */
#define USE_GALLICE_DRAG 1
#define BALLOON_DRAG_COEFF 0.50
/* Multiplier on the Gallice reference curve, for balloon trains that are not
 * TX1200s.  Leave at 1.0 to use the published curve directly. */
#define DRAG_CURVE_SCALE 1.0
/* Added-mass coefficient for a sphere in air.  A real balloon has to
 * accelerate some surrounding air, which slows its vertical response. */
#define ADDED_MASS_COEFF 0.50

/* Latex pressure-volume model.
 *
 * A thin-walled spherical latex envelope is modelled as an incompressible
 * Mooney-Rivlin membrane.  With stretch ratio lambda = (V / V_uninflated)^(1/3),
 * initial radius R0 and initial wall thickness H0, the elastic superpressure is
 *
 *   p_super(lambda) = 4 (H0 / R0) *
 *       [ C1 (lambda^-1 - lambda^-7) + C2 (lambda - lambda^-5) ]
 *
 * The neo-Hookean term (C1) peaks early, at lambda = 7^(1/6) ~ 1.38, and
 * then falls as the envelope becomes larger and thinner.  The small C2 term
 * represents the second Mooney-Rivlin invariant and leaves the pressure
 * lower at burst than at the early peak for the TX 1600 stretch range.  The
 * envelope is regarded as unstretched below its uninflated volume, where the
 * superpressure is zero.
 *
 * R0 is the equivalent uninflated spherical radius, and H0 follows from the
 * measured envelope mass (BALLOON_MASS_KG) and the density of natural latex:
 *
 *   H0 = BALLOON_MASS_KG / (LATEX_DENSITY_KG_M3 * 4 pi R0^2)
 *
 * The Mooney-Rivlin constants are effective calibration values for this
 * simplified membrane model.  With the geometric factor 4 and H0/R0 they set
 * the early peak superpressure (about 550 Pa for the default TX 1600 values);
 * over the float regime the superpressure is approximately 240-255 Pa.
 */
#define LATEX_DENSITY_KG_M3 950.0
#define BALLOON_UNINFLATED_RADIUS_M 0.50
#define LATEX_MOONEY_RIVLIN_C1_PA 200000.0
#define LATEX_MOONEY_RIVLIN_C2_PA 4000.0
/* Burst diameter 31.8 ft = 9.693 m -> (4/3) pi r^3 = 476.8 m^3. */
#define BALLOON_BURST_VOLUME_M3 476.7875

/* Vent valve.
 *
 * VENT_VALVE_DIAMETER_M is the *effective* inside diameter of the vent path,
 * not necessarily the raw balloon neck.  With the Mooney-Rivlin envelope the
 * superpressure at float is lower than in the earlier plateau model, so more
 * flow area is needed to remove the same lift.  A 32 mm effective throat,
 * combined with VENT_VALVE_CD = 0.70, centres the 14 lb TX 1600 near the
 * 23 km setpoint.  Calibrate this against real vent-flight data for a
 * different valve or controller.
 *
 * VENT_VALVE_CD folds in the discharge coefficient and flow losses; the
 * effective flow area is VENT_VALVE_CD * pi * (d/2)^2.
 */
#define VENT_VALVE_DIAMETER_M 0.032
#define VENT_VALVE_CD 0.70
#define VENT_VALVE_AREA_M2                                                     \
  (PI * (VENT_VALVE_DIAMETER_M / 2.0) * (VENT_VALVE_DIAMETER_M / 2.0))

/* Small random variation in valve flow (seal stiction, flutter, etc.) */
#define VENT_FLOW_JITTER 0.05 /* +/- 5% */

/* Wind / updraft model.
 *
 * The original simulation added a random walk directly to the balloon's
 * ascent rate.  That made the "ascent rate" drift in a way that is not
 * physical.  Instead, the balloon's air-relative velocity is driven by
 * buoyancy, weight and drag, and a separate low-pass-filtered wind field is
 * added to get the ground-track ascent rate that the flight computer sees.
 *
 * Hold times and the relaxation constant are in seconds and are applied
 * through the simulation timestep, so they do not change when SIM_DT_S
 * changes.
 */
#define WIND_MAX_MPS 1.5
#define WIND_TIME_CONSTANT_S 20.0
#define WIND_MIN_HOLD_S 30
#define WIND_MAX_HOLD_S 300

/* Thermal model.
 *
 * Gallice et al. (2011) solve radial heat diffusion inside the envelope and
 * account for adiabatic expansion as the balloon rises.  The full PDE is
 * more detail than this simulation needs, so the mean lifting-gas
 * temperature is approximated with two lumped terms:
 *
 *   1. adiabatic cooling/warming with the ambient pressure change,
 *   2. Newtonian relaxation toward the ambient air temperature with the
 *      diffusion time constant reported in their Appendix A (about 900 s at
 *      the ground and 300 s at 30 km).
 *
 * The result reproduces the main observed effect: the helium is colder than
 * the air for most of the ascent, and the ascent rate dips near the
 * tropopause where the ambient temperature stops falling.
 *
 * Set USE_THERMAL_MODEL to 0 to hold the helium at ambient temperature.
 */
#define USE_THERMAL_MODEL 1
#define THERMAL_TAU_GROUND_S 900.0
#define THERMAL_TAU_30KM_S 300.0

/* Minimum helium mass, to keep division well-conditioned if the balloon is
 * vented completely. */
#define MIN_HELIUM_MASS_KG 1e-6

/* Accepts control system signal (valve-open command for the current step)
 * and time in simulation steps. */
void TestSystem_Init(void);
void TestSystem_Update(int inp, int step);

/* Variables used by simulation, global for logging */
int vel = INITIAL_ASCENT_RATE;
int pos = 0;
double total_vent_time = 0.0;
int target_altitude_reached = 0;
int balloon_burst = 0;

/* Plant state (SI units) */
static double balloon_altitude_m = 0.0;
static double balloon_velocity_mps = 0.0;
static double helium_mass_kg = 0.0;
static double balloon_volume_m3 = 0.0;
static double superpressure_pa = 0.0;
static double balloon_temperature_k = 0.0;
static double prev_ambient_pressure_pa = 0.0;
static double vent_mass_flow_kg_s = 0.0;
static double wind_mps = 0.0;
static double wind_target_mps = 0.0;
static double wind_hold_s = 0.0;
static int plant_initialized = 0;

/* Float controller.
 *
 * Below the target the balloon may keep climbing at up to
 * FLOAT_ASCENT_RATE_DEADBAND without venting.  Starting FLOAT_TAPER_LEAD_M
 * below the target, the deadband shrinks linearly over FLOAT_TAPER_M to
 * FLOAT_ASCENT_RATE_MIN_DEADBAND, so a balloon that is at or above the target
 * and still climbing is vented instead of drifting upward. */
#define FLOAT_ASCENT_RATE_DEADBAND 1600
#define FLOAT_ASCENT_RATE_MIN_DEADBAND 50
#define FLOAT_TAPER_LEAD_M 200
#define FLOAT_TAPER_M 500
/* Altitude error divided by this time gives the desired ascent rate. */
#define ALTITUDE_CONTROL_TIME_S 1000
#define VENT_RATE_ERROR_FULL_DUTY_MMS 1200
#define VENT_RATE_ERROR_MIN_MMS 25

/* Variables used by control system */
IIRFirstOrder iir;
int setpoint = 23000 * 1000; // target altitude in meters * 1000
int altitude_control = 0; // control signal from outer altitude loop
int ascent_rate_control =
    0; // inner-loop output: open the vent for the current step (0/1)
static double vent_pulse_accumulator_s = 0.0;
int prev_altitude = 0;
int ascent_rate = 0;
int filtered_ascent_rate =
    0; // current calaculated ascent rate after low-pass filtering
int altitude = 0;

/* Initializes Control System, accepts a filter parameter used to filter ascent
 * rate from 0-1000 (992 recommended) */
void ControlSystem_Init(int32_t filter);

/* */
int ControlSystem_Update(int altitude, int ascent_rate);

/* -------------------------------------------------------------------------
 * Atmosphere
 *
 * International Standard Atmosphere, enough for the 0-32 km range of this
 * simulation.  Temperature, pressure and density are returned in SI units.
 * ---------------------------------------------------------------------- */
static void Atmosphere_Get(double h, double *temperature, double *pressure,
                           double *density) {
  double T, p;

  if (h < 0.0)
    h = 0.0;
  if (h > 32000.0)
    h = 32000.0;

  if (h <= 11000.0) {
    T = SEA_LEVEL_TEMP - LAPSE_RATE * h;
    p = SEA_LEVEL_PRESSURE * pow(T / SEA_LEVEL_TEMP,
                                 GRAVITY / (R_AIR * LAPSE_RATE));
  } else if (h <= 20000.0) {
    T = 216.65;
    p = 22632.1 * exp(-GRAVITY * (h - 11000.0) / (R_AIR * T));
  } else {
    T = 216.65 + 0.001 * (h - 20000.0);
    p = 5474.89 * pow(T / 216.65, -GRAVITY / (R_AIR * 0.001));
  }

  *temperature = T;
  *pressure = p;
  *density = p / (R_AIR * T);
}

/* Dynamic viscosity of air from Sutherland's law, in Pa s. */
#if USE_GALLICE_DRAG
static double Air_DynamicViscosity(double temperature) {
  return 1.458e-6 * pow(temperature, 1.5) / (temperature + 110.4);
}
#endif

/* Cross-sectional area of a sphere with volume V. */
static double Balloon_Area(double V) {
  if (V <= 0.0)
    return 0.0;
  return PI * pow(3.0 * V / (4.0 * PI), 2.0 / 3.0);
}

/* Drag coefficient at the current air-relative velocity.
 *
 * The Reynolds number uses the volume-equivalent sphere radius, matching
 * the reference area convention in Gallice et al. (2011).  The polynomial
 * is only fitted over the Reynolds numbers encountered by their balloons
 * (roughly 6e4 to 9e5), so the result is clamped to a physically plausible
 * range for very low speeds and for the near-burst regime.
 */
static double Balloon_DragCoefficient(double velocity, double volume,
                                      double rho_air, double temperature) {
#if USE_GALLICE_DRAG
  double radius;
  double reynolds;
  double ln_re;
  double cd;

  if (volume <= 0.0 || rho_air <= 0.0)
    return BALLOON_DRAG_COEFF;

  radius = pow(3.0 * volume / (4.0 * PI), 1.0 / 3.0);
  reynolds =
      rho_air * radius * fabs(velocity) / Air_DynamicViscosity(temperature);

  /* The fit is not meaningful as Re -> 0; the clamp keeps the drag force
   * continuous without changing the behaviour in the fitted range. */
  if (reynolds < 1.0)
    reynolds = 1.0;

  ln_re = log(reynolds);
  cd = DRAG_CURVE_SCALE *
       (4.808e-2 * ln_re * ln_re - 1.406 * ln_re + 10.490);

  if (cd < 0.20)
    cd = 0.20;
  if (cd > 1.60)
    cd = 1.60;

  return cd;
#else
  (void)velocity;
  (void)volume;
  (void)rho_air;
  (void)temperature;
  return BALLOON_DRAG_COEFF;
#endif
}

/* Elastic pressure inside the latex envelope at volume V. */
static double Balloon_Superpressure(double V) {
  const double R0 = BALLOON_UNINFLATED_RADIUS_M;
  const double V0 = (4.0 / 3.0) * PI * R0 * R0 * R0;
  const double H0 =
      BALLOON_MASS_KG / (LATEX_DENSITY_KG_M3 * 4.0 * PI * R0 * R0);
  double lambda;
  double inv_lambda;

  if (V <= V0)
    return 0.0;

  lambda = cbrt(V / V0);
  inv_lambda = 1.0 / lambda;
  return 4.0 * (H0 / R0) *
         (LATEX_MOONEY_RIVLIN_C1_PA *
              (inv_lambda - pow(inv_lambda, 7.0)) +
          LATEX_MOONEY_RIVLIN_C2_PA *
              (lambda - pow(inv_lambda, 5.0)));
}

/* Helium volume at a given mass, ambient pressure and temperature.
 *
 * p_internal = p_ambient + p_super(V)
 * p_internal * V = m_He * R_He * T
 *
 * Solved with a fixed-point iteration because p_super depends on V.  The
 * iteration is stable because p_super is small compared with p_ambient and
 * changes slowly with V.
 */
static double Balloon_Volume(double mass_he, double temperature,
                             double ambient_pressure) {
  double V;

  if (mass_he <= 0.0)
    return 0.0;

  V = mass_he * R_HE * temperature / ambient_pressure;

  for (int i = 0; i < 30; i++) {
    double p_super = Balloon_Superpressure(V);
    double V_new =
        mass_he * R_HE * temperature / (ambient_pressure + p_super);
    V = 0.5 * V + 0.5 * V_new;
  }

  return V;
}

/* Compressible orifice flow through the vent.
 *
 * For small pressure ratios the flow is subsonic; when the internal pressure
 * is more than ((GAMMA_HE+1)/2)^(GAMMA_HE/(GAMMA_HE-1)) ~ 2.05x ambient
 * (critical pressure ratio ~ 0.488 for helium), the throat is choked.  Both
 * cases are handled so the model still behaves sensibly if the balloon gets
 * close to burst at high altitude.
 */
static double Vent_MassFlow(double mass_he, double V, double p_super,
                            double ambient_pressure, double temperature) {
  double p_internal = ambient_pressure + p_super;
  double pressure_ratio;
  double rho_he;
  double critical_pressure_ratio =
      pow(2.0 / (GAMMA_HE + 1.0), GAMMA_HE / (GAMMA_HE - 1.0));

  if (V <= 0.0 || mass_he <= 0.0 || p_internal <= ambient_pressure)
    return 0.0;

  pressure_ratio = ambient_pressure / p_internal;
  rho_he = mass_he / V;

  if (pressure_ratio <= critical_pressure_ratio) {
    /* Choked flow */
    return VENT_VALVE_CD * VENT_VALVE_AREA_M2 * p_internal *
           sqrt(GAMMA_HE / (R_HE * temperature)) *
           pow(2.0 / (GAMMA_HE + 1.0),
               (GAMMA_HE + 1.0) / (2.0 * (GAMMA_HE - 1.0)));
  }

  /* Subsonic flow */
  return VENT_VALVE_CD * VENT_VALVE_AREA_M2 *
         sqrt(2.0 * p_internal * rho_he *
              (GAMMA_HE / (GAMMA_HE - 1.0)) *
              (pow(pressure_ratio, 2.0 / GAMMA_HE) -
               pow(pressure_ratio, (GAMMA_HE + 1.0) / GAMMA_HE)));
}

/* Speed at which buoyancy, weight and quadratic drag balance.  Used only to
 * pick the initial helium mass that produces INITIAL_ASCENT_RATE.  With the
 * Reynolds-dependent drag curve this is a fixed-point problem, so iterate a
 * few times starting from the zero-drag estimate. */
static double Balloon_EquilibriumVelocity(double mass_he, double V,
                                          double rho_air, double temperature) {
  double area = Balloon_Area(V);
  double mass_total = DRY_MASS_KG + mass_he;
  double net_force = rho_air * V * GRAVITY - mass_total * GRAVITY;
  double velocity = 0.0;

  if (net_force <= 0.0 || area <= 0.0)
    return 0.0;

  velocity = sqrt(2.0 * net_force / (rho_air * BALLOON_DRAG_COEFF * area));

  for (int i = 0; i < 20; i++) {
    double cd = Balloon_DragCoefficient(velocity, V, rho_air, temperature);
    double next = sqrt(2.0 * net_force / (rho_air * cd * area));
    velocity = 0.5 * velocity + 0.5 * next;
  }

  return velocity;
}

/* Pick the helium mass that gives the requested initial ascent rate at sea
 * level.  Bisection is more than fast enough and keeps the model consistent
 * if the balloon/payload constants are changed. */
static double Balloon_HeliumMassForAscentRate(double target_velocity) {
  double T, p, rho;
  double lo = 0.001;
  double hi = 10.0;

  Atmosphere_Get(0.0, &T, &p, &rho);

  for (int i = 0; i < 80; i++) {
    double mid = 0.5 * (lo + hi);
    double V = Balloon_Volume(mid, T, p);
    double v_eq = Balloon_EquilibriumVelocity(mid, V, rho, T);

    if (v_eq < target_velocity)
      lo = mid;
    else
      hi = mid;
  }

  return 0.5 * (lo + hi);
}

/* Deterministic, portable PRNG (SplitMix64).
 *
 * The C library rand() sequence is implementation-defined, so the same seed
 * does not give the same run on macOS/BSD and glibc.  This generator uses
 * only 64-bit integer arithmetic and gives identical sequences everywhere.
 */
static uint64_t rng_state = 0;

static uint64_t Rng_Next64(void) {
  uint64_t z;
  rng_state += 0x9E3779B97F4A7C15ULL;
  z = rng_state;
  z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
  z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
  return z ^ (z >> 31);
}

static void Rng_Seed(uint64_t seed) { rng_state = seed; }

static double Rng_Uniform01(void) {
  return (double)(Rng_Next64() >> 11) * (1.0 / 9007199254740992.0);
}

static double Rng_Uniform(double lo, double hi) {
  return lo + (hi - lo) * Rng_Uniform01();
}

static int Rng_RangeInt(int lo, int hi) {
  uint32_t span = (uint32_t)(hi - lo + 1);
  return lo + (int)((uint32_t)(Rng_Next64() >> 32) % span);
}

/* Random wind field.  A new target is chosen every 30-300 s and the actual
 * wind relaxes toward it.  This gives coherent updrafts/downdrafts that last
 * long enough to matter, unlike white noise added every second. */
static void Wind_Update(double dt) {
  if (wind_hold_s <= 0.0) {
    wind_target_mps = Rng_Uniform(-WIND_MAX_MPS, WIND_MAX_MPS);
    wind_hold_s = Rng_RangeInt(WIND_MIN_HOLD_S, WIND_MAX_HOLD_S);
  }

  wind_hold_s -= dt;
  wind_mps += (wind_target_mps - wind_mps) * (dt / WIND_TIME_CONSTANT_S);
}

/* Initializes the physical plant.  Call once before the main loop. */
void TestSystem_Init(void) {
  double T, p, rho;
  double target_velocity = INITIAL_ASCENT_RATE / 1000.0;

  helium_mass_kg = Balloon_HeliumMassForAscentRate(target_velocity);

  Atmosphere_Get(0.0, &T, &p, &rho);
  balloon_temperature_k = T;
  prev_ambient_pressure_pa = p;
  balloon_volume_m3 = Balloon_Volume(helium_mass_kg, balloon_temperature_k, p);
  superpressure_pa = Balloon_Superpressure(balloon_volume_m3);

  balloon_altitude_m = 0.0;
  balloon_velocity_mps = target_velocity;
  wind_mps = 0.0;
  wind_target_mps = 0.0;
  wind_hold_s = 0;
  vent_mass_flow_kg_s = 0.0;
  balloon_burst = 0;
  plant_initialized = 1;

  pos = (int)lround(balloon_altitude_m * 1000.0);
  vel = (int)lround((balloon_velocity_mps + wind_mps) * 1000.0);
}

void TestSystem_Update(int inp, int step) {
  int vent_open = 0;
  double T, p, rho;
  double area;
  double mass_total;
  double buoyancy;
  double weight;
  double drag_coefficient;
  double drag;
  double effective_mass;
  double acceleration;
  double ground_velocity_mps;

  (void)step; /* kept for compatibility with the original plant signature */

  if (!plant_initialized)
    TestSystem_Init();

  /* The controller now runs once per simulation step.  A nonzero command
   * opens the valve for one step, so the minimum vent pulse is SIM_DT_S
   * (0.5 s) rather than one full second. */
  if (inp > 0) {
    vent_open = 1;
    total_vent_time += SIM_DT_S;
  }

  Atmosphere_Get(balloon_altitude_m, &T, &p, &rho);

  balloon_volume_m3 =
      Balloon_Volume(helium_mass_kg, balloon_temperature_k, p);
  superpressure_pa = Balloon_Superpressure(balloon_volume_m3);

  /* ---- Vent helium ------------------------------------------------ */
  vent_mass_flow_kg_s = 0.0;
  if (vent_open) {
    double jitter =
        1.0 + Rng_Uniform(-1.0, 1.0) * VENT_FLOW_JITTER;

    vent_mass_flow_kg_s =
        Vent_MassFlow(helium_mass_kg, balloon_volume_m3, superpressure_pa, p,
                      balloon_temperature_k) *
        jitter;

    helium_mass_kg -= vent_mass_flow_kg_s * SIM_DT_S;
    if (helium_mass_kg < MIN_HELIUM_MASS_KG)
      helium_mass_kg = MIN_HELIUM_MASS_KG;

    /* The balloon contracts as helium leaves, which lowers the elastic
     * superpressure and therefore slows the remaining flow.  This is the
     * main reason real venting is not linear in vent time. */
    balloon_volume_m3 =
        Balloon_Volume(helium_mass_kg, balloon_temperature_k, p);
    superpressure_pa = Balloon_Superpressure(balloon_volume_m3);
  }

  /* ---- Vertical dynamics ----------------------------------------- */
  area = Balloon_Area(balloon_volume_m3);
  mass_total = DRY_MASS_KG + helium_mass_kg;

  buoyancy = rho * balloon_volume_m3 * GRAVITY;
  weight = mass_total * GRAVITY;
  drag_coefficient =
      Balloon_DragCoefficient(balloon_velocity_mps, balloon_volume_m3, rho, T);
  drag = 0.5 * rho * drag_coefficient * area * balloon_velocity_mps *
         fabs(balloon_velocity_mps);

  /* Added mass makes the balloon respond to lift changes over a finite time
   * instead of instantly. */
  effective_mass = mass_total + ADDED_MASS_COEFF * rho * balloon_volume_m3;
  if (effective_mass < 1e-6)
    effective_mass = 1e-6;

  acceleration = (buoyancy - weight - drag) / effective_mass;
  balloon_velocity_mps += acceleration * SIM_DT_S;

  /* ---- Wind and position ----------------------------------------- */
  Wind_Update(SIM_DT_S);
  ground_velocity_mps = balloon_velocity_mps + wind_mps;

  balloon_altitude_m += ground_velocity_mps * SIM_DT_S;
  if (balloon_altitude_m < 0.0) {
    balloon_altitude_m = 0.0;
    balloon_velocity_mps = 0.0;
    ground_velocity_mps = wind_mps;
  }

  /* ---- Lifting-gas temperature ------------------------------------ */
#if USE_THERMAL_MODEL
  {
    double T_ambient_new, p_new, rho_new;
    double tau;

    Atmosphere_Get(balloon_altitude_m, &T_ambient_new, &p_new, &rho_new);

    /* Adiabatic heating/cooling from the change in ambient pressure. */
    if (prev_ambient_pressure_pa > 0.0 && p_new > 0.0)
      balloon_temperature_k *=
          pow(p_new / prev_ambient_pressure_pa,
              (GAMMA_HE - 1.0) / GAMMA_HE);

    /* Lumped approximation of the heat diffusion solved by Gallice et al.
     * The mean gas temperature relaxes toward ambient on the dominant
     * diffusion time constant, which falls with altitude. */
    tau = THERMAL_TAU_GROUND_S +
          (THERMAL_TAU_30KM_S - THERMAL_TAU_GROUND_S) *
              (balloon_altitude_m / 30000.0);
    if (tau < 60.0)
      tau = 60.0;

    balloon_temperature_k +=
        (T_ambient_new - balloon_temperature_k) * (SIM_DT_S / tau);

    if (balloon_temperature_k < 100.0)
      balloon_temperature_k = 100.0;
    if (balloon_temperature_k > 400.0)
      balloon_temperature_k = 400.0;

    prev_ambient_pressure_pa = p_new;
  }
#endif

  /* A real latex balloon eventually bursts.  Stop the simulation cleanly
   * instead of letting an unvented failure case run forever. */
  if (balloon_volume_m3 >= BALLOON_BURST_VOLUME_M3)
    balloon_burst = 1;

  /* Convert back to the 1000x integer units used by the flight software. */
  pos = (int)lround(balloon_altitude_m * 1000.0);
  vel = (int)lround(ground_velocity_mps * 1000.0);
}

/* Diagnostic accessors for the CSV output. */
double TestSystem_HeliumMass(void) { return helium_mass_kg; }
double TestSystem_Volume(void) { return balloon_volume_m3; }
double TestSystem_Superpressure(void) { return superpressure_pa; }
double TestSystem_Temperature(void) { return balloon_temperature_k; }
double TestSystem_VentMassFlow(void) { return vent_mass_flow_kg_s; }
double TestSystem_Wind(void) { return wind_mps; }

int main(int argc, char **argv) {

  /* Optional first argument is an integer seed, for repeatable sweeps. */
  if (argc > 1)
    Rng_Seed(strtoull(argv[1], NULL, 10));
  else
    Rng_Seed((uint64_t)time(NULL));

  // -- START of application code in setup --
  /* Derive the filter coefficient from the time constant and timestep.
   * 60 s at a 0.5 s step gives alpha = 992. */
  int filter_alpha =
      (int)lround(1000.0 * exp(-SIM_DT_S / IIR_FILTER_TAU_S));
  if (filter_alpha > 999)
    filter_alpha = 999;
  ControlSystem_Init(filter_alpha);
  TestSystem_Init();
  // -- END of application code in setup --

  FILE *f = fopen("sim_output.csv", "w");
  if (f == NULL) {
    printf("Error opening file!\n");
    exit(1);
  }

  fprintf(f, "Time (s),Altitude (mm),Controller Output,Ascent Rate (mm/s),"
             "Filtered Ascent Rate (mm/s),Helium Mass (kg),Balloon Volume (m3),"
             "Superpressure (Pa),Balloon Temp (K),Vent Mass Flow (kg/s),"
             "Wind (m/s)\n");

  for (int step = 0; step <= SIMULATION_TIME_MAX * SIM_STEPS_PER_SECOND;
       step++) {
    double t = step * SIM_DT_S;
    int elapsed_s = (int)(t + 0.5);

    TestSystem_Update(ascent_rate_control, step);

    // -- START of application code in main() loop --

    /* Get measurement from system, calculate ascent rate, filter ascent_rate */
    altitude = pos;
    ascent_rate =
        (int)lround((double)(altitude - prev_altitude) / SIM_DT_S);
    prev_altitude = altitude;
    filtered_ascent_rate = IIRFirstOrder_Update(&iir, ascent_rate);

    altitude_control = 0;
    ascent_rate_control = 0;

    ControlSystem_Update(altitude, ascent_rate);

    // -- END of application code in main() loop --

    fprintf(f, "%.1f,%d,%d,%d,%d,%.6f,%.3f,%.2f,%.2f,%.6f,%.3f\n", t, altitude,
            ascent_rate_control, ascent_rate, filtered_ascent_rate,
            TestSystem_HeliumMass(), TestSystem_Volume(),
            TestSystem_Superpressure(), TestSystem_Temperature(),
            TestSystem_VentMassFlow(), TestSystem_Wind());

    if (balloon_burst) {
      printf("Balloon burst at %d m after %d min\n", altitude / 1000,
             elapsed_s / 60);
      break;
    }

    if (altitude > 35000 * 1000) {
      printf("Altitude limit reached\n");
      break;
    }

    if (altitude >= setpoint && target_altitude_reached == 0) {
      printf("Target altitude of %d m reached at %d min\n", setpoint / 1000,
             elapsed_s / 60);
      target_altitude_reached = 1;
    }

    if (step == 1 * 60 * 60 * SIM_STEPS_PER_SECOND)
      printf("Altitude at 1 hour: %d m\n", altitude / 1000);
    if (step == 2 * 60 * 60 * SIM_STEPS_PER_SECOND)
      printf("Altitude at 2 hours: %d m\n", altitude / 1000);
    if (step == 3 * 60 * 60 * SIM_STEPS_PER_SECOND)
      printf("Altitude at 3 hours: %d m\n", altitude / 1000);
    if (step == 4 * 60 * 60 * SIM_STEPS_PER_SECOND)
      printf("Altitude at 4 hours: %d m\n", altitude / 1000);
    if (step == 5 * 60 * 60 * SIM_STEPS_PER_SECOND)
      printf("Altitude at 5 hours: %d m\n", altitude / 1000);
  }

  printf("Total vent time: %.1f s\n", total_vent_time);

  fclose(f);

  return 0;
}

void ControlSystem_Init(int32_t filter) {
  IIRFirstOrder_Init(&iir, filter); // force initial ascent rate
  vent_pulse_accumulator_s = 0.0;

  for (int i = 0; i < 3000; i++)
    IIRFirstOrder_Update(&iir, 0);
}

int ControlSystem_Update(int altitude, int ascent_rate) {

  (void)ascent_rate; /* measurement is filtered before this call */

  /* Don't update control until above 3km */
  if (altitude < 3000 * 1000)
    return 0;

  /* Update position controller */
  altitude_control = (setpoint - altitude) / ALTITUDE_CONTROL_TIME_S;

  if (altitude_control < 0)
    altitude_control = 0;

  /* Shrink the deadband from its full value to its minimum near the target */
  int taper_m = (altitude - setpoint) / 1000 + FLOAT_TAPER_LEAD_M;
  if (taper_m < 0)
    taper_m = 0;
  if (taper_m > FLOAT_TAPER_M)
    taper_m = FLOAT_TAPER_M;
  int float_deadband =
      FLOAT_ASCENT_RATE_DEADBAND -
      (FLOAT_ASCENT_RATE_DEADBAND - FLOAT_ASCENT_RATE_MIN_DEADBAND) * taper_m /
          FLOAT_TAPER_M;

  int rate_error = filtered_ascent_rate - altitude_control;
  if (filtered_ascent_rate < float_deadband ||
      rate_error < VENT_RATE_ERROR_MIN_MMS) {
    vent_pulse_accumulator_s = 0.0;
    ascent_rate_control = 0;
    return ascent_rate_control;
  }

  double duty_cycle =
      0.5 * fmin(1.0, (double)rate_error / VENT_RATE_ERROR_FULL_DUTY_MMS);
  vent_pulse_accumulator_s += duty_cycle * SIM_DT_S;
  ascent_rate_control = 0;
  if (vent_pulse_accumulator_s >= SIM_DT_S) {
    vent_pulse_accumulator_s -= SIM_DT_S;
    ascent_rate_control = 1;
  }

  return ascent_rate_control;
}
