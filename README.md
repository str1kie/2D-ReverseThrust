# 🚀 2D Rigid-Body Rocket Propulsive Landing Simulation (3-DOF GNC)

A high-precision 2D rigid-body (3-DOF: x, y, θ) propulsive rocket landing simulator written in modern C++. This project models full translational and rotational flight dynamics, Thrust Vector Control (TVC), dynamic Suicide Burn (Hover Slam) ignition timing, atmospheric drag, wind shear disturbances, and cascaded Guidance, Navigation, and Control (GNC) loops.

---

## ✨ Key Features

* **3-DOF Rigid-Body Physics (`RK4` Integrator):**
  * Simulates horizontal position (x), altitude (y), and pitch attitude (θ) using a 4th-order Runge-Kutta numerical integrator (`dt = 0.01s`).
  * Dynamically updates vehicle mass and cylinder moment of inertia (\(I = \frac{1}{12}m(L^2 + 3R^2)\)) as propellant is consumed.
  * Interpolates exact ground contact (`stepFraction`) when y ≤ 0 for sub-timestep touchdown precision.

* **Realistic Propulsion & TVC Dynamics (`ThrustEngine`):**
  * Computes momentum thrust (\(\dot{m}v_e\)) plus pressure thrust (\((p_e - p_0)A_e\)) across varying atmospheric pressures.
  * Models engine ignition delay, throttle ramp-up/ramp-down rates, minimum stable throttle limits, and TVC gimbal angle/rate constraints.

* **Cascaded GNC Architecture (`GNCController`):**
  * **Dynamic Suicide Burn:** Predicts real-time stopping distance by forward-integrating mass depletion, aerodynamic drag, gravity, and engine ignition/ramp response time.
  * **Outer Guidance Loop:** Generates desired horizontal/vertical acceleration profiles and target pitch angles to steer toward `target_x`.
  * **Inner Attitude PD Controller:** Computes required TVC gimbal torque using natural frequency (\(\omega_n\)) and damping ratio (ζ) tuning, with feedforward compensation for aerodynamic pitching moments.

* **Environment & Disturbance Modeling:**
  * Exponential atmospheric density and pressure profiles (`scale height = 8500 m`) and altitude-varying gravity.
  * Altitude-dependent horizontal wind shear (`groundWind + windShear`) affecting relative airspeed, drag, and aerodynamic moments (CoP vs. CoM offset).

* **Automated Touchdown Evaluation & Telemetry:**
  * Evaluates landing success against strict structural criteria: vertical speed (≤ 2.5 m/s), horizontal speed (≤ 1.0 m/s), pitch angle (≤ 5°), and angular rate (≤ 3°/s).
  * Exports 19 high-resolution telemetry variables to `trajectory.csv` for post-flight analysis and visualization.

---

## 🛠️ Build & Run

### Prerequisites
* A C++17 (or newer) compiler (`g++`, `clang++`, or MSVC / Visual Studio)

### Compilation
```bash
g++ -O3 -std=c++17 main.cpp -o rocket_2d
```

### Execution
Run the compiled binary and enter the engine, vehicle, and environment parameters via standard input:
```bash
./rocket_2d
```

---

## 🧪 Example Input (Falcon 9 First-Stage Class)

You can copy and paste the following sample parameters directly into the console to test a full descent and landing sequence:

**1. Engine Parameters (8 values):**
```text
280 2820 80000 101325 0.65 0.4 0.3 0.2
```
*(Max fuel flow `280 kg/s`, exhaust velocity `2820 m/s`, exit pressure `80000 Pa`, sea-level pressure `101325 Pa`, nozzle area `0.65 m²`, min throttle `0.4`, ignition delay `0.3 s`, ramp time `0.2 s`)*

**2. Vehicle & Environment Parameters (21 values):**
```text
-150 2500 25 -140 12 0 25000 5500 9.80665 0.8 1.225 10.75 0 42 1.85 18.0 5.0 2.0 5.0 10.0 1000.0
```
*(Initial X `-150 m`, altitude `2500 m`, vx `25 m/s`, vy `-140 m/s`, pitch `12 deg`, omega `0 deg/s`, dry mass `25000 kg`, propellant `5500 kg`, gravity `9.80665 m/s²`, Cd `0.8`, air density `1.225 kg/m³`, ref area `10.75 m²`, target X `0 m`, length `42 m`, radius `1.85 m`, engine arm `18.0 m`, CoP offset `5.0 m`, normal force slope `2.0`, ground wind `5.0 m/s`, wind shear `10.0 m/s`, wind scale height `1000.0 m`)*

---

## 📊 Telemetry Output (`trajectory.csv`)

Upon completion, `trajectory.csv` is generated in the working directory with the following columns:

| Column | Description | Unit |
| :--- | :--- | :--- |
| `time_s` | Simulation elapsed time | s |
| `x_m`, `y_m` | Horizontal position and altitude | m |
| `vx_mps`, `vy_mps` | Horizontal and vertical velocity | m/s |
| `pitch_deg`, `omega_deg_s` | Vehicle pitch angle and angular velocity | deg, deg/s |
| `gimbal_deg`, `target_pitch_deg` | TVC nozzle gimbal angle and commanded pitch | deg |
| `wind_vx_mps` | Local horizontal wind speed at current altitude | m/s |
| `speed_mps` | Total inertial speed magnitude | m/s |
| `throttle_average` | Step-averaged engine throttle fraction | 0.0 - 1.0 |
| `mass_kg`, `propellant_kg` | Total vehicle mass and remaining propellant | kg |
| `ax_mps2`, `ay_mps2` | Horizontal and vertical acceleration | m/s² |
| `gravity_mps2` | Local gravitational acceleration | m/s² |
| `engine_ignited` | Engine firing status flag (`1` or `0`) | - |
| `stopping_distance_m` | Predicted vertical stopping distance | m |

---

## ⚠️ Modeling Assumptions & Limitations

* **Atmosphere:** Uses an isothermal exponential approximation rather than the full US Standard Atmosphere 1976 temperature lapse layers.
* **Control Hold:** Control commands (throttle and gimbal angle) are held constant across each RK4 integration step (Zero-Order Hold, `100 Hz`), matching digital flight computer behavior.
* **Engine Transients:** Ignition delay and linear throttle ramping are modeled, though complex turbopump spool dynamics and propellant sloshing are omitted.

---

## 🗺️ Future Roadmap

* [ ] Add terminal vertical alignment phase below 15m altitude to guarantee near-zero touchdown pitch under heavy crosswinds.
* [ ] Provide a Python (`matplotlib`) visualization script to animate rocket attitude, TVC gimbal motion, and trajectory plots from `trajectory.csv`.
* [ ] Extend the physics engine to a full **3D 6-DOF** rigid-body model using quaternion attitude representation.

---

## 📄 License

This project is open-source and available under the [MIT License](https://mit-license.org).
