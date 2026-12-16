# Formula Bharat EV Lap Time Simulator & Energy Budget Tool

A point-mass quasi-steady-state lap time simulator and 22 km Endurance energy budget tool for an electric Formula Student vehicle, built from scratch in MATLAB and Simulink.

---

## Repository Structure

```text
lap_sim_v1/
├── README.md
├── images/
│   ├── stage1_speed_profile.png
│   ├── stage2_telemetry.png
│   ├── stage2_speed_profile.png
│   ├── stage2_tractive_effort.png
│   └── stage3_battery_energy.png
├── stage1/
│   ├── params.m             # Baseline vehicle & track parameters (217 kg)
│   ├── acc75.m              # 75 m acceleration event solver (time domain)
│   ├── ckt.m                # Geometrically closed 2D track generator
│   └── lapsim_ckt.m         # Distance-domain forward/backward lap solver
├── stage2/
│   ├── params.m             # Baseline vehicle (217 kg) + motor/drivetrain specs
│   └── lapsim_stage2.m      # Motor torque-speed curve & redline-capped lap solver
└── stage3/
    ├── params.m             # Updated vehicle (265 kg), efficiency, regen & battery specs
    ├── lapsim_stage3.m      # Battery power, regen recovery & 22 km Endurance budget
    └── lapsim_stage3_sim.slx # Time-domain Simulink powertrain & battery model
```

---

## Stage 1: Point-Mass Quasi-Steady-State Lap Simulator

**What it models:**
* Distance-domain forward (acceleration) and backward (braking) pass solver using an idealized motor ($F_{\text{motor}} = P/v$) and constant tyre grip ($\mu = 1.4$).
* Verified against hand calculations on a 75 m straight (`acc75.m`), 9 m skidpad, and a closed 333.4 m multi-corner circuit (`ckt.m`, `lapsim_ckt.m`).

![Stage 1 Speed Profile](images/stage1_speed_profile.png)

**How to run Stage 1:**
```matlab
cd('C:\MATLAB\lapsim\stage1')
acc75        % Runs 75 m acceleration event
lapsim_ckt   % Runs closed-circuit flying lap & 2D speed map
```

---

## Stage 2: Motor Torque–Speed Curve & Drivetrain Gearing

**What it models:**
* Replaces the ideal $P/v$ motor with a realistic electric motor envelope: constant torque ($230\text{ N}\cdot\text{m}$) up to base speed, followed by constant power ($80\text{ kW}$) up to a $5500\text{ RPM}$ redline.
* Incorporates final drive gear ratio ($G = 3.5$), tyre radius ($0.203\text{ m}$), drivetrain efficiency ($92\%$), and baseline mass ($217\text{ kg}$).
* **Flying lap result:** `17.982 s` with a `33.41 m/s` redline plateau on the main straight.

### 2D Telemetry Map
![Stage 2 Telemetry](images/stage2_telemetry.png)

### Acceleration & Speed Profile
![Stage 2 Speed Profile](images/stage2_speed_profile.png)

### Motor Tractive Effort & Gear Ratio Curve
![Stage 2 Tractive Effort](images/stage2_tractive_effort.png)

**How to run Stage 2:**
```matlab
cd('C:\MATLAB\lapsim\stage2')
lapsim_stage2
```

---

## Stage 3: Battery Energy Consumption, Regen Braking & 22 km Endurance Sizing

**What it models:**
* Updates total vehicle + driver mass to **$265\text{ kg}$** (accounting for the `18.034 s` lap time compared to Stage 2's `17.982 s`).
* Integrates electrical battery power over each step of the flying lap, accounting for drivetrain ($92\%$), motor ($94\%$), and inverter ($96\%$) efficiencies.
* Models regenerative braking capped by brake-bias fraction ($50\%$), driven traction, motor torque, and BMS charging power limit ($40\text{ kW}$).
* Scales single-lap energy to the **22 km Formula Bharat Endurance** distance (`65.99 laps`).

**Key Results (`lapsim_stage3.m`):**
| Metric | Value |
| :--- | :--- |
| Flying Lap Time (`265 kg`) | `18.034 s` |
| Drive Energy / Lap | `115.82 Wh` |
| Regen Energy / Lap | `27.12 Wh` (`23.4%` recovered) |
| Net Energy / Lap | `88.70 Wh` (`0.089 kWh`) |
| 22 km Endurance Net Energy | `5.85 kWh` |
| Remaining SoC (7.5 kWh Pack) | `22.0%` |

![Stage 3 Battery Power and Energy](images/stage3_battery_energy.png)

**How to run Stage 3 (MATLAB):**
```matlab
cd('C:\MATLAB\lapsim\stage3')
lapsim_stage3
```

**How to run Stage 3 (Simulink):**
1. Run `lapsim_stage3` first, then prepare the time-domain input in the Command Window:
   ```matlab
   t_sim       = [0, cumsum(dt_step)]';
   v_sim       = v_lap';
   sim_v_input = [t_sim, v_sim];
   T_end       = t_sim(end);
   ```
2. Open and run `lapsim_stage3_sim.slx` in Simulink.

---

## Prerequisites
* MATLAB (R2022b or later recommended)
* Simulink (for Stage 3 `.slx` model)
* No additional toolboxes (Vehicle Dynamics Blockset is not required)
````[cite: 2]
