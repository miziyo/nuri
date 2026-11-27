# 묶음 2 조사: Simscape Foundation 집중 블록과 공개 검증 문제 (2026-11-27)

이 문서는 검수 에이전트의 조사 원본이다 (영어). 묶음 2 명세를 쓸 때 블록 식과 기본값, 검증 문제를 여기서 가져온다.
범위 결정 (2026-11-27, 검수 에이전트): Foundation 기계 직선·회전·기구, 자기, 열, 신호 블록에 Driveline의 Simple Gear와 Rack & Pinion을 넣는다. 두 Driveline 블록은 소스가 암호화되어 있으므로 공개 문서의 식으로 만들고 Simscape를 블랙박스로 돌린 결과와 비교한다. 마찰과 멈춤 벽은 묶음 3이다.


Scope: (a) mechanical translational, (b) mechanical rotational, (c) magnetic, (d) thermal lumped, (e) physical signal utilities, (f) gears. Research only. No file in the Nuri repository was changed.

Sources of block data:
- Local MATLAB R2026a Simscape `.ssc` sources under `C:\Program Files\MATLAB\R2026a\toolbox\physmod\simscape\library\m\+foundation` (read with the shell).
- Driveline block defaults read with MATLAB `get_param` on `sdl_lib` (read-only, library loaded, not saved).
- Equations marked "(src)" come from the `.ssc` text. Equations marked "(derived)" are my algebra, not from a source.

---

## 1. Block list per domain

### 1a. Mechanical translational
Library path: `foundation.mechanical.translational` (folder `+mechanical/+translational`)

| Block | Defaults | Governing equations (src) |
|---|---|---|
| mass | mass = 1 kg; num_ports = one | `f == mass*der(v)`; `v == M.v` (src) |
| spring | spr_rate = 1000 N/m | `v == der(x)`; `f == spr_rate*x`; energy 0.5*k*x^2 (src) |
| damper | D = 100 N*s/m | `f == D*v` (src) |
| inerter | B = 1 kg | `v == R.v - C.v`; `f == B*der(v)` (src) |
| friction | brkwy_frc 25 N; brkwy_vel 0.1 m/s; Col_frc 20 N; visc_coef 100 N*s/m | `f == visc*v + static_scale*(v/static_thr)*exp(-(v/static_thr)^2) + Col_frc*tanh(v/Col_thr)`; static_scale = sqrt(2e)*(brkwy_frc-Col_frc); static_thr = sqrt(2)*brkwy_vel; Col_thr = brkwy_vel/10 (src) |
| hardstop | upper_bnd 0.1 m; lower_bnd -0.1 m; model = smooth; stiff_up = stiff_low = 1e6 N/m; D_up = D_low = 150 N*s/m; transition 0.1 mm; coeff_rest 0.7; v_tol 1e-3 m/s; f_tol 1e-3 N | smooth model: spring-damper force with cubic blend over `transition`; modechart model: impact with `coeff_rest` (src) |
| free_end, reference, branch, translational | port and reference blocks | `v == R.v - C.v` style connections (src) |

Mechanisms (library path `foundation.mechanical.mechanisms`, folder `+mechanical/+mechanisms`):

| Block | Defaults | Equations (src) |
|---|---|---|
| gear_box | ratio = 5 (1); t_in, t_out | `t_out == -ratio*t_in`; `S.w == ratio*O.w` (src) |
| wheel_axle | R = 0.05 m; orientation | `t + orient*R*f == 0`; `P.v - orient*R*A.w == 0` (src) |
| lever | arm_AC = 0.1 m; arm_BC = 0.1 m | `C.v == k_AC*A.v + k_BC*B.v`; k_AC = arm_BC/(arm_AC+arm_BC); k_BC = arm_AC/(arm_AC+arm_BC) (src) |
| slider_crank | (in folder; not read) | not read |

Note: gear_box and wheel_axle are in `+mechanical/+mechanisms`. A second copy of wheel_axle and cam_follower is in `+mechanisms`.

### 1b. Mechanical rotational
Library path: `foundation.mechanical.rotational` (folder `+mechanical/+rotational`)

| Block | Defaults | Equations (src) |
|---|---|---|
| inertia | inertia = 0.01 kg*m^2 | `t == inertia*der(w)`; `w == I.w`; ports I, J (src) |
| spring | spr_rate = 10 N*m/rad | `w == der(phi)`; `t == spr_rate*phi` (src) |
| damper | D = 0.001 N*m*s/rad | `t == D*w` (src) |
| friction | brkwy_trq 25 N*m; brkwy_vel 0.1 rad/s; Col_trq 20 N*m; visc_coef 0.001 N*m*s/rad | same form as translational friction with torque and angular velocity (src) |
| inerter | B = 1 kg*m^2 | `w == R.w - C.w`; `t == B*der(w)` (src) |
| hardstop, free_end, branch, reference | angle limit blocks | (not all read) |

Also in `+rotational/+elements`: `inerter` (src read). Sensors/sources in `+rotational` are not read.

### 1c. Magnetic
Library path: `foundation.magnetic.elements` (folder `+magnetic/+elements`)

| Block | Defaults | Equations (src) |
|---|---|---|
| fundamental_reluctance | R = 8e4 1/H | `mmf == R*phi`; energy 0.5*R*phi^2 (src) |
| reluctance | g = 1 mm; CSA = 0.01 m^2; mur = 1 | R = g/(mu0*mur*CSA); `mmf == R*phi` (src) |
| permanent_magnet | a = 25 mm^2; l = 0.02 m; remanent parameterization brAndMu; muR = 1.05; bR = 1.2 T; hC = bR/muR/mu0 | `B == B0 + mu*H`; `phi == a*B`; `mmf == l*H` (src) |
| electromagnetic_converter | Nw = 1 turn | `v == p.v - n.v`; `mmf == N.mmf - S.mmf`; `mmf == Nw*i`; `der(phi) == -v/Nw` (Faraday, src) |
| variable_reluctance, reluctance_force_actuator | not read | not read |

### 1d. Thermal (lumped)
Library path: `foundation.thermal.elements` (folder `+thermal/+elements`)

| Block | Defaults | Equations (src) |
|---|---|---|
| mass | mass = 1 kg; sp_heat = 447 J/(kg*K); mass_type constant | `Q == mass*sp_heat*der(T)` (src) |
| resistance | resistance = 1 K/W | `T == resistance*Q` (src) |
| convection | area = 1e-4 m^2; heat_tr_coeff = 20 W/(m^2*K); constant or variable | `Q == area*heat_tr_coeff*T` (src) |
| conduction | area = 1e-4 m^2; thickness = 0.1 m; th_cond = 401 W/(m*K); planar or cylindrical; constant, variable, or tabulated | `cond_length = area/thickness` (planar); `cond_length = 2*pi*L/log(d_out/d_in)` (cylindrical) (src) |
| radiation | area = 1e-4 m^2; rad_tr_coeff = 4e-8 W/(m^2*K^4) | `Q == area*rad_tr_coeff*(A.T^2+B.T^2)*abs(A.T+B.T)*(A.T-B.T)` (src) |
| infinite_thermal_resistance, perfect_insulator, variable_resistance | not read | not read |

Note: the convection block has the same block names as the Foundation thermal library. Check the names before mapping to the Nuri block set.

### 1e. Physical signal utilities
Source folder: `physical_signal_legacy\+foundation\+physical_signal`. The listing below is the legacy package. The current library may differ, so verify before mapping.

| Subfolder | Blocks |
|---|---|
| +functions | add, subtract, product, divide, gain, math_function |
| +linear | integrator |
| +nonlinear | abs, ceil, floor, fix, round, sign, dead_zone, saturation, max, min, controlled_switch |
| +lookup_tables | one_dimensional, two_dimensional, three_dimensional, four_dimensional |
| +delays | constant_delay, variable_delay |
| +discrete | asynchronous_sample_and_hold (and _init, _pre), hit_crossing |
| +periodic_operators | RMS, constant_offset, harmonic_estimator_amplitude_phase, harmonic_estimator_real_imag |
| +sources | constant, counter, random_number, repeating_sequence, uniform_random_number |
| +sinks | terminator |

Signal sources and utilities in `+foundation\+signal` (not physical signal) are also present: sources (constant, ramp, sine_wave, step, counter, random), nonlinear, linear, delays, discrete, periodic, sinks, and `signal_specification`.

### 1f. Gears
Simple gear, Rack & Pinion, and Simple Gear with Variable Efficiency are NOT in the Foundation library. They are in Driveline (`sdl_lib/Gears/...`). The Foundation library has only `gear_box`.

Driveline defaults read with `get_param` (MATLAB R2026a):

Simple Gear (`sdl_lib/Gears/Simple Gear`):

| Parameter | Default |
|---|---|
| ratio | 2 |
| rotation_direction | sdl.enum.shaftOutputDirection.opposite |
| friction_model | sdl.enum.gear_efficiencies_load.off |
| T_noload | 0.1 N*m |
| T_nom | 5 N*m |
| efficiency_nom | 0.8 |
| enable_backlash | false |
| backlash_distance | 1e-3 m |
| backlash_stiffness | 1e6 |
| backlash_damping | 1e3 |
| hardstop_model | simscape.enum.hardstop.smooth |
| transition | 1e-4 |
| coeff_rest | 0.7 |
| v_tol | 1e-3 m/s |
| f_tol | 1e-3 N |
| tau | 0.1 s |
| mu_visc | [0, 0] |
| thermal_mass | 50 J/K |
| temperature_specify | off |
| w_thr | 0.01 |
| pwr_thr | 1e-3 |

Rack & Pinion (`sdl_lib/Gears/Rotational-Translational/Rack & Pinion`):

| Parameter | Default (value only; unit not checked) |
|---|---|
| param | sdl.enum.rackPinionParameters.radius |
| radius | 100 (unit not checked; likely mm) |
| n_teeth | 20 |
| x_tooth | 5 |
| rack_direction_sign | sdl.enum.pinionDirection.positive |
| friction_model | sdl.enum.gear_friction.none |
| efficiency | 0.8 |
| efficiency_TLU | [0.95, 0.9, 0.85] at temperature_TLU [280, 300, 320] K |
| pwr_thr | 1e-3 |
| mu_visc_P, mu_visc_R | 0, 0 |
| thermal_mass | 50 |
| temperature | 300 K |

Equations for Simple Gear and Rack & Pinion are NOT read. The `.sscp` files are encrypted. Public Driveline documentation pages (https://www.mathworks.com/help/sdl/ref/rackpinion.html) can give the equations. I did not fetch these.

Dependent state reduction (bundle 2 numerical feature), derived by me, not from a source:
- Two inertias on one node: `J_eq = J1 + J2` (derived).
- Gear-coupled inertias with ratio `N`: `J_eq = J1 + J2/N^2` referred to the input shaft (derived).
- Parallel capacitors: `C_eq = C1 + C2` (derived).
- Rigid mass on one node: `M_eq = m1 + m2` (derived).

---

## 2. Public verification problems

| # | Name | Source | Quantity compared | Reference value / analytic? | Blocks used |
|---|---|---|---|---|---|
| 1 | MSL Oscillator (Mechanics.Translational.Examples) | https://simulationresearch.lbl.gov/modelica/releases/msl/3.2/help/Modelica_Mechanics_Translational_Examples.html | Position of mass under sine force at resonance | Stated: m = 1 kg, c = 1e4 N/m, d = 10 N*s/m, forcing 15.9155 Hz. Analytic: omega_n = sqrt(c/m) = 100 rad/s. No published result file found. | mass, spring, damper, sine source |
| 2 | MSL Damper example (variants) | same page | Damped motion of masses m = 1 kg, starting s = 3 m, v = 10 m/s; spring c = 1, d = 25 | Analytic ODE solvable (linear); no published result file found | mass, damper, spring, springDamper |
| 3 | MSL Friction example (MassWithStopAndFriction) | same page | Stick-slip with stop limits | No analytic; reference only from MSL | mass, friction, hardstop/stop, spring, sine force |
| 4 | MSL HeatLosses example | same page | Dissipated power converted to heat flow | No analytic; check thermal energy balance | mass, spring damper, brake, convection |
| 5 | MSL SignConvention example | same page | v = 1 m/s and s = 0.5 m at t = 1 s, a = 1 m/s^2 | Analytic (from m = 1 kg, F = 1 N) | mass, force source |
| 6 | MSL InitialConditions example | same page | Rest state of spring chain with initial lengths | Analytic (static equilibrium) | mass, spring, springDamper |
| 7 | MSL ElastoGap example | same page | Eigenfrequency change of coupled masses | Analytic (linear system, if gap not closed) | mass, elastoGap, spring |
| 8 | MSL Brake example | same page | Stop time of a mass under brake force | Analytic (constant deceleration fn_max/m = 1 m/s^2 after 0.1 s) | mass, brake, sine/step source |
| 9 | MSL Rotational FirstGrounded | https://simulationresearch.lbl.gov/modelica/releases/msl/3.2/help/Modelica_Mechanics_Rotational_Examples.html | Rotational speed of load inertia through gearbox | No published result file found | inertia, gear_box (ideal gear), spring, sine torque source |
| 10 | MSL Rotational First, LossyGearDemo1, SimpleGearShift, Backlash, CoupledClutches | same page | Speed/torque response | Not checked numerically | inertia, gear, clutch, backlash |
| 11 | MSL Thermal TwoMasses | https://simulationresearch.lbl.gov/modelica/releases/msl/3.2/help/Modelica_Thermal_HeatTransfer_Examples.html | Temperature of two masses joined by conduction | No analytic result given on the page; analytic for two-capacitor RC ladder can be derived | thermal mass, conduction, ThermalConductor |
| 12 | MSL Thermal Motor | same page | Temperature of motor with convection | No analytic result found | thermal mass, convection, heat source |
| 13 | MSL Magnetic SolenoidActuator, MovingCoilActuator, Hysteresis | https://doc.modelica.org/Modelica%203.2.3/Resources/helpMapleSim/Magnetic/FluxTubes/Examples/index.html | Flux and force vs time | No analytic; compare with published plots only | reluctance, permanent_magnet, electromagnetic_converter (FluxTubes components) |
| 14 | MSL FluxTubes BasicExamples (QuadraticCoreAirgap, ToroidalCoreAirgap) | https://doc.modelica.org/Modelica%204.0.0/Resources/helpDymola/Modelica_Magnetic_FluxTubes_Examples_BasicExamples.html | Magnetic flux with air gap | Analytic: R = g/(mu0*mu_r*A); flux = mmf/R (derived from the block equation) | reluctance |
| 15 | MathWorks "Creating and Simulating a Simple Model" | https://www.mathworks.com/help/simscape/ug/creating-and-simulating-a-simple-model.html | Mass displacement under step force | Analytic: 1-DOF m x'' + c x' + k x = F; closed form | mass, spring, damper, force source |
| 16 | MathWorks "Mass-Spring-Damper in Simulink and Simscape" | https://ch.mathworks.com/help/simscape/ug/mass-spring-damper-in-simulink-and-simscape.html | Comparison with Simulink input/output model | Two models compared; same result expected | mass, spring, damper |
| 17 | MathWorks "Initialize Variables for a Mass-Spring-Damper System" | https://www.mathworks.com/help/simscape/ug/initialize-variables-for-a-mass-spring-damper-system.html | Free decay from initial spring deformation | Analytic: x(t) = x0 e^{-zeta w t}(...) for damped free vibration | mass, spring, damper |
| 18 | MathWorks "Mechanical System with Translational Friction" | https://www.mathworks.com/help/simscape/ug/mechanical-system-with-translational-friction.html | Mass velocity with Stribeck/Coulomb friction | No analytic | mass, friction, velocity source |
| 19 | MathWorks Driveline rack and pinion | https://www.mathworks.com/help/sdl/ref/rackpinion.html | Rack velocity vs pinion speed | Analytic: v = r*omega (ideal) | Rack & Pinion |
| 20 | Ansys VM-WB-MECH-014 (harmonic response, 1-DOF) | https://ansyshelp.ansys.com/public/Views/Secured/corp/v252/en/wb_vm/wbvt_VM-WB-MECH-014.html | Peak amplitude and phase vs damping | Yes (textbook closed form, cited as "any vibration book"); not a lumped-block model in Ansys | spring, mass, damper (Ansys, not Simscape) |
| 21 | Ansys VM-LSDYNA-WB-001 (step response, Thomson) | https://ansyshelp.ansys.com/public/Views/Secured/corp/v242/en/lsdyna_vm/vm-lsdyna-wb-001.html | Peak displacement of mass | Yes, closed form in Thomson, Vibration Theory and Applications | spring, mass |
| 22 | Ansys VM-LSDYNA-SOLVE-049 (natural frequency) | https://ansyshelp.ansys.com/public/Views/Secured/corp/v261/en/lsdyna_vm/vm-lsdyna-solve-049.html | Natural frequency of spring-mass | Yes, analytic omega_n = sqrt(k/m) | spring, mass. Cross-references MAPDL VM45 (not checked). |
| 23 | ARGESIM C07 Constrained Pendulum | https://www.argesim.org/benchmarks/c07 (not fetched; SNE page only lists the title) | Pendulum motion | Reference solution in ARGESIM report; mechanical multibody, not pure lumped 1D | Not Foundation 1D. Likely out of scope. |
| 24 | ARGESIM C03 Generalized Class-E Amplifier | SNE benchmarks page | Electrical | Electrical, out of scope for this bundle | electrical |

ARGESIM notes: the SNE benchmarks page (https://www.sne-journal.org/benchmarks) lists C01 to C21, CP, and C22, but no C23. Titles only; no classification. Titles that may be 0D/1D lumped mechanical or thermal: C07 (Constrained Pendulum, probably multibody), C21 (State Events and Structural-dynamic Systems, possibly lumped), C05 (Two State Model, unclear). None is clearly a lumped thermal or magnetic problem. Each comparison page on argesim.org must be read to confirm.

Gaps: no published MSL reference-result files were found in the search. The MSL regression reference results live in the MSL repository (`Resources/ReferenceResults`) and were not fetched. OpenModelica can run MSL examples but was not used here.

---

## 3. Suggested task ordering (a few files each)

1. **Block set and translational core.** Files: mass, spring, damper, inerter, friction, hardstop (translational). Tests: problems 1, 5, 15, 17 (analytic 1-DOF).
2. **Rotational core and mechanisms.** Files: inertia, spring, damper, friction, inerter (rotational); gear_box; lever; wheel_axle. Tests: problems 9, 19-analytic (ideal gear ratio), 22 (natural frequency).
3. **Dependent state reduction.** Files: rigid node merge, gear-coupled inertia reduction, parallel capacitor reduction. Tests: derived analytic cases (two inertias, gear ratio 2 and 5, two capacitors) and problem 1 with two masses on one node.
4. **Thermal lumped.** Files: thermal mass, resistance, convection, conduction (planar, cylindrical), radiation. Tests: problem 11 (TwoMasses) with analytic RC ladder; problem 12.
5. **Magnetic.** Files: fundamental reluctance, reluctance, permanent magnet, electromagnetic converter. Tests: problem 14 analytic flux; problem 13 (published plots).
6. **Physical signal utilities.** Files: add, subtract, product, divide, gain, integrator, nonlinear set, lookup tables, sources. Tests: unit tests against closed-form outputs.
7. **Driveline gears (if in scope).** Files: Simple Gear, Rack & Pinion, simple gear with variable efficiency. Tests: problem 19 and efficiency defaults (ratio 2, efficiency 0.8). Equations must be fetched from the MathWorks reference page first, because the `.sscp` source is encrypted.

Open items for the user:
- Confirm whether Simple Gear and Rack & Pinion (Driveline) are in Bundle 2 scope. They are not Foundation blocks.
- Confirm the unit of Rack & Pinion `radius` (value 100).
- Equations for Simple Gear and Rack & Pinion are not yet confirmed.
- Not checked: slider_crank, variable_reluctance, reluctance_force_actuator, thermal variable_resistance, hardstop modechart equations in detail.
