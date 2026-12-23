# Driveline 엔진 부품 (작업 209): Exhaust Manifold Thermal, Ignition Trigger, Bearing, Piston, Piston Engine.
# 식과 기본값은 `.ssc`·문서 식 (PC 원본, 저장소에 올리지 않음)을 우리 기호로 다시 쓴 것이다.

"""
    ExhaustManifoldThermal(; inputs=1, ambient_temperature_K=298.15, area_m2=π 0.75², mass_kg=5,
        specific_heat_J_kg_K=100, gas_time_constant_s=10, convection_W_m2_K=100, radiation_factor=0.3,
        stefan_boltzmann=5.7e-8, initial_temperature_K=ambient_temperature_K)

Simscape Driveline Exhaust Manifold Thermal. 포트가 없고, 입력은 실린더 배기 열 흐름 Q₁…Q_n [W],
출력은 배기 다기관 온도 T [K]다. 상태는 지연 열 흐름 Q와 T이고

    dQ/dt = (Σ Qᵢ − Q) / k_gas
    M C dT/dt = Q − S [h (T − T_amb) + k_rad σ (T⁴ − T_amb⁴)]

이다. Q는 0에서 시작한다.
"""
struct ExhaustManifoldThermal <: Component
    inputs::Int
    ambient_temperature_K::Float64
    area_m2::Float64
    heat_capacity_J_K::Float64
    gas_time_constant_s::Float64
    convection_W_m2_K::Float64
    radiation_coefficient::Float64
    initial_temperature_K::Float64

    function ExhaustManifoldThermal(; inputs=1, ambient_temperature_K=298.15, area_m2=pi * 0.75^2, mass_kg=5,
                                    specific_heat_J_kg_K=100, gas_time_constant_s=10, convection_W_m2_K=100,
                                    radiation_factor=0.3, stefan_boltzmann=5.7e-8,
                                    initial_temperature_K=ambient_temperature_K)
        if inputs < 1
            throw(ArgumentError("inputs must be at least 1"))
        end
        ambient_temperature_K = checked_positive_parameter(ambient_temperature_K, :ambient_temperature_K)
        heat_capacity = checked_positive_parameter(mass_kg, :mass_kg) *
                        checked_positive_parameter(specific_heat_J_kg_K, :specific_heat_J_kg_K)
        radiation = checked_nonnegative_parameter(radiation_factor, :radiation_factor) *
                    checked_nonnegative_parameter(stefan_boltzmann, :stefan_boltzmann)
        return new(Int(inputs), ambient_temperature_K, checked_positive_parameter(area_m2, :area_m2), heat_capacity,
            checked_positive_parameter(gas_time_constant_s, :gas_time_constant_s),
            checked_nonnegative_parameter(convection_W_m2_K, :convection_W_m2_K), radiation,
            checked_positive_parameter(initial_temperature_K, :initial_temperature_K))
    end
end

port_domains(::ExhaustManifoldThermal) = ()
component_states(::ExhaustManifoldThermal) = 2
component_inputs(exhaust::ExhaustManifoldThermal) = exhaust.inputs
component_outputs(::ExhaustManifoldThermal) = 1
is_linear(::ExhaustManifoldThermal) = false
initial_states(exhaust::ExhaustManifoldThermal) = [0.0, exhaust.initial_temperature_K]

@inline evaluate!(residual, jacobian, ::ExhaustManifoldThermal, view, point, mode) = nothing

@inline function state_derivatives!(dx, exhaust::ExhaustManifoldThermal, view, point, mode)
    heat_in_W = sum(input(point, view, k) for k in 1:exhaust.inputs)
    heat_W = state(point, view, 1)
    temperature_K = state(point, view, 2)
    ambient_K = exhaust.ambient_temperature_K
    loss_W = exhaust.area_m2 * (exhaust.convection_W_m2_K * (temperature_K - ambient_K) +
                                exhaust.radiation_coefficient * (temperature_K^4 - ambient_K^4))
    dx[view.states[1]] = (heat_in_W - heat_W) / exhaust.gas_time_constant_s
    dx[view.states[2]] = (heat_W - loss_W) / exhaust.heat_capacity_J_K
    return nothing
end

@inline function component_outputs!(y, ::ExhaustManifoldThermal, view, point, mode)
    y[view.outputs[1]] = state(point, view, 2)
    return nothing
end

"""
    IgnitionTrigger(; cylinders=1)

Simscape Driveline Ignition Trigger. 포트가 없고, 입력은 (Sw, crkpos₁…crkpos_n [°], SA [°]),
출력은 실린더별 점화 신호 fire₁…fire_n (0 또는 1)이다. 점화 각은 spa = 360 − SA다.

- Sw > 0.5이고 crkposᵢ가 spa를 위로 지나면 fireᵢ = 1이다.
- 1기통은 crkpos₁이 540°를 위로 지나면 fire₁ = 0이다.
- 여러 기통은 점화한 실린더가 다른 실린더 하나를 끈다: 2기통 1↔2, 3기통 1→3, 2→1, 3→2,
  4기통 1→3, 2→4, 3→1, 4→2.
- Sw가 0.5 아래로 내려가면 모두 0이다.

모드는 fire 비트 Σ fireᵢ 2^(i−1)와 지남 비트 Σ passedᵢ 2^(i+3)의 합이다. 지남 비트가 0이면 감시 함수는
crkposᵢ − spa이고, 0을 지나면 점화하고 지남 비트를 켠다. 지남 비트가 1이면 감시 함수는 spa − crkposᵢ이고,
크랭크 각이 720 → 0으로 감겨 양수가 되면 지남 비트를 끈다. 점화는 crkposᵢ < spa + 0.1° 창 안에서만 한다
(원본 판정). 그래서 시작할 때 이미 spa를 지난 실린더는 점화하지 않고 지남 비트만 켠다.
"""
struct IgnitionTrigger <: Component
    cylinders::Int
    clears::Vector{Int}

    function IgnitionTrigger(; cylinders=1)
        if cylinders ∉ (1, 2, 3, 4)
            throw(ArgumentError("cylinders must be 1, 2, 3 or 4"))
        end
        clears = ([0], [2, 1], [3, 1, 2], [3, 4, 1, 2])[cylinders]
        return new(Int(cylinders), clears)
    end
end

port_domains(::IgnitionTrigger) = ()
component_inputs(trigger::IgnitionTrigger) = trigger.cylinders + 2
component_outputs(trigger::IgnitionTrigger) = trigger.cylinders
component_guards(trigger::IgnitionTrigger) = trigger.cylinders + 2
guard_directions(trigger::IgnitionTrigger) = ntuple(_ -> 1, trigger.cylinders + 2)
is_linear(::IgnitionTrigger) = false

@inline evaluate!(residual, jacobian, ::IgnitionTrigger, view, point, mode) = nothing

# 실린더 k의 지남 비트 (bit k + 3).
@inline ignition_passed_bit(k) = 1 << (k + 3)

@inline function guards!(guard_values, trigger::IgnitionTrigger, view, point, mode)
    n = trigger.cylinders
    spark_angle_deg = 360 - input(point, view, n + 2)
    for k in 1:n
        crank_deg = input(point, view, k + 1)
        if mode & ignition_passed_bit(k) == 0
            guard_values[view.guards[k]] = crank_deg - spark_angle_deg
        else
            guard_values[view.guards[k]] = spark_angle_deg - crank_deg
        end
    end
    # 1기통 끄기 (540°)와 Sw 끄기.
    guard_values[view.guards[n + 1]] = n == 1 ? input(point, view, 2) - 540.0 : -1.0
    guard_values[view.guards[n + 2]] = 0.5 - input(point, view, 1)
    return nothing
end

function next_mode(trigger::IgnitionTrigger, mode, guard, view, point)
    n = trigger.cylinders
    if guard == n + 2
        # Sw 끄기: fire 비트만 끈다.
        return mode & ~((1 << n) - 1)
    elseif guard == n + 1
        return mode & ~1
    end
    passed = ignition_passed_bit(guard)
    if mode & passed != 0
        # 크랭크 각이 감겨 spa 아래로 돌아왔다.
        return mode & ~passed
    end
    mode = mode | passed
    spark_angle_deg = 360 - input(point, view, n + 2)
    crank_deg = input(point, view, guard + 1)
    if input(point, view, 1) <= 0.5 || crank_deg >= spark_angle_deg + 0.1
        return mode
    end
    fired = mode | (1 << (guard - 1))
    cleared = trigger.clears[guard]
    return cleared == 0 ? fired : fired & ~(1 << (cleared - 1))
end

@inline function component_outputs!(y, trigger::IgnitionTrigger, view, point, mode)
    for k in 1:trigger.cylinders
        y[view.outputs[k]] = Float64((mode >> (k - 1)) & 1)
    end
    return nothing
end

"""
    Bearing(; bearing_type=:ball_roller, radius_m=0.03, load=:constant, load_N=10, friction=:constant,
        friction_coefficient=0.002, speed_breakpoints_rpm=[10, 2500, 5000, 10000, 25000],
        friction_values=[0.004, 0.001, 0.0005, 0.00025, 0.000125], speed_threshold_rev_s=1e-3,
        force_threshold_N=1e-3, journal_length_m=0.1, oil_viscosity_Pa_s=0.29, minimum_friction=0.002,
        hersey_scale_rev=7.2519e-8)

Simscape Driveline Bearing. 포트 (B, C) 회전이고 B가 C에 대해 ω = ω_B − ω_C로 돌 때 마찰 토크

    τ = μ F r tanh(4 ω / ω_th),  ω_th = 2π × speed_threshold_rev_s

가 B에서 C로 흐른다 (감쇠기와 같은 방향). 하중 F는 고정값이거나 (load=:variable) 입력 F_in에서
F = √(F_in² + F_th²)다. 마찰 계수 μ:

- 구름 (bearing_type=:ball_roller): friction=:constant면 상수, :table이면 |ω| [rpm]의 선형 표 (선형 외삽).
- 저널 (bearing_type=:journal): P = F / (2 r l), Hersey 수 H = μ_oil |ω| / P (ω [rev/s]),
  μ = μ_min g(H/K). g는 Stribeck 정규화 표 9점 선형 보간·외삽이다.

tanh 인자 4는 문서에서 확인하지 못한 가정이다. Simscape의 출력 포트 F (B와 같은 축)는 B 마디에 잇는다.
"""
struct Bearing <: Component
    journal::Bool
    radius_m::Float64
    variable_load::Bool
    load_N::Float64
    friction_table::Union{Nothing, TabulatedCurve}
    friction_coefficient::Float64
    speed_threshold_rad_s::Float64
    force_threshold_N::Float64
    journal_length_m::Float64
    oil_viscosity_Pa_s::Float64
    minimum_friction::Float64
    hersey_scale_rev::Float64
    stribeck::TabulatedCurve

    function Bearing(; bearing_type=:ball_roller, radius_m=0.03, load=:constant, load_N=10, friction=:constant,
                     friction_coefficient=0.002, speed_breakpoints_rpm=[10, 2500, 5000, 10000, 25000],
                     friction_values=[0.004, 0.001, 0.0005, 0.00025, 0.000125], speed_threshold_rev_s=1e-3,
                     force_threshold_N=1e-3, journal_length_m=0.1, oil_viscosity_Pa_s=0.29,
                     minimum_friction=0.002, hersey_scale_rev=7.2519e-8)
        if bearing_type ∉ (:ball_roller, :journal)
            throw(ArgumentError("bearing_type must be :ball_roller or :journal"))
        end
        if load ∉ (:constant, :variable)
            throw(ArgumentError("load must be :constant or :variable"))
        end
        if friction ∉ (:constant, :table)
            throw(ArgumentError("friction must be :constant or :table"))
        end
        table = friction == :table ? TabulatedCurve(speed_breakpoints_rpm, friction_values) : nothing
        stribeck = TabulatedCurve([0.4306, 0.6124, 0.6651, 0.7512, 0.866, 1.0, 1.1962, 1.4354, 3.8517],
            [3.6621, 1.672, 1.3397, 1.1811, 1.0743, 1.0, 1.0358, 1.1173, 2.2792])
        return new(bearing_type == :journal, checked_positive_parameter(radius_m, :radius_m), load == :variable,
            checked_nonnegative_parameter(load_N, :load_N), table,
            checked_nonnegative_parameter(friction_coefficient, :friction_coefficient),
            2pi * checked_positive_parameter(speed_threshold_rev_s, :speed_threshold_rev_s),
            checked_positive_parameter(force_threshold_N, :force_threshold_N),
            checked_positive_parameter(journal_length_m, :journal_length_m),
            checked_positive_parameter(oil_viscosity_Pa_s, :oil_viscosity_Pa_s),
            checked_positive_parameter(minimum_friction, :minimum_friction),
            checked_positive_parameter(hersey_scale_rev, :hersey_scale_rev), stribeck)
    end
end

port_domains(::Bearing) = (MechanicalRotational, MechanicalRotational)
component_inputs(bearing::Bearing) = bearing.variable_load ? 1 : 0
is_linear(::Bearing) = false

"""
    bearing_friction(bearing, speed_rad_s, load_N)

베어링 마찰 계수 μ와 ∂μ/∂ω [s/rad]를 반환한다.
"""
function bearing_friction(bearing::Bearing, speed_rad_s, load_N)
    magnitude = abs(speed_rad_s)
    direction = speed_rad_s >= 0 ? 1.0 : -1.0
    if bearing.journal
        pressure_Pa = load_N / (2 * bearing.radius_m * bearing.journal_length_m)
        scale = bearing.oil_viscosity_Pa_s / (2pi * pressure_Pa * bearing.hersey_scale_rev)
        ratio, slope = curve_value_slope(bearing.stribeck, scale * magnitude)
        return bearing.minimum_friction * ratio, bearing.minimum_friction * slope * scale * direction
    elseif bearing.friction_table !== nothing
        rpm_per_rad_s = 30 / pi
        value, slope = curve_value_slope(bearing.friction_table, magnitude * rpm_per_rad_s)
        return value, slope * rpm_per_rad_s * direction
    end
    return bearing.friction_coefficient, 0.0
end

"""
    bearing_torque(bearing, speed_rad_s, load_N)

베어링 토크 τ [N·m]와 ∂τ/∂ω를 반환한다.
"""
function bearing_torque(bearing::Bearing, speed_rad_s, load_N)
    friction, friction_slope = bearing_friction(bearing, speed_rad_s, load_N)
    smoothing = tanh(4 * speed_rad_s / bearing.speed_threshold_rad_s)
    smoothing_slope = 4 * (1 - smoothing^2) / bearing.speed_threshold_rad_s
    scale = load_N * bearing.radius_m
    return friction * scale * smoothing, scale * (friction_slope * smoothing + friction * smoothing_slope)
end

@inline function evaluate!(residual, jacobian, bearing::Bearing, view, point, mode)
    load_N = bearing.load_N
    if bearing.variable_load
        load_N = sqrt(input(point, view, 1)^2 + bearing.force_threshold_N^2)
    end
    torque_N_m, slope = bearing_torque(bearing, across(point, view, 1) - across(point, view, 2), load_N)
    add_flow!(residual, view, 1, torque_N_m)
    add_flow!(residual, view, 2, -torque_N_m)
    stamp_conductance!(jacobian, view, 1, 2, slope)
    return nothing
end

# 크랭크 팔 길이 비 sin θ + sin 2θ/(2 √((r/c)² − sin² θ)).
function piston_arm(angle_rad, rod_ratio)
    s = sin(angle_rad)
    return s + sin(2 * angle_rad) / (2 * sqrt(rod_ratio^2 - s^2))
end

"""
    PistonEngine(; pistons=4, offsets_deg=[0, 180, 360, -180], bore_m=0.1, stroke_m=0.06, rod_length_m=0.1,
        angle_breakpoints_deg=[-360, -90, -30, 10, 30, 90, 160, 360], pressure_values_bar=[0, 3, 20, 50, 20, 10, 8, 0],
        viscous_friction_N_m_s_rad=0, initial_angle_deg=90)

Simscape Driveline Piston Engine (4행정). 포트 (B, F) 회전, 입력은 스로틀 T (0~1)이다. 상태는 크랭크 각
θ [rad] (dθ/dt = ω, ω = ω_F − ω_B)이고, 실린더 k의 주기 각은 θₖ = mod(θ + offsetₖ + 360°, 720°) − 360°다.

    τ_j = p_j (π bore² / 4) c [sin θ_j + sin 2θ_j / (2 √((r/c)² − sin² θ_j))]  (표의 각 θ_j마다, c = stroke / 2)
    τ = Σ T τ_table(θₖ) − μ ω  (τ_table은 τ_j의 선형 보간)

압력이 아니라 표의 각마다 구한 토크를 보간한다 (Simscape 기록, PC 2026-12-24, docs/problems/174).
τ는 F를 B에 대해 양으로 돌린다. θ = 0은 점화 상사점이다.
"""
struct PistonEngine <: Component
    offsets_rad::Vector{Float64}
    area_m2::Float64
    crank_radius_m::Float64
    rod_ratio::Float64
    torque::TabulatedCurve
    viscous_friction_N_m_s_rad::Float64
    initial_angle_rad::Float64

    function PistonEngine(; pistons=4, offsets_deg=[0, 180, 360, -180], bore_m=0.1, stroke_m=0.06,
                          rod_length_m=0.1, angle_breakpoints_deg=[-360, -90, -30, 10, 30, 90, 160, 360],
                          pressure_values_bar=[0, 3, 20, 50, 20, 10, 8, 0], viscous_friction_N_m_s_rad=0,
                          initial_angle_deg=90)
        if length(offsets_deg) != pistons || pistons < 1
            throw(ArgumentError("offsets_deg must have one value for each piston"))
        end
        crank_radius_m = checked_positive_parameter(stroke_m, :stroke_m) / 2
        rod_length_m = checked_positive_parameter(rod_length_m, :rod_length_m)
        if rod_length_m <= crank_radius_m
            throw(ArgumentError("rod_length_m must be greater than half the stroke"))
        end
        if first(angle_breakpoints_deg) > -360 || last(angle_breakpoints_deg) < 360
            throw(ArgumentError("angle_breakpoints_deg must cover -360 to 360 degrees"))
        end
        area_m2 = pi * checked_positive_parameter(bore_m, :bore_m)^2 / 4
        rod_ratio = rod_length_m / crank_radius_m
        torques_N_m = [1e5 * pressure * area_m2 * crank_radius_m * piston_arm(deg2rad(angle), rod_ratio)
                       for (angle, pressure) in zip(angle_breakpoints_deg, pressure_values_bar)]
        torque = TabulatedCurve(angle_breakpoints_deg, torques_N_m)
        return new(deg2rad.(Float64.(offsets_deg)), area_m2, crank_radius_m, rod_ratio, torque,
            checked_nonnegative_parameter(viscous_friction_N_m_s_rad, :viscous_friction_N_m_s_rad),
            deg2rad(finite_mechanical_parameter(initial_angle_deg, :initial_angle_deg)))
    end
end

"""
    Piston(; offset_deg=0, kwargs...)

Simscape Driveline Piston. 실린더 하나의 `PistonEngine`이다 (pistons=1, offsets_deg=[offset_deg]).
"""
Piston(; offset_deg=0, kwargs...) = PistonEngine(; pistons=1, offsets_deg=[offset_deg], kwargs...)

port_domains(::PistonEngine) = (MechanicalRotational, MechanicalRotational)
component_states(::PistonEngine) = 1
component_inputs(::PistonEngine) = 1
is_linear(::PistonEngine) = false
initial_states(engine::PistonEngine) = [engine.initial_angle_rad]

"""
    piston_torque(engine, angle_rad, throttle)

크랭크 각 θ와 스로틀 T에서 실린더 압력 토크 합 [N·m]를 반환한다 (점성 마찰은 빼고).
"""
function piston_torque(engine::PistonEngine, angle_rad, throttle)
    torque_N_m = 0.0
    for offset_rad in engine.offsets_rad
        cycle_rad = mod(angle_rad + offset_rad + pi * 2, pi * 4) - pi * 2
        torque_N_m += throttle * curve_value(engine.torque, rad2deg(cycle_rad))
    end
    return torque_N_m
end

@inline function evaluate!(residual, jacobian, engine::PistonEngine, view, point, mode)
    speed_rad_s = across(point, view, 2) - across(point, view, 1)
    torque_N_m = piston_torque(engine, state(point, view, 1), input(point, view, 1)) -
                 engine.viscous_friction_N_m_s_rad * speed_rad_s
    add_flow!(residual, view, 1, torque_N_m)
    add_flow!(residual, view, 2, -torque_N_m)
    stamp_conductance!(jacobian, view, 1, 2, engine.viscous_friction_N_m_s_rad)
    return nothing
end

@inline function state_derivatives!(dx, ::PistonEngine, view, point, mode)
    dx[view.states[1]] = across(point, view, 2) - across(point, view, 1)
    return nothing
end

"""
    AirIntake(; gas_constant_J_kg_K=287.058, heat_ratio=1.4, ambient_pressure_Pa=101325,
        ambient_temperature_K=298.15, rest_angle_deg=3, plate_diameter_m=0.05, leakage_area_m2=1e-4,
        manifold_volume_m3=1e-3, displacement_m3=1.5e-3, throttle_time_constant_s=0.1,
        initial_pressure_Pa=ambient_pressure_Pa)

Simscape Driveline Air Intake. 포트가 없고, 입력은 (스로틀 Thr 0~1, 엔진 속도 ω [rad/s]),
출력은 흡기 다기관 압력 P_im [Pa]이다. 상태는 (P_im, 지연 스로틀 각 a_d [rad])다.

    a = max(a_rest, Thr π/2),  da_d/dt = (a − a_d) / τ_thr
    S = k₁ + k₂ a_d + k₃ a_d² + k₄ a_d³  [cm²]
    dP_im/dt = R T_amb / V_im (ṁ_thr − ṁ_cyl),  ṁ_cyl = max(0, ω V_d P_im / (2 R T_amb))

k₁…k₄는 원본의 3차 맞춤식이다 (S(a_rest) = S_leak, 3° 항이 식에 박혀 있다). 스로틀 유량은 pr = P_im / P_amb로

    pr > 0.999:  ṁ = c₁ S (P_amb − P_im) / √T_amb  (층류, c₁은 pr = 0.999에서 아음속 식과 이음)
    pr > pr_cr:  ṁ = S P_amb √(c₂ (pr^(2/κ) − pr^((κ+1)/κ))) / √T_amb,  c₂ = 2κ / (R (κ − 1))
    그 밖:       ṁ = S P_amb √(κ / R pr_cr^((κ+1)/κ)) / √T_amb,  pr_cr = (2 / (κ + 1))^(κ/(κ−1))

이다. 지연 스로틀 각은 원본 선언대로 0에서 시작한다. ṁ_cyl 식의 ω는 원본처럼 rad/s 값 그대로 쓴다
(4행정 물리 흡입량 ω V_d ρ / 4π의 2π배다).
"""
struct AirIntake <: Component
    gas_constant_J_kg_K::Float64
    heat_ratio::Float64
    ambient_pressure_Pa::Float64
    ambient_temperature_K::Float64
    rest_angle_rad::Float64
    coefficients_m2::NTuple{4, Float64}
    manifold_volume_m3::Float64
    displacement_m3::Float64
    throttle_time_constant_s::Float64
    initial_pressure_Pa::Float64

    function AirIntake(; gas_constant_J_kg_K=287.058, heat_ratio=1.4, ambient_pressure_Pa=101325,
                       ambient_temperature_K=298.15, rest_angle_deg=3, plate_diameter_m=0.05, leakage_area_m2=1e-4,
                       manifold_volume_m3=1e-3, displacement_m3=1.5e-3, throttle_time_constant_s=0.1,
                       initial_pressure_Pa=ambient_pressure_Pa)
        heat_ratio = checked_positive_parameter(heat_ratio, :heat_ratio)
        if heat_ratio <= 1
            throw(ArgumentError("heat_ratio must be greater than 1"))
        end
        rest_angle_rad = deg2rad(checked_nonnegative_parameter(rest_angle_deg, :rest_angle_deg))
        if rest_angle_rad >= pi / 2
            throw(ArgumentError("rest_angle_deg must be less than 90"))
        end
        coefficients = throttle_area_coefficients(checked_positive_parameter(leakage_area_m2, :leakage_area_m2),
            checked_positive_parameter(plate_diameter_m, :plate_diameter_m), rest_angle_rad)
        return new(checked_positive_parameter(gas_constant_J_kg_K, :gas_constant_J_kg_K), heat_ratio,
            checked_positive_parameter(ambient_pressure_Pa, :ambient_pressure_Pa),
            checked_positive_parameter(ambient_temperature_K, :ambient_temperature_K), rest_angle_rad, coefficients,
            checked_positive_parameter(manifold_volume_m3, :manifold_volume_m3),
            checked_positive_parameter(displacement_m3, :displacement_m3),
            checked_positive_parameter(throttle_time_constant_s, :throttle_time_constant_s),
            checked_positive_parameter(initial_pressure_Pa, :initial_pressure_Pa))
    end
end

"""
    throttle_area_coefficients(leakage_area_m2, plate_diameter_m, rest_angle_rad)

스로틀 면적 3차식 S(a) = k₁ + k₂ a + k₃ a² + k₄ a³의 계수 (k₁…k₄) [m²]를 반환한다. 원본 맞춤식은 cm 단위로
sec = 1 / cos a_rest와 박힌 3° 항 c₃ = cos 3°, s₃ = sin 3°를 쓴다:

    k₁ = S_L + π D²/4 − sec π D² (3294600 c₃ + 59245 π s₃) / 13232832
    k₂ = −7.708100578923695e-5 sec D² (1620 c₃ − 3731 π s₃)
    k₃ = 1.632303652007371e-4 / π sec D² (23760 c₃ − 7093 π s₃)
    k₄ = −2.938146573613267e-2 / π² sec D² (180 c₃ − 41 π s₃)
"""
function throttle_area_coefficients(leakage_area_m2, plate_diameter_m, rest_angle_rad)
    leakage_cm2 = leakage_area_m2 * 1e4
    diameter_cm = plate_diameter_m * 100
    secant = 1 / cos(rest_angle_rad)
    cos3 = cos(pi / 60)
    sin3 = sin(pi / 60)
    plate_cm2 = secant * diameter_cm^2
    k1 = leakage_cm2 + pi * diameter_cm^2 / 4 - pi * plate_cm2 * (3294600 * cos3 + 59245 * pi * sin3) / 13232832
    k2 = -7.708100578923695e-5 * plate_cm2 * (1620 * cos3 - 3731 * pi * sin3)
    k3 = 1.632303652007371e-4 / pi * plate_cm2 * (23760 * cos3 - 7093 * pi * sin3)
    k4 = -2.938146573613267e-2 / pi^2 * plate_cm2 * (180 * cos3 - 41 * pi * sin3)
    return (k1 * 1e-4, k2 * 1e-4, k3 * 1e-4, k4 * 1e-4)
end

"""
    throttle_mass_flow(intake, area_m2, manifold_pressure_Pa)

스로틀을 지나 다기관으로 들어가는 질량 유량 ṁ [kg/s]다 (식은 `AirIntake` 문서).
"""
function throttle_mass_flow(intake::AirIntake, area_m2, manifold_pressure_Pa)
    kappa = intake.heat_ratio
    gas_constant = intake.gas_constant_J_kg_K
    upstream_Pa = intake.ambient_pressure_Pa
    root_temperature = sqrt(intake.ambient_temperature_K)
    critical_ratio = (2 / (kappa + 1))^(kappa / (kappa - 1))
    subsonic_factor = 2 * kappa / (gas_constant * (kappa - 1))
    ratio = manifold_pressure_Pa / upstream_Pa
    if ratio > 0.999
        laminar_ratio = 0.999
        laminar_flow = sqrt(subsonic_factor * (laminar_ratio^(2 / kappa) - laminar_ratio^((kappa + 1) / kappa)))
        laminar_factor = laminar_flow / (1 - laminar_ratio)
        return laminar_factor * area_m2 * (upstream_Pa - manifold_pressure_Pa) / root_temperature
    elseif ratio > critical_ratio
        flow_function = sqrt(subsonic_factor * (ratio^(2 / kappa) - ratio^((kappa + 1) / kappa)))
        return area_m2 * upstream_Pa * flow_function / root_temperature
    end
    choked_function = sqrt(kappa / gas_constant * critical_ratio^((kappa + 1) / kappa))
    return area_m2 * upstream_Pa * choked_function / root_temperature
end

port_domains(::AirIntake) = ()
component_states(::AirIntake) = 2
component_inputs(::AirIntake) = 2
component_outputs(::AirIntake) = 1
is_linear(::AirIntake) = false
initial_states(intake::AirIntake) = [intake.initial_pressure_Pa, 0.0]

@inline evaluate!(residual, jacobian, ::AirIntake, view, point, mode) = nothing

@inline function state_derivatives!(dx, intake::AirIntake, view, point, mode)
    pressure_Pa = state(point, view, 1)
    lagged_angle_rad = state(point, view, 2)
    # 스로틀 각 명령과 1차 지연.
    command_rad = max(intake.rest_angle_rad, input(point, view, 1) * pi / 2)
    dx[view.states[2]] = (command_rad - lagged_angle_rad) / intake.throttle_time_constant_s
    # 열린 면적과 스로틀 유량.
    (k1, k2, k3, k4) = intake.coefficients_m2
    area_m2 = k1 + k2 * lagged_angle_rad + k3 * lagged_angle_rad^2 + k4 * lagged_angle_rad^3
    throttle_flow = throttle_mass_flow(intake, area_m2, pressure_Pa)
    # 실린더가 빨아들이는 유량 (원본 식: ω [rad/s]를 그대로 곱한다).
    gas_temperature = intake.gas_constant_J_kg_K * intake.ambient_temperature_K
    speed_rad_s = input(point, view, 2)
    cylinder_flow = max(0.0, speed_rad_s * intake.displacement_m3 * pressure_Pa / (2 * gas_temperature))
    dx[view.states[1]] = gas_temperature / intake.manifold_volume_m3 * (throttle_flow - cylinder_flow)
    return nothing
end

@inline function component_outputs!(y, ::AirIntake, view, point, mode)
    y[view.outputs[1]] = state(point, view, 1)
    return nothing
end
