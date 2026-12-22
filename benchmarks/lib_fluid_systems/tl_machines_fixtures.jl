# 작업 503c 고정 용량 펌프·모터 (TL)의 시험 모델 H1 (펌프 5개), H2 (모터 5개)와 독립 기준해다.
# 다섯 손실 방식 (해석, 표 효율, 표 손실, 입력 효율, 입력 손실)을 한 모델에 한 회로씩 둔다.
# 기준해는 블록 코드를 쓰지 않고 문서 식을 이 파일에서 다시 세운다. 물성은 기본 열액체 (물) 표를
# NuriNetwork의 표 조회 함수로 읽는다. 에너지는 h_B = h_A + (p_B − p_A)/ρ̄ (기계), h 보존 (국부 저항)으로 잇는다.
module TLMachinesFixtures

using NuriNetwork
using NuriODE: DormandPrince, DormandPrinceIntegrator, ODEProblem, advance_dopri5_to!
using NuriSystem: BlockSystem, Constant, SineWave, add_block!, connect!

export TL_MACHINES_MODELS, TL_MACHINES_STEPS, TL_MACHINES_END_S, TL_MACHINES_REFERENCE_LIMITS, TL_MACHINE_VARIANTS,
    build_tl_machines_network, build_tl_machines_system, tl_machines_reference, tl_machines_simscape,
    tl_machines_relative_error

const TL_MACHINES_MODELS = ("H1", "H2")
const TL_MACHINES_STEPS = 100
const TL_MACHINES_END_S = 1.0
# 입구 저장조 (H1 고정 압력, H2 압력 입력)와 출구 저장조.
const INLET_PA = 1e6
const INLET_TEMPERATURE_K = 330.0
const OUTLET_PA = 1e6
const OUTLET_TEMPERATURE_K = 300.0
const RESERVOIR_AREA_M2 = 0.01
# H1 축 각속도 ω(t) = A sin(2πνt) + b [rad/s]. H2 입구 압력 p(t) = A sin(2πνt) + b [Pa].
const H1_SPEED = (60.0, 150.0, 1.0)
const H2_PRESSURE = (1.5e6, 3e6, 1.0)
const EFFICIENCY_INPUTS = (0.9, 0.85)
const LOSS_INPUTS = (2e-5, 0.3)
# 기계 B 뒤의 국부 저항 (손실 계수 1). H1은 좁게, H2는 넓게 둔다.
const H1_RESISTANCE = (forward_loss_coefficient=1.0, reverse_loss_coefficient=1.0, area_m2=1e-5, critical_reynolds=150)
const H2_RESISTANCE = (forward_loss_coefficient=1.0, reverse_loss_coefficient=1.0, area_m2=3e-5, critical_reynolds=150)
const SHAFT = (inertia_kg_m2=1e-3, damping_N_m_s_rad=0.05)

# 열은 DOPRI5, BDF, NDF 순이다. 각 열은 rtol 1e-6, 1e-8, 1e-10의 한계다.
# 측정 최대 (2026-12-22)의 4배를 유효숫자 한 자리로 올림했다. H1은 대수 모델이라 풀이기와 무관하게 4.0e-15다.
const TL_MACHINES_REFERENCE_LIMITS = (H1=((2e-14, 2e-14, 2e-14), (2e-14, 2e-14, 2e-14), (2e-14, 2e-14, 2e-14)),
    H2=((3e-5, 3e-6, 2e-8), (3e-6, 6e-8, 2e-9), (8e-6, 7e-8, 2e-9)))

const DISPLACEMENT = 30e-6 / (2π)
const TABLE_PRESSURES = [5e5, 2e6, 5e6]
const TABLE_SPEEDS = [10.0, 50.0, 100.0, 300.0]
const VOLUMETRIC_EFFICIENCY = [0.97 0.975 0.98 0.985; 0.92 0.94 0.95 0.96; 0.85 0.88 0.9 0.93]
const MECHANICAL_EFFICIENCY = [0.9 0.92 0.93 0.92; 0.92 0.94 0.95 0.94; 0.93 0.95 0.96 0.95]
const VOLUMETRIC_LOSS = [2e-6 2.2e-6 2.5e-6 3e-6; 8e-6 9e-6 1e-5 1.2e-5; 2e-5 2.2e-5 2.5e-5 3e-5]
const MECHANICAL_LOSS = [0.1 0.12 0.15 0.2; 0.3 0.32 0.35 0.4; 0.6 0.65 0.7 0.8]
const MACHINE_AREA_M2 = 2e-4

# 다섯 손실 방식의 블록 매개변수. 해석 방식은 기본값, 무부하 토크 0.2 N·m, 공칭 점성 1 cP를 쓴다.
const TL_MACHINE_VARIANTS = (
    (loss_model=:analytical, displacement_m3_rad=DISPLACEMENT, no_load_torque_N_m=0.2, nominal_viscosity_Pa_s=1e-3,
        area_m2=MACHINE_AREA_M2),
    (loss_model=:tabulated_efficiency, displacement_m3_rad=DISPLACEMENT, pressure_table_Pa=TABLE_PRESSURES,
        speed_table_rad_s=TABLE_SPEEDS, volumetric_efficiency_table=VOLUMETRIC_EFFICIENCY,
        mechanical_efficiency_table=MECHANICAL_EFFICIENCY, area_m2=MACHINE_AREA_M2),
    (loss_model=:tabulated_loss, displacement_m3_rad=DISPLACEMENT, pressure_table_Pa=TABLE_PRESSURES,
        speed_table_rad_s=TABLE_SPEEDS, volumetric_loss_table_m3_s=VOLUMETRIC_LOSS,
        mechanical_loss_table_N_m=MECHANICAL_LOSS, area_m2=MACHINE_AREA_M2),
    (loss_model=:input_efficiency, displacement_m3_rad=DISPLACEMENT, area_m2=MACHINE_AREA_M2),
    (loss_model=:input_loss, displacement_m3_rad=DISPLACEMENT, area_m2=MACHINE_AREA_M2),
)

input_values(variant) = variant.loss_model === :input_efficiency ? EFFICIENCY_INPUTS :
    (variant.loss_model === :input_loss ? LOSS_INPUTS : ())

"""
    build_tl_machines_network(name="H1")

H1: 입구 저장조 n0 (1 MPa, 330 K). 펌프 k마다 각속도 원천 (입력 ω) → 토크 센서 → 축 r_k, n0 → 유량 센서 → a_k →
펌프 (A a_k, B b_k, R r_k, C 기준) → b_k → 국부 저항 → 출구 저장조 out (1 MPa, 300 K).
출력: 펌프마다 ṁ, Φ, 축 토크, p_b, T_b.
H2: 입구 저장조 hp (압력 입력, 330 K). 모터 k마다 hp → 유량 센서 → a_k → 모터 (A a_k, B b_k, R r_k, C 기준) → b_k →
국부 저항 → out. 축 r_k에 관성과 감쇠기. 출력: 모터마다 ṁ, Φ, ω, θ, p_b, T_b.
입력 순서: H1은 회로 k마다 (ω, 손실 입력). H2는 hp 압력 하나 뒤에 회로마다 손실 입력이다.
"""
function build_tl_machines_network(name="H1")
    network = PhysicalNetwork()
    inlet = name == "H2" ? "hp" : "n0"
    add_component!(network, "inlet", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=INLET_PA,
        pressure_input=name == "H2", reservoir_temperature_K=INLET_TEMPERATURE_K, area_m2=RESERVOIR_AREA_M2), inlet)
    add_component!(network, "outlet", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=OUTLET_PA,
        reservoir_temperature_K=OUTLET_TEMPERATURE_K, area_m2=RESERVOIR_AREA_M2), "out")
    for (k, variant) in enumerate(TL_MACHINE_VARIANTS)
        add_component!(network, "flow$k", FlowRateSensorTL(), inlet, "a$k")
        if name == "H2"
            add_component!(network, "motor$k", FixedDisplacementMotorTL(; variant...), "a$k", "b$k", "r$k", "ground")
            add_component!(network, "resistance$k", LocalResistanceTL(; H2_RESISTANCE...), "b$k", "out")
            add_component!(network, "inertia$k", Inertia(; inertia_kg_m2=SHAFT.inertia_kg_m2), "r$k")
            add_component!(network, "damper$k", RotationalDamper(; damping_N_m_s_rad=SHAFT.damping_N_m_s_rad), "r$k", "ground")
            add_component!(network, "motion$k", RotationalMotionSensor(), "r$k", "ground")
        else
            add_component!(network, "source$k", ControlledAngularVelocitySource(), "s$k", "ground")
            add_component!(network, "torque$k", TorqueSensor(), "s$k", "r$k")
            add_component!(network, "pump$k", FixedDisplacementPumpTL(; variant...), "a$k", "b$k", "r$k", "ground")
            add_component!(network, "resistance$k", LocalResistanceTL(; H1_RESISTANCE...), "b$k", "out")
        end
        add_component!(network, "sensor$k", PressureTemperatureSensorTL(; temperature=true), "b$k")
    end
    return network
end

function build_tl_machines_system(name="H1")
    system = BlockSystem()
    amplitude, bias, frequency_Hz = name == "H2" ? H2_PRESSURE : H1_SPEED
    add_block!(system, "u", SineWave(; amplitude, bias, frequency_Hz, phase_rad=0.0))
    add_block!(system, "net", NetworkBlock(build_tl_machines_network(name)))
    port = 1
    if name == "H2"
        connect!(system, ("u", 1), ("net", port))
        port += 1
    end
    for (k, variant) in enumerate(TL_MACHINE_VARIANTS)
        if name != "H2"
            connect!(system, ("u", 1), ("net", port))
            port += 1
        end
        for (n, value) in enumerate(input_values(variant))
            add_block!(system, "c$(k)_$n", Constant(value))
            connect!(system, ("c$(k)_$n", 1), ("net", port))
            port += 1
        end
    end
    return system
end

# ---------------------------------------------------------------------------
# 독립 기준해
# ---------------------------------------------------------------------------

const FLUID = NuriNetwork.DEFAULT_THERMAL_LIQUID
density(T, p) = NuriNetwork.tl_density(FLUID, T, p).value
kinematic_viscosity(T, p) = NuriNetwork.tl_kinematic_viscosity(FLUID, T, p).value
enthalpy(T, p) = NuriNetwork.tl_internal_energy(FLUID, T, p).value + p / density(T, p)

const PRESSURE_THRESHOLD = 1e3
const SPEED_THRESHOLD = 100 * 2π / 60
const NOMINAL_SPEED = 1800 * 2π / 60
const NOMINAL_PRESSURE = 10e6

# h(T, p) = h를 T에 대해 Newton으로 푼다 (∂h/∂T는 중심 차분).
function temperature_from_enthalpy(h, p, guess)
    T = guess
    for _ in 1:50
        slope = (enthalpy(T + 1e-3, p) - enthalpy(T - 1e-3, p)) / 2e-3
        step = (enthalpy(T, p) - h) / slope
        T -= step
        if abs(step) < 1e-13 * T
            break
        end
    end
    return T
end

# 구간 [lower, upper]에서 f = 0을 푼다 (Illinois 할선법, 부호가 바뀌는 구간).
function solve_bracketed(f, lower, upper)
    f_lower = f(lower)
    f_upper = f(upper)
    if sign(f_lower) == sign(f_upper)
        throw(ArgumentError("root is not bracketed"))
    end
    side = 0
    for _ in 1:200
        middle = (lower * f_upper - upper * f_lower) / (f_upper - f_lower)
        f_middle = f(middle)
        if f_middle == 0 || upper - lower <= 1e-15 * max(1.0, abs(middle))
            return middle
        end
        if sign(f_middle) == sign(f_upper)
            upper, f_upper = middle, f_middle
            if side == -1
                f_lower /= 2
            end
            side = -1
        else
            lower, f_lower = middle, f_middle
            if side == 1
                f_upper /= 2
            end
            side = 1
        end
        if abs(f_middle) <= 1e-15 * (abs(f_lower) + abs(f_upper)) && upper - lower <= 1e-12 * abs(middle)
            return middle
        end
    end
    return (lower + upper) / 2
end

function mirrored(grid, table, dimension, odd)
    if dimension == 1
        return [-reverse(grid); grid], [(odd ? -1 : 1) .* reverse(table, dims=1); table]
    end
    return [-reverse(grid); grid], [(odd ? -1 : 1) .* reverse(table, dims=2) table]
end

function linear(grid, values, x)
    x = clamp(x, grid[1], grid[end])
    k = clamp(searchsortedlast(grid, x), 1, length(grid) - 1)
    return values[k] + (values[k + 1] - values[k]) * (x - grid[k]) / (grid[k + 1] - grid[k])
end

function lookup(table, pressure, speed; odd_pressure=false, odd_speed=false)
    pressures, table_p = mirrored(TABLE_PRESSURES, table, 1, odd_pressure)
    speeds, full = mirrored(TABLE_SPEEDS, table_p, 2, odd_speed)
    row_values = [linear(speeds, full[i, :], speed) for i in eachindex(pressures)]
    return linear(pressures, row_values, pressure)
end

# 일차식 x = c(x)의 해 (c는 x에 일차). 두 점에서 E(x) = x − c(x)를 재서 근을 구한다.
linear_root(equation) = -equation(0.0) / (equation(1.0) - equation(0.0))

# 기계 하나의 (ṁ, τ). ρ̄는 두 포트 밀도의 평균, μ̄ = ρ̄ ν̄다. 펌프: Δp = p_B − p_A, 모터: Δp = p_A − p_B.
function machine_flows(variant, is_pump, ρ, μ, Δp, ω)
    D = variant.displacement_m3_rad
    m_ideal = ρ * D * ω
    τ_ideal = D * Δp
    model = variant.loss_model
    if model === :analytical
        η_v, η_m = 0.92, 0.88
        # K_HP = D ω_nom μ_nom (1 − η_v)/Δp_nom (펌프), 모터는 (1/η_v − 1). ṁ_leak = K_HP ρ̄ Δp/μ̄.
        K = D * NOMINAL_SPEED * variant.nominal_viscosity_Pa_s * (is_pump ? 1 - η_v : 1 / η_v - 1) / NOMINAL_PRESSURE
        τ_nominal = is_pump ? (1 - η_m) / η_m * D * NOMINAL_PRESSURE : (1 - η_m) * D * NOMINAL_PRESSURE
        k = (τ_nominal - variant.no_load_torque_N_m) / NOMINAL_PRESSURE
        m_leak = K * ρ * Δp / μ
        τ_fr = (variant.no_load_torque_N_m + k * abs(Δp)) * tanh(4ω / (5e-5 * NOMINAL_SPEED))
    elseif model === :tabulated_loss
        m_leak = ρ * lookup(VOLUMETRIC_LOSS, Δp, ω; odd_pressure=true)
        τ_fr = lookup(MECHANICAL_LOSS, Δp, ω; odd_speed=true) * tanh(4ω / SPEED_THRESHOLD)
    elseif model === :input_loss
        m_leak = ρ * LOSS_INPUTS[1] * tanh(4Δp / PRESSURE_THRESHOLD)
        τ_fr = LOSS_INPUTS[2] * tanh(4ω / SPEED_THRESHOLD)
    else
        if model === :tabulated_efficiency
            η_v = lookup(VOLUMETRIC_EFFICIENCY, Δp, ω)
            η_m = lookup(MECHANICAL_EFFICIENCY, Δp, ω)
        else
            η_v, η_m = EFFICIENCY_INPUTS
        end
        α = tanh(4Δp / PRESSURE_THRESHOLD) * tanh(4ω / SPEED_THRESHOLD)
        # 문서의 식: 펌프 ṁ_leak = (1−η_v) ṁ_i (1+α)/2 − (1−η_v) ṁ (1−α)/2, τ_fr = (1−η_m) τ (1+α)/2 − (1−η_m) τ_i (1−α)/2.
        if is_pump
            leak_equation = l -> l - ((1 - η_v) * m_ideal * (1 + α) / 2 + (η_v - 1) * (m_ideal - l) * (1 - α) / 2)
            friction_equation = f -> f - ((1 - η_m) * (τ_ideal + f) * (1 + α) / 2 + (η_m - 1) * τ_ideal * (1 - α) / 2)
        else
            leak_equation = l -> l - ((1 - η_v) * (m_ideal + l) * (1 + α) / 2 + (η_v - 1) * m_ideal * (1 - α) / 2)
            friction_equation = f -> f - ((1 - η_m) * τ_ideal * (1 + α) / 2 + (η_m - 1) * (τ_ideal - f) * (1 - α) / 2)
        end
        m_leak = linear_root(leak_equation)
        τ_fr = linear_root(friction_equation)
    end
    if is_pump
        return m_ideal - m_leak, τ_ideal + τ_fr
    end
    return m_ideal + m_leak, τ_ideal - τ_fr
end

# 국부 저항 (손실 계수 1, 두 방향 같음)의 ṁ(p_b → p_out). ρ̄, ν̄는 두 포트 풍상 온도의 값 평균이다.
# 나가는 포트 B의 풍상 온도는 부품 안 온도 (단열이라 h_b와 p_out의 온도)다.
function resistance_flow(parameters, p_b, T_b)
    T_out = temperature_from_enthalpy(enthalpy(T_b, p_b), OUTLET_PA, T_b)
    ρ = (density(T_b, p_b) + density(T_out, OUTLET_PA)) / 2
    ν = (kinematic_viscosity(T_b, p_b) + kinematic_viscosity(T_out, OUTLET_PA)) / 2
    area = parameters.area_m2
    diameter = sqrt(4 * area / π)
    loss = parameters.forward_loss_coefficient
    critical = ρ / 2 * loss * (ν * parameters.critical_reynolds / diameter)^2
    Δp = p_b - OUTLET_PA
    return area * sqrt(2ρ / loss) * Δp / (Δp^2 + critical^2)^0.25
end

# B 절점 온도: h_B = h_A + (p_B − p_A)/ρ̄를 고정점 반복으로 푼다 (ρ̄는 T_B에 약하게 의존).
function outlet_temperature(p_a, p_b)
    h_a = enthalpy(INLET_TEMPERATURE_K, p_a)
    T_b = INLET_TEMPERATURE_K
    for _ in 1:100
        ρ = (density(INLET_TEMPERATURE_K, p_a) + density(T_b, p_b)) / 2
        next = temperature_from_enthalpy(h_a + (p_b - p_a) / ρ, p_b, T_b)
        if abs(next - T_b) <= 1e-14 * T_b
            return next
        end
        T_b = next
    end
    return T_b
end

# 회로 하나: p_B를 풀어 (ṁ, τ, p_B, T_B)를 돌려준다. 기계 ṁ와 저항 ṁ가 같아야 한다.
# flows(variant, is_pump, ρ̄, μ̄, Δp, ω)는 기계 식이다 (가변 용량 기준해가 바꿔 넣는다).
function loop_state(variant, is_pump, p_a, ω, resistance, flows=machine_flows)
    function state(p_b)
        T_b = outlet_temperature(p_a, p_b)
        ρ = (density(INLET_TEMPERATURE_K, p_a) + density(T_b, p_b)) / 2
        # μ̄ = ρ̄ ν̄ (Simscape 대조, 2026-12-22).
        μ = ρ * (kinematic_viscosity(INLET_TEMPERATURE_K, p_a) + kinematic_viscosity(T_b, p_b)) / 2
        Δp = is_pump ? p_b - p_a : p_a - p_b
        flow, torque = flows(variant, is_pump, ρ, μ, Δp, ω)
        return flow, torque, T_b
    end
    balance(p_b) = state(p_b)[1] - resistance_flow(resistance, p_b, state(p_b)[3])
    p_b = solve_bracketed(balance, OUTLET_PA, 4e7)
    flow, torque, T_b = state(p_b)
    return flow, torque, p_b, T_b
end

function h1_outputs(t)
    amplitude, bias, frequency = H1_SPEED
    ω = amplitude * sin(2π * frequency * t) + bias
    h_in = enthalpy(INLET_TEMPERATURE_K, INLET_PA)
    outputs = Float64[]
    for variant in TL_MACHINE_VARIANTS
        flow, torque, p_b, T_b = loop_state(variant, true, INLET_PA, ω, H1_RESISTANCE)
        push!(outputs, flow, flow * h_in, torque, p_b, T_b)
    end
    return outputs
end

function h2_inlet(t)
    amplitude, bias, frequency = H2_PRESSURE
    return amplitude * sin(2π * frequency * t) + bias
end

# H2 상태 x = [ω_1, θ_1, …, ω_5, θ_5].
function h2_rhs!(dx, x, t)
    p_in = h2_inlet(t)
    for (k, variant) in enumerate(TL_MACHINE_VARIANTS)
        ω = x[2k - 1]
        torque = loop_state(variant, false, p_in, ω, H2_RESISTANCE)[2]
        dx[2k - 1] = (torque - SHAFT.damping_N_m_s_rad * ω) / SHAFT.inertia_kg_m2
        dx[2k] = ω
    end
    return nothing
end

function h2_outputs(x, t)
    p_in = h2_inlet(t)
    h_in = enthalpy(INLET_TEMPERATURE_K, p_in)
    outputs = Float64[]
    for (k, variant) in enumerate(TL_MACHINE_VARIANTS)
        flow, _, p_b, T_b = loop_state(variant, false, p_in, x[2k - 1], H2_RESISTANCE)
        push!(outputs, flow, flow * h_in, x[2k - 1], x[2k], p_b, T_b)
    end
    return outputs
end

"""
    tl_machines_reference(name="H1")

H1은 시각마다 회로별 p_B를 Illinois 할선법으로 푼다 (기계 ṁ = 저항 ṁ, T_B는 h_B = h_A + Δp/ρ̄).
H2는 축 각속도와 각을 NuriODE DOPRI5 (rtol 1e-12)로 적분한다: J ω̇ = τ_모터 − c ω.
포트 대류의 작은 열전도는 넣지 않는다.
"""
function tl_machines_reference(name="H1")
    times_s = collect(range(0.0, TL_MACHINES_END_S; length=TL_MACHINES_STEPS + 1))
    if name == "H1"
        return (times_s=times_s, outputs=reduce(hcat, [h1_outputs(t) for t in times_s]))
    end
    x0 = zeros(2 * length(TL_MACHINE_VARIANTS))
    problem = ODEProblem(h2_rhs!, x0, (0.0, TL_MACHINES_END_S))
    integrator = DormandPrinceIntegrator(problem, DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-10))
    columns = [h2_outputs(x0, 0.0)]
    for t in times_s[2:end]
        push!(columns, h2_outputs(copy(advance_dopri5_to!(integrator, t)), t))
    end
    return (times_s=times_s, outputs=reduce(hcat, columns))
end

"""
    tl_machines_simscape(name="H1")

Simscape 기록 `benchmarks/data/simscape_lib_fluid_systems_tl_machines_<name>.csv`가 있으면 읽고, 없으면 nothing이다.
"""
function tl_machines_simscape(name="H1")
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_tl_machines_$name.csv")
    if !isfile(path)
        return nothing
    end
    header, rows... = readlines(path)
    records = Matrix{Float64}(undef, length(split(header, ',')), length(rows))
    for (i, row) in enumerate(rows)
        records[:, i] = parse.(Float64, split(row, ','))
    end
    return (times_s=records[1, :], outputs=records[2:end, :])
end

# 온도 행의 번호 (회로마다 마지막 출력).
temperature_rows(name, rows) = name == "H2" ? (6:6:rows) : (5:5:rows)

"""
    tl_machines_relative_error(outputs, reference, name="H1")

행마다 최대 절대 오차를 그 행 기준값의 최대 크기로 나눈 값 가운데 최댓값이다. 온도 행은 273.15 K를 뺀 값으로 잰다.
H2의 온도 행은 t = 0을 뺀다. 축이 멈춘 t = 0에는 효율 방식 회로의 ṁ이 0이라 T_B가 포트 열전도로 정해지고,
기준해는 열전도를 넣지 않는다.
"""
function tl_machines_relative_error(outputs, reference, name="H1")
    worst = 0.0
    hot_rows = temperature_rows(name, size(reference, 1))
    for row in axes(reference, 1)
        offset = 0.0
        columns = axes(reference, 2)
        if row in hot_rows
            offset = 273.15
            if name == "H2"
                columns = 2:size(reference, 2)
            end
        end
        scale = maximum(x -> abs(x - offset), reference[row, columns])
        worst = max(worst, maximum(abs, outputs[row, columns] .- reference[row, columns]) / scale)
    end
    return worst
end

end
