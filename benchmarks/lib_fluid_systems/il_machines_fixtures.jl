# 작업 503 고정 용량 펌프·모터 (IL)의 시험 모델 M1 (펌프 5개), M2 (모터 5개)와 독립 기준해다.
# 다섯 손실 방식 (해석, 표 효율, 표 손실, 입력 효율, 입력 손실)을 한 모델에 한 회로씩 둔다.
# 기준해는 블록 코드를 쓰지 않고 문서 식을 이 파일에서 다시 세운다. 표 효율 방식은 암시 식을 이분법으로 푼다
# (블록은 닫힌 꼴). 표는 거울상으로 넓힌 격자에서 보간한다 (블록은 절댓값으로 찾는다).
module ILMachinesFixtures

using NuriNetwork
using NuriODE: DormandPrince, DormandPrinceIntegrator, ODEProblem, advance_dopri5_to!
using NuriSystem: BlockSystem, Constant, SineWave, add_block!, connect!

export IL_MACHINES_MODELS, IL_MACHINES_STEPS, IL_MACHINES_END_S, IL_MACHINES_REFERENCE_LIMITS, IL_MACHINES_FLUID,
    MACHINE_VARIANTS, build_il_machines_network, build_il_machines_system, il_machines_reference, il_machines_simscape,
    il_machines_relative_error

const IL_MACHINES_MODELS = ("M1", "M2")
const IL_MACHINES_STEPS = 100
const IL_MACHINES_END_S = 1.0
const IL_MACHINES_FLUID = (density_kg_m3=870, bulk_modulus_Pa=1.5e9, kinematic_viscosity_m2_s=2e-5, air_fraction=0)
const ATMOSPHERIC_PA = 101325.0
# 저장조 압력. 펌프가 거꾸로 돌 때도 B 압력이 양수로 남게 높게 둔다.
const BASE_PA = 3e6
# M1 축 각속도 ω(t) = A sin(2πνt) + b [rad/s]. M2 입구 압력 p(t) = A sin(2πνt) + b [Pa].
const M1_SPEED = (150.0, 60.0, 1.0)
const M2_PRESSURE = (2.5e6, BASE_PA, 1.0)
# 입력 효율과 입력 손실 상수.
const EFFICIENCY_INPUTS = (0.9, 0.85)
const LOSS_INPUTS = (2e-5, 0.3)
# M1 누설 (원 d 3 mm, L 0.5 m)과 M2 축 (관성, 감쇠기).
const LEAKAGE = (diameter_m=3e-3, length_m=0.5)
const SHAFT = (inertia_kg_m2=1e-3, damping_N_m_s_rad=0.05)

# 열은 DOPRI5, BDF, NDF 순이다. 각 열은 rtol 1e-6, 1e-8, 1e-10의 한계다.
# 측정 최대의 4배를 유효숫자 한 자리로 올림했다. M1은 대수 모델이라 풀이기와 무관하게 1.1e-14다.
const IL_MACHINES_REFERENCE_LIMITS = (M1=((5e-14, 5e-14, 5e-14), (5e-14, 5e-14, 5e-14), (5e-14, 5e-14, 5e-14)),
    M2=((6e-5, 3e-6, 5e-8), (4e-6, 7e-8, 3e-8), (8e-6, 2e-7, 3e-8)))

const DISPLACEMENT = 30e-6 / (2π)
const TABLE_PRESSURES = [5e5, 2e6, 5e6]
const TABLE_SPEEDS = [10.0, 50.0, 100.0, 300.0]
const VOLUMETRIC_EFFICIENCY = [0.97 0.975 0.98 0.985; 0.92 0.94 0.95 0.96; 0.85 0.88 0.9 0.93]
const MECHANICAL_EFFICIENCY = [0.9 0.92 0.93 0.92; 0.92 0.94 0.95 0.94; 0.93 0.95 0.96 0.95]
const VOLUMETRIC_LOSS = [2e-6 2.2e-6 2.5e-6 3e-6; 8e-6 9e-6 1e-5 1.2e-5; 2e-5 2.2e-5 2.5e-5 3e-5]
const MECHANICAL_LOSS = [0.1 0.12 0.15 0.2; 0.3 0.32 0.35 0.4; 0.6 0.65 0.7 0.8]

# 다섯 손실 방식의 블록 매개변수. 해석 방식은 기본값과 무부하 토크 0.2 N·m를 쓴다.
const MACHINE_VARIANTS = (
    (loss_model=:analytical, displacement_m3_rad=DISPLACEMENT, no_load_torque_N_m=0.2),
    (loss_model=:tabulated_efficiency, displacement_m3_rad=DISPLACEMENT, pressure_table_Pa=TABLE_PRESSURES,
        speed_table_rad_s=TABLE_SPEEDS, volumetric_efficiency_table=VOLUMETRIC_EFFICIENCY,
        mechanical_efficiency_table=MECHANICAL_EFFICIENCY),
    (loss_model=:tabulated_loss, displacement_m3_rad=DISPLACEMENT, pressure_table_Pa=TABLE_PRESSURES,
        speed_table_rad_s=TABLE_SPEEDS, volumetric_loss_table_m3_s=VOLUMETRIC_LOSS, mechanical_loss_table_N_m=MECHANICAL_LOSS),
    (loss_model=:input_efficiency, displacement_m3_rad=DISPLACEMENT),
    (loss_model=:input_loss, displacement_m3_rad=DISPLACEMENT),
)

input_values(variant) = variant.loss_model === :input_efficiency ? EFFICIENCY_INPUTS :
    (variant.loss_model === :input_loss ? LOSS_INPUTS : ())

"""
    build_il_machines_network(name="M1")

M1: 저장조 n0 (3 MPa). 펌프 k마다 각속도 원천 (입력 ω) → 토크 센서 → 축 r_k, n0 → 유량 센서 → a_k → 펌프 (A a_k,
B b_k, R r_k, C 기준) → b_k → 층류 누설 → n0. 출력: 펌프마다 ṁ_A [kg/s], 축 토크 [N·m].
M2: 입구 저장조 hp (압력 입력), 출구 n0 (3 MPa). 모터 k마다 hp → 유량 센서 → a_k → 모터 (A a_k, B n0, R r_k, C 기준),
축 r_k에 관성과 감쇠기. 출력: 모터마다 ṁ_A, ω, θ.
입력 순서: 회로 k마다 (M1 ω, 그다음 손실 입력 2개). M2는 hp 압력 하나 뒤에 회로마다 손실 입력이다.
"""
function build_il_machines_network(name="M1")
    network = PhysicalNetwork()
    add_component!(network, "properties", IsothermalLiquidPropertiesIL(; IL_MACHINES_FLUID...), "n0")
    add_component!(network, "base", ReservoirIL(; pressure_spec=:specified, reservoir_pressure_Pa=BASE_PA), "n0")
    if name == "M2"
        add_component!(network, "inlet", ReservoirIL(; pressure_input=true), "hp")
    end
    for (k, variant) in enumerate(MACHINE_VARIANTS)
        if name == "M2"
            add_component!(network, "flow$k", FlowRateSensorIL(), "hp", "a$k")
            add_component!(network, "motor$k", FixedDisplacementMotorIL(; variant...), "a$k", "n0", "r$k", "ground")
            add_component!(network, "inertia$k", Inertia(; inertia_kg_m2=SHAFT.inertia_kg_m2), "r$k")
            add_component!(network, "damper$k", RotationalDamper(; damping_N_m_s_rad=SHAFT.damping_N_m_s_rad), "r$k", "ground")
            add_component!(network, "motion$k", RotationalMotionSensor(), "r$k", "ground")
        else
            add_component!(network, "flow$k", FlowRateSensorIL(), "n0", "a$k")
            add_component!(network, "source$k", ControlledAngularVelocitySource(), "s$k", "ground")
            add_component!(network, "torque$k", TorqueSensor(), "s$k", "r$k")
            add_component!(network, "pump$k", FixedDisplacementPumpIL(; variant...), "a$k", "b$k", "r$k", "ground")
            add_component!(network, "leakage$k", LaminarLeakageIL(; LEAKAGE...), "b$k", "n0")
        end
    end
    return network
end

function build_il_machines_system(name="M1")
    system = BlockSystem()
    amplitude, bias, frequency_Hz = name == "M2" ? M2_PRESSURE : M1_SPEED
    add_block!(system, "u", SineWave(; amplitude, bias, frequency_Hz, phase_rad=0.0))
    add_block!(system, "net", NetworkBlock(build_il_machines_network(name)))
    port = 1
    if name == "M2"
        connect!(system, ("u", 1), ("net", port))
        port += 1
    end
    for (k, variant) in enumerate(MACHINE_VARIANTS)
        if name != "M2"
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

const RHO0 = IL_MACHINES_FLUID.density_kg_m3
const BETA = IL_MACHINES_FLUID.bulk_modulus_Pa
const NU = IL_MACHINES_FLUID.kinematic_viscosity_m2_s
density(p) = RHO0 * exp((p - ATMOSPHERIC_PA) / BETA)
# 원 층류 누설: ṁ = π d⁴/(128 ν L) Δp.
const LEAKAGE_CONDUCTANCE = π * LEAKAGE.diameter_m^4 / (128 * NU * LEAKAGE.length_m)
const PRESSURE_THRESHOLD = 1e3
const SPEED_THRESHOLD = 100 * 2π / 60
const NOMINAL_SPEED = 1800 * 2π / 60
const NOMINAL_PRESSURE = 10e6

function bisect(f, lower, upper)
    f_lower = f(lower)
    for _ in 1:200
        middle = (lower + upper) / 2
        f_middle = f(middle)
        if (f_middle > 0) == (f_lower > 0)
            lower, f_lower = middle, f_middle
        else
            upper = middle
        end
        if upper - lower <= 1e-15 * max(1.0, abs(lower))
            break
        end
    end
    return (lower + upper) / 2
end

# 거울상 격자: 축 [−x_n … −x_1, x_1 … x_n]. sign_x = −1이면 음수 쪽 값의 부호를 바꾼다 (홀함수).
function mirrored(grid, table, dimension, odd)
    if dimension == 1
        return [-reverse(grid); grid], [(odd ? -1 : 1) .* reverse(table, dims=1); table]
    end
    return [-reverse(grid); grid], [(odd ? -1 : 1) .* reverse(table, dims=2) table]
end

# 1차 선형 보간, 끝값 연장.
function linear(grid, values, x)
    x = clamp(x, grid[1], grid[end])
    k = searchsortedlast(grid, x)
    k = clamp(k, 1, length(grid) - 1)
    return values[k] + (values[k + 1] - values[k]) * (x - grid[k]) / (grid[k + 1] - grid[k])
end

function lookup(table, pressure, speed; odd_pressure=false, odd_speed=false)
    pressures, table_p = mirrored(TABLE_PRESSURES, table, 1, odd_pressure)
    speeds, full = mirrored(TABLE_SPEEDS, table_p, 2, odd_speed)
    row_values = [linear(speeds, full[i, :], speed) for i in eachindex(pressures)]
    return linear(pressures, row_values, pressure)
end

# 기계 하나의 (ṁ, τ). 펌프: Δp = p_B − p_A, 모터: Δp = p_A − p_B. ω = ω_R − ω_C.
function machine_flows(variant, is_pump, p_a, p_b, ω)
    D = variant.displacement_m3_rad
    ρ = (density(p_a) + density(p_b)) / 2
    Δp = is_pump ? p_b - p_a : p_a - p_b
    m_ideal = ρ * D * ω
    τ_ideal = D * Δp
    model = variant.loss_model
    if model === :analytical
        η_v, η_m = 0.92, 0.88
        K = is_pump ? D * NOMINAL_SPEED * (1 - η_v) / NOMINAL_PRESSURE : D * NOMINAL_SPEED * (1 / η_v - 1) / NOMINAL_PRESSURE
        τ_nominal = is_pump ? (1 - η_m) / η_m * D * NOMINAL_PRESSURE : (1 - η_m) * D * NOMINAL_PRESSURE
        k = (τ_nominal - variant.no_load_torque_N_m) / NOMINAL_PRESSURE
        m_leak = K * ρ * Δp
        τ_fr = (variant.no_load_torque_N_m + k * abs(Δp)) * tanh(4ω / (5e-5 * NOMINAL_SPEED))
    elseif model === :tabulated_loss
        m_leak = ρ * lookup(VOLUMETRIC_LOSS, Δp, ω; odd_pressure=true)
        # 마찰 손실 표는 ω에 홀함수로 펼친다 (Simscape 대조, 2026-12-18).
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
        # 문서의 암시 식을 이분법으로 푼다: 펌프 ṁ = ṁ_i − ṁ_leak, τ = τ_i + τ_fr; 모터 ṁ = ṁ_i + ṁ_leak, τ = τ_i − τ_fr.
        if is_pump
            leak_equation = l -> l - ((1 - η_v) * m_ideal * (1 + α) / 2 + (η_v - 1) * (m_ideal - l) * (1 - α) / 2)
            friction_equation = f -> f - ((1 - η_m) * (τ_ideal + f) * (1 + α) / 2 + (η_m - 1) * τ_ideal * (1 - α) / 2)
        else
            leak_equation = l -> l - ((1 - η_v) * (m_ideal + l) * (1 + α) / 2 + (η_v - 1) * m_ideal * (1 - α) / 2)
            friction_equation = f -> f - ((1 - η_m) * τ_ideal * (1 + α) / 2 + (η_m - 1) * (τ_ideal - f) * (1 - α) / 2)
        end
        leak_scale = 10 * abs(m_ideal) + 1e-9
        friction_scale = 10 * abs(τ_ideal) + 1e-9
        m_leak = bisect(leak_equation, -leak_scale, leak_scale)
        τ_fr = bisect(friction_equation, -friction_scale, friction_scale)
    end
    if is_pump
        return m_ideal - m_leak, τ_ideal + τ_fr
    end
    return m_ideal + m_leak, τ_ideal - τ_fr
end

function m1_outputs(t)
    amplitude, bias, frequency = M1_SPEED
    ω = amplitude * sin(2π * frequency * t) + bias
    outputs = Float64[]
    for variant in MACHINE_VARIANTS
        balance(p_b) = machine_flows(variant, true, BASE_PA, p_b, ω)[1] - LEAKAGE_CONDUCTANCE * (p_b - BASE_PA)
        p_b = bisect(balance, 1.0, BASE_PA + 3e7)
        flow, torque = machine_flows(variant, true, BASE_PA, p_b, ω)
        push!(outputs, flow, torque)
    end
    return outputs
end

# M2 상태 x = [ω_1, θ_1, …, ω_5, θ_5].
function m2_inlet(t)
    amplitude, bias, frequency = M2_PRESSURE
    return amplitude * sin(2π * frequency * t) + bias
end

function m2_rhs!(dx, x, t)
    p_in = m2_inlet(t)
    for (k, variant) in enumerate(MACHINE_VARIANTS)
        ω = x[2k - 1]
        torque = machine_flows(variant, false, p_in, BASE_PA, ω)[2]
        dx[2k - 1] = (torque - SHAFT.damping_N_m_s_rad * ω) / SHAFT.inertia_kg_m2
        dx[2k] = ω
    end
    return nothing
end

function m2_outputs(x, t)
    p_in = m2_inlet(t)
    outputs = Float64[]
    for (k, variant) in enumerate(MACHINE_VARIANTS)
        flow = machine_flows(variant, false, p_in, BASE_PA, x[2k - 1])[1]
        push!(outputs, flow, x[2k - 1], x[2k])
    end
    return outputs
end

"""
    il_machines_reference(name="M1")

M1은 시각마다 펌프 B 압력을 이분법으로 푼다 (ṁ_펌프 = 누설 ṁ). M2는 축 각속도와 각을 NuriODE DOPRI5
(rtol 1e-12)로 적분한다: J ω̇ = τ_모터 − c ω.
"""
function il_machines_reference(name="M1")
    times_s = collect(range(0.0, IL_MACHINES_END_S; length=IL_MACHINES_STEPS + 1))
    if name == "M1"
        return (times_s=times_s, outputs=reduce(hcat, [m1_outputs(t) for t in times_s]))
    end
    x0 = zeros(2 * length(MACHINE_VARIANTS))
    problem = ODEProblem(m2_rhs!, x0, (0.0, IL_MACHINES_END_S))
    integrator = DormandPrinceIntegrator(problem, DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-10))
    columns = [m2_outputs(x0, 0.0)]
    for t in times_s[2:end]
        push!(columns, m2_outputs(copy(advance_dopri5_to!(integrator, t)), t))
    end
    return (times_s=times_s, outputs=reduce(hcat, columns))
end

"""
    il_machines_simscape(name="M1")

Simscape 기록 `benchmarks/data/simscape_lib_fluid_systems_il_machines_<name>.csv`가 있으면 읽고, 없으면 nothing이다.
"""
function il_machines_simscape(name="M1")
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_il_machines_$name.csv")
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

"""
    il_machines_relative_error(outputs, reference)

행마다 최대 절대 오차를 그 행 기준값의 최대 크기로 나눈 값 가운데 최댓값이다.
"""
function il_machines_relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        worst = max(worst, maximum(abs, outputs[row, :] .- reference[row, :]) / maximum(abs, reference[row, :]))
    end
    return worst
end

end
