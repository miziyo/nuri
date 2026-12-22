# 작업 503b 가변 용량 펌프·모터 (IL)의 시험 모델 V1 (펌프 5개), V2 (모터 5개)와 독립 기준해다.
# 다섯 손실 방식을 한 모델에 한 회로씩 둔다. 모든 회로는 같은 용량 입력 D(t)를 받고, D(t)는 부호가 바뀐다.
# 기준해는 블록 코드를 쓰지 않고 문서 식을 다시 세운다 (503 기준해의 거울상 격자 보간과 이분법을 다시 쓴다).
module ILVariableMachinesFixtures

using NuriNetwork
using NuriODE: DormandPrince, DormandPrinceIntegrator, ODEProblem, advance_dopri5_to!
using NuriSystem: BlockSystem, Constant, SineWave, add_block!, connect!

include("il_machines_fixtures.jl")
using .ILMachinesFixtures
const FIXED = ILMachinesFixtures

export IL_VARIABLE_MACHINES_MODELS, IL_VARIABLE_MACHINES_STEPS, IL_VARIABLE_MACHINES_END_S,
    IL_VARIABLE_MACHINES_REFERENCE_LIMITS, VARIABLE_MACHINE_VARIANTS, build_il_variable_machines_system,
    il_variable_machines_reference, il_variable_machines_simscape, il_variable_machines_relative_error

const IL_VARIABLE_MACHINES_MODELS = ("V1", "V2")
const IL_VARIABLE_MACHINES_STEPS = 100
const IL_VARIABLE_MACHINES_END_S = 1.0
# 열은 DOPRI5, BDF, NDF 순이다. 각 열은 rtol 1e-6, 1e-8, 1e-10의 한계다.
# 측정 최대의 4배를 유효숫자 한 자리로 올림했다. V1은 대수 모델이라 풀이기와 무관하게 9.6e-14다.
const IL_VARIABLE_MACHINES_REFERENCE_LIMITS = (V1=((4e-13, 4e-13, 4e-13), (4e-13, 4e-13, 4e-13), (4e-13, 4e-13, 4e-13)),
    V2=((4e-5, 4e-6, 3e-8), (1e-5, 8e-8, 2e-9), (2e-5, 9e-8, 4e-9)))

const NOMINAL_DISPLACEMENT = 30e-6 / (2π)
const DISPLACEMENT_THRESHOLD = 0.1e-6 / (2π)
# 용량 입력 D(t) = D_nom (0.8 cos(1.5πt) + 0.2) [m³/rad]. t ≈ 0.39 s ~ 0.94 s에 음수다.
const DISPLACEMENT_INPUT = (0.8 * NOMINAL_DISPLACEMENT, 0.2 * NOMINAL_DISPLACEMENT, 0.75)
displacement_input(t) = DISPLACEMENT_INPUT[1] * cos(2π * DISPLACEMENT_INPUT[3] * t) + DISPLACEMENT_INPUT[2]

# 용량 축과 쪽마다 손실 배율 (음수 쪽과 양수 쪽을 다르게 둔다).
const DISPLACEMENT_TABLE = [-30e-6, -10e-6, 10e-6, 30e-6] ./ (2π)
const PAGE_SCALES = (1.2, 1.5, 1.4, 1.0)
efficiency_pages(table) = cat([1 .- (1 .- table) .* s for s in PAGE_SCALES]...; dims=3)
loss_pages(table) = cat([table .* s for s in PAGE_SCALES]...; dims=3)
const VOLUMETRIC_EFFICIENCY3 = efficiency_pages(FIXED.VOLUMETRIC_EFFICIENCY)
const MECHANICAL_EFFICIENCY3 = efficiency_pages(FIXED.MECHANICAL_EFFICIENCY)
const VOLUMETRIC_LOSS3 = loss_pages(FIXED.VOLUMETRIC_LOSS)
const MECHANICAL_LOSS3 = loss_pages(FIXED.MECHANICAL_LOSS)

const COMMON = (nominal_displacement_m3_rad=NOMINAL_DISPLACEMENT, displacement_threshold_m3_rad=DISPLACEMENT_THRESHOLD)
const TABLES = (pressure_table_Pa=FIXED.TABLE_PRESSURES, speed_table_rad_s=FIXED.TABLE_SPEEDS,
    displacement_table_m3_rad=DISPLACEMENT_TABLE)
const VARIABLE_MACHINE_VARIANTS = (
    (; loss_model=:analytical, COMMON..., no_load_torque_N_m=0.2),
    (; loss_model=:tabulated_efficiency, COMMON..., TABLES..., volumetric_efficiency_table=VOLUMETRIC_EFFICIENCY3,
        mechanical_efficiency_table=MECHANICAL_EFFICIENCY3),
    (; loss_model=:tabulated_loss, COMMON..., TABLES..., volumetric_loss_table_m3_s=VOLUMETRIC_LOSS3,
        mechanical_loss_table_N_m=MECHANICAL_LOSS3),
    (; loss_model=:input_efficiency, COMMON...),
    (; loss_model=:input_loss, COMMON...),
)

input_values(variant) = variant.loss_model === :input_efficiency ? FIXED.EFFICIENCY_INPUTS :
    (variant.loss_model === :input_loss ? FIXED.LOSS_INPUTS : ())

"""
    build_il_variable_machines_system(name="V1")

V1, V2는 503의 M1, M2와 같은 회로에서 고정 용량 기계를 가변 용량 기계로 바꾼 것이다.
망 입력 순서: V2는 입구 압력 하나 뒤에, 회로 k마다 (V1은 ω 먼저) D, 손실 입력이다.
"""
function build_il_variable_machines_system(name="V1")
    network = PhysicalNetwork()
    add_component!(network, "properties", IsothermalLiquidPropertiesIL(; FIXED.IL_MACHINES_FLUID...), "n0")
    add_component!(network, "base", ReservoirIL(; pressure_spec=:specified, reservoir_pressure_Pa=FIXED.BASE_PA), "n0")
    if name == "V2"
        add_component!(network, "inlet", ReservoirIL(; pressure_input=true), "hp")
    end
    for (k, variant) in enumerate(VARIABLE_MACHINE_VARIANTS)
        if name == "V2"
            add_component!(network, "flow$k", FlowRateSensorIL(), "hp", "a$k")
            add_component!(network, "motor$k", VariableDisplacementMotorIL(; variant...), "a$k", "n0", "r$k", "ground")
            add_component!(network, "inertia$k", Inertia(; inertia_kg_m2=FIXED.SHAFT.inertia_kg_m2), "r$k")
            add_component!(network, "damper$k", RotationalDamper(; damping_N_m_s_rad=FIXED.SHAFT.damping_N_m_s_rad),
                "r$k", "ground")
            add_component!(network, "motion$k", RotationalMotionSensor(), "r$k", "ground")
        else
            add_component!(network, "flow$k", FlowRateSensorIL(), "n0", "a$k")
            add_component!(network, "source$k", ControlledAngularVelocitySource(), "s$k", "ground")
            add_component!(network, "torque$k", TorqueSensor(), "s$k", "r$k")
            add_component!(network, "pump$k", VariableDisplacementPumpIL(; variant...), "a$k", "b$k", "r$k", "ground")
            add_component!(network, "leakage$k", LaminarLeakageIL(; FIXED.LEAKAGE...), "b$k", "n0")
        end
    end
    system = BlockSystem()
    amplitude, bias, frequency_Hz = name == "V2" ? FIXED.M2_PRESSURE : FIXED.M1_SPEED
    add_block!(system, "u", SineWave(; amplitude, bias, frequency_Hz, phase_rad=0.0))
    amplitude, bias, frequency_Hz = DISPLACEMENT_INPUT
    add_block!(system, "d", SineWave(; amplitude, bias, frequency_Hz, phase_rad=π / 2))
    add_block!(system, "net", NetworkBlock(network))
    port = 1
    if name == "V2"
        connect!(system, ("u", 1), ("net", port))
        port += 1
    end
    for (k, variant) in enumerate(VARIABLE_MACHINE_VARIANTS)
        if name != "V2"
            connect!(system, ("u", 1), ("net", port))
            port += 1
        end
        connect!(system, ("d", 1), ("net", port))
        port += 1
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

# 3차원 표: 용량 쪽마다 503 기준해의 거울상 보간을 하고 D 방향으로 선형 보간한다 (끝값 연장).
function lookup3(table3, Δp, ω, D; odd_pressure=false, odd_speed=false)
    pages = [FIXED.lookup(table3[:, :, k], Δp, ω; odd_pressure, odd_speed) for k in axes(table3, 3)]
    return FIXED.linear(DISPLACEMENT_TABLE, pages, D)
end

# 기계 하나의 (ṁ, τ). 펌프: Δp = p_B − p_A, 모터: Δp = p_A − p_B. ω = ω_R − ω_C.
function machine_flows(variant, is_pump, p_a, p_b, ω, D)
    D_nom = NOMINAL_DISPLACEMENT
    ρ = (FIXED.density(p_a) + FIXED.density(p_b)) / 2
    Δp = is_pump ? p_b - p_a : p_a - p_b
    m_ideal = ρ * D * ω
    τ_ideal = D * Δp
    model = variant.loss_model
    if model === :analytical
        η_v, η_m = 0.92, 0.88
        K = is_pump ? D_nom * FIXED.NOMINAL_SPEED * (1 - η_v) / FIXED.NOMINAL_PRESSURE :
            D_nom * FIXED.NOMINAL_SPEED * (1 / η_v - 1) / FIXED.NOMINAL_PRESSURE
        τ_nominal = is_pump ? (1 - η_m) / η_m * D_nom * FIXED.NOMINAL_PRESSURE : (1 - η_m) * D_nom * FIXED.NOMINAL_PRESSURE
        k = (τ_nominal - variant.no_load_torque_N_m) / FIXED.NOMINAL_PRESSURE
        m_leak = K * ρ * Δp
        τ_fr = (variant.no_load_torque_N_m + k * abs(Δp * D / D_nom)) * tanh(4ω / (5e-5 * FIXED.NOMINAL_SPEED))
    elseif model === :tabulated_loss
        m_leak = ρ * lookup3(VOLUMETRIC_LOSS3, Δp, ω, D; odd_pressure=true)
        # 가변 용량 기계는 고정 용량과 달리 tanh(4ω/ω_th)를 곱하지 않는다 (문서, Simscape 대조 2026-12-22).
        τ_fr = lookup3(MECHANICAL_LOSS3, Δp, ω, D; odd_speed=true)
    elseif model === :input_loss
        m_leak = ρ * FIXED.LOSS_INPUTS[1] * tanh(4Δp / FIXED.PRESSURE_THRESHOLD)
        τ_fr = FIXED.LOSS_INPUTS[2] * tanh(4ω / FIXED.SPEED_THRESHOLD)
    else
        if model === :tabulated_efficiency
            η_v = lookup3(VOLUMETRIC_EFFICIENCY3, Δp, ω, D)
            η_m = lookup3(MECHANICAL_EFFICIENCY3, Δp, ω, D)
        else
            η_v, η_m = FIXED.EFFICIENCY_INPUTS
        end
        α = tanh(4Δp / FIXED.PRESSURE_THRESHOLD) * tanh(4ω / FIXED.SPEED_THRESHOLD) * tanh(4D / DISPLACEMENT_THRESHOLD)
        # 문서의 암시 식을 이분법으로 푼다.
        if is_pump
            leak_equation = l -> l - ((1 - η_v) * m_ideal * (1 + α) / 2 + (η_v - 1) * (m_ideal - l) * (1 - α) / 2)
            friction_equation = f -> f - ((1 - η_m) * (τ_ideal + f) * (1 + α) / 2 + (η_m - 1) * τ_ideal * (1 - α) / 2)
        else
            leak_equation = l -> l - ((1 - η_v) * (m_ideal + l) * (1 + α) / 2 + (η_v - 1) * m_ideal * (1 - α) / 2)
            friction_equation = f -> f - ((1 - η_m) * τ_ideal * (1 + α) / 2 + (η_m - 1) * (τ_ideal - f) * (1 - α) / 2)
        end
        leak_scale = 10 * abs(m_ideal) + 1e-9
        friction_scale = 10 * abs(τ_ideal) + 1e-9
        m_leak = FIXED.bisect(leak_equation, -leak_scale, leak_scale)
        τ_fr = FIXED.bisect(friction_equation, -friction_scale, friction_scale)
    end
    if is_pump
        return m_ideal - m_leak, τ_ideal + τ_fr
    end
    return m_ideal + m_leak, τ_ideal - τ_fr
end

function v1_outputs(t)
    amplitude, bias, frequency = FIXED.M1_SPEED
    ω = amplitude * sin(2π * frequency * t) + bias
    D = displacement_input(t)
    outputs = Float64[]
    for variant in VARIABLE_MACHINE_VARIANTS
        balance(p_b) = machine_flows(variant, true, FIXED.BASE_PA, p_b, ω, D)[1] -
            FIXED.LEAKAGE_CONDUCTANCE * (p_b - FIXED.BASE_PA)
        p_b = FIXED.bisect(balance, 1.0, FIXED.BASE_PA + 3e7)
        flow, torque = machine_flows(variant, true, FIXED.BASE_PA, p_b, ω, D)
        push!(outputs, flow, torque)
    end
    return outputs
end

function v2_inlet(t)
    amplitude, bias, frequency = FIXED.M2_PRESSURE
    return amplitude * sin(2π * frequency * t) + bias
end

# V2 상태 x = [ω_1, θ_1, …, ω_5, θ_5].
function v2_rhs!(dx, x, t)
    p_in = v2_inlet(t)
    D = displacement_input(t)
    for (k, variant) in enumerate(VARIABLE_MACHINE_VARIANTS)
        ω = x[2k - 1]
        torque = machine_flows(variant, false, p_in, FIXED.BASE_PA, ω, D)[2]
        dx[2k - 1] = (torque - FIXED.SHAFT.damping_N_m_s_rad * ω) / FIXED.SHAFT.inertia_kg_m2
        dx[2k] = ω
    end
    return nothing
end

function v2_outputs(x, t)
    p_in = v2_inlet(t)
    D = displacement_input(t)
    outputs = Float64[]
    for (k, variant) in enumerate(VARIABLE_MACHINE_VARIANTS)
        flow = machine_flows(variant, false, p_in, FIXED.BASE_PA, x[2k - 1], D)[1]
        push!(outputs, flow, x[2k - 1], x[2k])
    end
    return outputs
end

"""
    il_variable_machines_reference(name="V1")

V1은 시각마다 펌프 B 압력을 이분법으로 푼다. V2는 축 각속도와 각을 NuriODE DOPRI5 (rtol 1e-12)로 적분한다.
"""
function il_variable_machines_reference(name="V1")
    times_s = collect(range(0.0, IL_VARIABLE_MACHINES_END_S; length=IL_VARIABLE_MACHINES_STEPS + 1))
    if name == "V1"
        return (times_s=times_s, outputs=reduce(hcat, [v1_outputs(t) for t in times_s]))
    end
    x0 = zeros(2 * length(VARIABLE_MACHINE_VARIANTS))
    problem = ODEProblem(v2_rhs!, x0, (0.0, IL_VARIABLE_MACHINES_END_S))
    integrator = DormandPrinceIntegrator(problem, DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-10))
    columns = [v2_outputs(x0, 0.0)]
    for t in times_s[2:end]
        push!(columns, v2_outputs(copy(advance_dopri5_to!(integrator, t)), t))
    end
    return (times_s=times_s, outputs=reduce(hcat, columns))
end

"""
    il_variable_machines_simscape(name="V1")

Simscape 기록 `benchmarks/data/simscape_lib_fluid_systems_il_variable_machines_<name>.csv`가 있으면 읽고, 없으면 nothing이다.
"""
function il_variable_machines_simscape(name="V1")
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_il_variable_machines_$name.csv")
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
    il_variable_machines_relative_error(outputs, reference)

고정 용량 기계의 상대 오차 (행마다 최대 절대 오차를 그 행 기준값의 최대 크기로 나눈 값의 최댓값)를 그대로 쓴다.
시험 모듈에 고정 용량 기계의 고정 장치가 함께 들어와도 이름이 겹치지 않게 따로 둔다.
"""
il_variable_machines_relative_error(outputs, reference) = il_machines_relative_error(outputs, reference)

end
