# 작업 503d 가변 용량 펌프·모터 (TL)의 시험 모델 W1 (펌프 5개), W2 (모터 5개)와 독립 기준해다.
# 회로는 503c의 H1, H2와 같고 고정 용량 기계를 가변 용량 기계로 바꾼다. 모든 회로는 같은 용량 입력 D(t)를 받는다.
# D(t)는 양수로 둔다 (흐름이 뒤집히면 열액체 온도가 저장조 사이에서 뛴다). 음수 D는 503b (IL)에서 확인했다.
# 기준해는 블록 코드를 쓰지 않고 문서 식을 다시 세운다 (503c 기준해의 회로 풀이에 가변 용량 식을 넣는다).
module TLVariableMachinesFixtures

using NuriNetwork
using NuriODE: DormandPrince, DormandPrinceIntegrator, ODEProblem, advance_dopri5_to!
using NuriSystem: BlockSystem, Constant, SineWave, add_block!, connect!

include("tl_machines_fixtures.jl")
const FIXED = TLMachinesFixtures

export TL_VARIABLE_MACHINES_MODELS, TL_VARIABLE_MACHINES_STEPS, TL_VARIABLE_MACHINES_END_S,
    TL_VARIABLE_MACHINES_REFERENCE_LIMITS, TL_VARIABLE_MACHINE_VARIANTS, build_tl_variable_machines_system,
    tl_variable_machines_reference, tl_variable_machines_simscape, tl_variable_machines_relative_error

const TL_VARIABLE_MACHINES_MODELS = ("W1", "W2")
const TL_VARIABLE_MACHINES_STEPS = 100
const TL_VARIABLE_MACHINES_END_S = 1.0
# 열은 DOPRI5, BDF, NDF 순이다. 각 열은 rtol 1e-6, 1e-8, 1e-10의 한계다.
# 측정 최대 (2026-12-22)의 4배를 유효숫자 한 자리로 올림했다. W1은 대수 모델이라 풀이기와 무관하게 5.0e-15다.
const TL_VARIABLE_MACHINES_REFERENCE_LIMITS = (W1=((2e-14, 2e-14, 2e-14), (2e-14, 2e-14, 2e-14), (2e-14, 2e-14, 2e-14)),
    W2=((8e-5, 2e-6, 6e-8), (4e-6, 8e-8, 2e-9), (5e-6, 8e-8, 2e-9)))

const NOMINAL_DISPLACEMENT = 30e-6 / (2π)
const DISPLACEMENT_THRESHOLD = 0.1e-6 / (2π)
# 용량 입력 D(t) = D_nom (0.4 cos(1.5πt) + 0.6) [m³/rad]. 0.2 D_nom ~ D_nom이다.
const DISPLACEMENT_INPUT = (0.4 * NOMINAL_DISPLACEMENT, 0.6 * NOMINAL_DISPLACEMENT, 0.75)
displacement_input(t) = DISPLACEMENT_INPUT[1] * cos(2π * DISPLACEMENT_INPUT[3] * t) + DISPLACEMENT_INPUT[2]

# 용량 축과 쪽마다 손실 배율 (503b와 같다).
const DISPLACEMENT_TABLE = [-30e-6, -10e-6, 10e-6, 30e-6] ./ (2π)
const PAGE_SCALES = (1.2, 1.5, 1.4, 1.0)
efficiency_pages(table) = cat([1 .- (1 .- table) .* s for s in PAGE_SCALES]...; dims=3)
loss_pages(table) = cat([table .* s for s in PAGE_SCALES]...; dims=3)
const VOLUMETRIC_EFFICIENCY3 = efficiency_pages(FIXED.VOLUMETRIC_EFFICIENCY)
const MECHANICAL_EFFICIENCY3 = efficiency_pages(FIXED.MECHANICAL_EFFICIENCY)
const VOLUMETRIC_LOSS3 = loss_pages(FIXED.VOLUMETRIC_LOSS)
const MECHANICAL_LOSS3 = loss_pages(FIXED.MECHANICAL_LOSS)

const COMMON = (nominal_displacement_m3_rad=NOMINAL_DISPLACEMENT, displacement_threshold_m3_rad=DISPLACEMENT_THRESHOLD,
    area_m2=FIXED.MACHINE_AREA_M2)
const TABLES = (pressure_table_Pa=FIXED.TABLE_PRESSURES, speed_table_rad_s=FIXED.TABLE_SPEEDS,
    displacement_table_m3_rad=DISPLACEMENT_TABLE)
const TL_VARIABLE_MACHINE_VARIANTS = (
    (; loss_model=:analytical, COMMON..., no_load_torque_N_m=0.2, nominal_viscosity_Pa_s=1e-3),
    (; loss_model=:tabulated_efficiency, COMMON..., TABLES..., volumetric_efficiency_table=VOLUMETRIC_EFFICIENCY3,
        mechanical_efficiency_table=MECHANICAL_EFFICIENCY3),
    (; loss_model=:tabulated_loss, COMMON..., TABLES..., volumetric_loss_table_m3_s=VOLUMETRIC_LOSS3,
        mechanical_loss_table_N_m=MECHANICAL_LOSS3),
    (; loss_model=:input_efficiency, COMMON...),
    (; loss_model=:input_loss, COMMON...),
)

"""
    build_tl_variable_machines_system(name="W1")

W1, W2는 503c의 H1, H2와 같은 회로에서 고정 용량 기계를 가변 용량 기계로 바꾼 것이다.
망 입력 순서: W2는 입구 압력 하나 뒤에, 회로 k마다 (W1은 ω 먼저) D, 손실 입력이다.
출력은 H1, H2와 같다.
"""
function build_tl_variable_machines_system(name="W1")
    network = PhysicalNetwork()
    motors = name == "W2"
    inlet = motors ? "hp" : "n0"
    add_component!(network, "inlet", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=FIXED.INLET_PA,
        pressure_input=motors, reservoir_temperature_K=FIXED.INLET_TEMPERATURE_K, area_m2=FIXED.RESERVOIR_AREA_M2), inlet)
    add_component!(network, "outlet", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=FIXED.OUTLET_PA,
        reservoir_temperature_K=FIXED.OUTLET_TEMPERATURE_K, area_m2=FIXED.RESERVOIR_AREA_M2), "out")
    for (k, variant) in enumerate(TL_VARIABLE_MACHINE_VARIANTS)
        add_component!(network, "flow$k", FlowRateSensorTL(), inlet, "a$k")
        if motors
            add_component!(network, "motor$k", VariableDisplacementMotorTL(; variant...), "a$k", "b$k", "r$k", "ground")
            add_component!(network, "resistance$k", LocalResistanceTL(; FIXED.H2_RESISTANCE...), "b$k", "out")
            add_component!(network, "inertia$k", Inertia(; inertia_kg_m2=FIXED.SHAFT.inertia_kg_m2), "r$k")
            add_component!(network, "damper$k", RotationalDamper(; damping_N_m_s_rad=FIXED.SHAFT.damping_N_m_s_rad),
                "r$k", "ground")
            add_component!(network, "motion$k", RotationalMotionSensor(), "r$k", "ground")
        else
            add_component!(network, "source$k", ControlledAngularVelocitySource(), "s$k", "ground")
            add_component!(network, "torque$k", TorqueSensor(), "s$k", "r$k")
            add_component!(network, "pump$k", VariableDisplacementPumpTL(; variant...), "a$k", "b$k", "r$k", "ground")
            add_component!(network, "resistance$k", LocalResistanceTL(; FIXED.H1_RESISTANCE...), "b$k", "out")
        end
        add_component!(network, "sensor$k", PressureTemperatureSensorTL(; temperature=true), "b$k")
    end
    system = BlockSystem()
    amplitude, bias, frequency_Hz = motors ? FIXED.H2_PRESSURE : FIXED.H1_SPEED
    add_block!(system, "u", SineWave(; amplitude, bias, frequency_Hz, phase_rad=0.0))
    amplitude, bias, frequency_Hz = DISPLACEMENT_INPUT
    add_block!(system, "d", SineWave(; amplitude, bias, frequency_Hz, phase_rad=π / 2))
    add_block!(system, "net", NetworkBlock(network))
    port = 1
    if motors
        connect!(system, ("u", 1), ("net", port))
        port += 1
    end
    for (k, variant) in enumerate(TL_VARIABLE_MACHINE_VARIANTS)
        if !motors
            connect!(system, ("u", 1), ("net", port))
            port += 1
        end
        connect!(system, ("d", 1), ("net", port))
        port += 1
        for (n, value) in enumerate(FIXED.input_values(variant))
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

# 3차원 표: 용량 쪽마다 503c 기준해의 거울상 보간을 하고 D 방향으로 선형 보간한다 (끝값 연장).
function lookup3(table3, Δp, ω, D; odd_pressure=false, odd_speed=false)
    pages = [FIXED.lookup(table3[:, :, k], Δp, ω; odd_pressure, odd_speed) for k in axes(table3, 3)]
    return FIXED.linear(DISPLACEMENT_TABLE, pages, D)
end

# 가변 용량 기계 하나의 (ṁ, τ). ρ̄는 두 포트 밀도의 평균, μ̄ = ρ̄ ν̄다.
function variable_flows(variant, is_pump, ρ, μ, Δp, ω, D)
    D_nom = NOMINAL_DISPLACEMENT
    m_ideal = ρ * D * ω
    τ_ideal = D * Δp
    model = variant.loss_model
    if model === :analytical
        η_v, η_m = 0.92, 0.88
        # K_HP = D_nom ω_nom μ_nom (1 − η_v)/Δp_nom (펌프), 모터는 (1/η_v − 1). ṁ_leak = K_HP ρ̄ Δp/μ̄.
        K = D_nom * FIXED.NOMINAL_SPEED * variant.nominal_viscosity_Pa_s * (is_pump ? 1 - η_v : 1 / η_v - 1) /
            FIXED.NOMINAL_PRESSURE
        τ_nominal = is_pump ? (1 - η_m) / η_m * D_nom * FIXED.NOMINAL_PRESSURE : (1 - η_m) * D_nom * FIXED.NOMINAL_PRESSURE
        k = (τ_nominal - variant.no_load_torque_N_m) / FIXED.NOMINAL_PRESSURE
        m_leak = K * ρ * Δp / μ
        τ_fr = (variant.no_load_torque_N_m + k * abs(Δp * D / D_nom)) * tanh(4ω / (5e-5 * FIXED.NOMINAL_SPEED))
    elseif model === :tabulated_loss
        m_leak = ρ * lookup3(VOLUMETRIC_LOSS3, Δp, ω, D; odd_pressure=true)
        # 가변 용량 기계는 손실 표 마찰에 tanh(4ω/ω_th)를 곱하지 않는다 (503b Simscape 대조).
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
        if is_pump
            leak_equation = l -> l - ((1 - η_v) * m_ideal * (1 + α) / 2 + (η_v - 1) * (m_ideal - l) * (1 - α) / 2)
            friction_equation = f -> f - ((1 - η_m) * (τ_ideal + f) * (1 + α) / 2 + (η_m - 1) * τ_ideal * (1 - α) / 2)
        else
            leak_equation = l -> l - ((1 - η_v) * (m_ideal + l) * (1 + α) / 2 + (η_v - 1) * m_ideal * (1 - α) / 2)
            friction_equation = f -> f - ((1 - η_m) * τ_ideal * (1 + α) / 2 + (η_m - 1) * (τ_ideal - f) * (1 - α) / 2)
        end
        m_leak = FIXED.linear_root(leak_equation)
        τ_fr = FIXED.linear_root(friction_equation)
    end
    if is_pump
        return m_ideal - m_leak, τ_ideal + τ_fr
    end
    return m_ideal + m_leak, τ_ideal - τ_fr
end

# 시각 t의 용량으로 503c 회로 풀이를 부른다.
function loop_at(variant, is_pump, p_a, ω, resistance, t)
    D = displacement_input(t)
    flows(v, pump, ρ, μ, Δp, speed) = variable_flows(v, pump, ρ, μ, Δp, speed, D)
    return FIXED.loop_state(variant, is_pump, p_a, ω, resistance, flows)
end

function w1_outputs(t)
    amplitude, bias, frequency = FIXED.H1_SPEED
    ω = amplitude * sin(2π * frequency * t) + bias
    h_in = FIXED.enthalpy(FIXED.INLET_TEMPERATURE_K, FIXED.INLET_PA)
    outputs = Float64[]
    for variant in TL_VARIABLE_MACHINE_VARIANTS
        flow, torque, p_b, T_b = loop_at(variant, true, FIXED.INLET_PA, ω, FIXED.H1_RESISTANCE, t)
        push!(outputs, flow, flow * h_in, torque, p_b, T_b)
    end
    return outputs
end

# W2 상태 x = [ω_1, θ_1, …, ω_5, θ_5].
function w2_rhs!(dx, x, t)
    p_in = FIXED.h2_inlet(t)
    for (k, variant) in enumerate(TL_VARIABLE_MACHINE_VARIANTS)
        ω = x[2k - 1]
        torque = loop_at(variant, false, p_in, ω, FIXED.H2_RESISTANCE, t)[2]
        dx[2k - 1] = (torque - FIXED.SHAFT.damping_N_m_s_rad * ω) / FIXED.SHAFT.inertia_kg_m2
        dx[2k] = ω
    end
    return nothing
end

function w2_outputs(x, t)
    p_in = FIXED.h2_inlet(t)
    h_in = FIXED.enthalpy(FIXED.INLET_TEMPERATURE_K, p_in)
    outputs = Float64[]
    for (k, variant) in enumerate(TL_VARIABLE_MACHINE_VARIANTS)
        flow, _, p_b, T_b = loop_at(variant, false, p_in, x[2k - 1], FIXED.H2_RESISTANCE, t)
        push!(outputs, flow, flow * h_in, x[2k - 1], x[2k], p_b, T_b)
    end
    return outputs
end

"""
    tl_variable_machines_reference(name="W1")

W1은 시각마다 회로별 p_B를 푼다 (503c 회로 풀이). W2는 축 각속도와 각을 NuriODE DOPRI5 (rtol 1e-12)로 적분한다.
"""
function tl_variable_machines_reference(name="W1")
    times_s = collect(range(0.0, TL_VARIABLE_MACHINES_END_S; length=TL_VARIABLE_MACHINES_STEPS + 1))
    if name == "W1"
        return (times_s=times_s, outputs=reduce(hcat, [w1_outputs(t) for t in times_s]))
    end
    x0 = zeros(2 * length(TL_VARIABLE_MACHINE_VARIANTS))
    problem = ODEProblem(w2_rhs!, x0, (0.0, TL_VARIABLE_MACHINES_END_S))
    integrator = DormandPrinceIntegrator(problem, DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-10))
    columns = [w2_outputs(x0, 0.0)]
    for t in times_s[2:end]
        push!(columns, w2_outputs(copy(advance_dopri5_to!(integrator, t)), t))
    end
    return (times_s=times_s, outputs=reduce(hcat, columns))
end

"""
    tl_variable_machines_simscape(name="W1")

Simscape 기록 `benchmarks/data/simscape_lib_fluid_systems_tl_variable_machines_<name>.csv`가 있으면 읽고, 없으면 nothing이다.
"""
function tl_variable_machines_simscape(name="W1")
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_tl_variable_machines_$name.csv")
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
    tl_variable_machines_relative_error(outputs, reference, name="W1")

503c의 상대 오차를 그대로 쓴다 (W1은 H1, W2는 H2 규칙: 온도 행은 273.15 K를 빼고, W2 온도 행은 t = 0을 뺀다).
"""
function tl_variable_machines_relative_error(outputs, reference, name="W1")
    return FIXED.tl_machines_relative_error(outputs, reference, name == "W2" ? "H2" : "H1")
end

end
