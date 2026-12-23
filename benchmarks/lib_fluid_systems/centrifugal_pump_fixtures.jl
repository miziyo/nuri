# 작업 503e 원심 펌프의 시험 모델 C1 (IL 해석), C2 (IL 1-D 표), C3 (IL 2-D 표), C4 (TL 해석)다.
# 회로 (IL): 대기 저장조 n0 → 유량 센서 → a → 펌프 (A = a, B = b) → b → 층류 누설 → n0.
# 체적실은 두지 않는다 (펌프 곡선은 Q ≤ 0에서 평평해 역류하면 ṁ이 정해지지 않는다. 대수 회로는 늘 정방향이다).
# 축: 관성 J가 마디 r에 있고 토크 원천 u(t) = U_b + U_a sin(2πt) [N·m]이 r을 민다. 펌프 R = r, C = 바닥. 축은 정지에서 출발한다.
# 회로 (TL): 같은 꼴에 열액체 부품 (물 표). 흐름 저항 (TL)은 b에서 다른 대기 저장조 n1로 간다. 포트 면적 0.01 m².
# 기준해 (IL): 상태 [ω, θ]의 식을 이 파일에서 세워 DOPRI5 (rtol 1e-12)로 푼다. 펌프 유량은 Δp(ṁ) = ṁ/G를
# 이분법으로 푼다. 곡선 Δp, τ는 블록 함수 `centrifugal_pump_pressure_torque`를 쓴다 (곡선은 Simscape 탐침 기록 19개와 1e-12로
# 맞춘 것을 단위 시험에서 따로 확인한다). 기준해 (TL): 같은 회로 BDF rtol 1e-12.
module CentrifugalPumpFixtures

using NuriNetwork
using NuriODE: BDF, DormandPrince, DormandPrinceIntegrator, ODEProblem, advance_dopri5_to!
using NuriSystem: BlockSystem, SineWave, add_block!, connect!, simulate

include(joinpath(dirname(@__DIR__), "thermal_liquid_pipe_fixtures.jl"))
using .ThermalLiquidPipeFixtures: thermal_liquid_water_table_keywords

export CENTRIFUGAL_PUMP_MODELS, CENTRIFUGAL_PUMP_STEPS, CENTRIFUGAL_PUMP_END_S, CENTRIFUGAL_PUMP, centrifugal_pump,
    build_centrifugal_pump_network, build_centrifugal_pump_system, centrifugal_pump_reference, centrifugal_pump_simscape,
    centrifugal_pump_relative_error

const CENTRIFUGAL_PUMP_MODELS = ("C1", "C2", "C3", "C4")
const CENTRIFUGAL_PUMP_STEPS = 100
const CENTRIFUGAL_PUMP_END_S = 2.0
const ATMOSPHERIC_PA = 101325.0
const IL_FLUID = (density_kg_m3=870, bulk_modulus_Pa=1.5e9, kinematic_viscosity_m2_s=2e-5, air_fraction=0)
# 층류 누설 ṁ = G Δp, G = π d⁴/(128 ν L) (약 1.9e-6 kg/(s·Pa)).
const LEAKAGE = (diameter_m=6.3e-3, length_m=1.0)
const SHAFT_INERTIA_KG_M2 = 0.05
const PORT_AREA_M2 = 0.01
# TL 흐름 저항: 3.4e5 Pa에서 0.65 kg/s.
const TL_RESISTANCE = (nominal_pressure_drop_Pa=3.4e5, nominal_mass_flow_kg_s=0.65)
# 모델마다 매질, 펌프 방식, 토크 (U_b, U_a) [N·m].
const CENTRIFUGAL_PUMP = (
    C1=(medium=:il, parameterization=:analytical, torque=(4.0, 2.0)),
    C2=(medium=:il, parameterization=:table_1d, torque=(6.0, 2.0)),
    C3=(medium=:il, parameterization=:table_2d, torque=(9.0, 2.0)),
    C4=(medium=:tl, parameterization=:analytical, torque=(4.0, 2.0)),
)

function centrifugal_pump(spec)
    if spec.medium === :tl
        return CentrifugalPumpTL(; parameterization=spec.parameterization, area_m2=PORT_AREA_M2)
    end
    return CentrifugalPumpIL(; parameterization=spec.parameterization)
end

"""
    build_centrifugal_pump_network(name)

출력: ω [rad/s], θ [rad], ṁ (A로 들어가는 질량 유량) [kg/s], p_b [Pa] (TL은 T_b [K]가 뒤에 붙는다).
"""
function build_centrifugal_pump_network(name)
    spec = getproperty(CENTRIFUGAL_PUMP, Symbol(name))
    network = PhysicalNetwork()
    add_component!(network, "torque", ControlledTorqueSource(), "r", "ground")
    add_component!(network, "shaft", Inertia(; inertia_kg_m2=SHAFT_INERTIA_KG_M2), "r")
    add_component!(network, "motion", RotationalMotionSensor(), "r", "ground")
    if spec.medium === :tl
        add_component!(network, "settings", ThermalLiquidSettingsTL(; thermal_liquid_water_table_keywords()...), "n0")
        add_component!(network, "atmosphere", ReservoirTL(; area_m2=PORT_AREA_M2), "n0")
        add_component!(network, "flow", FlowRateSensorTL(; energy_flow=false), "n0", "a")
        add_component!(network, "pump", centrifugal_pump(spec), "a", "b", "r", "ground")
        add_component!(network, "outlet", ReservoirTL(; area_m2=PORT_AREA_M2), "n1")
        add_component!(network, "resistance", FlowResistanceTL(; TL_RESISTANCE..., area_m2=PORT_AREA_M2), "b", "n1")
        add_component!(network, "sensor", PressureTemperatureSensorTL(; temperature=true), "b")
        return network
    end
    add_component!(network, "properties", IsothermalLiquidPropertiesIL(; IL_FLUID...), "n0")
    add_component!(network, "atmosphere", ReservoirIL(), "n0")
    add_component!(network, "flow", FlowRateSensorIL(), "n0", "a")
    add_component!(network, "pump", centrifugal_pump(spec), "a", "b", "r", "ground")
    add_component!(network, "leakage", LaminarLeakageIL(; LEAKAGE...), "b", "n0")
    add_component!(network, "sensor", PressureSensorIL(; pressure_measure=:absolute), "b")
    return network
end

function build_centrifugal_pump_system(name)
    spec = getproperty(CENTRIFUGAL_PUMP, Symbol(name))
    bias, amplitude = spec.torque
    system = BlockSystem()
    add_block!(system, "u", SineWave(; amplitude, bias, frequency_Hz=1.0, phase_rad=0.0))
    add_block!(system, "net", NetworkBlock(build_centrifugal_pump_network(name)))
    connect!(system, ("u", 1), ("net", 1))
    return system
end

# ---------------------------------------------------------------------------
# 독립 기준해 (IL)
# ---------------------------------------------------------------------------

const RHO0 = IL_FLUID.density_kg_m3
const BETA = IL_FLUID.bulk_modulus_Pa
density(p) = RHO0 * exp((p - ATMOSPHERIC_PA) / BETA)
const CONDUCTANCE = π * LEAKAGE.diameter_m^4 / (128 * IL_FLUID.kinematic_viscosity_m2_s * LEAKAGE.length_m)

# Δp(ṁ/ρ_A, ω) = ṁ/G를 ṁ에 대해 이분법으로 푼다 (Q > 0에서 Δp − ṁ/G는 ṁ에 대해 줄어든다). ρ_A = ρ(p_atm).
function pump_mass_flow(curve, speed)
    inlet_density = density(ATMOSPHERIC_PA)
    residual(mass_flow) = first(centrifugal_pump_pressure_torque(curve, mass_flow / inlet_density, speed,
        inlet_density)) - mass_flow / CONDUCTANCE
    lower = 0.0
    upper = 0.5
    while residual(upper) > 0
        upper *= 2
    end
    for _ in 1:200
        middle = (lower + upper) / 2
        if residual(middle) > 0
            lower = middle
        else
            upper = middle
        end
        if upper - lower <= 1e-16 * max(1.0, upper)
            break
        end
    end
    return (lower + upper) / 2
end

# 상태 [ω, θ]. J ω̇ = u − τ, θ̇ = ω.
function pump_rhs!(dx, state, spec, curve, t)
    speed = state[1]
    mass_flow = pump_mass_flow(curve, speed)
    inlet_density = density(ATMOSPHERIC_PA)
    _, torque = centrifugal_pump_pressure_torque(curve, mass_flow / inlet_density, speed, inlet_density)
    bias, amplitude = spec.torque
    dx[1] = (bias + amplitude * sin(2π * t) - torque) / SHAFT_INERTIA_KG_M2
    dx[2] = speed
    return nothing
end

function pump_outputs(state, spec, curve)
    mass_flow = pump_mass_flow(curve, state[1])
    return [state[1], state[2], mass_flow, ATMOSPHERIC_PA + mass_flow / CONDUCTANCE]
end

"""
    centrifugal_pump_reference(name)

IL은 독립 식 (DOPRI5 rtol 1e-12), TL은 같은 회로 BDF rtol 1e-12로 푼 기록 시각마다의 출력이다.
"""
function centrifugal_pump_reference(name)
    spec = getproperty(CENTRIFUGAL_PUMP, Symbol(name))
    times_s = collect(range(0.0, CENTRIFUGAL_PUMP_END_S; length=CENTRIFUGAL_PUMP_STEPS + 1))
    if spec.medium === :tl
        method = BDF(; relative_tolerance=1e-12, absolute_tolerance=1e-15)
        result = simulate(build_centrifugal_pump_system(name), method; t_end=CENTRIFUGAL_PUMP_END_S,
            n_steps=CENTRIFUGAL_PUMP_STEPS)
        return (times_s=times_s, outputs=result.outputs["net"])
    end
    curve = centrifugal_pump(spec).curve
    x0 = [0.0, 0.0]
    rhs!(dx, state, t) = pump_rhs!(dx, state, spec, curve, t)
    problem = ODEProblem(rhs!, x0, (0.0, CENTRIFUGAL_PUMP_END_S))
    integrator = DormandPrinceIntegrator(problem, DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-12))
    columns = [pump_outputs(x0, spec, curve)]
    for t in times_s[2:end]
        push!(columns, pump_outputs(copy(advance_dopri5_to!(integrator, t)), spec, curve))
    end
    return (times_s=times_s, outputs=reduce(hcat, columns))
end

"""
    centrifugal_pump_simscape(name)

Simscape 기록 `benchmarks/data/simscape_lib_fluid_systems_centrifugal_pump_<name>.csv`가 있으면 읽고, 없으면 nothing이다.
"""
function centrifugal_pump_simscape(name)
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_centrifugal_pump_$name.csv")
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
    centrifugal_pump_relative_error(outputs, reference)

행마다 최대 절대 오차를 그 행 기준값의 최대 크기로 나눈 값 가운데 최댓값이다.
"""
function centrifugal_pump_relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        worst = max(worst, maximum(abs, outputs[row, :] .- reference[row, :]) / maximum(abs, reference[row, :]))
    end
    return worst
end

end
