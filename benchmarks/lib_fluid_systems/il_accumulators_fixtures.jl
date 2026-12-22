# 작업 504 축압기·탱크 (IL)의 시험 모델 A1 (축압기 4개), T1 (탱크 3개)과 독립 기준해다.
# 기준해는 블록 코드를 쓰지 않고 문서 식을 이 파일에서 다시 세운다. 상태는 NuriODE DOPRI5 (rtol 1e-12)로 적분하고,
# 탱크 포트 압력은 시각마다 이분법으로 푼다.
module ILAccumulatorsFixtures

using NuriNetwork
using NuriODE: DormandPrince, DormandPrinceIntegrator, ODEProblem, advance_dopri5_to!
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

export IL_ACCUMULATORS_MODELS, IL_ACCUMULATORS_STEPS, IL_ACCUMULATORS_END_S, IL_ACCUMULATORS_REFERENCE_LIMITS,
    IL_ACCUMULATORS_FLUID, ACCUMULATOR_VARIANTS, TANK_VARIANTS, build_il_accumulators_network,
    build_il_accumulators_system, il_accumulators_reference, il_accumulators_simscape, il_accumulators_relative_error

const IL_ACCUMULATORS_MODELS = ("A1", "T1")
const IL_ACCUMULATORS_STEPS = 100
const IL_ACCUMULATORS_END_S = 1.0
const IL_ACCUMULATORS_FLUID = (density_kg_m3=870, bulk_modulus_Pa=1.5e9, kinematic_viscosity_m2_s=2e-5, air_fraction=0)
const ATMOSPHERIC_PA = 101325.0

# A1 입구 압력 p(t) = A sin(2πνt) + b [Pa]. 0.5–3.5 MPa로 두 축압기의 위·아래 멈춤을 모두 지난다.
const A1_PRESSURE = (1.5e6, 2e6, 1.0)
# T1 탱크 1 유입 ṁ(t) [kg/s], 탱크 3 압력 P(t) [Pa].
const T1_INFLOW = (0.5, 1.0, 1.0)
const T1_PRESSURE = (5e4, 1.5e5, 1.0)
# 층류 누설 (원 d, L). A1은 축압기 앞, T1은 탱크 출구 뒤.
const A1_LEAKAGE = (diameter_m=1e-2, length_m=0.5)
const T1_LEAKAGE = (diameter_m=1.5e-2, length_m=0.5)

# 열은 DOPRI5, BDF, NDF 순이다. 각 열은 rtol 1e-6, 1e-8, 1e-10의 한계다.
# 측정 최대의 4배를 유효숫자 한 자리로 올림했다. A1 DOPRI5는 멈춤의 꺾인 점 때문에 rtol을 줄여도 천천히 준다.
const IL_ACCUMULATORS_REFERENCE_LIMITS = (A1=((6e-3, 2e-4, 3e-7), (2e-3, 4e-6, 1e-7), (2e-4, 4e-6, 9e-8)),
    T1=((1e-5, 5e-6, 5e-8), (2e-5, 3e-7, 5e-9), (2e-5, 2e-7, 5e-9)))

const START_PRESSURE = A1_PRESSURE[2]
# 축압기 4개: 기체 충전 (압축성 있음, 없음), 스프링 (압축성 있음, 없음). 블록 기본값을 쓴다.
const ACCUMULATOR_VARIANTS = (
    (kind=:gas, dynamic_compressibility=true),
    (kind=:gas, dynamic_compressibility=false),
    (kind=:spring, dynamic_compressibility=true),
    (kind=:spring, dynamic_compressibility=false),
)

# 탱크 3개. 1: 대기압, 단면적 일정, 입구 2개 (A 유입 원천, B 출구 누설). 2: 지정 압력, 표 부피, 출구 하나.
# 3: 입력 압력, 단면적 일정, 출구 하나 (흐름이 양쪽으로 바뀐다). t = 0.33–0.5 s에 비어 빈 탱크 멈춤을 시험한다.
const TANK_VARIANTS = (
    (pressure_spec=:atmospheric, volume_spec=:constant_area, tank_area_m2=1e-3, inlet_heights_m=[0.1, 0.05],
        inlet_areas_m2=[1e-3, 1e-3], initial_volume_m3=1e-3, outlet_pressure_Pa=ATMOSPHERIC_PA),
    (pressure_spec=:specified, tank_pressure_Pa=2e5, volume_spec=:tabulated, level_table_m=[0.0, 0.8, 2.0],
        volume_table_m3=[0.0, 6e-4, 2e-3], inlet_heights_m=[0.1], inlet_areas_m2=[1e-3], initial_volume_m3=1.5e-3,
        outlet_pressure_Pa=2e5),
    (pressure_spec=:input, volume_spec=:constant_area, tank_area_m2=2e-3, inlet_heights_m=[0.0],
        inlet_areas_m2=[5e-4], initial_volume_m3=1e-3, initial_pressure_Pa=1.5e5, outlet_pressure_Pa=1.5e5),
)

function accumulator(variant)
    if variant.kind === :gas
        return GasChargedAccumulatorIL(; dynamic_compressibility=variant.dynamic_compressibility,
            initial_pressure_Pa=START_PRESSURE)
    end
    return SpringLoadedAccumulatorIL(; dynamic_compressibility=variant.dynamic_compressibility,
        initial_pressure_Pa=START_PRESSURE)
end

function tank(variant)
    keywords = Base.structdiff(variant, NamedTuple{(:outlet_pressure_Pa,)})
    return TankIL(; keywords...)
end

"""
    build_il_accumulators_network(name="A1")

A1: 입구 저장조 hp (압력 입력). 축압기 k마다 hp → 유량 센서 → m_k → 층류 누설 → a_k → 축압기,
a_k에 절대 압력 센서. 출력: 축압기마다 ṁ [kg/s], p_a [Pa].
T1: 탱크 k마다 출구 포트 t_k → 유량 센서 → l_k → 층류 누설 → 출구 저장조 r_k, t_k에 절대 압력 센서.
탱크 2, 3 회로에는 물성 블록을 따로 둔다. 탱크 1의 포트 A (s1)에는 대기 저장조 n0에서 질량 유량 원천 (입력)이 들어간다. 탱크 3의 압력은 입력이다.
출력: 탱크마다 (V, L), 출구 ṁ (탱크에서 나가는 방향), p_t. 입력 순서: 유입 ṁ, 탱크 3 압력.
"""
function build_il_accumulators_network(name="A1")
    network = PhysicalNetwork()
    if name == "A1"
        add_component!(network, "properties", IsothermalLiquidPropertiesIL(; IL_ACCUMULATORS_FLUID...), "hp")
        add_component!(network, "inlet", ReservoirIL(; pressure_input=true), "hp")
        for (k, variant) in enumerate(ACCUMULATOR_VARIANTS)
            add_component!(network, "flow$k", FlowRateSensorIL(), "hp", "m$k")
            add_component!(network, "leakage$k", LaminarLeakageIL(; A1_LEAKAGE...), "m$k", "a$k")
            add_component!(network, "accumulator$k", accumulator(variant), "a$k")
            add_component!(network, "pressure$k", PressureSensorIL(; pressure_measure=:absolute), "a$k")
        end
        return network
    end
    add_component!(network, "properties", IsothermalLiquidPropertiesIL(; IL_ACCUMULATORS_FLUID...), "n0")
    add_component!(network, "atmosphere", ReservoirIL(), "n0")
    add_component!(network, "source", FlowRateSourceIL(), "n0", "s1")
    for (k, variant) in enumerate(TANK_VARIANTS)
        if k == 1
            add_component!(network, "tank$k", tank(variant), "s1", "t$k")
        else
            # 탱크 2, 3의 회로는 n0와 이어지지 않으므로 물성 블록을 따로 둔다.
            add_component!(network, "properties$k", IsothermalLiquidPropertiesIL(; IL_ACCUMULATORS_FLUID...), "t$k")
            add_component!(network, "tank$k", tank(variant), "t$k")
        end
        add_component!(network, "flow$k", FlowRateSensorIL(), "t$k", "l$k")
        add_component!(network, "leakage$k", LaminarLeakageIL(; T1_LEAKAGE...), "l$k", "r$k")
        add_component!(network, "outlet$k", ReservoirIL(; pressure_spec=:specified,
            reservoir_pressure_Pa=variant.outlet_pressure_Pa), "r$k")
        add_component!(network, "pressure$k", PressureSensorIL(; pressure_measure=:absolute), "t$k")
    end
    return network
end

function build_il_accumulators_system(name="A1")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(build_il_accumulators_network(name)))
    if name == "A1"
        amplitude, bias, frequency_Hz = A1_PRESSURE
        add_block!(system, "u", SineWave(; amplitude, bias, frequency_Hz, phase_rad=0.0))
        connect!(system, ("u", 1), ("net", 1))
        return system
    end
    amplitude, bias, frequency_Hz = T1_INFLOW
    add_block!(system, "inflow", SineWave(; amplitude, bias, frequency_Hz, phase_rad=0.0))
    amplitude, bias, frequency_Hz = T1_PRESSURE
    add_block!(system, "pressure", SineWave(; amplitude, bias, frequency_Hz, phase_rad=0.0))
    connect!(system, ("inflow", 1), ("net", 1))
    connect!(system, ("pressure", 1), ("net", 2))
    return system
end

# ---------------------------------------------------------------------------
# 독립 기준해
# ---------------------------------------------------------------------------

const RHO0 = IL_ACCUMULATORS_FLUID.density_kg_m3
const BETA = IL_ACCUMULATORS_FLUID.bulk_modulus_Pa
const NU = IL_ACCUMULATORS_FLUID.kinematic_viscosity_m2_s
const GRAVITY = 9.81
density(p) = RHO0 * exp((p - ATMOSPHERIC_PA) / BETA)
density_slope(p) = density(p) / BETA
# 원 층류 누설: ṁ = π d⁴/(128 ν L) Δp.
leakage_conductance(leakage) = π * leakage.diameter_m^4 / (128 * NU * leakage.length_m)

# 블록 기본값 (절대압, PC 확인): 기체 V_T 8e-3, V_dead 4e-5, p_pr 1 MPa, k 1.4. 스프링 V_C 8e-3, p_pr 1, p_max 3 MPa.
# 멈춤 강성 1e4 MPa/m³.
const STIFFNESS = 1e10
const GAS = (total=8e-3, dead=4e-5, precharge=1e6, ratio=1.4)
const SPRING = (capacity=8e-3, preload=1e6, full=3e6)

# p_I(V_L)와 dp_I/dV_L.
function liquid_pressure(kind, V)
    if kind === :gas
        V_G = GAS.total - V
        p = GAS.precharge * (GAS.total / V_G)^GAS.ratio
        slope = GAS.ratio * p / V_G
        capacity = GAS.total - GAS.dead
    else
        K_spring = (SPRING.full - SPRING.preload) / SPRING.capacity
        p = SPRING.preload + K_spring * V
        slope = K_spring
        capacity = SPRING.capacity
    end
    if V >= capacity
        p += STIFFNESS * (V - capacity)
        slope += STIFFNESS
    elseif V <= 0
        p += STIFFNESS * V
        slope += STIFFNESS
    end
    return p, slope
end

function bisect(f, lower, upper)
    f_lower = f(lower)
    for _ in 1:300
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

sine(parameters, t) = parameters[1] * sin(2π * parameters[3] * t) + parameters[2]

# A1 상태 x = [V_1, …, V_4]. ṁ_k = G (p_in − p_I(V_k)).
function a1_flow(variant, V, t)
    p, _ = liquid_pressure(variant.kind, V)
    return leakage_conductance(A1_LEAKAGE) * (sine(A1_PRESSURE, t) - p)
end

function a1_rhs!(dx, x, t)
    for (k, variant) in enumerate(ACCUMULATOR_VARIANTS)
        flow = a1_flow(variant, x[k], t)
        p, slope = liquid_pressure(variant.kind, x[k])
        if variant.dynamic_compressibility
            capacity = density_slope(p) * x[k] * slope + density(p)
        else
            precharge = variant.kind === :gas ? GAS.precharge : SPRING.preload
            capacity = density(precharge)
        end
        dx[k] = flow / capacity
    end
    return nothing
end

function a1_outputs(x, t)
    outputs = Float64[]
    for (k, variant) in enumerate(ACCUMULATOR_VARIANTS)
        push!(outputs, a1_flow(variant, x[k], t), first(liquid_pressure(variant.kind, x[k])))
    end
    return outputs
end

function a1_start()
    return [bisect(V -> first(liquid_pressure(variant.kind, V)) - START_PRESSURE, -1e-3, 7.9e-3)
        for variant in ACCUMULATOR_VARIANTS]
end

# 탱크 높이 L(V): 단면적 일정 또는 표 1차 보간 (끝 구간 직선 연장).
function tank_level(variant, V)
    if variant.volume_spec === :constant_area
        return V / variant.tank_area_m2
    end
    volumes = variant.volume_table_m3
    levels = variant.level_table_m
    k = clamp(searchsortedlast(volumes, V), 1, length(volumes) - 1)
    return levels[k] + (levels[k + 1] - levels[k]) * (V - volumes[k]) / (volumes[k + 1] - volumes[k])
end

function tank_pressure(variant, t)
    if variant.pressure_spec === :input
        return sine(T1_PRESSURE, t)
    end
    if variant.pressure_spec === :specified
        return variant.tank_pressure_Pa
    end
    return ATMOSPHERIC_PA
end

# 출구 포트 (마지막 입구)의 압력 p_t와 나가는 유량 ṁ_out = G (p_t − p_r)을 푼다.
# 포트 식: p_t = P + ρ(P) g max(L − h, 0) − [ṁ_out > 0] ṁ_out²/(2 ρ(P) A²). V = M/ρ(P).
function tank_outlet(variant, M, t)
    P = tank_pressure(variant, t)
    G = leakage_conductance(T1_LEAKAGE)
    height = variant.inlet_heights_m[end]
    area = variant.inlet_areas_m2[end]
    V = M / density(P)
    static = P + density(P) * GRAVITY * max(tank_level(variant, V) - height, 0.0)
    function balance(p)
        outflow = G * (p - variant.outlet_pressure_Pa)
        dynamic = outflow > 0 ? outflow^2 / (2 * density(P) * area^2) : 0.0
        return p - static + dynamic
    end
    p = bisect(balance, variant.outlet_pressure_Pa - 1e6, variant.outlet_pressure_Pa + 1e6)
    return p, G * (p - variant.outlet_pressure_Pa)
end

# 상태 x = 탱크 질량 [kg]. dM/dt = ṁ_in − ṁ_out, 빈 탱크 (M ≤ 0)는 더 비지 않는다.
function t1_rhs!(dx, x, t)
    for (k, variant) in enumerate(TANK_VARIANTS)
        _, outflow = tank_outlet(variant, x[k], t)
        inflow = k == 1 ? sine(T1_INFLOW, t) : 0.0
        dx[k] = inflow - outflow
        if x[k] <= 0 && dx[k] < 0
            dx[k] = 0.0
        end
    end
    return nothing
end

function t1_outputs(x, t)
    outputs = Float64[]
    for (k, variant) in enumerate(TANK_VARIANTS)
        p, outflow = tank_outlet(variant, x[k], t)
        V = x[k] / density(tank_pressure(variant, t))
        push!(outputs, V, tank_level(variant, V), outflow, p)
    end
    return outputs
end

"""
    il_accumulators_reference(name="A1")

A1: 액체 부피 V_k를 적분한다. 압축성이 있으면 (ρ′(p) V p′(V) + ρ(p)) V̇ = ṁ, 없으면 ρ(p_pr) V̇ = ṁ,
ṁ = G (p_in − p_I(V)). T1: 질량 Ṁ = ṁ_in − ṁ_out (빈 탱크 멈춤), V = M/ρ(P), 출구 압력은 이분법.
모두 NuriODE DOPRI5 (rtol 1e-12)다.
"""
function il_accumulators_reference(name="A1")
    times_s = collect(range(0.0, IL_ACCUMULATORS_END_S; length=IL_ACCUMULATORS_STEPS + 1))
    if name == "A1"
        rhs!, outputs, x0 = a1_rhs!, a1_outputs, a1_start()
    else
        rhs!, outputs, x0 = t1_rhs!, t1_outputs, [density(tank_pressure(variant, 0.0)) * variant.initial_volume_m3
            for variant in TANK_VARIANTS]
    end
    problem = ODEProblem(rhs!, x0, (0.0, IL_ACCUMULATORS_END_S))
    integrator = DormandPrinceIntegrator(problem, DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-15))
    columns = [outputs(x0, 0.0)]
    for t in times_s[2:end]
        push!(columns, outputs(copy(advance_dopri5_to!(integrator, t)), t))
    end
    return (times_s=times_s, outputs=reduce(hcat, columns))
end

"""
    il_accumulators_simscape(name="A1")

Simscape 기록 `benchmarks/data/simscape_lib_fluid_systems_il_accumulators_<name>.csv`가 있으면 읽고, 없으면 nothing이다.
"""
function il_accumulators_simscape(name="A1")
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_il_accumulators_$name.csv")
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
    il_accumulators_relative_error(outputs, reference)

행마다 최대 절대 오차를 그 행 기준값의 최대 크기로 나눈 값 가운데 최댓값이다.
"""
function il_accumulators_relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        worst = max(worst, maximum(abs, outputs[row, :] .- reference[row, :]) / maximum(abs, reference[row, :]))
    end
    return worst
end

end
