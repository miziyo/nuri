# 작업 504b 축압기·탱크 (TL)의 시험 모델 C1과 독립 기준해다.
# 한 회로망에 Gas-Charged Accumulator (TL) 하나와 Tank (TL) 하나를 둔다. 둘 다 유량 원천으로 채운다.
# 기준해는 블록 코드를 쓰지 않고 문서 식을 이 파일에서 다시 세운다 (물성 표는 NuriNetwork의 열액체 물성 함수).
# 유량이 늘 0.3 kg/s 이상이라 포트 대류의 열전도 항 (G/ṁ)² ~ 1e-9는 넣지 않는다 (순수 풍상).
module TLAccumulatorsFixtures

using NuriNetwork
using NuriODE: DormandPrince, DormandPrinceIntegrator, ODEProblem, advance_dopri5_to!
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

export TL_ACCUMULATORS_MODELS, TL_ACCUMULATORS_STEPS, TL_ACCUMULATORS_END_S, TL_ACCUMULATORS_REFERENCE_LIMITS,
    TL_ACCUMULATOR_PARAMETERS, TL_TANK_PARAMETERS, build_tl_accumulators_network, build_tl_accumulators_system,
    tl_accumulators_reference, tl_accumulators_simscape, tl_accumulators_relative_error

const TL_ACCUMULATORS_MODELS = ("C1",)
const TL_ACCUMULATORS_STEPS = 100
const TL_ACCUMULATORS_END_S = 1.0
const FLUID = NuriNetwork.DEFAULT_THERMAL_LIQUID
const ATMOSPHERIC_PA = FLUID.atmospheric_pressure_Pa
const INLET_TEMPERATURE_K = 330.0
const OUTLET_TEMPERATURE_K = 300.0
const AMBIENT_TEMPERATURE_K = 280.0
# 원천 질량 유량 ṁ(t) = A sin(2πνt) + b [kg/s]: 축압기, 탱크.
const ACCUMULATOR_INFLOW = (0.2, 0.5, 1.0)
const TANK_INFLOW = (0.5, 1.0, 1.0)
# 축압기: V_T 1e-3 m³, V_dead 3e-4 m³ (V_C 7e-4), 게이지 충전 1 MPa, 시작 2 MPa, 300 K. t ≈ 0.6 s에 위 멈춤에 닿는다.
const TL_ACCUMULATOR_PARAMETERS = (capacity_m3=1e-3, dead_volume_m3=3e-4, precharge_gauge_Pa=1e6,
    specific_heat_ratio=1.4, area_m2=0.01, stiffness_Pa_m3=1e10, damping_Pa_s_m6=1e10, initial_pressure_Pa=2e6,
    initial_temperature_K=300.0)
# 탱크: 대기압, 단면적 1e-3 m², 입구 A (0.1 m, 유입), B (0.05 m, 출구), V(0) 1e-3 m³, 300 K.
const TL_TANK_PARAMETERS = (inlet_heights_m=[0.1, 0.05], inlet_areas_m2=[1e-3, 1e-3], tank_area_m2=1e-3,
    initial_volume_m3=1e-3, initial_temperature_K=300.0)
# 출구 흐름 저항 (Δp_nom 1e4 Pa at 1 kg/s, 층류 비 1e-3)과 탱크 벽 대류 (면적 1 m², 1000 W/(m²·K)).
const OUTLET_RESISTANCE = (nominal_pressure_drop_Pa=1e4, nominal_mass_flow_kg_s=1.0, area_m2=1e-3, laminar_fraction=1e-3)
const WALL = (area_m2=1.0, coefficient_W_m2_K=1000.0)

# 열은 DOPRI5, BDF, NDF 순이다. 각 열은 rtol 1e-6, 1e-8, 1e-10의 한계다.
# 측정 최대 (2026-12-22, 상태 p_L로 바꾼 뒤)의 4배를 유효숫자 한 자리로 올림했다.
# 가장 큰 오차는 위 멈춤에 닿은 뒤의 축압기 압력이다.
const TL_ACCUMULATORS_REFERENCE_LIMITS = (C1=((3e-4, 6e-6, 2e-7), (2e-4, 2e-6, 4e-8), (2e-4, 3e-6, 3e-8)),)

"""
    build_tl_accumulators_network(name="C1")

입구 저장조 n0 (대기압, 330 K). 원천 1 (입력 ṁ₁, 일률 없음): n0 → a → 축압기 (열 포트 h1, 단열),
a에 압력 센서, h1에 온도 센서. 원천 2 (입력 ṁ₂): n0 → s → 탱크 입구 A. 탱크 입구 B (t) → 유량 센서 → l →
흐름 저항 → 출구 저장조 out (대기압, 300 K). 탱크 열 포트 h2 → 대류 → 온도 원천 280 K. t에 압력 센서.
출력: p_a, T_acc, (V, L, T)_tank, ṁ_out, p_t. 입력 순서: ṁ₁, ṁ₂.
"""
function build_tl_accumulators_network(name="C1")
    network = PhysicalNetwork()
    add_component!(network, "inlet", ReservoirTL(; reservoir_temperature_K=INLET_TEMPERATURE_K), "n0")
    add_component!(network, "source1", FlowRateSourceTL(; power_spec=:none), "n0", "a")
    add_component!(network, "accumulator", GasChargedAccumulatorTL(; TL_ACCUMULATOR_PARAMETERS...), "a", "h1")
    add_component!(network, "pressure1", PressureTemperatureSensorTL(), "a")
    add_component!(network, "temperature1", TemperatureSensor(), "h1", "ground")
    add_component!(network, "source2", FlowRateSourceTL(; power_spec=:none), "n0", "s")
    add_component!(network, "tank", TankTL(; TL_TANK_PARAMETERS...), "s", "t", "h2")
    add_component!(network, "flow", FlowRateSensorTL(; energy_flow=false), "t", "l")
    add_component!(network, "resistance", FlowResistanceTL(; OUTLET_RESISTANCE...), "l", "out")
    add_component!(network, "outlet", ReservoirTL(; reservoir_temperature_K=OUTLET_TEMPERATURE_K), "out")
    add_component!(network, "pressure2", PressureTemperatureSensorTL(), "t")
    add_component!(network, "wall", ConvectiveHeatTransfer(; WALL...), "h2", "ambient")
    add_component!(network, "ambient", TemperatureSource(; temperature_K=AMBIENT_TEMPERATURE_K), "ambient")
    return network
end

function build_tl_accumulators_system(name="C1")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(build_tl_accumulators_network(name)))
    amplitude, bias, frequency_Hz = ACCUMULATOR_INFLOW
    add_block!(system, "inflow1", SineWave(; amplitude, bias, frequency_Hz, phase_rad=0.0))
    amplitude, bias, frequency_Hz = TANK_INFLOW
    add_block!(system, "inflow2", SineWave(; amplitude, bias, frequency_Hz, phase_rad=0.0))
    connect!(system, ("inflow1", 1), ("net", 1))
    connect!(system, ("inflow2", 1), ("net", 2))
    return system
end

# ---------------------------------------------------------------------------
# 독립 기준해
# ---------------------------------------------------------------------------

const GRAVITY = 9.81
property(f, T, p) = f(FLUID, T, p).value
density(T, p) = property(NuriNetwork.tl_density, T, p)
inner_energy(T, p) = property(NuriNetwork.tl_internal_energy, T, p)
enthalpy(T, p) = inner_energy(T, p) + p / density(T, p)
sine(parameters, t) = parameters[1] * sin(2π * parameters[3] * t) + parameters[2]
# 원천이 나르는 비엔탈피: 입구 저장조 (330 K, 대기압)의 h. 일률 없는 원천은 엔탈피 유량을 보존한다.
const INLET_ENTHALPY = enthalpy(INLET_TEMPERATURE_K, ATMOSPHERIC_PA)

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

# 축압기 정적 압력 p_s(V) = p_pr (V_T/V_G)^k + K_s 멈춤 항과 기울기.
function static_pressure(V)
    c = TL_ACCUMULATOR_PARAMETERS
    precharge = c.precharge_gauge_Pa + ATMOSPHERIC_PA
    V_G = c.capacity_m3 - V
    p = precharge * (c.capacity_m3 / V_G)^c.specific_heat_ratio
    slope = c.specific_heat_ratio * p / V_G
    liquid_capacity = c.capacity_m3 - c.dead_volume_m3
    if V >= liquid_capacity
        p += c.stiffness_Pa_m3 * (V - liquid_capacity)
        slope += c.stiffness_Pa_m3
    elseif V <= 0
        p += c.stiffness_Pa_m3 * V
        slope += c.stiffness_Pa_m3
    end
    return p, slope
end

# 액체 압력 p_L = p_s(V) + p_d, 위 멈춤에서 채우는 흐름의 감쇠 p_d = (V − V_C) K_d ṁ/ρ (ṁ > 0만).
# 상태는 p_L이다. V는 p_L = p_s(V) + p_d(V)를 이분법으로 풀고, S = dp_s/dV + K_d ṁ/ρ (멈춤 안)다.
function accumulator_volume(p_L, flow, ρ)
    c = TL_ACCUMULATOR_PARAMETERS
    liquid_capacity = c.capacity_m3 - c.dead_volume_m3
    damping(V) = V >= liquid_capacity && flow > 0 ? (V - liquid_capacity) * c.damping_Pa_s_m6 * flow / ρ : 0.0
    V = bisect(V -> first(static_pressure(V)) + damping(V) - p_L, -1e-4, c.capacity_m3 - 1e-9)
    _, slope = static_pressure(V)
    if V >= liquid_capacity && flow > 0
        slope += c.damping_Pa_s_m6 * flow / ρ
    end
    return V, slope
end

# 상태 (p_L, T). 물성은 (T, p_L)이다.
function accumulator_rates(p, T, t)
    flow = sine(ACCUMULATOR_INFLOW, t)
    ρ = density(T, p)
    V, S = accumulator_volume(p, flow, ρ)
    u = inner_energy(T, p)
    β = property(NuriNetwork.tl_bulk_modulus, T, p)
    α = property(NuriNetwork.tl_expansion, T, p)
    c_p = property(NuriNetwork.tl_specific_heat, T, p)
    h = u + p / ρ
    # 질량: ρ V (ṗ/β − α Ṫ) + ρ ṗ/S = ṁ. 에너지: V (ṗ (ρh/β − Tα) + Ṫ ρ (c_p − hα)) + ρ h ṗ/S = ṁ h_in.
    matrix = [ρ * V / β + ρ / S -ρ * V * α; V * (ρ * h / β - T * α) + ρ * h / S ρ * V * (c_p - h * α)]
    return matrix \ [flow, flow * INLET_ENTHALPY]
end

function tank_level(V)
    return V / TL_TANK_PARAMETERS.tank_area_m2
end

# 풍상 온도 T_c: u(T_c, p) = u_I를 Newton으로 푼다.
function upwind_temperature(u_target, p, guess)
    T = guess
    for _ in 1:50
        slope = (inner_energy(T + 1e-3, p) - inner_energy(T - 1e-3, p)) / 2e-3
        step = (inner_energy(T, p) - u_target) / slope
        T -= step
        if abs(step) < 1e-13 * T
            break
        end
    end
    return T
end

# 탱크 출구 B: p_B = P + ρ(T,P) g (L − h_B) − ṁ²/(2 ρ(T, P) A²), p_B − p_out = K ṁ √(ṁ² + ṁ_lam²).
# 동압의 밀도는 탱크 압력의 값이다 (IL 탱크 Simscape 대조, 2026-12-22).
function tank_outlet(M, T)
    P = ATMOSPHERIC_PA
    V = M / density(T, P)
    K = OUTLET_RESISTANCE.nominal_pressure_drop_Pa / OUTLET_RESISTANCE.nominal_mass_flow_kg_s^2
    laminar = OUTLET_RESISTANCE.laminar_fraction * OUTLET_RESISTANCE.nominal_mass_flow_kg_s
    area = TL_TANK_PARAMETERS.inlet_areas_m2[2]
    static = P + density(T, P) * GRAVITY * max(tank_level(V) - TL_TANK_PARAMETERS.inlet_heights_m[2], 0.0)
    port_pressure(flow) = static - flow^2 / (2 * density(T, P) * area^2)
    balance(flow) = port_pressure(flow) - ATMOSPHERIC_PA - K * flow * sqrt(flow^2 + laminar^2)
    flow = bisect(balance, 0.0, 10.0)
    return flow, port_pressure(flow)
end

function tank_rates(M, T, t)
    P = ATMOSPHERIC_PA
    inflow = sine(TANK_INFLOW, t)
    outflow, p_B = tank_outlet(M, T)
    ρ = density(T, P)
    u = inner_energy(T, P)
    h = u + P / ρ
    u_T = NuriNetwork.tl_internal_energy(FLUID, T, P).slope_T
    L = tank_level(M / ρ)
    # 나가는 포트의 에너지 유량: ṁ (u_I + p_B/ρ(T_c, p_B)), u(T_c, p_B) = u_I.
    T_c = upwind_temperature(u, p_B, T)
    outflow_energy = outflow * (u + p_B / density(T_c, p_B))
    heat = WALL.area_m2 * WALL.coefficient_W_m2_K * (AMBIENT_TEMPERATURE_K - T)
    # Ṁ = Σ ṁ, (M + ρ A 1 mm) (∂u/∂T) Ṫ = Σ Φ + Q − (h + g L) Σ ṁ (Simscape 기록에 맞춘 식, PC 2026-12-22).
    capacity = (M + ρ * TL_TANK_PARAMETERS.tank_area_m2 * 1e-3) * u_T
    temperature_rate = (inflow * INLET_ENTHALPY - outflow_energy - (h + GRAVITY * L) * (inflow - outflow) + heat) /
        capacity
    return inflow - outflow, temperature_rate, outflow, p_B
end

# 상태 x = [p_acc, T_acc, M_tank, T_tank]. 탱크 부피는 V = M/ρ(T, P)다.
function c1_rhs!(dx, x, t)
    dx[1], dx[2] = accumulator_rates(x[1], x[2], t)
    dx[3], dx[4], _, _ = tank_rates(x[3], x[4], t)
    return nothing
end

function c1_outputs(x, t)
    p_a = x[1]
    _, _, outflow, p_t = tank_rates(x[3], x[4], t)
    V = x[3] / density(x[4], ATMOSPHERIC_PA)
    return [p_a, x[2], V, tank_level(V), x[4], outflow, p_t]
end

function c1_start()
    c = TL_ACCUMULATOR_PARAMETERS
    tank_temperature = TL_TANK_PARAMETERS.initial_temperature_K
    tank_mass = density(tank_temperature, ATMOSPHERIC_PA) * TL_TANK_PARAMETERS.initial_volume_m3
    return [c.initial_pressure_Pa, c.initial_temperature_K, tank_mass, tank_temperature]
end

"""
    tl_accumulators_reference(name="C1")

상태 (p_acc, T_acc, M_tank, T_tank)를 NuriODE DOPRI5 (rtol 1e-12)로 적분한다. 축압기는 부피를 이분법으로 구한 뒤 2 × 2 선형식으로
(ṗ, Ṫ)를 풀고, 탱크 출구 유량은 이분법으로 푼다.
"""
function tl_accumulators_reference(name="C1")
    times_s = collect(range(0.0, TL_ACCUMULATORS_END_S; length=TL_ACCUMULATORS_STEPS + 1))
    x0 = c1_start()
    problem = ODEProblem(c1_rhs!, x0, (0.0, TL_ACCUMULATORS_END_S))
    integrator = DormandPrinceIntegrator(problem, DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-15))
    columns = [c1_outputs(x0, 0.0)]
    for t in times_s[2:end]
        push!(columns, c1_outputs(copy(advance_dopri5_to!(integrator, t)), t))
    end
    return (times_s=times_s, outputs=reduce(hcat, columns))
end

"""
    tl_accumulators_simscape(name="C1")

Simscape 기록 `benchmarks/data/simscape_lib_fluid_systems_tl_accumulators_<name>.csv`가 있으면 읽고, 없으면 nothing이다.
"""
function tl_accumulators_simscape(name="C1")
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_tl_accumulators_$name.csv")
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
    tl_accumulators_relative_error(outputs, reference)

행마다 최대 절대 오차를 그 행 기준값의 최대 크기로 나눈 값 가운데 최댓값이다.
"""
function tl_accumulators_relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        worst = max(worst, maximum(abs, outputs[row, :] .- reference[row, :]) / maximum(abs, reference[row, :]))
    end
    return worst
end

end
