# 작업 504c 기체-액체 탱크 (Tank (G-IL), Tank (G-TL))의 시험 모델 GL1, GL2와 독립 기준해다.
# 기준해는 블록 코드를 쓰지 않고 문서 식을 이 파일에서 다시 세운다 (물성 함수는 NuriNetwork의 것을 읽는다).
# 기체 역류 문턱 (Mach_rev)은 1e-9로 둔다. 그러면 포트 대류는 순수 풍상이 된다 (들어오는 흐름은 저장조 전엔탈피,
# 나가는 흐름은 탱크 전엔탈피를 나른다). 기체 저항은 공칭 밀도 보정이 없다 (단열, 전엔탈피 보존).
module GasLiquidTanksFixtures

using NuriNetwork
using NuriODE: DormandPrince, DormandPrinceIntegrator, ODEProblem, advance_dopri5_to!
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

export GAS_LIQUID_TANKS_MODELS, GAS_LIQUID_TANKS_STEPS, GAS_LIQUID_TANKS_END_S, GAS_LIQUID_TANKS_REFERENCE_LIMITS,
    GAS_LIQUID_TANK_PARAMETERS, build_gas_liquid_tanks_network, build_gas_liquid_tanks_system,
    gas_liquid_tanks_reference, gas_liquid_tanks_simscape, gas_liquid_tanks_relative_error

const GAS_LIQUID_TANKS_MODELS = ("GL1", "GL2")
const GAS_LIQUID_TANKS_STEPS = 100
const GAS_LIQUID_TANKS_END_S = 1.0
const ATMOSPHERIC_PA = 101325.0
const REVERSAL_MACH = 1e-9
const GAS = NuriNetwork.GasProperties(; reversal_mach=REVERSAL_MACH)
const IL_FLUID = (density_kg_m3=870, bulk_modulus_Pa=1.5e9, kinematic_viscosity_m2_s=2e-5, air_fraction=0)
const TL_FLUID = NuriNetwork.DEFAULT_THERMAL_LIQUID

# 탱크: V_T 2e-2 m³, 단면적 0.05 m², 액체 입구 A2 (높이 0.05 m, 유입), B2 (바닥, 출구), 면적 1e-3 m²,
# 기체 입구 면적 1e-3 m², 시작 V_L 1e-2 m³, p 2e5 Pa, 기체 300 K, 액체 (GL2) 300 K.
const GAS_LIQUID_TANK_PARAMETERS = (total_volume_m3=2e-2, gas_inlet_areas_m2=[1e-3, 1e-3],
    inlet_heights_m=[0.05, 0.0], inlet_areas_m2=[1e-3, 1e-3], tank_area_m2=0.05, initial_volume_m3=1e-2,
    initial_pressure_Pa=2e5, initial_temperature_K=300.0)
const INITIAL_LIQUID_TEMPERATURE_K = 300.0
# 기체 입구 저장조 3.5e5 Pa, 320 K. 출구 저장조는 대기압 300 K. 두 기체 저항 Δp_nom 1e5 Pa at 0.02 kg/s.
const GAS_INLET = (pressure_Pa=3.5e5, temperature_K=320.0)
const GAS_OUTLET_TEMPERATURE_K = 300.0
const GAS_RESISTANCE = (nominal_pressure_drop_Pa=1e5, nominal_mass_flow_kg_s=0.02, area_m2=1e-3,
    laminar_fraction=1e-3)
const GAS_PORT_AREA_M2 = 1e-3
# 액체 유입 원천 ṁ(t) = A sin(2πνt) + b [kg/s].
const LIQUID_INFLOW = (0.5, 1.0, 1.0)
# GL1 출구 층류 누설 (원 d, L), GL2 출구 흐름 저항.
const IL_LEAKAGE = (diameter_m=5e-3, length_m=0.5)
const TL_RESISTANCE = (nominal_pressure_drop_Pa=1e5, nominal_mass_flow_kg_s=0.5, area_m2=1e-3, laminar_fraction=1e-3)
const LIQUID_INLET_TEMPERATURE_K = 330.0
const LIQUID_OUTLET_TEMPERATURE_K = 300.0
# 벽 대류: 기체 쪽 (면적 0.5 m², 20 W/(m²·K)), 액체 쪽 GL2 (면적 0.5 m², 200 W/(m²·K)), 주변 280 K.
const GAS_WALL = (area_m2=0.5, coefficient_W_m2_K=20.0)
const LIQUID_WALL = (area_m2=0.5, coefficient_W_m2_K=200.0)
const AMBIENT_TEMPERATURE_K = 280.0

# 열은 DOPRI5, BDF, NDF 순이다. 각 열은 rtol 1e-6, 1e-8, 1e-10의 한계다.
# 측정 최대 (2026-12-22, GL1 BDF 2.1e-9, GL2 BDF 1.2e-9)의 4배를 유효숫자 한 자리로 올림했다.
# DOPRI5는 비강성이라 rtol에 상관없이 3e-11 안이다.
const GAS_LIQUID_TANKS_REFERENCE_LIMITS = (
    GL1=((2e-10, 2e-10, 2e-10), (2e-5, 4e-7, 9e-9), (1e-5, 3e-7, 9e-9)),
    GL2=((7e-11, 7e-11, 7e-11), (9e-6, 3e-7, 5e-9), (6e-6, 3e-7, 6e-9)))

"""
    build_gas_liquid_tanks_network(name="GL1")

기체: 저장조 g0 (3.5e5 Pa, 320 K) → 저항 → ga (탱크 A1, 압력 센서) / 탱크 B1 (gb) → 저항 → 출구 저장조 (대기압, 300 K).
기체 열 포트 h1 → 대류 → 주변 280 K, h1에 온도 센서. 액체: 대기 저장조 l0 → 유량 원천 (입력) → la (탱크 A2),
탱크 B2 (lb) → 유량 센서 → lc → 출구 (GL1 층류 누설, GL2 흐름 저항) → 대기 저장조.
GL1은 Tank (G-IL)과 등온 액체 물성 블록, GL2는 Tank (G-TL)과 기본 물이다. GL2는 액체 열 포트 h2 → 대류 → 주변,
h2에 온도 센서, 입구 저장조 330 K, 출구 300 K다.
출력: GL1 (V, L, p, T_G, ṁ_out), GL2 (V, L, p, T_G, T_L, ṁ_out). 입력: 액체 유입 ṁ.
"""
function build_gas_liquid_tanks_network(name="GL1")
    network = PhysicalNetwork()
    add_component!(network, "gas_properties", GasPropertiesG(; reversal_mach=REVERSAL_MACH), "g0")
    add_component!(network, "gas_inlet", ReservoirG(; pressure_spec=:specified,
        reservoir_pressure_Pa=GAS_INLET.pressure_Pa, reservoir_temperature_K=GAS_INLET.temperature_K,
        area_m2=GAS_PORT_AREA_M2), "g0")
    add_component!(network, "gas_resistance_in", FlowResistanceG(; GAS_RESISTANCE...), "g0", "ga")
    if name == "GL1"
        add_component!(network, "tank", TankGIL(; GAS_LIQUID_TANK_PARAMETERS...), "ga", "gb", "la", "lb", "h1")
    elseif name == "GL2"
        add_component!(network, "tank", TankGTL(; GAS_LIQUID_TANK_PARAMETERS...,
            initial_liquid_temperature_K=INITIAL_LIQUID_TEMPERATURE_K), "ga", "gb", "la", "lb", "h1", "h2")
    else
        throw(ArgumentError("unknown model $name"))
    end
    add_component!(network, "gas_pressure", PressureTemperatureSensorG(), "ga")
    add_component!(network, "gas_temperature", TemperatureSensor(), "h1", "ground")
    add_component!(network, "gas_resistance_out", FlowResistanceG(; GAS_RESISTANCE...), "gb", "gout")
    add_component!(network, "gas_outlet", ReservoirG(; reservoir_temperature_K=GAS_OUTLET_TEMPERATURE_K,
        area_m2=GAS_PORT_AREA_M2), "gout")
    add_component!(network, "gas_wall", ConvectiveHeatTransfer(; GAS_WALL...), "h1", "ambient")
    add_component!(network, "ambient", TemperatureSource(; temperature_K=AMBIENT_TEMPERATURE_K), "ambient")
    if name == "GL1"
        add_component!(network, "liquid_properties", IsothermalLiquidPropertiesIL(; IL_FLUID...), "l0")
        add_component!(network, "liquid_inlet", ReservoirIL(), "l0")
        add_component!(network, "source", FlowRateSourceIL(), "l0", "la")
        add_component!(network, "flow", FlowRateSensorIL(), "lb", "lc")
        add_component!(network, "leakage", LaminarLeakageIL(; IL_LEAKAGE...), "lc", "lr")
        add_component!(network, "liquid_outlet", ReservoirIL(), "lr")
        return network
    end
    add_component!(network, "liquid_temperature", TemperatureSensor(), "h2", "ground")
    add_component!(network, "liquid_wall", ConvectiveHeatTransfer(; LIQUID_WALL...), "h2", "ambient")
    add_component!(network, "liquid_inlet", ReservoirTL(; reservoir_temperature_K=LIQUID_INLET_TEMPERATURE_K), "l0")
    add_component!(network, "source", FlowRateSourceTL(; power_spec=:none), "l0", "la")
    add_component!(network, "flow", FlowRateSensorTL(; energy_flow=false), "lb", "lc")
    add_component!(network, "resistance", FlowResistanceTL(; TL_RESISTANCE...), "lc", "lr")
    add_component!(network, "liquid_outlet", ReservoirTL(; reservoir_temperature_K=LIQUID_OUTLET_TEMPERATURE_K), "lr")
    return network
end

function build_gas_liquid_tanks_system(name="GL1")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(build_gas_liquid_tanks_network(name)))
    amplitude, bias, frequency_Hz = LIQUID_INFLOW
    add_block!(system, "inflow", SineWave(; amplitude, bias, frequency_Hz, phase_rad=0.0))
    connect!(system, ("inflow", 1), ("net", 1))
    return system
end

# ---------------------------------------------------------------------------
# 독립 기준해
# ---------------------------------------------------------------------------

const GRAVITY = 9.81
sine(parameters, t) = parameters[1] * sin(2π * parameters[3] * t) + parameters[2]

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

# 완전 기체: R = 287, c_p = 1000, h = h_ref + c_p (T − T_ref).
const GAS_R = 287.0
const GAS_CP = 1000.0
gas_density(T, p) = p / (GAS_R * T)
gas_enthalpy(T) = 420e3 + GAS_CP * (T - 293.15)

# 저항 p_A − p_B = K ṁ √(ṁ² + ṁ_lam²)를 ṁ에 대해 푼다.
function resistance_flow(drop_Pa, resistance)
    K = resistance.nominal_pressure_drop_Pa / resistance.nominal_mass_flow_kg_s^2
    laminar = resistance.laminar_fraction * resistance.nominal_mass_flow_kg_s
    limit = 10 * resistance.nominal_mass_flow_kg_s * max(1.0, sqrt(abs(drop_Pa) / resistance.nominal_pressure_drop_Pa))
    return bisect(flow -> K * flow * sqrt(flow^2 + laminar^2) - drop_Pa, -limit, limit)
end

"""
    gas_inflows(p, T)

기체 포트 두 개로 들어오는 질량 유량의 합 [kg/s]과 에너지 유량의 합 [W].
들어오는 흐름은 저장조 전엔탈피 h(T_r) + (ṁ/(S ρ_r))²/2, 나가는 흐름은 탱크 전엔탈피 h(T) + (ṁ/(S ρ))²/2를 나른다.
"""
function gas_inflows(p, T)
    area = GAS_PORT_AREA_M2
    tank_total(flow) = gas_enthalpy(T) + (flow / (area * gas_density(T, p)))^2 / 2
    inflow = resistance_flow(GAS_INLET.pressure_Pa - p, GAS_RESISTANCE)
    if inflow > 0
        inlet_density = gas_density(GAS_INLET.temperature_K, GAS_INLET.pressure_Pa)
        inflow_energy = inflow * (gas_enthalpy(GAS_INLET.temperature_K) + (inflow / (area * inlet_density))^2 / 2)
    else
        inflow_energy = inflow * tank_total(inflow)
    end
    outflow = resistance_flow(p - ATMOSPHERIC_PA, GAS_RESISTANCE)
    if outflow > 0
        outflow_energy = outflow * tank_total(outflow)
    else
        outlet_density = gas_density(GAS_OUTLET_TEMPERATURE_K, ATMOSPHERIC_PA)
        outflow_energy = outflow * (gas_enthalpy(GAS_OUTLET_TEMPERATURE_K) + (outflow / (area * outlet_density))^2 / 2)
    end
    return inflow - outflow, inflow_energy - outflow_energy
end

"""
    gas_rates(p, T, V_L, compliance, expansion_term, gas_heat, liquid_inflow, liquid_density, liquid_rate)

기체 질량·에너지 두 식에서 (ṗ, Ṫ_G)를 푼다. compliance는 −∂V_G/∂p (V_L ρ_L'/ρ_L 또는 V_L/β),
liquid_rate (a, b)는 Ṫ_L = a + b ṗ이고 expansion_term은 V_L α (GL1은 0)이다.
- 질량: (V_G ρ/p + ρ c) ṗ − V_G ρ/T Ṫ − ρ V_L α Ṫ_L = Σ ṁ_G + ρ Ṁ_L/ρ_L,
- 에너지: (V_G (h/(R T) − 1) + ρ h c) ṗ + (V_G ρ (c_p − h/T) + C_0) Ṫ − ρ h V_L α Ṫ_L = Q + Σ Φ_G + ρ h Ṁ_L/ρ_L.
C_0 = c_v ρ(p₀, T₀) A·1 mm는 Simscape 기록에 맞춘 항이다 (문서에 없음).
"""
function gas_rates(p, T, V_L, compliance, expansion_term, gas_heat, liquid_inflow, liquid_density, liquid_rate)
    V_G = GAS_LIQUID_TANK_PARAMETERS.total_volume_m3 - V_L
    ρ = gas_density(T, p)
    h = gas_enthalpy(T)
    mass_flow, energy_flow = gas_inflows(p, T)
    a, b = liquid_rate
    matrix = [V_G * ρ / p + ρ * compliance - ρ * expansion_term * b  -V_G * ρ / T;
        V_G * (h / (GAS_R * T) - 1) + ρ * h * compliance - ρ * h * expansion_term * b  V_G * ρ * (GAS_CP - h / T) + GAS_MINIMUM_LEVEL_CAPACITY]
    rhs = [mass_flow + ρ * liquid_inflow / liquid_density + ρ * expansion_term * a,
        gas_heat + energy_flow + ρ * h * liquid_inflow / liquid_density + ρ * h * expansion_term * a]
    return matrix \ rhs
end

# C_0 = c_v ρ(p₀, T₀) A·1 mm [J/K].
const GAS_MINIMUM_LEVEL_CAPACITY = (GAS_CP - GAS_R) *
    gas_density(GAS_LIQUID_TANK_PARAMETERS.initial_temperature_K, GAS_LIQUID_TANK_PARAMETERS.initial_pressure_Pa) *
    GAS_LIQUID_TANK_PARAMETERS.tank_area_m2 * 1e-3

gas_heat(T) = GAS_WALL.area_m2 * GAS_WALL.coefficient_W_m2_K * (AMBIENT_TEMPERATURE_K - T)
tank_level(V) = V / GAS_LIQUID_TANK_PARAMETERS.tank_area_m2

# GL1 액체: ρ_L(p) = ρ₀ exp((p − p_atm)/β). 출구 B2 (바닥): p_B = p + ρ_L g L − ṁ²/(2 ρ_L A²), ṁ = G (p_B − p_atm).
il_density(p) = IL_FLUID.density_kg_m3 * exp((p - ATMOSPHERIC_PA) / IL_FLUID.bulk_modulus_Pa)
const IL_CONDUCTANCE = π * IL_LEAKAGE.diameter_m^4 / (128 * IL_FLUID.kinematic_viscosity_m2_s * IL_LEAKAGE.length_m)

function il_outflow(p, M)
    ρ = il_density(p)
    static = p + ρ * GRAVITY * max(tank_level(M / ρ) - GAS_LIQUID_TANK_PARAMETERS.inlet_heights_m[2], 0.0)
    area = GAS_LIQUID_TANK_PARAMETERS.inlet_areas_m2[2]
    function balance(port_pressure)
        outflow = IL_CONDUCTANCE * (port_pressure - ATMOSPHERIC_PA)
        dynamic = outflow > 0 ? outflow^2 / (2 * ρ * area^2) : 0.0
        return port_pressure - static + dynamic
    end
    port_pressure = bisect(balance, ATMOSPHERIC_PA - 1e6, static + 1e6)
    return IL_CONDUCTANCE * (port_pressure - ATMOSPHERIC_PA)
end

# GL1 상태 x = [p, T_G, M_L].
function gl1_rates(x, t)
    p, T, M = x
    ρ_L = il_density(p)
    V_L = M / ρ_L
    liquid_inflow = sine(LIQUID_INFLOW, t) - il_outflow(p, M)
    compliance = V_L / IL_FLUID.bulk_modulus_Pa
    pressure_rate, temperature_rate = gas_rates(p, T, V_L, compliance, 0.0, gas_heat(T), liquid_inflow, ρ_L, (0.0, 0.0))
    return [pressure_rate, temperature_rate, liquid_inflow]
end

function gl1_outputs(x, t)
    p, T, M = x
    V = M / il_density(p)
    return [V, tank_level(V), p, T, il_outflow(p, M)]
end

# GL2 열액체 물성 (기본 물 표).
property(f, T, p) = f(TL_FLUID, T, p).value
tl_density(T, p) = property(NuriNetwork.tl_density, T, p)
tl_energy(T, p) = property(NuriNetwork.tl_internal_energy, T, p)
tl_enthalpy(T, p) = tl_energy(T, p) + p / tl_density(T, p)
const LIQUID_INLET_ENTHALPY = tl_enthalpy(LIQUID_INLET_TEMPERATURE_K, ATMOSPHERIC_PA)

# 풍상 온도 T_c: u(T_c, p) = u_I를 Newton으로 푼다.
function upwind_temperature(u_target, p, guess)
    T = guess
    for _ in 1:50
        slope = (tl_energy(T + 1e-3, p) - tl_energy(T - 1e-3, p)) / 2e-3
        step = (tl_energy(T, p) - u_target) / slope
        T -= step
        if abs(step) < 1e-13 * T
            break
        end
    end
    return T
end

# GL2 출구 B2: p_B = p + ρ g L − ṁ²/(2 ρ A²), p_B − p_atm = K ṁ √(ṁ² + ṁ_lam²).
function tl_outflow(p, M, T_L)
    ρ = tl_density(T_L, p)
    static = p + ρ * GRAVITY * max(tank_level(M / ρ) - GAS_LIQUID_TANK_PARAMETERS.inlet_heights_m[2], 0.0)
    area = GAS_LIQUID_TANK_PARAMETERS.inlet_areas_m2[2]
    K = TL_RESISTANCE.nominal_pressure_drop_Pa / TL_RESISTANCE.nominal_mass_flow_kg_s^2
    laminar = TL_RESISTANCE.laminar_fraction * TL_RESISTANCE.nominal_mass_flow_kg_s
    port_pressure(flow) = static - flow^2 / (2 * ρ * area^2)
    balance(flow) = port_pressure(flow) - ATMOSPHERIC_PA - K * flow * sqrt(flow^2 + laminar^2)
    flow = bisect(balance, 0.0, 10.0)
    return flow, port_pressure(flow)
end

# GL2 상태 x = [p, T_G, M_L, T_L].
function gl2_rates(x, t)
    p, T, M, T_L = x
    ρ_L = tl_density(T_L, p)
    V_L = M / ρ_L
    level = tank_level(V_L)
    β = property(NuriNetwork.tl_bulk_modulus, T_L, p)
    α = property(NuriNetwork.tl_expansion, T_L, p)
    c_p = property(NuriNetwork.tl_specific_heat, T_L, p)
    u = tl_energy(T_L, p)
    h_L = u + p / ρ_L
    inflow = sine(LIQUID_INFLOW, t)
    outflow, p_B = tl_outflow(p, M, T_L)
    heights = GAS_LIQUID_TANK_PARAMETERS.inlet_heights_m
    # 나가는 포트의 에너지 유량: ṁ (u_I + p_B/ρ(T_c, p_B)), u(T_c, p_B) = u_I.
    T_c = upwind_temperature(u, p_B, T_L)
    outflow_energy = outflow * (u + p_B / tl_density(T_c, p_B))
    liquid_heat = LIQUID_WALL.area_m2 * LIQUID_WALL.coefficient_W_m2_K * (AMBIENT_TEMPERATURE_K - T_L)
    # 액체 에너지: −T α V ṗ + c_p (M + ρ A·1 mm) Ṫ_L = Q₂ + Σ Φ + Σ ṁ_i g (h_i − L) − h Σ ṁ.
    # ρ A·1 mm는 Simscape 기록에 맞춘 항이다 (문서는 c_p ρ V).
    gravity_work = inflow * GRAVITY * (heights[1] - level) - outflow * GRAVITY * (heights[2] - level)
    liquid_rhs = liquid_heat + inflow * LIQUID_INLET_ENTHALPY - outflow_energy + gravity_work - h_L * (inflow - outflow)
    capacity = c_p * (M + ρ_L * GAS_LIQUID_TANK_PARAMETERS.tank_area_m2 * 1e-3)
    liquid_rate = (liquid_rhs / capacity, T_L * α * V_L / capacity)
    liquid_inflow = inflow - outflow
    pressure_rate, temperature_rate = gas_rates(p, T, V_L, V_L / β, V_L * α, gas_heat(T), liquid_inflow, ρ_L,
        liquid_rate)
    return [pressure_rate, temperature_rate, liquid_inflow, liquid_rate[1] + liquid_rate[2] * pressure_rate]
end

function gl2_outputs(x, t)
    p, T, M, T_L = x
    V = M / tl_density(T_L, p)
    outflow, _ = tl_outflow(p, M, T_L)
    return [V, tank_level(V), p, T, T_L, outflow]
end

function gas_liquid_start(name)
    c = GAS_LIQUID_TANK_PARAMETERS
    p = c.initial_pressure_Pa
    if name == "GL1"
        return [p, c.initial_temperature_K, il_density(p) * c.initial_volume_m3]
    end
    T_L = INITIAL_LIQUID_TEMPERATURE_K
    return [p, c.initial_temperature_K, tl_density(T_L, p) * c.initial_volume_m3, T_L]
end

"""
    gas_liquid_tanks_reference(name="GL1")

GL1 상태 (p, T_G, M_L), GL2 상태 (p, T_G, M_L, T_L)를 NuriODE DOPRI5 (rtol 1e-12)로 적분한다.
기체 두 식은 2 × 2 선형식으로 풀고, GL2는 액체 에너지 식에서 Ṫ_L = a + b ṗ를 먼저 넣는다. 출구 유량은 이분법이다.
"""
function gas_liquid_tanks_reference(name="GL1")
    times_s = collect(range(0.0, GAS_LIQUID_TANKS_END_S; length=GAS_LIQUID_TANKS_STEPS + 1))
    rates, outputs = name == "GL1" ? (gl1_rates, gl1_outputs) : (gl2_rates, gl2_outputs)
    rhs!(dx, x, t) = (dx .= rates(x, t); nothing)
    x0 = gas_liquid_start(name)
    problem = ODEProblem(rhs!, x0, (0.0, GAS_LIQUID_TANKS_END_S))
    integrator = DormandPrinceIntegrator(problem, DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-15))
    columns = [outputs(x0, 0.0)]
    for t in times_s[2:end]
        push!(columns, outputs(copy(advance_dopri5_to!(integrator, t)), t))
    end
    return (times_s=times_s, outputs=reduce(hcat, columns))
end

"""
    gas_liquid_tanks_simscape(name="GL1")

Simscape 기록 `benchmarks/data/simscape_lib_fluid_systems_gas_liquid_tanks_<name>.csv`가 있으면 읽고, 없으면 nothing이다.
"""
function gas_liquid_tanks_simscape(name="GL1")
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_gas_liquid_tanks_$name.csv")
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
    gas_liquid_tanks_relative_error(outputs, reference)

출력마다 max |y − y_ref| / max(max |y_ref|, 1e-12)의 최댓값이다.
"""
function gas_liquid_tanks_relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        scale = max(maximum(abs, reference[row, :]), 1e-12)
        worst = max(worst, maximum(abs, outputs[row, :] .- reference[row, :]) / scale)
    end
    return worst
end

end
