# 작업 402 방향 밸브 시험 모델 D1 (IL 4방향 3위치), D2 (유압 4방향 K)의 망과 독립 기준해를 제공한다.
# 두 모델 모두 공급 압력 → 밸브 → 체적실 A, B (서로 층류 누설) → 탱크다. 입력은 스풀 위치 사인 하나다.
# 기준해는 블록 코드를 쓰지 않고 손으로 다시 쓴 상태 방정식 (p_A, p_B)을 DOPRI5 (rtol 1e-12)로 푼 것이다.
module DirectionalValves402Fixtures

using NuriNetwork
using NuriNetwork: DEFAULT_ISOTHERMAL_LIQUID, DEFAULT_HYDRAULIC_FLUID, liquid_density, liquid_density_derivative,
    hydraulic_bulk_modulus
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

export DIRECTIONAL_402_MODELS, DIRECTIONAL_402_STEPS, DIRECTIONAL_402_END_S,
    DIRECTIONAL_402_MAXIMUM_STEP_S, DIRECTIONAL_402_REFERENCE_LIMITS,
    build_directional_402_system, directional_402_reference, directional_402_relative_error

const DIRECTIONAL_402_MODELS = ("D1", "D2")
const DIRECTIONAL_402_STEPS = 200
const DIRECTIONAL_402_END_S = (D1=1.0, D2=0.5)
# 최대 걸음 [s]. 열림 매끈하게 하기 (Simscape smoothLimit)는 이음점에서 2차 미분이 끊긴다. DOPRI5가 이음점을
# 큰 걸음으로 넘으면 엄격한 허용오차에서 오차 한계를 넘어서 t_end/20000으로 묶는다 (2026-12-23 측정).
# D2는 작업 175에서 유로가 바뀐 뒤 (열림이 0을 자주 지남) t_end/100000으로 묶는다 (2026-12-24 측정).
const DIRECTIONAL_402_MAXIMUM_STEP_S = (D1=5e-5, D2=5e-6)

# 스풀 위치 u(t) = A sin(2πνt) + b의 (A [m], b [m], ν [Hz]).
const DIRECTIONAL_402_INPUT = (D1=(3e-3, 0.5e-3, 1.0), D2=(4e-4, 0.0, 2.0))

# 열은 DOPRI5, BDF, NDF 순이고, 각 열은 rtol 1e-6, 1e-8, 1e-10의 상대 오차 한계다 (검수 에이전트 측정값 (2026-12-17)의 약 4배).
const DIRECTIONAL_402_REFERENCE_LIMITS = (
    D1=((3e-6, 3e-8, 2e-10), (8e-6, 2e-7, 3e-9), (2e-5, 2e-7, 2e-9)),
    # D2 DOPRI5 rtol 1e-8은 작업 175의 유로 변경 뒤 4.3e-8이라 사용자 결정 (2026-12-24)으로 이 한 칸만 2e-7.
    D2=((7e-6, 2e-7, 3e-10), (2e-6, 3e-8, 5e-10), (3e-6, 3e-8, 5e-10)),
)

# D1 매개변수 (IL). 공급 계기 압력 4 MPa, 탱크는 대기압.
const D1_SUPPLY_PA = 101325.0 + 4e6
const D1_VOLUME_M3 = 5e-5
const D1_VALVE = (offset_PA_m=-2e-4, offset_PB_m=-2e-4, offset_AT_m=1e-4, offset_BT_m=1e-4, maximum_opening_m=4e-3,
    maximum_area_m2=1e-5, leakage_area_m2=1e-10, smoothing_factor=0.01)
const D1_LEAK = (diameter_m=1e-3, length_m=0.5)

# D2 매개변수 (H). 공급 계기 압력 10 MPa, 탱크 0.
const D2_SUPPLY_PA = 1e7
const D2_VOLUME_M3 = 1e-4
const D2_STROKE_M = 5e-4
const D2_MAXIMUM_AREA_M2 = 5e-5
const D2_LEAKAGE_AREA_M2 = 1e-12
const D2_LEAK_RESISTANCE = 5e11

function network_d1()
    network = PhysicalNetwork()
    add_component!(network, "tank", ReservoirIL(), "t")
    add_component!(network, "supply", PressureSourceIL(; source_type=:constant, pressure_differential_Pa=4e6), "t", "p")
    add_component!(network, "valve", FourWayThreePositionValveIL(; D1_VALVE...), "p", "a", "b", "t")
    add_component!(network, "chamber_a", ConstantVolumeChamberIL(; volume_m3=D1_VOLUME_M3), "a")
    add_component!(network, "chamber_b", ConstantVolumeChamberIL(; volume_m3=D1_VOLUME_M3), "b")
    add_component!(network, "leak", LaminarLeakageIL(; D1_LEAK...), "a", "b")
    add_component!(network, "sensor_a", PressureSensorIL(; pressure_measure=:absolute), "a")
    add_component!(network, "sensor_b", PressureSensorIL(; pressure_measure=:absolute), "b")
    return network
end

function network_d2()
    network = PhysicalNetwork()
    add_component!(network, "supply", HydraulicPressureSource(; source_type=:constant, pressure_Pa=D2_SUPPLY_PA), "ground", "p")
    valve = FourWayDirectionalValveVariantH(; laminar_spec=:reynolds, variant=:K, maximum_opening_m=D2_STROKE_M,
        maximum_area_m2=D2_MAXIMUM_AREA_M2, leakage_area_m2=D2_LEAKAGE_AREA_M2)
    add_component!(network, "valve", valve, "p", "a", "b", "ground")
    add_component!(network, "chamber_a", ConstantVolumeHydraulicChamber(; volume_m3=D2_VOLUME_M3), "a")
    add_component!(network, "chamber_b", ConstantVolumeHydraulicChamber(; volume_m3=D2_VOLUME_M3), "b")
    add_component!(network, "leak", LinearHydraulicResistance(; resistance_Pa_s_m3=D2_LEAK_RESISTANCE), "a", "b")
    add_component!(network, "sensor_a", HydraulicPressureSensor(), "a", "ground")
    add_component!(network, "sensor_b", HydraulicPressureSensor(), "b", "ground")
    return network
end

"""
    build_directional_402_system(name)

스풀 위치 사인을 망 입력 1에 연결한 시스템을 만든다. 출력은 (p_A, p_B)다.
"""
function build_directional_402_system(name)
    network = name == "D1" ? network_d1() : network_d2()
    amplitude, bias, frequency_Hz = getproperty(DIRECTIONAL_402_INPUT, Symbol(name))
    system = BlockSystem()
    add_block!(system, "u1", SineWave(; amplitude, bias, frequency_Hz, phase_rad=0.0))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("u1", 1), ("net", 1))
    return system
end

function spool_position(name, t)
    amplitude, bias, frequency_Hz = getproperty(DIRECTIONAL_402_INPUT, Symbol(name))
    return amplitude * sin(2π * frequency_Hz * t) + bias
end

# 손으로 다시 쓴 매끈한 열림 비 (Simscape smoothLimit, w = f/2): 양 끝 구간은 2차식, 가운데는 직선이다.
function reference_fraction(fraction, factor)
    width = factor / 2
    if fraction <= 0
        return 0.0
    elseif fraction < width
        return fraction^2 / (2 * width * (1 - width))
    elseif fraction <= 1 - width
        return (fraction - width / 2) / (1 - width)
    elseif fraction < 1
        return 1 - (1 - fraction)^2 / (2 * width * (1 - width))
    end
    return 1.0
end

# 손으로 다시 쓴 IL 경로 유량 (C_d 0.64, Re_c 150, 압력 회복 없음).
function reference_il_flow(opening_m, pressure_from_Pa, pressure_to_Pa)
    fraction = opening_m / D1_VALVE.maximum_opening_m
    smoothed = reference_fraction(fraction, D1_VALVE.smoothing_factor)
    area_m2 = D1_VALVE.leakage_area_m2 + smoothed * (D1_VALVE.maximum_area_m2 - D1_VALVE.leakage_area_m2)
    fluid = DEFAULT_ISOTHERMAL_LIQUID
    density = (liquid_density(fluid, pressure_from_Pa) + liquid_density(fluid, pressure_to_Pa)) / 2
    diameter_m = sqrt(4 * area_m2 / π)
    critical_Pa = density / 2 * (150 * fluid.kinematic_viscosity_m2_s / (0.64 * diameter_m))^2
    drop_Pa = pressure_from_Pa - pressure_to_Pa
    return 0.64 * area_m2 * sqrt(2 * density) * drop_Pa / (drop_Pa^2 + critical_Pa^2)^(1 / 4)
end

function d1_derivative!(dx, x, t)
    pressure_a = x[1]
    pressure_b = x[2]
    tank_Pa = 101325.0
    u = spool_position("D1", t)
    flow_pa = reference_il_flow(D1_VALVE.offset_PA_m + u, D1_SUPPLY_PA, pressure_a)
    flow_pb = reference_il_flow(D1_VALVE.offset_PB_m - u, D1_SUPPLY_PA, pressure_b)
    flow_at = reference_il_flow(D1_VALVE.offset_AT_m - u, pressure_a, tank_Pa)
    flow_bt = reference_il_flow(D1_VALVE.offset_BT_m + u, pressure_b, tank_Pa)
    # 원 관 층류 누설 ṁ = π d⁴/(128 ν L) Δp.
    leak = π * D1_LEAK.diameter_m^4 / (128 * DEFAULT_ISOTHERMAL_LIQUID.kinematic_viscosity_m2_s * D1_LEAK.length_m) *
        (pressure_a - pressure_b)
    fluid = DEFAULT_ISOTHERMAL_LIQUID
    dx[1] = (flow_pa - flow_at - leak) / (D1_VOLUME_M3 * liquid_density_derivative(fluid, pressure_a))
    dx[2] = (flow_pb - flow_bt + leak) / (D1_VOLUME_M3 * liquid_density_derivative(fluid, pressure_b))
    return nothing
end

# 손으로 다시 쓴 H 경로 유량 (C_d 0.7, Re_cr 12, h_max에서 자른 선형 면적).
function reference_h_flow(opening_m, drop_Pa)
    area_m2 = D2_LEAKAGE_AREA_M2 + D2_MAXIMUM_AREA_M2 * min(max(opening_m, 0.0), D2_STROKE_M) / D2_STROKE_M
    fluid = DEFAULT_HYDRAULIC_FLUID
    diameter_m = sqrt(4 * area_m2 / π)
    critical_Pa = fluid.density_kg_m3 / 2 * (12 * fluid.kinematic_viscosity_m2_s / (0.7 * diameter_m))^2
    return 0.7 * area_m2 * sqrt(2 / fluid.density_kg_m3) * drop_Pa / (drop_Pa^2 + critical_Pa^2)^(1 / 4)
end

function d2_derivative!(dx, x, t)
    pressure_a = x[1]
    pressure_b = x[2]
    u = spool_position("D2", t)
    # 변형 K: 가운데에서 P→A와 B→T가 열린다 (x₀ = h_max/2), P→B와 A→T는 닫힌다 (x₀ = 0).
    half = D2_STROKE_M / 2
    # 바꿈 4: Simscape K형의 유로는 P→A 둘 (x₀ = −h/2, 방향 +와 −), P→B (−h/2, −), B→T (−h/2, +)이고 A→T는 없다.
    # P→T1→T 우회 유로는 압력이 정해진 P와 탱크 사이라서 체적실 압력에 들어오지 않는다.
    flow_pa = reference_h_flow(-half + u, D2_SUPPLY_PA - pressure_a) + reference_h_flow(-half - u, D2_SUPPLY_PA - pressure_a)
    flow_pb = reference_h_flow(-half - u, D2_SUPPLY_PA - pressure_b)
    flow_at = 0.0
    flow_bt = reference_h_flow(-half + u, pressure_b)
    leak = (pressure_a - pressure_b) / D2_LEAK_RESISTANCE
    fluid = DEFAULT_HYDRAULIC_FLUID
    dx[1] = hydraulic_bulk_modulus(fluid, pressure_a, 1.4) / D2_VOLUME_M3 * (flow_pa - flow_at - leak)
    dx[2] = hydraulic_bulk_modulus(fluid, pressure_b, 1.4) / D2_VOLUME_M3 * (flow_pb - flow_bt + leak)
    return nothing
end

"""
    directional_402_reference(name)

기록 시각 tₖ = k t_end/N의 독립 기준해 (p_A, p_B)를 행렬로 반환한다.
"""
function directional_402_reference(name)
    end_s = getproperty(DIRECTIONAL_402_END_S, Symbol(name))
    times = collect(range(0.0, end_s; length=DIRECTIONAL_402_STEPS + 1))
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-12)
    rhs! = name == "D1" ? d1_derivative! : d2_derivative!
    state = name == "D1" ? [101325.0, 101325.0] : [0.0, 0.0]
    outputs = zeros(2, length(times))
    outputs[:, 1] = state
    for k in 2:length(times)
        solution = solve_ode(ODEProblem(rhs!, state, (times[k - 1], times[k])), method)
        state = solution.x[:, end]
        outputs[:, k] = state
    end
    return outputs
end

"""
    directional_402_relative_error(outputs, reference)

출력마다 maxₖ |y − y_ref| / maxₖ |y_ref|의 가장 큰 값이다.
"""
function directional_402_relative_error(outputs, reference)
    worst = 0.0
    for (output, expected) in zip(eachrow(outputs), eachrow(reference))
        worst = max(worst, maximum(abs, output .- expected) / maximum(abs, expected))
    end
    return worst
end

end
