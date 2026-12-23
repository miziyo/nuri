# 작업 406 경로 압력 밸브 시험 모델 C1 (등온 액체 3방향 감압), C2 (유압 셔틀 + 카운터밸런스)의 망과 독립 기준해.
# 기준해는 블록 코드를 쓰지 않고 이 파일에 손으로 다시 쓴 상태 방정식을 DOPRI5 (rtol 1e-12)로 푼 것이다.
module PressurePathValves406Fixtures

using NuriNetwork
using NuriNetwork: DEFAULT_ISOTHERMAL_LIQUID, liquid_density, liquid_density_derivative,
    hydraulic_bulk_modulus
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

export PATH_VALVES_406_MODELS, PATH_VALVES_406_STEPS, PATH_VALVES_406_END_S, PATH_VALVES_406_REFERENCE_LIMITS,
    build_path_valves_406_system, path_valves_406_reference, path_valves_406_relative_error,
    simscape_path_valves_406_file

const PATH_VALVES_406_MODELS = ("C1", "C2")
const PATH_VALVES_406_STEPS = 200
const PATH_VALVES_406_END_S = (C1=1.0, C2=0.5)

# 입력 u(t) = A sin(2πνt + φ) + b의 (A, b, ν [Hz], φ [rad]).
# C1: 공급 계기압 [Pa], 펌프 질량 유량 [kg/s]. C2: 포트 A 공급 [Pa], 포트 A1 공급 [Pa].
const PATH_VALVES_406_INPUTS = (
    C1=((5e5, 2e6, 1.0, 0.0), (0.05, 0.05, 1.3, 0.0)),
    C2=((2e6, 3e6, 3.0, 0.0), (0.0, 3e6, 1.0, 0.0)),
)

# 열은 DOPRI5, BDF, NDF 순이고, 각 열은 rtol 1e-6, 1e-8, 1e-10의 상대 오차 한계다.
# 한계는 검수 에이전트 측정값 (2026-12-17)의 약 4배를 유효 숫자 1개로 올린 값이다.
const PATH_VALVES_406_REFERENCE_LIMITS = (
    C1=((9e-5, 2e-6, 3e-9), (7e-5, 2e-6, 2e-8), (4e-5, 9e-7, 2e-8)),
    # 2026-12-23 사용자 결정: C2 DOPRI5 rtol 1e-10 한 칸만 다시 쟀다 (Simscape smoothLimit 식으로 바꾼 뒤 4.4e-10,
    # 끝 시각 직전 빠른 압력 변화의 누적 오차, rtol 1e-11이면 3e-11). 다른 칸은 예전 한계 그대로다.
    C2=((2e-5, 2e-6, 2e-9), (4e-6, 4e-8, 3e-9), (4e-6, 7e-8, 7e-10)),
)

const C1_VOLUME_M3 = 5e-4
const C1_REDUCING = (set_pressure_Pa=1e6, pressure_range_Pa=2e5, transition_range_Pa=1e5, maximum_area_m2=1e-5,
    leakage_area_m2=1e-10)
const C1_ORIFICE_AREA_M2 = 1e-6
const C1_SMOOTHING = 0.01

const C2_VOLUME_L_M3 = 2e-4
const C2_VOLUME_B_M3 = 2e-4
const C2_SHUTTLE = (maximum_area_m2=2e-5, leakage_area_m2=1e-12, laminar_spec=:reynolds)
const C2_COUNTERBALANCE = (set_pressure_Pa=1.2e7, maximum_opening_pressure_Pa=1.3e7, maximum_area_m2=1e-5,
    leakage_area_m2=1e-12, check_maximum_area_m2=1e-5, check_cracking_pressure_Pa=1e4,
    check_maximum_opening_pressure_Pa=1e5, laminar_spec=:reynolds)
const C2_ORIFICE_AREA_M2 = 2e-6
# C2 유체: 기준 오차 한도를 정할 때 쓴 옛 기본 유체 (850 kg/m³, 18e-6 m²/s)로 고정한다.
const C2_FLUID_PARAMETERS = (density_kg_m3=850, kinematic_viscosity_m2_s=18e-6)
const C2_FLUID = HydraulicFluid(; C2_FLUID_PARAMETERS...)
const C2_SMOOTHING = 0.0

function network_c1()
    network = PhysicalNetwork()
    add_component!(network, "reservoir", ReservoirIL(), "tank")
    add_component!(network, "supply", PressureSourceIL(), "tank", "p")
    add_component!(network, "pump", FlowRateSourceIL(), "tank", "a")
    valve = PressureReducingThreeWayValveIL(; C1_REDUCING..., smoothing_factor=C1_SMOOTHING)
    add_component!(network, "valve", valve, "p", "a", "tank")
    add_component!(network, "chamber", ConstantVolumeChamberIL(; volume_m3=C1_VOLUME_M3, initial_pressure_Pa=101325), "a")
    add_component!(network, "orifice", OrificeIL(; orifice_type=:constant, area_m2=C1_ORIFICE_AREA_M2), "a", "tank")
    add_component!(network, "pressure", PressureSensorIL(; pressure_measure=:absolute), "a")
    return network
end

function network_c2()
    network = PhysicalNetwork()
    add_component!(network, "source_a", HydraulicPressureSource(), "ground", "a")
    add_component!(network, "source_a1", HydraulicPressureSource(), "ground", "a1")
    # locate_kinks: 열림 식 이음점에서 적분 걸음을 맞춘다 (없으면 NDF rtol 1e-10이 한계를 넘는다).
    shuttle = ShuttleValveH(; C2_SHUTTLE..., smoothing_factor=C2_SMOOTHING, locate_kinks=true)
    add_component!(network, "shuttle", shuttle, "a", "a1", "l")
    add_component!(network, "chamber_l", ConstantVolumeHydraulicChamber(; volume_m3=C2_VOLUME_L_M3), "l")
    add_component!(network, "fluid", CustomHydraulicFluid(; C2_FLUID_PARAMETERS...), "l")
    # 기준식은 열림 지연이 없는 정적 열림이다 (Simscape 기본 지연 0.06 s는 끈다).
    valve = CounterbalanceValveH(; C2_COUNTERBALANCE..., smoothing_factor=C2_SMOOTHING, locate_kinks=true,
        opening_dynamics=false)
    add_component!(network, "counterbalance", valve, "l", "b", "a1")
    add_component!(network, "chamber_b", ConstantVolumeHydraulicChamber(; volume_m3=C2_VOLUME_B_M3), "b")
    orifice = FixedOrificeH(; area_m2=C2_ORIFICE_AREA_M2, laminar_spec=:reynolds)
    add_component!(network, "orifice", orifice, "b", "ground")
    add_component!(network, "pressure_l", HydraulicPressureSensor(), "l", "ground")
    add_component!(network, "pressure_b", HydraulicPressureSensor(), "b", "ground")
    return network
end

"""
    build_path_valves_406_system(name)

망 입력 k에 u_k(t) = A sin(2πνt + φ) + b를 연결한 시스템을 만든다. 출력은 C1이 (p_A), C2가 (p_L, p_B)다.
"""
function build_path_valves_406_system(name)
    network = name == "C1" ? network_c1() : network_c2()
    inputs = getproperty(PATH_VALVES_406_INPUTS, Symbol(name))
    system = BlockSystem()
    for (k, (amplitude, bias, frequency_Hz, phase_rad)) in enumerate(inputs)
        add_block!(system, "u$k", SineWave(; amplitude, bias, frequency_Hz, phase_rad))
    end
    add_block!(system, "net", NetworkBlock(network))
    for k in eachindex(inputs)
        connect!(system, ("u$k", 1), ("net", k))
    end
    return system
end

function sine_input(name, k, t)
    amplitude, bias, frequency_Hz, phase_rad = getproperty(PATH_VALVES_406_INPUTS, Symbol(name))[k]
    return amplitude * sin(2π * frequency_Hz * t + phase_rad) + bias
end

# 손으로 다시 쓴 매끈한 열림 비 (Simscape smoothLimit, w = f/2): 양 끝 구간은 2차식, 가운데는 직선이다.
function reference_fraction(fraction, factor)
    if factor == 0    # 바꿈 1: 유압 블록은 열림을 0과 1에서 바로 자른다
        return clamp(fraction, 0.0, 1.0)
    end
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

# 선형 면적: 상시 닫힘 S = S_leak + λ_s ΔS, 상시 열림 S = S_max − λ_s ΔS.
function reference_area(control_Pa, set_Pa, range_Pa, largest_m2, leakage_m2, factor; normally_open=false)
    fraction = reference_fraction((control_Pa - set_Pa) / range_Pa, factor)
    if normally_open
        return largest_m2 - fraction * (largest_m2 - leakage_m2)
    end
    return leakage_m2 + fraction * (largest_m2 - leakage_m2)
end

function reference_il_flow(area_m2, pressure_a_Pa, pressure_b_Pa)
    fluid = DEFAULT_ISOTHERMAL_LIQUID
    density = (liquid_density(fluid, pressure_a_Pa) + liquid_density(fluid, pressure_b_Pa)) / 2
    diameter_m = sqrt(4 * area_m2 / π)
    critical_Pa = density / 2 * (150 * fluid.kinematic_viscosity_m2_s / (0.64 * diameter_m))^2
    drop_Pa = pressure_a_Pa - pressure_b_Pa
    return 0.64 * area_m2 * sqrt(2 * density) * drop_Pa / (drop_Pa^2 + critical_Pa^2)^(1 / 4)
end

function reference_h_flow(area_m2, drop_Pa)
    fluid = C2_FLUID
    diameter_m = sqrt(4 * area_m2 / π)
    critical_Pa = fluid.density_kg_m3 / 2 * (12 * fluid.kinematic_viscosity_m2_s / (0.7 * diameter_m))^2
    return 0.7 * area_m2 * sqrt(2 / fluid.density_kg_m3) * drop_Pa / (drop_Pa^2 + critical_Pa^2)^(1 / 4)
end

# C1의 상태 p_A (절대 압력)에 대한 미분. 3방향 감압의 제어 압력은 p_A − p_T다.
function c1_derivative!(dx, x, t)
    tank = 101325.0
    pressure_a = x[1]
    supply = tank + sine_input("C1", 1, t)
    pump = sine_input("C1", 2, t)
    parameters = C1_REDUCING
    control = pressure_a - tank
    reducing_area = reference_area(control, parameters.set_pressure_Pa, parameters.pressure_range_Pa,
        parameters.maximum_area_m2, parameters.leakage_area_m2, C1_SMOOTHING; normally_open=true)
    relief_set = parameters.set_pressure_Pa + parameters.pressure_range_Pa + parameters.transition_range_Pa
    relief_area = reference_area(control, relief_set, parameters.pressure_range_Pa, parameters.maximum_area_m2,
        parameters.leakage_area_m2, C1_SMOOTHING)
    inflow = pump + reference_il_flow(reducing_area, supply, pressure_a)
    outflow = reference_il_flow(relief_area, pressure_a, tank) + reference_il_flow(C1_ORIFICE_AREA_M2, pressure_a, tank)
    dx[1] = (inflow - outflow) / (C1_VOLUME_M3 * liquid_density_derivative(DEFAULT_ISOTHERMAL_LIQUID, pressure_a))
    return nothing
end

# C2의 상태 (p_L, p_B) (계기압)에 대한 미분.
function c2_derivative!(dx, x, t)
    pressure_l = x[1]
    pressure_b = x[2]
    supply_a = sine_input("C2", 1, t)
    supply_a1 = sine_input("C2", 2, t)
    # 셔틀: p̂ = (p_A − p_A1 + 1e4)/2e4, A→B는 p̂₀ = 1 − 1/1.9에서 열리고 A1→B는 p̂₁ = 1/1.9에서 닫힌다.
    difference = supply_a - supply_a1
    # 바꿈 5: 유압 셔틀은 p_A − p_A1이 −1e4에서 0까지 갈 때 한 경로의 면적이 다른 경로로 옮겨 간다.
    zero_ab = 0.0
    zero_a1b = 0.5
    ab_area = reference_area(difference, -1e4, 1e4, C2_SHUTTLE.maximum_area_m2,
        C2_SHUTTLE.leakage_area_m2, C2_SMOOTHING)
    a1b_area = reference_area(difference, -1e4, zero_a1b * 2e4, C2_SHUTTLE.maximum_area_m2,
        C2_SHUTTLE.leakage_area_m2, C2_SMOOTHING; normally_open=true)
    shuttle_flow = reference_h_flow(ab_area, supply_a - pressure_l) + reference_h_flow(a1b_area, supply_a1 - pressure_l)
    # 카운터밸런스: 릴리프 L→B p_c = 3 p_P + p_L − 4 p_B (p_P = p_A1), 체크 B→L p_c = p_B − p_L.
    parameters = C2_COUNTERBALANCE
    relief_area = reference_area(3 * supply_a1 + pressure_l - 4 * pressure_b, parameters.set_pressure_Pa,
        parameters.maximum_opening_pressure_Pa - parameters.set_pressure_Pa, parameters.maximum_area_m2,
        parameters.leakage_area_m2, C2_SMOOTHING)
    check_area = reference_area(pressure_b - pressure_l, 1e4, 9e4, parameters.check_maximum_area_m2,
        parameters.leakage_area_m2, C2_SMOOTHING)
    valve_flow = reference_h_flow(relief_area, pressure_l - pressure_b) - reference_h_flow(check_area, pressure_b - pressure_l)
    outflow = reference_h_flow(C2_ORIFICE_AREA_M2, pressure_b)
    fluid = C2_FLUID
    dx[1] = hydraulic_bulk_modulus(fluid, pressure_l, 1.4) / C2_VOLUME_L_M3 * (shuttle_flow - valve_flow)
    dx[2] = hydraulic_bulk_modulus(fluid, pressure_b, 1.4) / C2_VOLUME_B_M3 * (valve_flow - outflow)
    return nothing
end

"""
    path_valves_406_reference(name)

기록 시각 tₖ = k t_end/N (k = 0…N)의 독립 기준해 출력 행렬을 반환한다. 행은 망 출력 순서다.
"""
function path_valves_406_reference(name)
    end_s = getproperty(PATH_VALVES_406_END_S, Symbol(name))
    times = collect(range(0.0, end_s; length=PATH_VALVES_406_STEPS + 1))
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    rhs! = name == "C1" ? c1_derivative! : c2_derivative!
    state = name == "C1" ? [101325.0] : [0.0, 0.0]
    outputs = zeros(length(state), length(times))
    outputs[:, 1] = state
    for k in 2:length(times)
        solution = solve_ode(ODEProblem(rhs!, state, (times[k - 1], times[k])), method)
        state = solution.x[:, end]
        outputs[:, k] = state
    end
    return outputs
end

"""
    path_valves_406_relative_error(outputs, reference)

출력마다 maxₖ |y − y_ref| / maxₖ |y_ref|를 구해 가장 큰 값을 반환한다.
"""
function path_valves_406_relative_error(outputs, reference)
    worst = 0.0
    for (output, expected) in zip(eachrow(outputs), eachrow(reference))
        worst = max(worst, maximum(abs, output .- expected) / maximum(abs, expected))
    end
    return worst
end

"""
    simscape_path_valves_406_file(name)

Simscape 기록 CSV 경로 (PC에서 만든다). 파일이 없으면 Simscape 비교를 건너뛴다.
"""
simscape_path_valves_406_file(name) =
    joinpath(@__DIR__, "..", "data", "simscape_lib_fluid_valves_pressure_path_valves_406_$name.csv")

end
