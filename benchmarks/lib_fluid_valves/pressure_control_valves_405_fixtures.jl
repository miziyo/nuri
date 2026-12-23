# 작업 405 압력 제어 밸브 시험 모델 P1 (등온 액체), P2 (유압)의 망과 독립 기준해를 제공한다.
# 기준해는 블록 코드를 쓰지 않고 이 파일에 손으로 다시 쓴 상태 방정식을 DOPRI5 (rtol 1e-12)로 푼 것이다.
# 물성 함수 (liquid_density, hydraulic_bulk_modulus)는 이미 검증된 공통 코드라서 그대로 쓴다.
module PressureControlValves405Fixtures

using NuriNetwork
using NuriNetwork: DEFAULT_ISOTHERMAL_LIQUID, DEFAULT_HYDRAULIC_FLUID, liquid_density, liquid_density_derivative,
    hydraulic_bulk_modulus
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

export PRESSURE_VALVES_405_MODELS, PRESSURE_VALVES_405_STEPS, PRESSURE_VALVES_405_END_S,
    PRESSURE_VALVES_405_MAXIMUM_STEP_S,
    PRESSURE_VALVES_405_REFERENCE_LIMITS, build_pressure_valves_405_system, pressure_valves_405_reference,
    pressure_valves_405_relative_error, simscape_pressure_valves_405_file

const PRESSURE_VALVES_405_MODELS = ("P1", "P2")
const PRESSURE_VALVES_405_STEPS = 200
const PRESSURE_VALVES_405_END_S = (P1=1.0, P2=0.4)
# 최대 걸음 [s]. 열림 매끈하게 하기 (Simscape smoothLimit)는 이음점에서 2차 미분이 끊긴다. DOPRI5가 이음점을
# 큰 걸음으로 넘으면 엄격한 허용오차에서 오차 한계를 넘어서 t_end/20000으로 묶는다 (2026-12-23 측정).
const PRESSURE_VALVES_405_MAXIMUM_STEP_S = (P1=5e-5, P2=Inf)

# 입력 u(t) = A sin(2πνt + φ) + b의 (A, b, ν [Hz], φ [rad]).
# P1: 펌프 질량 유량 [kg/s]. P2: 공급 압력 [Pa].
const PRESSURE_VALVES_405_INPUTS = (
    P1=((0.1, 0.2, 2.0, 0.0),),
    P2=((2e6, 4e6, 5.0, 0.0),),
)

# 열은 DOPRI5, BDF, NDF 순이고, 각 열은 rtol 1e-6, 1e-8, 1e-10의 상대 오차 한계다.
# 한계는 검수 에이전트 측정값 (2026-12-17)의 약 4배를 유효 숫자 1개로 올린 값이다.
const PRESSURE_VALVES_405_REFERENCE_LIMITS = (
    P1=((2e-5, 9e-7, 5e-10), (4e-5, 6e-7, 2e-8), (6e-5, 5e-7, 2e-8)),
    P2=((3e-6, 2e-8, 2e-10), (2e-6, 2e-7, 3e-9), (5e-6, 1e-7, 4e-9)),
)

const P1_VOLUME_A_M3 = 1e-3
const P1_VOLUME_B_M3 = 5e-4
const P1_RELIEF = (set_pressure_Pa=3e6, pressure_range_Pa=5e5, maximum_area_m2=1e-5, leakage_area_m2=1e-10)
const P1_REDUCING = (set_pressure_Pa=1e6, pressure_range_Pa=1e6, maximum_area_m2=1e-5, leakage_area_m2=1e-10)
const P1_ORIFICE_AREA_M2 = 3e-6
const P1_SMOOTHING = 0.01

const P2_VOLUME_M3 = 2e-4
const P2_CHECK = (cracking_pressure_Pa=3e4, maximum_opening_pressure_Pa=1.2e5, maximum_area_m2=1e-5,
    leakage_area_m2=1e-12)
const P2_RELIEF = (set_pressure_Pa=4.5e6, pressure_range_Pa=5e5, maximum_area_m2=2e-5, leakage_area_m2=1e-12)
const P2_ORIFICE_AREA_M2 = 1e-6
const P2_SMOOTHING = 0.0

function network_p1()
    network = PhysicalNetwork()
    add_component!(network, "reservoir", ReservoirIL(), "n0")
    add_component!(network, "pump", FlowRateSourceIL(), "n0", "a")
    add_component!(network, "chamber_a", ConstantVolumeChamberIL(; volume_m3=P1_VOLUME_A_M3, initial_pressure_Pa=101325), "a")
    add_component!(network, "relief", PressureReliefValveIL(; P1_RELIEF..., smoothing_factor=P1_SMOOTHING), "a", "n0")
    add_component!(network, "reducing", PressureReducingValveIL(; P1_REDUCING..., smoothing_factor=P1_SMOOTHING), "a", "b")
    add_component!(network, "chamber_b", ConstantVolumeChamberIL(; volume_m3=P1_VOLUME_B_M3, initial_pressure_Pa=101325), "b")
    add_component!(network, "orifice", OrificeIL(; orifice_type=:constant, area_m2=P1_ORIFICE_AREA_M2), "b", "n0")
    add_component!(network, "pressure_a", PressureSensorIL(; pressure_measure=:absolute), "a")
    add_component!(network, "pressure_b", PressureSensorIL(; pressure_measure=:absolute), "b")
    return network
end

function network_p2()
    network = PhysicalNetwork()
    add_component!(network, "source", HydraulicPressureSource(), "ground", "n1")
    check = CheckValveH(; P2_CHECK..., laminar_spec=:reynolds, smoothing_factor=P2_SMOOTHING)
    add_component!(network, "check", check, "n1", "n2")
    add_component!(network, "chamber", ConstantVolumeHydraulicChamber(; volume_m3=P2_VOLUME_M3), "n2")
    relief = PressureReliefValveH(; P2_RELIEF..., laminar_spec=:reynolds, smoothing_factor=P2_SMOOTHING)
    add_component!(network, "relief", relief, "n2", "ground")
    orifice = FixedOrificeH(; area_m2=P2_ORIFICE_AREA_M2, laminar_spec=:reynolds)
    add_component!(network, "orifice", orifice, "n2", "ground")
    add_component!(network, "pressure", HydraulicPressureSensor(), "n2", "ground")
    return network
end

"""
    build_pressure_valves_405_system(name)

망 입력에 u(t) = A sin(2πνt + φ) + b를 연결한 시스템을 만든다. 출력은 P1이 (p_A, p_B), P2가 (p_chamber)다.
"""
function build_pressure_valves_405_system(name)
    network = name == "P1" ? network_p1() : network_p2()
    inputs = getproperty(PRESSURE_VALVES_405_INPUTS, Symbol(name))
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
    amplitude, bias, frequency_Hz, phase_rad = getproperty(PRESSURE_VALVES_405_INPUTS, Symbol(name))[k]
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

# 상시 닫힘 (릴리프, 체크) 면적.
function closed_valve_area(parameters, set_Pa, range_Pa, control_Pa, factor)
    fraction = reference_fraction((control_Pa - set_Pa) / range_Pa, factor)
    return parameters.leakage_area_m2 + fraction * (parameters.maximum_area_m2 - parameters.leakage_area_m2)
end

# 손으로 다시 쓴 IL 오리피스 질량 유량 (압력 회복 없음, A_port = ∞).
function reference_il_flow(area_m2, pressure_a_Pa, pressure_b_Pa)
    fluid = DEFAULT_ISOTHERMAL_LIQUID
    density = (liquid_density(fluid, pressure_a_Pa) + liquid_density(fluid, pressure_b_Pa)) / 2
    diameter_m = sqrt(4 * area_m2 / π)
    critical_Pa = density / 2 * (150 * fluid.kinematic_viscosity_m2_s / (0.64 * diameter_m))^2
    drop_Pa = pressure_a_Pa - pressure_b_Pa
    return 0.64 * area_m2 * sqrt(2 * density) * drop_Pa / (drop_Pa^2 + critical_Pa^2)^(1 / 4)
end

# P1의 상태 (p_A, p_B)에 대한 미분.
function p1_derivative!(dx, x, t)
    atmosphere_Pa = 101325.0
    pressure_a = x[1]
    pressure_b = x[2]
    pump = sine_input("P1", 1, t)
    # 릴리프: p_c = p_A − p_B (대기).
    relief_area = closed_valve_area(P1_RELIEF, P1_RELIEF.set_pressure_Pa, P1_RELIEF.pressure_range_Pa,
        pressure_a - atmosphere_Pa, P1_SMOOTHING)
    relief_flow = reference_il_flow(relief_area, pressure_a, atmosphere_Pa)
    # 감압: p_c = p_B − p_atm, S = S_max − λ_s (S_max − S_leak).
    fraction = reference_fraction((pressure_b - atmosphere_Pa - P1_REDUCING.set_pressure_Pa) /
        P1_REDUCING.pressure_range_Pa, P1_SMOOTHING)
    reducing_area = P1_REDUCING.maximum_area_m2 - fraction * (P1_REDUCING.maximum_area_m2 - P1_REDUCING.leakage_area_m2)
    reducing_flow = reference_il_flow(reducing_area, pressure_a, pressure_b)
    orifice_flow = reference_il_flow(P1_ORIFICE_AREA_M2, pressure_b, atmosphere_Pa)
    fluid = DEFAULT_ISOTHERMAL_LIQUID
    dx[1] = (pump - relief_flow - reducing_flow) / (P1_VOLUME_A_M3 * liquid_density_derivative(fluid, pressure_a))
    dx[2] = (reducing_flow - orifice_flow) / (P1_VOLUME_B_M3 * liquid_density_derivative(fluid, pressure_b))
    return nothing
end

# 손으로 다시 쓴 H 오리피스 유량 q(Δp) (C_d = 0.7, Re_cr = 12).
function reference_h_flow(area_m2, drop_Pa)
    fluid = DEFAULT_HYDRAULIC_FLUID
    diameter_m = sqrt(4 * area_m2 / π)
    critical_Pa = fluid.density_kg_m3 / 2 * (12 * fluid.kinematic_viscosity_m2_s / (0.7 * diameter_m))^2
    return 0.7 * area_m2 * sqrt(2 / fluid.density_kg_m3) * drop_Pa / (drop_Pa^2 + critical_Pa^2)^(1 / 4)
end

# P2의 상태 p (체적실 계기 압력)에 대한 미분.
function p2_derivative!(dx, x, t)
    pressure = x[1]
    supply = sine_input("P2", 1, t)
    check_area = closed_valve_area(P2_CHECK, P2_CHECK.cracking_pressure_Pa,
        P2_CHECK.maximum_opening_pressure_Pa - P2_CHECK.cracking_pressure_Pa, supply - pressure, P2_SMOOTHING)
    relief_area = closed_valve_area(P2_RELIEF, P2_RELIEF.set_pressure_Pa, P2_RELIEF.pressure_range_Pa, pressure,
        P2_SMOOTHING)
    inflow = reference_h_flow(check_area, supply - pressure)
    outflow = reference_h_flow(relief_area, pressure) + reference_h_flow(P2_ORIFICE_AREA_M2, pressure)
    dx[1] = hydraulic_bulk_modulus(DEFAULT_HYDRAULIC_FLUID, pressure, 1.4) / P2_VOLUME_M3 * (inflow - outflow)
    return nothing
end

"""
    pressure_valves_405_reference(name)

기록 시각 tₖ = k t_end/N (k = 0…N)의 독립 기준해 출력 행렬을 반환한다. 행은 망 출력 순서다.
"""
function pressure_valves_405_reference(name)
    end_s = getproperty(PRESSURE_VALVES_405_END_S, Symbol(name))
    times = collect(range(0.0, end_s; length=PRESSURE_VALVES_405_STEPS + 1))
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    rhs! = name == "P1" ? p1_derivative! : p2_derivative!
    state = name == "P1" ? [101325.0, 101325.0] : [0.0]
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
    pressure_valves_405_relative_error(outputs, reference)

출력마다 maxₖ |y − y_ref| / maxₖ |y_ref|를 구해 가장 큰 값을 반환한다.
"""
function pressure_valves_405_relative_error(outputs, reference)
    worst = 0.0
    for (output, expected) in zip(eachrow(outputs), eachrow(reference))
        worst = max(worst, maximum(abs, output .- expected) / maximum(abs, expected))
    end
    return worst
end

"""
    simscape_pressure_valves_405_file(name)

Simscape 기록 CSV 경로 (PC에서 만든다). 파일이 없으면 Simscape 비교를 건너뛴다.
"""
simscape_pressure_valves_405_file(name) =
    joinpath(@__DIR__, "..", "data", "simscape_lib_fluid_valves_pressure_control_valves_405_$name.csv")

end
