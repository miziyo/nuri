# 작업 404 유량 제어 밸브 시험 모델 F1 (등온 액체), F2 (유압)의 망과 독립 기준해를 제공한다.
# 기준해는 블록 코드를 쓰지 않고 이 파일에 손으로 다시 쓴 상태 방정식을 DOPRI5 (rtol 1e-12)로 푼 것이다.
# 물성 함수 (liquid_density, hydraulic_bulk_modulus)는 이미 검증된 공통 코드라서 그대로 쓴다.
module FlowControlValves404Fixtures

using NuriNetwork
using NuriNetwork: DEFAULT_ISOTHERMAL_LIQUID, DEFAULT_HYDRAULIC_FLUID, liquid_density, liquid_density_derivative,
    hydraulic_bulk_modulus
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

export FLOW_VALVES_404_MODELS, FLOW_VALVES_404_STEPS, FLOW_VALVES_404_END_S,
    FLOW_VALVES_404_MAXIMUM_STEP_S, FLOW_VALVES_404_REFERENCE_LIMITS,
    build_flow_valves_404_system, flow_valves_404_reference, flow_valves_404_relative_error,
    simscape_flow_valves_404_file

const FLOW_VALVES_404_MODELS = ("F1", "F2")
const FLOW_VALVES_404_STEPS = 200
const FLOW_VALVES_404_END_S = (F1=1.0, F2=0.2)
# 최대 걸음 [s]. 열림 매끈하게 하기 (Simscape smoothLimit)는 이음점에서 2차 미분이 끊긴다. DOPRI5가 이음점을
# 큰 걸음으로 넘으면 엄격한 허용오차에서 오차 한계를 넘어서 t_end/20000으로 묶는다 (2026-12-23 측정).
# 작업 175에서 회전 볼 각과 유압 게이트 면적이 바로 잘리게 바뀐 뒤 F1은 t_end/20000, F2는 t_end/100000으로 묶는다
# (2026-12-24 측정).
const FLOW_VALVES_404_MAXIMUM_STEP_S = (F1=5e-5, F2=2e-6)

# 입력 u(t) = A sin(2πνt + φ) + b의 (A, b, ν [Hz], φ [rad]). 망 입력 순서와 같다.
# F1: 압력 원천 [Pa], 볼 회전각 [rad], 게이트 [m], 니들 [m], 공 포핏 [m].
# F2: 압력 원천 [Pa], 줄기 포핏 [m], 게이트 [m], 니들 [m], 공 포핏 [m].
const FLOW_VALVES_404_INPUTS = (
    F1=((1e6, 2e6, 1.0, 0.0), (0.6, 0.8, 1.5, 0.0), (2e-3, 2e-3, 2.0, 0.5), (1e-3, 1e-3, 0.7, 0.0),
        (1e-3, 1e-3, 1.2, 1.0)),
    F2=((2e6, 5e6, 5.0, 0.0), (5e-4, 5e-4, 7.0, 0.0), (1e-3, 1e-3, 3.0, 0.3), (5e-4, 5e-4, 4.0, 0.0),
        (5e-4, 5e-4, 6.0, 1.0)),
)

# 열은 DOPRI5, BDF, NDF 순이고, 각 열은 rtol 1e-6, 1e-8, 1e-10의 상대 오차 한계다.
# 한계는 검수 에이전트 측정값 (2026-12-17)의 약 4배를 유효 숫자 1개로 올린 값이다.
const FLOW_VALVES_404_REFERENCE_LIMITS = (
    F1=((1e-5, 1e-7, 4e-10), (5e-6, 7e-8, 2e-9), (9e-6, 9e-8, 3e-9)),
    F2=((2e-5, 4e-8, 2e-10), (2e-5, 3e-7, 8e-9), (2e-5, 4e-7, 6e-9)),
)

const F1_VOLUME_M3 = 1e-3
const F1_BALL = (valve_port_area_m2=π * 0.01^2 / 4, bore_area_m2=π * 0.008^2 / 4, leakage_area_m2=1e-10)
const F1_GATE = (orifice_diameter_m=4e-3, leakage_area_m2=1e-10)
const F1_NEEDLE = (orifice_diameter_m=3e-3, cone_angle_deg=60, leakage_area_m2=1e-10)
const F1_POPPET = (poppet_geometry=:round_ball, seat=:sharp_edged, ball_diameter_m=6e-3, orifice_diameter_m=4e-3,
    leakage_area_m2=1e-10)
const F1_SMOOTHING = 0.01

const F2_VOLUME_M3 = 2e-4
const F2_POPPET = (stem_diameter_m=6e-3, cone_angle_deg=90, leakage_area_m2=1e-12)
const F2_GATE = (orifice_diameter_m=2e-3, leakage_area_m2=1e-12)
const F2_NEEDLE = (orifice_diameter_m=2e-3, cone_angle_deg=90, leakage_area_m2=1e-12)
const F2_BALL = (seat=:conical, ball_diameter_m=4e-3, orifice_diameter_m=2.5e-3, cone_angle_deg=90,
    leakage_area_m2=1e-12)
const F2_SMOOTHING = 0.0
# 기준해는 C_d 0.7, 임계 레이놀즈 수 12의 층류 전이로 쓴다 (Simscape 기본은 C_d 0.65, 압력비 방식).
const F2_FLOW = (discharge_coefficient=0.7, laminar_spec=:reynolds, critical_reynolds=12)

function network_f1()
    network = PhysicalNetwork()
    add_component!(network, "reservoir", ReservoirIL(), "n0")
    add_component!(network, "source", PressureSourceIL(), "n0", "n1")
    add_component!(network, "flow", FlowRateSensorIL(), "n1", "n3")
    add_component!(network, "ball", BallValveIL(; F1_BALL..., smoothing_factor=F1_SMOOTHING), "n3", "n2")
    add_component!(network, "chamber", ConstantVolumeChamberIL(; volume_m3=F1_VOLUME_M3, initial_pressure_Pa=101325), "n2")
    add_component!(network, "gate", GateValveIL(; F1_GATE..., smoothing_factor=F1_SMOOTHING), "n2", "n0")
    add_component!(network, "needle", NeedleValveIL(; F1_NEEDLE..., smoothing_factor=F1_SMOOTHING), "n2", "n0")
    add_component!(network, "poppet", PoppetValveIL(; F1_POPPET..., smoothing_factor=F1_SMOOTHING), "n2", "n0")
    add_component!(network, "pressure", PressureSensorIL(; pressure_measure=:absolute), "n2")
    return network
end

function network_f2()
    network = PhysicalNetwork()
    add_component!(network, "source", HydraulicPressureSource(), "ground", "n1")
    poppet = PoppetValveH(; F2_POPPET..., F2_FLOW..., smoothing_factor=F2_SMOOTHING)
    add_component!(network, "poppet", poppet, "n1", "n2")
    add_component!(network, "chamber", ConstantVolumeHydraulicChamber(; volume_m3=F2_VOLUME_M3), "n2")
    add_component!(network, "gate", GateValveH(; F2_GATE..., F2_FLOW..., smoothing_factor=F2_SMOOTHING), "n2", "ground")
    needle = NeedleValveH(; F2_NEEDLE..., F2_FLOW..., smoothing_factor=F2_SMOOTHING)
    add_component!(network, "needle", needle, "n2", "ground")
    add_component!(network, "ball", BallValveH(; F2_BALL..., F2_FLOW..., smoothing_factor=F2_SMOOTHING), "n2", "ground")
    add_component!(network, "pressure", HydraulicPressureSensor(), "n2", "ground")
    return network
end

"""
    build_flow_valves_404_system(name)

망 입력 k에 u_k(t) = A sin(2πνt + φ) + b를 연결한 시스템을 만든다. 출력은 F1이 (공급 질량 유량, p_chamber),
F2가 (p_chamber)다.
"""
function build_flow_valves_404_system(name)
    network = name == "F1" ? network_f1() : network_f2()
    inputs = getproperty(FLOW_VALVES_404_INPUTS, Symbol(name))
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
    amplitude, bias, frequency_Hz, phase_rad = getproperty(FLOW_VALVES_404_INPUTS, Symbol(name))[k]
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

# 손으로 다시 쓴 매끈한 자르기: h_s = h_max λ_s(h/h_max).
function reference_clip(opening, travel, factor)
    fraction = opening / travel
    smoothed = reference_fraction(fraction, factor)
    return travel * smoothed
end

# 게이트: h_max = d, S = π d²/4 − (d²/2 acos(h/d) − h/2 √(d² − h²)).
function reference_gate_area(diameter, opening, factor)
    lift = reference_clip(opening, diameter, factor)
    return π * diameter^2 / 4 - (diameter^2 / 2 * acos(lift / diameter) - lift / 2 * sqrt(max(diameter^2 - lift^2, 0.0)))
end

# 바꿈 3: 유압 게이트는 지름이 같은 두 원의 겹친 면적이다 (중심 거리 |d − h|).
function reference_hydraulic_gate_area(diameter, opening)
    distance = abs(diameter - max(opening, 0.0))
    if distance >= diameter
        return 0.0
    end
    return diameter^2 / 2 * acos(distance / diameter) - distance / 2 * sqrt(diameter^2 - distance^2)
end

# 니들: h_max = d (1 − √(1 − cos(θ/2)))/sin θ, S = π h sin(θ/2) (d − h/2 sin θ).
function reference_needle_area(diameter, angle_deg, opening, factor)
    angle = deg2rad(angle_deg)
    travel = diameter * (1 - sqrt(1 - cos(angle / 2))) / sin(angle)
    lift = reference_clip(opening, travel, factor)
    return π * lift * sin(angle / 2) * (diameter - lift / 2 * sin(angle))
end

# 줄기 포핏: h_max = d (√(1 + cos(θ/2)) − 1)/sin θ, S = π h sin(θ/2) (d + h/2 sin θ).
function reference_stem_area(diameter, angle_deg, opening, factor)
    angle = deg2rad(angle_deg)
    travel = diameter * (sqrt(1 + cos(angle / 2)) - 1) / sin(angle)
    lift = reference_clip(opening, travel, factor)
    return π * lift * sin(angle / 2) * (diameter + lift / 2 * sin(angle))
end

# 날카로운 시트 공 포핏.
function reference_sharp_ball_area(ball_diameter, orifice_diameter, opening, factor)
    ball = ball_diameter / 2
    orifice = orifice_diameter / 2
    offset = sqrt(ball^2 - orifice^2)
    travel = sqrt((2 * ball^2 - orifice^2 + orifice * sqrt(orifice^2 + 4 * ball^2)) / 2) - offset
    lift = reference_clip(opening, travel, factor)
    squared = (offset + lift)^2 + orifice^2
    return π * orifice * sqrt(squared) * (1 - ball^2 / squared)
end

# 원뿔 시트 공 포핏.
function reference_conical_ball_area(ball_diameter, orifice_diameter, angle_deg, opening, factor)
    ball = ball_diameter / 2
    orifice = orifice_diameter / 2
    angle = deg2rad(angle_deg)
    travel = (sqrt(ball^2 + orifice^2 / cos(angle / 2)) - ball) / sin(angle / 2)
    lift = reference_clip(opening, travel, factor)
    return π * ball * sin(angle) * lift + π / 2 * sin(angle) * sin(angle / 2) * lift^2
end

# 회전 볼: l = (R_p + R_b) cos φ, 문서의 겹친 원 식 (λ는 [−1, 1]로 자른다).
function reference_rotary_ball_area(port_area, bore_area, angle, factor)
    port = sqrt(port_area / π)
    bore = sqrt(bore_area / π)
    phi = clamp(angle, 0.0, π / 2)    # 바꿈 2: 각은 매끈하게 하지 않고 바로 자른다
    distance = (port + bore) * (1 - 2 * phi / π)    # 바꿈 2: 두 원의 중심 거리는 각에 비례해 준다
    if distance <= port - bore
        return sin(phi) * π * bore^2
    end
    bore_ratio = clamp((bore^2 - port^2 + distance^2) / (2 * bore * distance), -1.0, 1.0)
    port_ratio = clamp((port^2 - bore^2 + distance^2) / (2 * port * distance), -1.0, 1.0)
    bore_part = sin(phi) * bore^2 * (acos(bore_ratio) - bore_ratio * sqrt(1 - bore_ratio^2))
    port_part = port^2 * (acos(port_ratio) - port_ratio * sqrt(1 - port_ratio^2))
    return bore_part + port_part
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

# F1의 상태 p (체적실 압력)에 대한 dp/dt와 공급 질량 유량.
function f1_derivative(pressure_Pa, t)
    atmosphere_Pa = 101325.0
    supply_Pa = atmosphere_Pa + sine_input("F1", 1, t)
    ball_area = reference_rotary_ball_area(F1_BALL.valve_port_area_m2, F1_BALL.bore_area_m2, sine_input("F1", 2, t),
        F1_SMOOTHING) + F1_BALL.leakage_area_m2
    inflow = reference_il_flow(ball_area, supply_Pa, pressure_Pa)
    gate_area = reference_gate_area(F1_GATE.orifice_diameter_m, sine_input("F1", 3, t), F1_SMOOTHING) +
        F1_GATE.leakage_area_m2
    needle_area = reference_needle_area(F1_NEEDLE.orifice_diameter_m, F1_NEEDLE.cone_angle_deg, sine_input("F1", 4, t),
        F1_SMOOTHING) + F1_NEEDLE.leakage_area_m2
    poppet_area = reference_sharp_ball_area(F1_POPPET.ball_diameter_m, F1_POPPET.orifice_diameter_m,
        sine_input("F1", 5, t), F1_SMOOTHING) + F1_POPPET.leakage_area_m2
    outflow = reference_il_flow(gate_area, pressure_Pa, atmosphere_Pa) +
        reference_il_flow(needle_area, pressure_Pa, atmosphere_Pa) +
        reference_il_flow(poppet_area, pressure_Pa, atmosphere_Pa)
    capacity = F1_VOLUME_M3 * liquid_density_derivative(DEFAULT_ISOTHERMAL_LIQUID, pressure_Pa)
    return (inflow - outflow) / capacity, inflow
end

# 손으로 다시 쓴 H 오리피스 유량 q(Δp) (C_d = 0.7, Re_cr = 12).
function reference_h_flow(area_m2, drop_Pa)
    fluid = DEFAULT_HYDRAULIC_FLUID
    diameter_m = sqrt(4 * area_m2 / π)
    critical_Pa = fluid.density_kg_m3 / 2 * (12 * fluid.kinematic_viscosity_m2_s / (0.7 * diameter_m))^2
    return 0.7 * area_m2 * sqrt(2 / fluid.density_kg_m3) * drop_Pa / (drop_Pa^2 + critical_Pa^2)^(1 / 4)
end

# F2의 상태 p (체적실 계기 압력)에 대한 dp/dt.
function f2_derivative!(dx, x, t)
    pressure_Pa = x[1]
    supply_Pa = sine_input("F2", 1, t)
    poppet_area = reference_stem_area(F2_POPPET.stem_diameter_m, F2_POPPET.cone_angle_deg, sine_input("F2", 2, t),
        F2_SMOOTHING) + F2_POPPET.leakage_area_m2
    gate_area = reference_hydraulic_gate_area(F2_GATE.orifice_diameter_m, sine_input("F2", 3, t)) +
        F2_GATE.leakage_area_m2
    needle_area = reference_needle_area(F2_NEEDLE.orifice_diameter_m, F2_NEEDLE.cone_angle_deg, sine_input("F2", 4, t),
        F2_SMOOTHING) + F2_NEEDLE.leakage_area_m2
    ball_area = reference_conical_ball_area(F2_BALL.ball_diameter_m, F2_BALL.orifice_diameter_m, F2_BALL.cone_angle_deg,
        sine_input("F2", 5, t), F2_SMOOTHING) + F2_BALL.leakage_area_m2
    inflow = reference_h_flow(poppet_area, supply_Pa - pressure_Pa)
    outflow = reference_h_flow(gate_area, pressure_Pa) + reference_h_flow(needle_area, pressure_Pa) +
        reference_h_flow(ball_area, pressure_Pa)
    dx[1] = hydraulic_bulk_modulus(DEFAULT_HYDRAULIC_FLUID, pressure_Pa, 1.4) / F2_VOLUME_M3 * (inflow - outflow)
    return nothing
end

"""
    flow_valves_404_reference(name)

기록 시각 tₖ = k t_end/N (k = 0…N)의 독립 기준해 출력 행렬을 반환한다. 행은 망 출력 순서다.
"""
function flow_valves_404_reference(name)
    end_s = getproperty(FLOW_VALVES_404_END_S, Symbol(name))
    times = collect(range(0.0, end_s; length=FLOW_VALVES_404_STEPS + 1))
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    if name == "F1"
        rhs! = (dx, x, t) -> (dx[1] = first(f1_derivative(x[1], t)); nothing)
        state = [101325.0]
        outputs = zeros(2, length(times))
        outputs[1, 1] = last(f1_derivative(state[1], 0.0))
        outputs[2, 1] = state[1]
        for k in 2:length(times)
            solution = solve_ode(ODEProblem(rhs!, state, (times[k - 1], times[k])), method)
            state = solution.x[:, end]
            outputs[1, k] = last(f1_derivative(state[1], times[k]))
            outputs[2, k] = state[1]
        end
        return outputs
    end
    state = [0.0]
    outputs = zeros(1, length(times))
    for k in 2:length(times)
        solution = solve_ode(ODEProblem(f2_derivative!, state, (times[k - 1], times[k])), method)
        state = solution.x[:, end]
        outputs[1, k] = state[1]
    end
    return outputs
end

"""
    flow_valves_404_relative_error(outputs, reference)

출력마다 maxₖ |y − y_ref| / maxₖ |y_ref|를 구해 가장 큰 값을 반환한다.
"""
function flow_valves_404_relative_error(outputs, reference)
    worst = 0.0
    for (output, expected) in zip(eachrow(outputs), eachrow(reference))
        worst = max(worst, maximum(abs, output .- expected) / maximum(abs, expected))
    end
    return worst
end

"""
    simscape_flow_valves_404_file(name)

Simscape 기록 CSV 경로 (PC에서 만든다). 파일이 없으면 Simscape 비교를 건너뛴다.
"""
simscape_flow_valves_404_file(name) =
    joinpath(@__DIR__, "..", "data", "simscape_lib_fluid_valves_flow_control_valves_404_$name.csv")

end
