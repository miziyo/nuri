# 작업 303d: 회전 위치 센서의 시험 모델 R1~R4와 기준해를 만든다.
#
# 모든 모델에서 회전자는 각속도 원천으로 일정하게 돌고 케이스는 접지다 (θ = ω t).
# - R1: Resolver (동특성 없음, r = 0.5, N = 2). 1차 10 sin(2π 1000 t) V, 2차는 1 kΩ 부하, ω = 2π 5 rad/s. 출력 v_x, v_y.
# - R2: Resolver (식 매개변수 직접, 기본값). 1차 5 sin(2π 1000 t) V, 2차는 1 kΩ 부하, ω = 2π 20 rad/s.
#   기준해는 3×3 인덕턴스 식을 DOPRI5 (rtol 1e-12)로 적분한다. 출력 v_x, v_y.
# - R3: Incremental Shaft Encoder (N = 2, 5 V, 색인 오프셋 0.3 rad), ω = 2π 0.93 rad/s (기록 시각이 경계에 놓이지 않는다). 출력 A, B, Z.
# - R4: Hall-Effect Rotary Encoder (전기 출력, 오프셋·직교 오차)와 Inductive Rotor Position Sensor (각도 출력,
#   N = 2, K = 0.1), ω = 2π 1.3 rad/s. 출력 Inductive 각도, Hall v_y, v_x.
module ElectricalRotarySensorsFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export ROTARY_CASE_NAMES, ROTARY_CASES, rotary_case_system, rotary_reference_outputs, rotary_relative_error

const ROTARY_CASE_NAMES = ("R1", "R2", "R3", "R4")
const ROTARY_CASES = Dict("R1" => (stop_s=0.1, steps=500), "R2" => (stop_s=0.01, steps=400),
    "R3" => (stop_s=1.5, steps=150), "R4" => (stop_s=1.0, steps=200))

const R1 = (ratio=0.5, pole_pairs=2, amplitude_V=10.0, frequency_Hz=1000.0, speed_rad_s=2pi * 5, load_Ohm=1e3)
const R2 = (amplitude_V=5.0, frequency_Hz=1000.0, speed_rad_s=2pi * 20, load_Ohm=1e3, rotor_Ohm=70.0, stator_Ohm=180.0,
    rotor_H=0.0016, stator_H=0.0048, coupling=0.35)
const R3 = (pulses=2, amplitude_V=5.0, offset_rad=0.3, speed_rad_s=2pi * 0.93)
const R4 = (speed_rad_s=2pi * 1.3, hall_x_V=2.5, hall_y_V=2.4, hall_x_offset_V=0.1, hall_y_offset_V=-0.05,
    hall_beta_rad=deg2rad(5), inductive_pole_pairs=2, inductive_tumbling_V=0.1)

function add_rotor!(system, network, speed_rad_s)
    add_component!(network, "drive", ControlledAngularVelocitySource(), "r", "ground")
    add_block!(system, "speed", Constant(speed_rad_s))
    return nothing
end

"""
    rotary_case_system(name)

시험 모델의 BlockSystem이다. 회로망 블록 이름은 "net"이다.
"""
function rotary_case_system(name)
    system = BlockSystem()
    network = PhysicalNetwork()
    if name == "R1" || name == "R2"
        if name == "R1"
            resolver = Resolver(; transformation_ratio=R1.ratio, pole_pairs=R1.pole_pairs)
            case = R1
        else
            resolver = Resolver(; parameterization=:direct)
            case = R2
        end
        add_rotor!(system, network, case.speed_rad_s)
        add_component!(network, "primary", ACVoltageSource(; amplitude_V=case.amplitude_V, frequency_Hz=case.frequency_Hz),
            "p", "ground")
        add_component!(network, "resolver", resolver, "p", "ground", "r", "ground", "x", "ground", "y", "ground")
        add_component!(network, "x_load", Resistor(; resistance_Ohm=case.load_Ohm), "x", "ground")
        add_component!(network, "y_load", Resistor(; resistance_Ohm=case.load_Ohm), "y", "ground")
        add_component!(network, "x_voltage", VoltageSensor(), "x", "ground")
        add_component!(network, "y_voltage", VoltageSensor(), "y", "ground")
    elseif name == "R3"
        add_rotor!(system, network, R3.speed_rad_s)
        encoder = IncrementalShaftEncoder(; pulses_per_revolution=R3.pulses, amplitude_V=R3.amplitude_V,
            index_offset_rad=R3.offset_rad)
        add_component!(network, "encoder", encoder, "r", "ground", "a", "b", "z", "ground")
        add_component!(network, "a_voltage", VoltageSensor(), "a", "ground")
        add_component!(network, "b_voltage", VoltageSensor(), "b", "ground")
        add_component!(network, "z_voltage", VoltageSensor(), "z", "ground")
    elseif name == "R4"
        add_rotor!(system, network, R4.speed_rad_s)
        inductive = InductiveRotorPositionSensor(; pole_pairs=R4.inductive_pole_pairs,
            tumbling_V=R4.inductive_tumbling_V, output=:angle)
        hall = HallEffectRotaryEncoder(; x_amplitude_V=R4.hall_x_V, y_amplitude_V=R4.hall_y_V,
            x_offset_V=R4.hall_x_offset_V, y_offset_V=R4.hall_y_offset_V, quadrature_error_rad=R4.hall_beta_rad)
        add_component!(network, "inductive", inductive, "r", "ground")
        add_component!(network, "hall", hall, "r", "ground", "yp", "ground", "xp", "ground")
        add_component!(network, "y_voltage", VoltageSensor(), "yp", "ground")
        add_component!(network, "x_voltage", VoltageSensor(), "xp", "ground")
    else
        throw(ArgumentError("unknown case $name"))
    end
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("speed", 1), ("net", 1))
    return system
end

function r1_reference(times_s)
    x_V = Float64[]
    y_V = Float64[]
    for t in times_s
        primary_V = R1.amplitude_V * sin(2pi * R1.frequency_Hz * t)
        electrical_angle_rad = R1.pole_pairs * R1.speed_rad_s * t
        push!(x_V, R1.ratio * cos(electrical_angle_rad) * primary_V)
        push!(y_V, R1.ratio * sin(electrical_angle_rad) * primary_V)
    end
    return [x_V, y_V]
end

# 상태 (i_p, i_x, i_y). 2차는 부하 R_L이라 v_x = −R_L i_x다. L(θ) di/dt = v − R i를 직접 푼다.
function r2_reference(times_s)
    mutual_H = R2.coupling * sqrt(R2.rotor_H * R2.stator_H)
    function rhs!(dx, x, t)
        angle_rad = R2.speed_rad_s * t
        primary_V = R2.amplitude_V * sin(2pi * R2.frequency_Hz * t)
        matrix = [R2.rotor_H mutual_H * cos(angle_rad) mutual_H * sin(angle_rad);
            mutual_H * cos(angle_rad) R2.stator_H 0.0;
            mutual_H * sin(angle_rad) 0.0 R2.stator_H]
        right = [primary_V - R2.rotor_Ohm * x[1], -(R2.load_Ohm + R2.stator_Ohm) * x[2],
            -(R2.load_Ohm + R2.stator_Ohm) * x[3]]
        dx .= matrix \ right
        return nothing
    end
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-15)
    currents = zeros(3, length(times_s))
    state = zeros(3)
    for k in 2:length(times_s)
        problem = ODEProblem(rhs!, state, (times_s[k - 1], times_s[k]))
        state = solve_ode(problem, method).x[:, end]
        currents[:, k] = state
    end
    return [-R2.load_Ohm .* currents[2, :], -R2.load_Ohm .* currents[3, :]]
end

function r3_reference(times_s)
    a_V = Float64[]
    b_V = Float64[]
    z_V = Float64[]
    for t in times_s
        # 출력은 오른쪽 극한이다: t = 0에서 A는 sin(Nθ)이 바로 양수가 되므로 높다.
        # 바꿈 17: 오프셋은 세 출력의 처음 축 각이다 (θ + θ_off).
        angle_rad = R3.speed_rad_s * t + 1e-12 + R3.offset_rad
        pulse_angle_rad = R3.pulses * angle_rad
        # 색인 각도 φ = θ − θ_off를 [0, 2π)로 옮겨 (0, π/N) 안인지 본다.
        index_angle_rad = mod(angle_rad, 2pi)
        push!(a_V, sin(pulse_angle_rad) > 0 ? R3.amplitude_V : 0.0)
        push!(b_V, -cos(pulse_angle_rad) > 0 ? R3.amplitude_V : 0.0)
        push!(z_V, 0 < index_angle_rad < pi / R3.pulses ? R3.amplitude_V : 0.0)
    end
    return [a_V, b_V, z_V]
end

function r4_reference(times_s)
    angle_out = Float64[]
    hall_y = Float64[]
    hall_x = Float64[]
    for t in times_s
        angle_rad = R4.speed_rad_s * t
        tumbling_V = R4.inductive_tumbling_V * sin(angle_rad)
        inductive_x = 2.5 * cos(R4.inductive_pole_pairs * angle_rad) + tumbling_V
        inductive_y = 2.5 * cos(R4.inductive_pole_pairs * angle_rad - pi / 2) + tumbling_V
        push!(angle_out, mod(atan(inductive_y, inductive_x), 2pi))    # 바꿈 18: 각도 범위 [0, 2π)
        push!(hall_x, R4.hall_x_offset_V + R4.hall_x_V * cos(angle_rad))
        push!(hall_y, R4.hall_y_offset_V + R4.hall_y_V * cos(angle_rad - pi / 2 + R4.hall_beta_rad))
    end
    return [angle_out, hall_y, hall_x]
end

"""
    rotary_reference_outputs(name, times_s)

기준 출력 행렬 (행 = 출력, 열 = 시각)을 돌려준다.
"""
function rotary_reference_outputs(name, times_s)
    if name == "R1"
        rows = r1_reference(times_s)
    elseif name == "R2"
        rows = r2_reference(times_s)
    elseif name == "R3"
        rows = r3_reference(times_s)
    elseif name == "R4"
        rows = r4_reference(times_s)
    else
        throw(ArgumentError("unknown case $name"))
    end
    return permutedims(reduce(hcat, rows))
end

function rotary_relative_error(result, reference)
    worst = 0.0
    for row in 1:size(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        worst = max(worst, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return worst
end

end
