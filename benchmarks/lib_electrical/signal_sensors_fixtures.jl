# 작업 303e: 신호형 센서의 시험 모델 S1~S4와 기준해를 만든다.
#
# 기준해는 블록 코드와 따로 쓴 닫힌 식 또는 1차 지연 ODE (DOPRI5 rtol 1e-12)다.
# - S1: PS Sensor 세 종류 (A = 2, B = 0.5, Y ∈ [0.1, 4]), 입력 u = 3 sin(2π t).
#   전압 출력 (개방), 전류 출력 (100 Ω 부하 전압), 저항 출력 (1 V 원천의 전류). 출력 세 값.
# - S2: Gyro 둘 (동특성 없음, 대역폭 2 Hz), ω = 200 sin(2π t) deg/s. 두 출력 모두 1 V와 4 V에서 포화한다.
# - S3: Accelerometer (대역폭 5 Hz), 속도 v = (20/(2π)) sin(2π t) m/s라 a = 20 cos(2π t) m/s². 포화한다.
# - S4: Proximity Sensor N.O.와 N.C., R = 0.03 cos(2π t) m, Z = 6 mm. 각각 5 V와 1 kΩ에 직렬. 출력 전류 둘.
module ElectricalSignalSensorsFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export SIGNAL_CASE_NAMES, SIGNAL_CASES, signal_case_system, signal_reference_outputs, signal_relative_error

const SIGNAL_CASE_NAMES = ("S1", "S2", "S3", "S4")
const SIGNAL_CASES = Dict("S1" => (stop_s=1.0, steps=200), "S2" => (stop_s=2.0, steps=200),
    "S3" => (stop_s=2.0, steps=200), "S4" => (stop_s=1.0, steps=200))

const S1 = (gain=2.0, offset=0.5, maximum=4.0, minimum=0.1, amplitude=3.0, load_Ohm=100.0, probe_V=1.0)
const S2 = (amplitude_deg_s=200.0, bandwidth_Hz=2.0)
const S3 = (amplitude_m_s2=20.0, bandwidth_Hz=5.0)
const S4 = (radius_m=0.03, distance_m=0.006, supply_V=5.0, load_Ohm=1e3, closed_Ohm=0.01, open_S=1e-8)

"""
    signal_case_system(name)

시험 모델의 BlockSystem이다. 회로망 블록 이름은 "net"이다.
"""
function signal_case_system(name)
    system = BlockSystem()
    network = PhysicalNetwork()
    if name == "S1"
        keywords = (; gain=S1.gain, offset=S1.offset, maximum_output=S1.maximum, minimum_output=S1.minimum)
        add_component!(network, "voltage_out", PSSensor(; output_type=:voltage, keywords...), "v", "ground")
        add_component!(network, "current_out", PSSensor(; output_type=:current, keywords...), "c", "ground")
        add_component!(network, "current_load", Resistor(; resistance_Ohm=S1.load_Ohm), "c", "ground")
        add_component!(network, "resistor_out", PSSensor(; output_type=:resistor, keywords...), "r", "ground")
        add_component!(network, "probe", DCVoltageSource(; voltage_V=S1.probe_V), "s", "ground")
        add_component!(network, "probe_current", CurrentSensor(), "s", "r")
        add_component!(network, "v_voltage", VoltageSensor(), "v", "ground")
        add_component!(network, "c_voltage", VoltageSensor(), "c", "ground")
        add_block!(system, "u", SineWave(; amplitude=S1.amplitude, frequency_Hz=1.0))
    elseif name == "S2"
        add_component!(network, "drive", ControlledAngularVelocitySource(), "r", "ground")
        add_component!(network, "plain", Gyro(), "r", "g1", "ground")
        add_component!(network, "filtered", Gyro(; dynamics=true, bandwidth_Hz=S2.bandwidth_Hz), "r", "g2", "ground")
        add_component!(network, "plain_voltage", VoltageSensor(), "g1", "ground")
        add_component!(network, "filtered_voltage", VoltageSensor(), "g2", "ground")
        add_block!(system, "u", SineWave(; amplitude=deg2rad(S2.amplitude_deg_s), frequency_Hz=1.0))
    elseif name == "S3"
        add_component!(network, "drive", ControlledVelocitySource(), "x", "ground")
        add_component!(network, "accelerometer", Accelerometer(; bandwidth_Hz=S3.bandwidth_Hz), "x", "a", "ground")
        add_component!(network, "voltage", VoltageSensor(), "a", "ground")
        add_block!(system, "u", SineWave(; amplitude=S3.amplitude_m_s2 / (2pi), frequency_Hz=1.0))
    elseif name == "S4"
        keywords = (; closed_resistance_Ohm=S4.closed_Ohm, open_conductance_S=S4.open_S)
        add_component!(network, "supply", DCVoltageSource(; voltage_V=S4.supply_V), "s", "ground")
        add_component!(network, "open_sensor", ProximitySensor(; normally_open=true, keywords...), "s", "n1")
        add_component!(network, "open_load", Resistor(; resistance_Ohm=S4.load_Ohm), "n1", "m1")
        add_component!(network, "closed_sensor", ProximitySensor(; normally_open=false, keywords...), "s", "n2")
        add_component!(network, "closed_load", Resistor(; resistance_Ohm=S4.load_Ohm), "n2", "m2")
        add_component!(network, "open_current", CurrentSensor(), "m1", "ground")
        add_component!(network, "closed_current", CurrentSensor(), "m2", "ground")
        add_block!(system, "radius", SineWave(; amplitude=S4.radius_m, frequency_Hz=1.0, phase_rad=pi / 2))
        add_block!(system, "distance", Constant(S4.distance_m))
    else
        throw(ArgumentError("unknown case $name"))
    end
    add_block!(system, "net", NetworkBlock(network))
    if name == "S1"
        connect!(system, ("u", 1), ("net", 1))
        connect!(system, ("u", 1), ("net", 2))
        connect!(system, ("u", 1), ("net", 3))
    elseif name == "S2" || name == "S3"
        connect!(system, ("u", 1), ("net", 1))
    else
        connect!(system, ("radius", 1), ("net", 1))
        connect!(system, ("distance", 1), ("net", 2))
        connect!(system, ("radius", 1), ("net", 3))
        connect!(system, ("distance", 1), ("net", 4))
    end
    return system
end

# 1차 지연 dm/dt = (f(t) − m)/τ를 DOPRI5로 적분한다.
function first_order_lag(f, bandwidth_Hz, times_s)
    time_constant_s = 1 / (2pi * bandwidth_Hz)
    function rhs!(dx, x, t)
        dx[1] = (f(t) - x[1]) / time_constant_s
        return nothing
    end
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    values = zeros(length(times_s))
    state = [0.0]
    for k in 2:length(times_s)
        problem = ODEProblem(rhs!, state, (times_s[k - 1], times_s[k]))
        state = solve_ode(problem, method).x[:, end]
        values[k] = state[1]
    end
    return values
end

mems_voltage(measurement, sensitivity) = clamp(2.5 + sensitivity * measurement, 1.0, 4.0)

function interpolate_curve(radial_m)
    offsets = [-25, -20, -15, -10, -5, 0, 5, 10, 15, 20, 25] .* 1e-3
    distances = [0, 0, 5, 8, 9.5, 10, 9.5, 8, 5, 0, 0] .* 1e-3
    if radial_m <= offsets[1] || radial_m >= offsets[end]
        return 0.0
    end
    k = findlast(offsets .<= radial_m)
    fraction = (radial_m - offsets[k]) / (offsets[k + 1] - offsets[k])
    return distances[k] + fraction * (distances[k + 1] - distances[k])
end

function signal_rows(name, times_s)
    if name == "S1"
        outputs = [clamp(S1.gain * S1.amplitude * sin(2pi * t) + S1.offset, S1.minimum, S1.maximum) for t in times_s]
        # 출력 순서: 저항 출력의 전류 (전류 센서), 전압 출력, 전류 출력의 부하 전압.
        return [S1.probe_V ./ outputs, outputs, S1.load_Ohm .* outputs]
    elseif name == "S2"
        sensitivity = 0.0125 * 180 / pi
        speed(t) = deg2rad(S2.amplitude_deg_s) * sin(2pi * t)
        # 바꿈 16: 먼저 자르고 그다음 1차 지연을 지난다 (지연의 상태는 출력 전압, 처음 2.5 V).
        filtered = 2.5 .+ first_order_lag(t -> mems_voltage(speed(t), sensitivity) - 2.5, S2.bandwidth_Hz, times_s)
        return [mems_voltage.(speed.(times_s), sensitivity), filtered]
    elseif name == "S3"
        sensitivity = 1 / 9.80665
        acceleration(t) = S3.amplitude_m_s2 * cos(2pi * t)
        filtered = first_order_lag(acceleration, S3.bandwidth_Hz, times_s)
        return [mems_voltage.(filtered, sensitivity)]
    elseif name == "S4"
        open_A = Float64[]
        closed_A = Float64[]
        for t in times_s
            detected = S4.distance_m < interpolate_curve(S4.radius_m * cos(2pi * t))
            closed_branch_A = S4.supply_V / (S4.closed_Ohm + S4.load_Ohm)
            open_branch_A = S4.supply_V * S4.open_S / (1 + S4.open_S * S4.load_Ohm)
            push!(open_A, detected ? closed_branch_A : open_branch_A)
            push!(closed_A, detected ? open_branch_A : closed_branch_A)
        end
        return [open_A, closed_A]
    end
    throw(ArgumentError("unknown case $name"))
end

"""
    signal_reference_outputs(name, times_s)

기준 출력 행렬 (행 = 출력, 열 = 시각)을 돌려준다.
"""
signal_reference_outputs(name, times_s) = permutedims(reduce(hcat, signal_rows(name, times_s)))

function signal_relative_error(result, reference)
    worst = 0.0
    for row in 1:size(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        worst = max(worst, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return worst
end

end
