# 작업 300: Simscape Electrical 수동 소자 기본의 시험 모델 P1~P8과 기준해를 만든다.
#
# 기준해는 블록 코드와 따로 손으로 세운 식이다.
# - P1~P6: 닫힌 해 (구간 식).
# - P7: 거듭제곱 바리스터의 회로 식을 시각마다 이분법 (|Δv| ≤ 1e-14 V)으로 푼다.
# - P8: 백열등의 열 균형 C_th dT/dt = V²/R(T) − (T − T₀)/R_th를 DOPRI5 (rtol 1e-12, atol 1e-12)로 기록 시각 사이마다 푼다.
module ElectricalPassivesFixtures

using NuriNetwork
using NuriODE: BDF, DormandPrince, ODEProblem, solve_ode
using NuriSystem

export PASSIVE_CASE_NAMES, PASSIVE_CASES, passive_case_system, passive_reference_outputs, passive_relative_error

const PASSIVE_CASE_NAMES = ("P1", "P2", "P3", "P4", "P5", "P6", "P7", "P8")

# P1 가변 커패시터: 정전류 1 mA로 충전. C(t) = 1 µF − 1 µF/s · t, C_min = 0.4 µF (t > 0.6 s에서 자름).
const P1 = (current_A=1e-3, capacitance_F=1e-6, rate_F_s=-1e-6, minimum_F=0.4e-6, stop_s=1.0)
# P2 가변 인덕터: 정전압 2 V. L(t) = 1 mH − 1 mH/s · t, L_min = 0.2 mH (t > 0.8 s에서 자름).
const P2 = (voltage_V=2.0, inductance_H=1e-3, rate_H_s=-1e-3, minimum_H=0.2e-3, stop_s=1.0)
# P3 퍼텐쇼미터: 10 V, R = 1 kΩ, R_min = 1 Ω, W와 기준 사이 부하 500 Ω. x(t) = 1.2 t (t > 1/1.2 s에서 자름).
const P3 = (voltage_V=10.0, resistance_Ohm=1e3, minimum_Ohm=1.0, load_Ohm=500.0, rate_1_s=1.2, stop_s=1.0)
# P4 정전류 부하: 10 V 50 Hz 사인 원천, 직렬 2 Ω, I = 1 A, V_min = 3 V.
const P4 = (amplitude_V=10.0, frequency_Hz=50.0, series_Ohm=2.0, current_A=1.0, minimum_V=3.0, stop_s=0.02)
# P5 정전력 부하: 10 V 50 Hz, 직렬 1 Ω, P = 4 W, V_min = 2 V.
const P5 = (amplitude_V=10.0, frequency_Hz=50.0, series_Ohm=1.0, power_W=4.0, minimum_V=2.0, stop_s=0.02)
# P6 구간 선형 바리스터: 20 V 50 Hz, 직렬 10 Ω, V_c = 5 V, R_off = 10 kΩ, R_on = 1 Ω.
const P6 = (amplitude_V=20.0, frequency_Hz=50.0, series_Ohm=10.0, clamping_V=5.0, off_Ohm=1e4, on_Ohm=1.0, stop_s=0.02)
# P7 거듭제곱 바리스터: 20 V 50 Hz, 직렬 10 Ω, R_off = 1 MΩ, I_ref = 1 mA, V_ref = 10 V, α = 8.
const P7 = (amplitude_V=20.0, frequency_Hz=50.0, series_Ohm=10.0, off_Ohm=1e6, reference_A=1e-3,
    reference_V=10.0, exponent=8.0, stop_s=0.02)
# P8 백열등: 12 V 직류, R₀ = 1.2 Ω, 정격 12 V·1 A, α = 4.5e-3 1/K, T₀ = 298.15 K, τ = 0.1 s.
const P8 = (voltage_V=12.0, cold_Ohm=1.2, rated_V=12.0, rated_A=1.0, coefficient_1_K=4.5e-3,
    ambient_K=298.15, time_constant_s=0.1, stop_s=0.5)

const PASSIVE_CASES = Dict(
    "P1" => (stop_s=P1.stop_s,), "P2" => (stop_s=P2.stop_s,), "P3" => (stop_s=P3.stop_s,),
    "P4" => (stop_s=P4.stop_s,), "P5" => (stop_s=P5.stop_s,), "P6" => (stop_s=P6.stop_s,),
    "P7" => (stop_s=P7.stop_s,), "P8" => (stop_s=P8.stop_s,),
)

# 입력 하나를 u(t) = u₀ + rate t로 만드는 계통이다. 회로망 블록 이름은 "net"이다.
function ramp_input_system(network, initial_value, rate)
    system = BlockSystem()
    add_block!(system, "rate", Constant(rate))
    add_block!(system, "ramp", Integrator(initial_value))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("rate", 1), ("ramp", 1))
    connect!(system, ("ramp", 1), ("net", 1))
    return system
end

function plain_system(network)
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

# 사인 원천, 직렬 저항, 시험 부하. 출력은 부하 전압이다.
function sine_load_network(case, load)
    network = PhysicalNetwork()
    add_component!(network, "source", ACVoltageSource(; amplitude_V=case.amplitude_V, frequency_Hz=case.frequency_Hz),
        "s", "ground")
    add_component!(network, "series", Resistor(; resistance_Ohm=case.series_Ohm), "s", "a")
    add_component!(network, "load", load, "a", "ground")
    add_component!(network, "sensor", VoltageSensor(), "a", "ground")
    return network
end

"""
    passive_case_system(name)

시험 모델 `name`의 BlockSystem을 만든다. 회로망 블록 이름은 "net"이다.
"""
function passive_case_system(name)
    if name == "P1"
        network = PhysicalNetwork()
        # 전류원은 + 포트 (a)로 전류를 공급한다.
        add_component!(network, "source", DCCurrentSource(; current_A=P1.current_A), "a", "ground")
        add_component!(network, "capacitor", VariableCapacitor(; minimum_capacitance_F=P1.minimum_F), "a", "ground")
        add_component!(network, "sensor", VoltageSensor(), "a", "ground")
        return ramp_input_system(network, P1.capacitance_F, P1.rate_F_s)
    elseif name == "P2"
        network = PhysicalNetwork()
        add_component!(network, "source", DCVoltageSource(; voltage_V=P2.voltage_V), "s", "ground")
        add_component!(network, "inductor", VariableInductor(; minimum_inductance_H=P2.minimum_H), "s", "a")
        add_component!(network, "sensor", CurrentSensor(), "a", "ground")
        return ramp_input_system(network, P2.inductance_H, P2.rate_H_s)
    elseif name == "P3"
        network = PhysicalNetwork()
        add_component!(network, "source", DCVoltageSource(; voltage_V=P3.voltage_V), "s", "ground")
        pot = Potentiometer(; resistance_Ohm=P3.resistance_Ohm, minimum_resistance_Ohm=P3.minimum_Ohm)
        add_component!(network, "pot", pot, "s", "ground", "w")
        add_component!(network, "load", Resistor(; resistance_Ohm=P3.load_Ohm), "w", "ground")
        add_component!(network, "sensor", VoltageSensor(), "w", "ground")
        return ramp_input_system(network, 0.0, P3.rate_1_s)
    elseif name == "P4"
        load = ConstantCurrentLoad(; current_A=P4.current_A, minimum_voltage_V=P4.minimum_V)
        return plain_system(sine_load_network(P4, load))
    elseif name == "P5"
        load = ConstantPowerLoad(; power_W=P5.power_W, minimum_voltage_V=P5.minimum_V)
        return plain_system(sine_load_network(P5, load))
    elseif name == "P6"
        load = Varistor(; clamping_voltage_V=P6.clamping_V, off_resistance_Ohm=P6.off_Ohm, on_resistance_Ohm=P6.on_Ohm)
        return plain_system(sine_load_network(P6, load))
    elseif name == "P7"
        load = Varistor(; model=:power_law, off_resistance_Ohm=P7.off_Ohm, reference_current_A=P7.reference_A,
            reference_voltage_V=P7.reference_V, exponent=P7.exponent)
        return plain_system(sine_load_network(P7, load))
    elseif name == "P8"
        network = PhysicalNetwork()
        add_component!(network, "source", DCVoltageSource(; voltage_V=P8.voltage_V), "s", "ground")
        lamp = IncandescentLamp(; cold_resistance_Ohm=P8.cold_Ohm, rated_voltage_V=P8.rated_V,
            rated_current_A=P8.rated_A, temperature_coefficient_1_K=P8.coefficient_1_K,
            ambient_temperature_K=P8.ambient_K, time_constant_s=P8.time_constant_s)
        add_component!(network, "lamp", lamp, "s", "a")
        add_component!(network, "sensor", CurrentSensor(), "a", "ground")
        return plain_system(network)
    end
    throw(ArgumentError("unknown case $name"))
end

sine_voltage(case, time_s) = case.amplitude_V * sin(2pi * case.frequency_Hz * time_s)

# P4: v ≥ V_min이면 v = V_s − R I, 그 밖에는 v = V_s / (1 + R I / V_min).
function constant_current_voltage(time_s)
    source_V = sine_voltage(P4, time_s)
    if source_V < 0
        # 음의 전압에서는 역방향 컨덕턴스 1e-6 S만 남는다 (docs/problems/173 7번).
        return source_V / (1 + P4.series_Ohm * 1e-6)
    end
    high_V = source_V - P4.series_Ohm * P4.current_A
    if high_V >= P4.minimum_V
        return high_V
    end
    return source_V / (1 + P4.series_Ohm * P4.current_A / P4.minimum_V)
end

# P5: v ≥ V_min이면 v² − V_s v + R P = 0의 큰 근, 그 밖에는 v = V_s / (1 + R P / V_min²).
function constant_power_voltage(time_s)
    source_V = sine_voltage(P5, time_s)
    if source_V < 0
        return source_V / (1 + P5.series_Ohm * 1e-6)
    end
    discriminant = source_V^2 - 4 * P5.series_Ohm * P5.power_W
    if source_V > 0 && discriminant >= 0
        high_V = (source_V + sqrt(discriminant)) / 2
        if high_V >= P5.minimum_V
            return high_V
        end
    end
    return source_V / (1 + P5.series_Ohm * P5.power_W / P5.minimum_V^2)
end

# P6: 꺾인 점 안쪽은 분압, 바깥은 (V_s − v)/R = sign(v)(V_c/R_off + (|v| − V_c)/R_on).
function piecewise_varistor_voltage(time_s)
    source_V = sine_voltage(P6, time_s)
    inside_V = source_V * P6.off_Ohm / (P6.series_Ohm + P6.off_Ohm)
    if abs(inside_V) <= P6.clamping_V
        return inside_V
    end
    direction = sign(source_V)
    numerator = abs(source_V) / P6.series_Ohm - P6.clamping_V / P6.off_Ohm + P6.clamping_V / P6.on_Ohm
    return direction * numerator / (1 / P6.series_Ohm + 1 / P6.on_Ohm)
end

# P7: h(v) = (V_s − v)/R − v/R_off − sign(v) I_ref (|v|/V_ref)^α = 0은 v에 대해 줄어드는 함수다. 이분법으로 푼다.
function power_varistor_voltage(time_s)
    source_V = sine_voltage(P7, time_s)
    function circuit_current(voltage_V)
        varistor_A = voltage_V / P7.off_Ohm + sign(voltage_V) * P7.reference_A * (abs(voltage_V) / P7.reference_V)^P7.exponent
        return (source_V - voltage_V) / P7.series_Ohm - varistor_A
    end
    low_V = -abs(source_V) - 1
    high_V = abs(source_V) + 1
    while high_V - low_V > 1e-14
        middle_V = (low_V + high_V) / 2
        if middle_V == low_V || middle_V == high_V
            break
        end
        if circuit_current(middle_V) > 0
            low_V = middle_V
        else
            high_V = middle_V
        end
    end
    return (low_V + high_V) / 2
end

function lamp_currents(times_s)
    rated_resistance_Ohm = P8.rated_V / P8.rated_A
    rise_K = (rated_resistance_Ohm / P8.cold_Ohm - 1) / P8.coefficient_1_K
    thermal_resistance_K_W = rise_K / (P8.rated_V * P8.rated_A)
    heat_capacity_J_K = P8.time_constant_s / thermal_resistance_K_W
    resistance(temperature_K) = P8.cold_Ohm * (1 + P8.coefficient_1_K * (temperature_K - P8.ambient_K))
    function rhs!(dx, x, t)
        heating_W = P8.voltage_V^2 / resistance(x[1])
        cooling_W = (x[1] - P8.ambient_K) / thermal_resistance_K_W
        dx[1] = (heating_W - cooling_W) / heat_capacity_J_K
        return nothing
    end
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-12)
    temperatures_K = zeros(length(times_s))
    temperatures_K[1] = P8.ambient_K
    state = [P8.ambient_K]
    for k in 2:length(times_s)
        problem = ODEProblem(rhs!, state, (times_s[k - 1], times_s[k]))
        state = solve_ode(problem, method).x[:, end]
        temperatures_K[k] = state[1]
    end
    return P8.voltage_V ./ resistance.(temperatures_K)
end

"""
    passive_reference_outputs(name, times_s)

시험 모델 `name`의 기준 출력 (1 × 시각 수 행렬)을 돌려준다.
"""
function passive_reference_outputs(name, times_s)
    if name == "P1"
        values = [P1.current_A * t / max(P1.capacitance_F + P1.rate_F_s * t, P1.minimum_F) for t in times_s]
    elseif name == "P2"
        values = [P2.voltage_V * t / max(P2.inductance_H + P2.rate_H_s * t, P2.minimum_H) for t in times_s]
    elseif name == "P3"
        values = similar(times_s)
        for (k, t) in enumerate(times_s)
            fraction = clamp(P3.rate_1_s * t, 0.0, 1.0)
            # 잔류 저항은 더해진다 (docs/problems/173 6번).
            upper_Ohm = P3.minimum_Ohm + fraction * (P3.resistance_Ohm - 2 * P3.minimum_Ohm)
            lower_Ohm = P3.minimum_Ohm + (1 - fraction) * (P3.resistance_Ohm - 2 * P3.minimum_Ohm)
            parallel_Ohm = 1 / (1 / lower_Ohm + 1 / P3.load_Ohm)
            values[k] = P3.voltage_V * parallel_Ohm / (upper_Ohm + parallel_Ohm)
        end
    elseif name == "P4"
        values = constant_current_voltage.(times_s)
    elseif name == "P5"
        values = constant_power_voltage.(times_s)
    elseif name == "P6"
        values = piecewise_varistor_voltage.(times_s)
    elseif name == "P7"
        values = power_varistor_voltage.(times_s)
    elseif name == "P8"
        values = lamp_currents(times_s)
    else
        throw(ArgumentError("unknown case $name"))
    end
    return reshape(collect(values), 1, :)
end

# 행마다 max(1, 최대 크기)로 나눈 최대 절대 오차다.
function passive_relative_error(result, reference)
    worst = 0.0
    for row in 1:size(reference, 1)
        scale = max(1.0, maximum(abs, reference[row, :]))
        worst = max(worst, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return worst
end

end
