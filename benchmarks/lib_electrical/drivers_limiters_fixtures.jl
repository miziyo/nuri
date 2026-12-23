# 작업 304b: 게이트 구동기, Current Limiter, Optocoupler의 시험 모델 B1~B4와 기준해를 만든다.
#
# - B1: Gate Driver (PS 입력, 켜짐 지연 50 µs, 꺼짐 지연 30 µs, R_on 10 Ω, R_off 5 Ω)가 1 µF 게이트 용량을 구동한다.
#   입력 u = sin(2π 1000 t). 출력 게이트 전압.
# - B2: Half-Bridge Driver (전기 입력, PWM = 2.5 + 2.5 sin(2π 1000 t) V, t_pLH = t_pHL = 20 µs, t_dLH = t_dHL = 60 µs).
#   HO, LO가 각각 1 µF를 R 2 Ω으로 구동한다. 출력 HO, LO 전압.
# - B3: Current Limiter 넷 (대칭 1 A, 비대칭 1 A / 0.5 A, 가변 Lim = 0.5 + 0.3 sin(2π 20 t), 열 포트, m = 0.01 J/K)에
#   1 sin(2π 50 t) V. 열 포트는 1 K/W로 298.15 K에 묶는다. 출력 전류 넷과 온도.
# - B4: Optocoupler (기본값). 입력 3 sin(2π 50 t) V → 100 Ω → LED, 출력 5 V → 1 kΩ → C, E 접지. 출력 C 전압.
#
# 기준해: 구동기는 입력 문턱 교차 시각을 이분법 (폭 1e-15 s)으로 찾고 지연을 더한 사건 목록을 만든 뒤
# 게이트 용량 전압을 RC 지수 식으로 잇는다. Current Limiter는 닫힌 식과 온도 ODE (DOPRI5 rtol 1e-12),
# Optocoupler는 접합 전압 이분법이다.
module ElectricalDriversLimitersFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export DRIVER_CASE_NAMES, DRIVER_CASES, driver_case_system, driver_reference_outputs, driver_relative_error

const DRIVER_CASE_NAMES = ("B1", "B2", "B3", "B4")
const DRIVER_CASES = Dict("B1" => (stop_s=3e-3, steps=600), "B2" => (stop_s=3e-3, steps=600),
    "B3" => (stop_s=0.1, steps=200), "B4" => (stop_s=0.04, steps=400))

const B1 = (frequency_Hz=1000.0, on_delay_s=50e-6, off_delay_s=30e-6, on_Ohm=10.0, off_Ohm=5.0, gate_F=1e-6,
    on_V=15.0, off_V=0.0, logic1=0.7, logic0=0.3)
const B2 = (frequency_Hz=1000.0, propagation_s=20e-6, dead_time_s=60e-6, drive_Ohm=2.0, gate_F=1e-6, on_V=15.0,
    logic1_V=2.0, logic0_V=0.8)
const B3 = (amplitude_V=1.0, frequency_Hz=50.0, limit_voltage_V=0.1, conductance_S=1e-3, reverse_A=0.5,
    variable_bias_A=0.5, variable_amplitude_A=0.3, variable_frequency_Hz=20.0, thermal_mass_J_K=0.01,
    thermal_resistance_K_W=1.0, ambient_K=298.15)
const B4 = (amplitude_V=3.0, frequency_Hz=50.0, series_Ohm=100.0, supply_V=5.0, collector_Ohm=1e3, ratio=0.2,
    currents_A=(0.001, 0.015), voltages_V=(0.9, 1.05), diode_series_Ohm=0.1)

function driver_case_system(name)
    system = BlockSystem()
    network = PhysicalNetwork()
    if name == "B1"
        driver = GateDriver(; turn_on_delay_s=B1.on_delay_s, turn_off_delay_s=B1.off_delay_s,
            on_resistance_Ohm=B1.on_Ohm, off_resistance_Ohm=B1.off_Ohm)
        add_component!(network, "driver", driver, "g", "ground")
        add_component!(network, "gate", Capacitor(; capacitance_F=B1.gate_F, series_resistance_Ohm=0), "g", "ground")
        add_component!(network, "gate_voltage", VoltageSensor(), "g", "ground")
        add_block!(system, "u", SineWave(; amplitude=1.0, frequency_Hz=B1.frequency_Hz))
    elseif name == "B2"
        driver = HalfBridgeDriver(; input=:electrical, low_side_delay_s=B2.propagation_s,
            high_side_dead_time_s=B2.dead_time_s, high_side_delay_s=B2.propagation_s,
            low_side_dead_time_s=B2.dead_time_s, on_resistance_Ohm=B2.drive_Ohm, off_resistance_Ohm=B2.drive_Ohm)
        add_component!(network, "pwm", ControlledVoltageSource(), "pwm", "ground")
        add_component!(network, "driver", driver, "pwm", "ground", "ho", "ground", "lo", "ground")
        add_component!(network, "high_gate", Capacitor(; capacitance_F=B2.gate_F, series_resistance_Ohm=0), "ho",
            "ground")
        add_component!(network, "low_gate", Capacitor(; capacitance_F=B2.gate_F, series_resistance_Ohm=0), "lo",
            "ground")
        add_component!(network, "high_voltage", VoltageSensor(), "ho", "ground")
        add_component!(network, "low_voltage", VoltageSensor(), "lo", "ground")
        add_block!(system, "u", SineWave(; amplitude=2.5, bias=2.5, frequency_Hz=B2.frequency_Hz))
    elseif name == "B3"
        add_component!(network, "source", ACVoltageSource(; amplitude_V=B3.amplitude_V, frequency_Hz=B3.frequency_Hz),
            "s", "ground")
        limiters = (CurrentLimiter(), CurrentLimiter(; limiter=:asymmetric, reverse_current_limit_A=B3.reverse_A),
            CurrentLimiter(; limiter=:variable),
            CurrentLimiter(; thermal_port=true, thermal_mass_J_K=B3.thermal_mass_J_K))
        for (k, limiter) in enumerate(limiters)
            add_component!(network, "sensor$k", CurrentSensor(), "s", "n$k")
            if k == 4
                add_component!(network, "limiter$k", limiter, "n$k", "ground", "h")
            else
                add_component!(network, "limiter$k", limiter, "n$k", "ground")
            end
        end
        add_component!(network, "ambient", TemperatureSource(; temperature_K=B3.ambient_K), "air")
        add_component!(network, "loss", ThermalResistance(; resistance_K_W=B3.thermal_resistance_K_W), "h", "air")
        add_component!(network, "temperature", TemperatureSensor(), "h", "ground")
        add_block!(system, "limit", SineWave(; amplitude=B3.variable_amplitude_A, bias=B3.variable_bias_A,
            frequency_Hz=B3.variable_frequency_Hz))
    elseif name == "B4"
        add_component!(network, "source", ACVoltageSource(; amplitude_V=B4.amplitude_V, frequency_Hz=B4.frequency_Hz),
            "s", "ground")
        add_component!(network, "series", Resistor(; resistance_Ohm=B4.series_Ohm), "s", "a")
        add_component!(network, "coupler", Optocoupler(), "a", "ground", "c", "ground")
        add_component!(network, "supply", DCVoltageSource(; voltage_V=B4.supply_V), "v", "ground")
        add_component!(network, "collector", Resistor(; resistance_Ohm=B4.collector_Ohm), "v", "c")
        add_component!(network, "c_voltage", VoltageSensor(), "c", "ground")
    else
        throw(ArgumentError("unknown case $name"))
    end
    add_block!(system, "net", NetworkBlock(network))
    if name == "B1" || name == "B2"
        connect!(system, ("u", 1), ("net", 1))
    elseif name == "B3"
        connect!(system, ("limit", 1), ("net", 1))
    end
    return system
end

# margin(t) > 0이 되는 첫 시각을 [start, stop]에서 찾는다. 시작에서 이미 양수이면 start다.
function next_crossing(margin, start_s, stop_s)
    if margin(start_s) > 0
        return start_s
    end
    step_s = 1e-6
    low_s = start_s
    while low_s < stop_s
        high_s = min(low_s + step_s, stop_s)
        if margin(high_s) > 0
            for _ in 1:100
                middle_s = (low_s + high_s) / 2
                if margin(middle_s) > 0
                    high_s = middle_s
                else
                    low_s = middle_s
                end
                if high_s - low_s <= 1e-15
                    break
                end
            end
            return high_s
        end
        low_s = high_s
    end
    return Inf
end

# 출력이 바뀌는 시각과 새 출력 (true = 높음)의 목록. 규칙은 GateDriver 설명과 같다.
function channel_events(on_margin, off_margin, on_delay_s, off_delay_s, stop_s; initial_high=false)
    events = Tuple{Float64, Bool}[]
    time_s = 0.0
    high = initial_high
    if initial_high
        push!(events, (0.0, true))
    end
    while time_s < stop_s
        if high
            trigger_s = next_crossing(off_margin, time_s, stop_s)
            change_s = trigger_s + off_delay_s
        else
            trigger_s = next_crossing(on_margin, time_s, stop_s)
            change_s = trigger_s + on_delay_s
        end
        if change_s > stop_s
            break
        end
        high = !high
        push!(events, (change_s, high))
        time_s = change_s
    end
    return events
end

# 게이트 용량 전압: 사건 사이에서 v → V + (v₀ − V) exp(−Δt/(R C)).
function gate_voltage(events, times_s, high_V, low_V, high_Ohm, low_Ohm, capacitance_F)
    values = Float64[]
    for t in times_s
        voltage_V = 0.0
        last_s = 0.0
        high = false
        for (change_s, state) in events
            if change_s > t
                break
            end
            target_V = high ? high_V : low_V
            resistance_Ohm = high ? high_Ohm : low_Ohm
            voltage_V = target_V + (voltage_V - target_V) * exp(-(change_s - last_s) / (resistance_Ohm * capacitance_F))
            last_s = change_s
            high = state
        end
        target_V = high ? high_V : low_V
        resistance_Ohm = high ? high_Ohm : low_Ohm
        push!(values, target_V + (voltage_V - target_V) * exp(-(t - last_s) / (resistance_Ohm * capacitance_F)))
    end
    return values
end

function b1_rows(times_s)
    u(t) = sin(2pi * B1.frequency_Hz * t)
    stop_s = last(times_s)
    events = channel_events(t -> u(t) - B1.logic1, t -> B1.logic0 - u(t), B1.on_delay_s, B1.off_delay_s, stop_s)
    return [gate_voltage(events, times_s, B1.on_V, B1.off_V, B1.on_Ohm, B1.off_Ohm, B1.gate_F)]
end

function b2_rows(times_s)
    u(t) = 2.5 + 2.5 * sin(2pi * B2.frequency_Hz * t)
    stop_s = last(times_s)
    high_events = channel_events(t -> u(t) - B2.logic1_V, t -> B2.logic0_V - u(t),
        B2.dead_time_s + B2.propagation_s, B2.propagation_s, stop_s; initial_high=u(0.0) > B2.logic1_V)
    low_events = channel_events(t -> B2.logic0_V - u(t), t -> u(t) - B2.logic1_V,
        B2.dead_time_s + B2.propagation_s, B2.propagation_s, stop_s)
    high_V = gate_voltage(high_events, times_s, B2.on_V, 0.0, B2.drive_Ohm, B2.drive_Ohm, B2.gate_F)
    low_V = gate_voltage(low_events, times_s, B2.on_V, 0.0, B2.drive_Ohm, B2.drive_Ohm, B2.gate_F)
    return [high_V, low_V]
end

limiter_current(voltage_V, limit_A) = limit_A * tanh(4 * voltage_V / B3.limit_voltage_V) + B3.conductance_S * voltage_V

function b3_rows(times_s)
    voltage(t) = B3.amplitude_V * sin(2pi * B3.frequency_Hz * t)
    symmetric = [limiter_current(voltage(t), 1.0) for t in times_s]
    asymmetric = [limiter_current(voltage(t), voltage(t) < 0 ? B3.reverse_A : 1.0) for t in times_s]
    limit(t) = B3.variable_bias_A + B3.variable_amplitude_A * sin(2pi * B3.variable_frequency_Hz * t)
    variable = [limiter_current(voltage(t), limit(t)) for t in times_s]
    function rhs!(dx, x, t)
        loss_W = voltage(t) * limiter_current(voltage(t), 1.0)
        dx[1] = (loss_W + (B3.ambient_K - x[1]) / B3.thermal_resistance_K_W) / B3.thermal_mass_J_K
        return nothing
    end
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-12)
    temperatures_K = zeros(length(times_s))
    temperatures_K[1] = B3.ambient_K
    state = [B3.ambient_K]
    for k in 2:length(times_s)
        problem = ODEProblem(rhs!, state, (times_s[k - 1], times_s[k]))
        state = solve_ode(problem, method).x[:, end]
        temperatures_K[k] = state[1]
    end
    return [symmetric, asymmetric, variable, symmetric, temperatures_K]
end

function b4_rows(times_s)
    thermal_voltage_V = 1.3806503e-23 * 298.15 / 1.602176e-19
    first_A, second_A = B4.currents_A
    # 바꿈 13: 두 I-V 점은 단자 전압이다 (R_S의 전압 강하를 뺀다).
    first_V, second_V = B4.voltages_V .- B4.diode_series_Ohm .* B4.currents_A
    emission = ((first_V - second_V) / thermal_voltage_V) / (log(first_A) - log(second_A))
    emission_V = emission * thermal_voltage_V
    saturation_A = (first_A / (exp(first_V / emission_V) - 1) + second_A / (exp(second_V / emission_V) - 1)) / 2
    diode_current(junction_V) = saturation_A * (exp(junction_V / emission_V) - 1)
    values = Float64[]
    for t in times_s
        source_V = B4.amplitude_V * sin(2pi * B4.frequency_Hz * t)
        residual(junction_V) = junction_V + (B4.series_Ohm + B4.diode_series_Ohm) * diode_current(junction_V) - source_V
        low_V = -10.0
        high_V = 10.0
        for _ in 1:200
            middle_V = (low_V + high_V) / 2
            if residual(middle_V) > 0
                high_V = middle_V
            else
                low_V = middle_V
            end
        end
        current_A = diode_current((low_V + high_V) / 2)
        push!(values, B4.supply_V - B4.collector_Ohm * B4.ratio * current_A)
    end
    return [values]
end

function driver_reference_outputs(name, times_s)
    if name == "B1"
        rows = b1_rows(times_s)
    elseif name == "B2"
        rows = b2_rows(times_s)
    elseif name == "B3"
        rows = b3_rows(times_s)
    elseif name == "B4"
        rows = b4_rows(times_s)
    else
        throw(ArgumentError("unknown case $name"))
    end
    return permutedims(reduce(hcat, rows))
end

function driver_relative_error(result, reference)
    worst = 0.0
    for row in 1:size(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        worst = max(worst, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return worst
end

end
