# 작업 320b: Battery Cyclers (Charger, Discharger, Cycler)의 시험 모델 K1~K5와 닫힌 꼴 기준해를 만든다.
#
# 전지 대신 C = 1000 F, 직렬 저항 R = 0.1 Ω, 처음 11 V인 커패시터를 쓴다 (단자 v = v_C + R i_C, i_C는 + 로 들어감).
# 출력 [i, v]: i는 사이클러 p로 들어가는 전류 (p → 블록 → n), v = v_p − v_n.
# - K1: Charger 기본값 (I_cc 5 A, V_th 12 V, V_cv 12 V, I_end 0.5 A). 트리거 10.05~50.05 s, 60.05~80.05 s
#       (둘째는 정전류 중이라 무시). 정전류 → 110.05 s에 정전압 → 110.05 + 100 ln 10 s에 꺼짐. 0~400 s.
# - K2: Discharger 기본값 (I_dc 5 A, V_th 10 V). 트리거 20.05 s. 120.05 s에 꺼짐 (v_C 10.5 V). 0~300 s.
# - K3: Cycler (방전, Cycler 구성), iT 3 A, vT 10.8 V, c = 0 → 1.5 (20.05 s) → 2.5 (120.05 s). 0~400 s.
# - K4: Cycler (충전, Galvanostat), iT 2 A (전지 충전). 0~200 s.
# - K5: Cycler (Potentiostat), vT 11.5 V. 0~200 s.
# 사건 시각은 기록 점 (0.5 s 간격)과 겹치지 않는다.
module ElectricalBatteryCyclersFixtures

using NuriNetwork
using NuriSystem

export CYCLER_CASE_NAMES, CYCLER_CASES, cycler_case_system, cycler_reference_outputs, cycler_relative_error

const CYCLER_CASE_NAMES = ("K1", "K2", "K3", "K4", "K5")
const CYCLER_CASES = Dict(
    "K1" => (stop_s=400.0, steps=800),
    "K2" => (stop_s=300.0, steps=600),
    "K3" => (stop_s=400.0, steps=800),
    "K4" => (stop_s=200.0, steps=400),
    "K5" => (stop_s=200.0, steps=400))

const CAPACITANCE_F = 1000.0
const RESISTANCE_OHM = 0.1
const INITIAL_V = 11.0
const TIME_CONSTANT_S = CAPACITANCE_F * RESISTANCE_OHM

function cycler_case_system(name)
    network = PhysicalNetwork()
    add_component!(network, "battery", Capacitor(; capacitance_F=CAPACITANCE_F, series_resistance_Ohm=RESISTANCE_OHM,
        initial_voltage_V=INITIAL_V), "b", "ground")
    add_component!(network, "current", CurrentSensor(), "b", "p")
    add_component!(network, "voltage", VoltageSensor(), "p", "ground")
    system = BlockSystem()
    if name == "K1"
        add_component!(network, "cycler", BatteryCharger(), "p", "ground")
        steps = ((10.05, 1.0), (50.05, -1.0), (60.05, 1.0), (80.05, -1.0))
        for (k, (time_s, size)) in enumerate(steps)
            add_block!(system, "step_$k", Step(time_s, 0.0, size; zero_crossing=true))
        end
        add_block!(system, "trigger", Sum([1, 1, 1, 1]))
        for k in 1:4
            connect!(system, ("step_$k", 1), ("trigger", k))
        end
    elseif name == "K2"
        add_component!(network, "cycler", BatteryDischarger(), "p", "ground")
        add_block!(system, "trigger", Step(20.05, 0.0, 1.0; zero_crossing=true))
    elseif name == "K3"
        add_component!(network, "cycler", BatteryCycler(), "p", "ground")
        add_block!(system, "current_target", Constant(3.0))
        add_block!(system, "voltage_target", Constant(10.8))
        add_block!(system, "step_1", Step(20.05, 0.0, 1.5; zero_crossing=true))
        add_block!(system, "step_2", Step(120.05, 0.0, 1.0; zero_crossing=true))
        add_block!(system, "selector", Sum([1, 1]))
        connect!(system, ("step_1", 1), ("selector", 1))
        connect!(system, ("step_2", 1), ("selector", 2))
    elseif name == "K4"
        add_component!(network, "cycler", BatteryCycler(; current_option=:charge, configuration=:galvanostat), "p",
            "ground")
        add_block!(system, "current_target", Constant(2.0))
    else
        add_component!(network, "cycler", BatteryCycler(; configuration=:potentiostat), "p", "ground")
        add_block!(system, "voltage_target", Constant(11.5))
    end
    add_block!(system, "net", NetworkBlock(network))
    if name == "K1" || name == "K2"
        connect!(system, ("trigger", 1), ("net", 1))
    elseif name == "K3"
        connect!(system, ("current_target", 1), ("net", 1))
        connect!(system, ("voltage_target", 1), ("net", 2))
        connect!(system, ("selector", 1), ("net", 3))
    elseif name == "K4"
        connect!(system, ("current_target", 1), ("net", 1))
    else
        connect!(system, ("voltage_target", 1), ("net", 1))
    end
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 닫힌 꼴 기준해.

# 정전류 i (사이클러 p로 들어감, 커패시터에서는 −i가 + 로 들어감): v_C = v₀ − i (t − t₀)/C, v = v_C − R i.
constant_current(v0, current, elapsed) = (v0 - current * elapsed / CAPACITANCE_F, current)

# 정전압 V: v_C = V − (V − v₀) e^{−Δt/τ}, i = (v_C − V)/R.
function constant_voltage(v0, voltage, elapsed)
    capacitor_V = voltage - (voltage - v0) * exp(-elapsed / TIME_CONSTANT_S)
    return capacitor_V, (capacitor_V - voltage) / RESISTANCE_OHM
end

terminal(capacitor_V, current) = [current, capacitor_V - RESISTANCE_OHM * current]

function cycler_output(name, t)
    if name == "K1"
        start = 10.05
        if t < start
            return terminal(INITIAL_V, 0.0)
        end
        switch = start + 100
        if t < switch
            return terminal(constant_current(INITIAL_V, -5.0, t - start)...)
        end
        off = switch + TIME_CONSTANT_S * log(10)
        if t < off
            return terminal(constant_voltage(11.5, 12.0, t - switch)...)
        end
        final_V, _ = constant_voltage(11.5, 12.0, off - switch)
        return terminal(final_V, 0.0)
    elseif name == "K2"
        start = 20.05
        if t < start
            return terminal(INITIAL_V, 0.0)
        elseif t < start + 100
            return terminal(constant_current(INITIAL_V, 5.0, t - start)...)
        end
        return terminal(10.5, 0.0)
    elseif name == "K3"
        if t < 20.05
            return terminal(INITIAL_V, 0.0)
        elseif t < 120.05
            return terminal(constant_current(INITIAL_V, 3.0, t - 20.05)...)
        end
        return terminal(constant_voltage(10.7, 10.8, t - 120.05)...)
    elseif name == "K4"
        return terminal(constant_current(INITIAL_V, -2.0, t)...)
    end
    return terminal(constant_voltage(INITIAL_V, 11.5, t)...)
end

cycler_reference_outputs(name, times_s) = reduce(hcat, [cycler_output(name, t) for t in times_s])

# 출력마다 따로 최대 크기로 나눈 상대 오차의 최댓값.
function cycler_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
