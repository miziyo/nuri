# 작업 320c: Battery HIL 인터페이스의 시험 모델 H1~H3과 닫힌 꼴 기준해를 만든다.
#
# 전지 대신 직렬 저항 0.1 Ω인 커패시터를 쓴다 (단자 v = v_C + R i_C, i_C는 + 로 들어감).
# - H1: Active Interface (SOC 포트, 열 포트), 커패시터 1000 F·11 V. I_csc,discharge 4 A,
#       V_csc,charge 10 V → 11.5 V (50.05 s) → 10 V (150.05 s). SOC_in 0.7, H는 300 K 원천.
#       출력 [V_bat, I_csc, IsCharging, SOC_out, T]. 0~250 s.
# - H2: Passive Interface, I_csc = 3 sin(2π t/100) A. 출력 [V_bat, I_csc]. 0~200 s.
# - H3: Passive Balancing Interface 2회로, 직렬 셀 둘 (100 F, 4.0 V와 4.1 V), 블리드 1 A, 0.5 A. 출력 [v₁, v₂].
#       0~100 s.
# 기록 점은 0.25 s 간격이고 바뀜 시각과 겹치지 않는다.
module ElectricalBatteryHILFixtures

using NuriNetwork
using NuriSystem

export HIL_CASE_NAMES, HIL_CASES, hil_case_system, hil_reference_outputs, hil_relative_error

const HIL_CASE_NAMES = ("H1", "H2", "H3")
const HIL_CASES = Dict(
    "H1" => (stop_s=250.0, steps=1000),
    "H2" => (stop_s=200.0, steps=800),
    "H3" => (stop_s=100.0, steps=400))

const RESISTANCE_OHM = 0.1
const CSC_OHM = 1e-6

function hil_case_system(name)
    network = PhysicalNetwork()
    system = BlockSystem()
    if name == "H3"
        add_component!(network, "cell_1", Capacitor(; capacitance_F=100, series_resistance_Ohm=RESISTANCE_OHM,
            initial_voltage_V=4.0), "c1", "ground")
        add_component!(network, "cell_2", Capacitor(; capacitance_F=100, series_resistance_Ohm=RESISTANCE_OHM,
            initial_voltage_V=4.1), "c2", "c1")
        add_component!(network, "balancing", BatteryPassiveBalancingInterface(; circuit_count=2), "c1", "c2", "ground",
            "c1")
        add_block!(system, "bleed_1", Constant(1.0))
        add_block!(system, "bleed_2", Constant(0.5))
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("bleed_1", 1), ("net", 1))
        connect!(system, ("bleed_2", 1), ("net", 2))
        return system
    end
    add_component!(network, "battery", Capacitor(; capacitance_F=1000, series_resistance_Ohm=RESISTANCE_OHM,
        initial_voltage_V=11.0), "p", "ground")
    if name == "H1"
        add_component!(network, "interface", BatteryActiveInterface(; csc_resistance_Ohm=CSC_OHM, soc_port=true,
            thermal_port=true), "p", "ground", "h")
        add_component!(network, "ambient", TemperatureSource(; temperature_K=300), "h")
        add_block!(system, "charge_voltage_1", Step(50.05, 10.0, 11.5; zero_crossing=true))
        add_block!(system, "charge_voltage_2", Step(150.05, 0.0, -1.5; zero_crossing=true))
        add_block!(system, "charge_voltage", Sum([1, 1]))
        connect!(system, ("charge_voltage_1", 1), ("charge_voltage", 1))
        connect!(system, ("charge_voltage_2", 1), ("charge_voltage", 2))
        add_block!(system, "discharge_current", Constant(4.0))
        add_block!(system, "soc", Constant(0.7))
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("charge_voltage", 1), ("net", 1))
        connect!(system, ("discharge_current", 1), ("net", 2))
        connect!(system, ("soc", 1), ("net", 3))
        return system
    end
    add_component!(network, "interface", BatteryPassiveInterface(), "p", "ground")
    add_block!(system, "discharge_current", SineWave(; amplitude=3, frequency_Hz=0.01))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("discharge_current", 1), ("net", 1))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 닫힌 꼴 기준해.

function h1_output(t)
    discharge_A = 4.0
    capacitance = 1000.0
    if t < 50.05
        capacitor_V = 11.0 - discharge_A * t / capacitance
        return [capacitor_V - RESISTANCE_OHM * discharge_A, discharge_A, 0.0, 0.7, 300.0]
    end
    # 충전: i = (v_C − V_csc)/(R + R_csc), v_C → V_csc (시정수 (R + R_csc) C).
    start_V = 11.0 - discharge_A * 50.05 / capacitance
    loop_Ohm = RESISTANCE_OHM + CSC_OHM
    elapsed = min(t, 150.05) - 50.05
    capacitor_V = 11.5 - (11.5 - start_V) * exp(-elapsed / (loop_Ohm * capacitance))
    if t < 150.05
        current_A = (capacitor_V - 11.5) / loop_Ohm
        return [capacitor_V - RESISTANCE_OHM * current_A, current_A, 1.0, 0.7, 300.0]
    end
    capacitor_V -= discharge_A * (t - 150.05) / capacitance
    return [capacitor_V - RESISTANCE_OHM * discharge_A, discharge_A, 0.0, 0.7, 300.0]
end

function h2_output(t)
    current_A = 3 * sin(2pi * 0.01 * t)
    # ∫ i dt = 3 (1 − cos(2π f t))/(2π f).
    capacitor_V = 11.0 - 3 * (1 - cos(2pi * 0.01 * t)) / (2pi * 0.01) / 1000
    return [capacitor_V - RESISTANCE_OHM * current_A, current_A]
end

h3_output(t) = [4.0 - 1.0 * t / 100 - RESISTANCE_OHM * 1.0, 4.1 - 0.5 * t / 100 - RESISTANCE_OHM * 0.5]

function hil_reference_outputs(name, times_s)
    if name == "H1"
        return reduce(hcat, [h1_output(t) for t in times_s])
    elseif name == "H2"
        return reduce(hcat, [h2_output(t) for t in times_s])
    end
    return reduce(hcat, [h3_output(t) for t in times_s])
end

# 출력마다 따로 최대 크기로 나눈 상대 오차의 최댓값.
function hil_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
