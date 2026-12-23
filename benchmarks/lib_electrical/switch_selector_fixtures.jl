# 작업 311l: Semiconductor Switch Selector (Switch)의 시험 모델과 기준해를 만든다.
#
# 회로: 12 V 직류 원천 → 10 Ω → 소자 (+ → −) → 접지. 게이트는 0.525 ms에 0 → 10 V 계단 (사건). 1 ms, 기록 20 구간.
# 기록: 원천 전류.
# - S1~S5: 이상 소자 블록 (Ideal Semiconductor Switch, MOSFET·IGBT (Ideal, Switching), Thyristor (Piecewise Linear),
#   GTO) 기본값. 기준해는 닫힌 식: 꺼짐 i = 12 G_off/(1 + 10 G_off), 켜짐 i = (12 − V_f)/(10 + R_on).
# - S6: N-Channel MOSFET (원천 12 sin(2π 500 t) V, 게이트 10 sin(2π 1 kHz t) V + 10 Ω, 304d Q5와 같은 연결).
#   BDF만 쓴다 (강성). 기준해는 같은 회로를 NChannelMOSFET로 직접
#   만든 결과다 (선택 블록이 같은 부품을 돌려주는지 확인).
module ElectricalSwitchSelectorFixtures

using NuriNetwork
using NuriSystem

export SWITCH_SELECTOR_CASE_NAMES, SWITCH_SELECTOR_CASES, switch_selector_case_system,
    switch_selector_reference_outputs, switch_selector_relative_error

const SWITCH_SELECTOR_CASE_NAMES = ("S1", "S2", "S3", "S4", "S5", "S6")
const SWITCH_SELECTOR_CASES = Dict(name => (stop_s=1e-3, steps=20) for name in SWITCH_SELECTOR_CASE_NAMES)
const SELECTIONS = Dict("S1" => (:igbt, :ideal_semiconductor_switch), "S2" => (:mosfet, :mosfet_ideal_switching),
    "S3" => (:igbt, :igbt_ideal_switching), "S4" => (:thyristor, :thyristor_piecewise_linear), "S5" => (:gto, :gto),
    "S6" => (:mosfet, :n_channel_mosfet))
const STEP_S = 0.525e-3
const SUPPLY_V = 12.0
const LOAD_OHM = 10.0

"""
    switch_selector_case_system(name; direct=false)

시험 모델의 BlockSystem이다. direct = true이면 (S6) 선택 블록 대신 NChannelMOSFET를 직접 쓴다.
"""
function switch_selector_case_system(name; direct=false)
    network = PhysicalNetwork()
    system = BlockSystem()
    if name == "S6"
        # 직류로 t = 0에 걸면 ns 단자 용량 과도가 BDF 첫 걸음을 막는다 (304d Q5처럼 0에서 시작하는 사인).
        add_component!(network, "supply", WaveformVoltageSource(SineWaveform(; amplitude=SUPPLY_V, frequency_Hz=500)),
            "s", "ground")
    else
        add_component!(network, "supply", DCVoltageSource(; voltage_V=SUPPLY_V), "s", "ground")
    end
    add_component!(network, "current", CurrentSensor(), "s", "m")
    add_component!(network, "load", Resistor(; resistance_Ohm=LOAD_OHM), "m", "d")
    device_type, block = SELECTIONS[name]
    if name == "S6"
        device = direct ? NChannelMOSFET() : SemiconductorSwitchSelector(; switching_device=device_type,
            library_block=block)
        add_component!(network, "gate", WaveformVoltageSource(SineWaveform(; amplitude=10, frequency_Hz=1e3)), "e",
            "ground")
        add_component!(network, "gate_resistor", Resistor(; resistance_Ohm=10), "e", "g")
        add_component!(network, "device", device, "g", "d", "ground")
        add_block!(system, "net", NetworkBlock(network))
        return system
    end
    add_component!(network, "device", SemiconductorSwitchSelector(; switching_device=device_type, library_block=block),
        "d", "ground")
    add_block!(system, "gate", Step(STEP_S, 0.0, 10.0; zero_crossing=true))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("gate", 1), ("net", 1))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해

# 각 블록 기본값 (R_on, G_off, V_f).
const DEFAULTS = Dict("S1" => (1e-3, 1e-6, 0.0), "S2" => (1e-3, 1e-6, 0.0), "S3" => (1e-3, 1e-6, 0.8),
    "S4" => (1e-3, 1e-6, 0.8), "S5" => (1e-3, 1e-6, 0.8))

function switch_selector_reference_outputs(name, times_s; simulate_direct=nothing)
    if name == "S6"
        return simulate_direct(switch_selector_case_system(name; direct=true))
    end
    on_Ohm, off_S, forward_V = DEFAULTS[name]
    values = map(times_s) do t
        if t < STEP_S
            return SUPPLY_V * off_S / (1 + LOAD_OHM * off_S)
        end
        return (SUPPLY_V - forward_V) / (LOAD_OHM + on_Ohm)
    end
    return reshape(values, 1, :)
end

# 출력마다 따로 최대 크기로 나눈 상대 오차의 최댓값.
function switch_selector_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
