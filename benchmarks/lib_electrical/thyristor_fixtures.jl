# 작업 312q: Thyristor 시험 모델과 Simscape 기록 읽기.
#
# 사례는 PC 측정 스크립트 benchmarks/matlab/lib_electrical_312q_probe.m과 같다 (docs/problems/312q-pc-probe.md).
# 회로: 양극 원천 b (또는 c) → 부하 저항 → c → 전류 센서 → a (A), K는 접지. 게이트 쪽 마디 gs (전류원, R_GK) → 전류 센서 → g (G).
# 회로망 출력: [(표 방식 s), v_AK, i_A, v_GK, i_G].
module ElectricalThyristorFixtures

using NuriNetwork
using NuriSystem

export THYRISTOR_CASES, thyristor_system, record_thyristor, thyristor_compare_rows, thyristor_columns

# 기본 방식 비교에는 PC가 잰 Simscape R_on (0.41131831 Ω)을 준다. 정확히 푼 값 (0.41201 Ω, 기본)과의 차이는 단위 시험이 본다.
const SIMSCAPE_ON_OHM = 0.41131831
const EQUATIONS = (; on_resistance_Ohm=SIMSCAPE_ON_OHM)
const TABULATED = (; model=:tabulated)
const DELAYED = (; model=:tabulated, delay_time_s=5e-6, rise_time_s=10e-6)
const CYCLE_S = 1 / 60

# 양극 원천 신호: (:sine, 진폭, 주파수), (:ramp, 처음, 기울기), (:raised, 끝 값, 올리는 시간, 시작), (:constant, 값).
# 게이트: nothing, (:constant, A), (:ramp, 시작 시각, 기울기), (:step, 시각, 앞, 뒤), (:pulses, [시작들], 폭, 높이).
# 이름 => (키워드, 양극 원천, 부하 Ω (0이면 원천을 a에 바로), 게이트, R_GK Ω (0이면 없음), 1 nF 보조 용량, 끝 시각, 걸음 수)
const THYRISTOR_CASES = Dict{String, Tuple}()
for (prefix, keywords) in (("eq", EQUATIONS), ("tab", TABULATED))
    tab = prefix == "tab"
    THYRISTOR_CASES["th_$(prefix)_block"] = (keywords, (:sine, 500.0, 1.0), 0.0, nothing, 0.0, false, 1.0, 1000)
    THYRISTOR_CASES["th_$(prefix)_gate"] = (keywords, (:raised, 12.0, 1e-2, 0.0), 120.0, (:ramp, 0.1, 2e-5), 0.0, false,
        1.1, 1100)
    THYRISTOR_CASES["th_$(prefix)_turn_off"] = (keywords, (:ramp, 12.0, -14.0), 120.0, (:step, 0.1, 0.01, 0.0), 0.0,
        false, 1.0, 2000)
    THYRISTOR_CASES["th_$(prefix)_phase"] = (keywords, (:sine, 120 * sqrt(2), 60.0), 120.0,
        (:pulses, (0.25 .+ [0, 0.5, 1, 1.5]) .* CYCLE_S, 1e-3, 0.01), 1000.0, false, 2 * CYCLE_S, 4000)
    THYRISTOR_CASES["th_$(prefix)_on_curve"] = (keywords, (:ramp, 0.0, 600.0), 100.0, (:constant, 0.01), 0.0, tab,
        1.0, 1000)
end
THYRISTOR_CASES["th_eq_turn_on"] = (EQUATIONS, (:raised, 12.0, 20e-6, 0.0), 120.0, (:step, 30e-6, 0.0, 0.01), 0.0, false,
    50e-6, 5000)
for slope in (50, 100)
    THYRISTOR_CASES["th_eq_dvdt$(slope)"] = (EQUATIONS, (:raised, 400.0, 400 / (slope * 1e6), 1e-6), 400.0, nothing, 1000.0,
        false, 20e-6, 2000)
end
THYRISTOR_CASES["th_tab_dvdt100"] = (TABULATED, (:raised, 400.0, 4e-6, 1e-6), 400.0, nothing, 1000.0, false, 20e-6, 2000)
for (tag, milliampere) in (("05", 0.5), ("10", 1.0), ("100", 10.0))
    THYRISTOR_CASES["th_tab_delay$(tag)"] = (DELAYED, (:constant, 12.0), 120.0, (:step, 2e-6, 0.0, milliampere * 1e-3),
        0.0, false, 60e-6, 3000)
end
THYRISTOR_CASES["th_tab_short_pulse"] = (DELAYED, (:constant, 12.0), 120.0, (:pulses, [2e-6], 9e-6, 1e-3), 1000.0, false,
    60e-6, 3000)

# 양극 원천 신호 블록 이름.
function anode_signal!(system, spec)
    kind = spec[1]
    if kind === :sine
        add_block!(system, "anode", SineWave(; amplitude=spec[2], frequency_Hz=spec[3]))
    elseif kind === :ramp
        add_block!(system, "anode", Ramp(; slope=spec[3], start_time_s=0.0, initial_output=spec[2]))
    elseif kind === :constant
        add_block!(system, "anode", Constant(spec[2]))
    else
        _, final_V, rise_s, start_s = spec
        add_block!(system, "rise", Ramp(; slope=final_V / rise_s, start_time_s=start_s, initial_output=0.0))
        add_block!(system, "anode", Saturation(; upper=final_V, lower=0.0))
        connect!(system, ("rise", 1), ("anode", 1))
    end
    return "anode"
end

# 게이트 전류 신호 블록 이름.
function gate_signal!(system, spec)
    kind = spec[1]
    if kind === :constant
        add_block!(system, "gate", Constant(spec[2]))
    elseif kind === :ramp
        add_block!(system, "gate", Ramp(; slope=spec[3], start_time_s=spec[2], initial_output=0.0))
    elseif kind === :step
        add_block!(system, "gate", Step(spec[2], spec[3], spec[4]; zero_crossing=true))
    else
        _, starts_s, width_s, height_A = spec
        parts = String[]
        for (k, start_s) in enumerate(starts_s)
            add_block!(system, "gate_on_$k", Step(start_s, 0.0, height_A; zero_crossing=true))
            add_block!(system, "gate_off_$k", Step(start_s + width_s, 0.0, -height_A; zero_crossing=true))
            push!(parts, "gate_on_$k", "gate_off_$k")
        end
        add_block!(system, "gate", Sum(ones(Int, length(parts))))
        for (k, part) in enumerate(parts)
            connect!(system, (part, 1), ("gate", k))
        end
    end
    return "gate"
end

function thyristor_system(name; keywords...)
    block_keywords, anode, load_Ohm, gate, shunt_Ohm, helper, _, _ = THYRISTOR_CASES[name]
    network = PhysicalNetwork()
    system = BlockSystem()
    add_component!(network, "device", Thyristor(; block_keywords..., keywords...), "a", "ground", "g")
    add_component!(network, "v_ak", VoltageSensor(), "a", "ground")
    add_component!(network, "i_a", CurrentSensor(), "c", "a")
    add_component!(network, "v_gk", VoltageSensor(), "g", "ground")
    add_component!(network, "i_g", CurrentSensor(), "gs", "g")
    if load_Ohm > 0
        add_component!(network, "supply", ControlledVoltageSource(), "b", "ground")
        add_component!(network, "load", Resistor(; resistance_Ohm=load_Ohm), "b", "c")
    else
        add_component!(network, "supply", ControlledVoltageSource(), "c", "ground")
    end
    if gate !== nothing
        add_component!(network, "gate_source", ControlledCurrentSource(), "gs", "ground")
    end
    if shunt_Ohm > 0
        add_component!(network, "shunt", Resistor(; resistance_Ohm=shunt_Ohm), "gs", "ground")
    end
    if helper
        add_component!(network, "helper", Capacitor(; capacitance_F=1e-9), "a", "ground")
    end
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, (anode_signal!(system, anode), 1), ("net", 1))
    if gate !== nothing
        connect!(system, (gate_signal!(system, gate), 1), ("net", 2))
    end
    return system
end

function record_thyristor(name)
    lines = readlines(joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_312q_$(name).csv"))
    header = split(lines[1], ',')
    data = reduce(hcat, [parse.(Float64, split(line, ',')) for line in lines[2:end]])
    return Dict(String(header[k]) => data[k, :] for k in eachindex(header))
end

# 소자가 스스로 바뀌는 시각이 기록 점과 겹치는 사례 (Nuri 출력은 사건 앞 값): th_tab_turn_off는 t = 0 (Simscape는 처음
# 기록이 꺼짐, 게이트로 바로 켜짐)과 유지 전류 I_H를 지나는 0.845 s.
# th_eq_on_curve의 t = 0은 내부 마디 시작값 차이 (v_GK 2.5e-5 V, 이후 점은 3e-8 안)라 뺀다.
const SELF_EVENTS = Dict("th_tab_turn_off" => [0.0, 0.845], "th_eq_turn_off" => [0.0], "th_eq_on_curve" => [0.0])

# 계단 시각과 위 사건 시각의 기록 점은 뺀다 (Nuri 출력은 사건 앞 값, Simscape 기록은 사건 뒤 값).
function thyristor_compare_rows(name, record)
    _, _, _, gate, _, _, _, _ = THYRISTOR_CASES[name]
    events = copy(get(SELF_EVENTS, name, Float64[]))
    if gate !== nothing && gate[1] === :step
        push!(events, gate[2])
    elseif gate !== nothing && gate[1] === :pulses
        append!(events, gate[2])
        append!(events, gate[2] .+ gate[3])
    end
    return findall(t -> all(event -> abs(t - event) > 1e-12, events), record["t_s"])
end

# 비교하는 열 (기록 열 이름, 회로망 출력 행에서 소자 출력 수를 뺀 번호).
# th_tab_on_curve의 게이트 전압은 빼다: Simscape 기록이 1.2e17 V로 물리 값이 아니다 (게이트 전류원 + 표 방식).
# 표 방식 s (on_fraction)는 상승 시간이 있는 사례만 본다 (상승 시간 0이면 Simscape 기록은 늘 0).
function thyristor_columns(name)
    columns = [("v_AK_V", 1), ("i_A_A", 2), ("i_G_A", 4)]
    if name != "th_tab_on_curve"
        push!(columns, ("v_GK_V", 3))
    end
    if THYRISTOR_CASES[name][1] === DELAYED
        push!(columns, ("on_fraction", 0))
    end
    return columns
end

end
