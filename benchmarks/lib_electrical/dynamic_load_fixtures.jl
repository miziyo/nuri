# 작업 312r: Dynamic Load (직류, 단상), Dynamic Load (Three-Phase) 시험 모델과 Simscape 기록 읽기.
#
# 사례는 PC 측정 스크립트 benchmarks/matlab/lib_electrical_312r_probe.m의 load_cases와 같다 (docs/problems/312r-pc-probe.md 4절).
# 직류: 원천 v를 부하 (+, −)에 바로 건다. 교류: 300 V (실효값) 60 Hz, start 뒤에 extra·sin(ωt + φ + shift)를 더한다.
# 3상: 상간 200 V (실효값) 60 Hz, 상마다 같은 변화 (unbalance는 a상만).
module ElectricalDynamicLoadFixtures

using NuriNetwork
using NuriSystem

export LOAD_CASES, load_system, record_load, load_columns, load_compare_rows

const AC_PEAK_V = 300 * sqrt(2)
const THREE_PHASE_PEAK_V = 200 * sqrt(2 / 3)
const ROTATE = (2 * sin(pi / 12), pi / 2 + pi / 12)

# 이름 => (종류, 부품 키워드, 신호 설명, 끝 시각, 걸음 수)
const LOAD_CASES = Dict{String, Tuple}(
    "dl_dc_voltage" => (:dc, (;), (; voltage=(-50.0, 200.0), power=(1000.0, 0.0)), 1.0, 1000),
    "dl_dc_width" => (:dc, (; transition_width_V=5.0), (; voltage=(-50.0, 200.0), power=(1000.0, 0.0)), 1.0, 1000),
    "dl_dc_power" => (:dc, (;), (; voltage=(50.0, 0.0), power=(-500.0, 1000.0)), 1.0, 1000),
    "dl_ac_step" => (:ac, (;), (; extra=(0.0, 0.0), steps=true), 0.2, 2000),
    "dl_ac_sag" => (:ac, (;), (; extra=(-0.2, 0.0), steps=false), 0.2, 2000),
    "dl_ac_low" => (:ac, (;), (; extra=(-160 / 300, 0.0), steps=false), 0.2, 2000),
    "dl_ac_phase" => (:ac, (;), (; extra=ROTATE, steps=false), 0.2, 2000),
    "dl_ac_initial" => (:ac, (; initial_voltage_V=100.0, initial_angle_deg=40.0), (; extra=(0.0, 0.0), steps=false),
        0.2, 2000),
    "dl_3ph_step" => (:three, (;), (; extra=(0.0, 0.0), applies=(1, 1, 1), steps=true), 0.12, 2400),
    "dl_3ph_sag" => (:three, (;), (; extra=(-0.3, 0.0), applies=(1, 1, 1), steps=false), 0.12, 2400),
    "dl_3ph_low" => (:three, (;), (; extra=(-0.7, 0.0), applies=(1, 1, 1), steps=false), 0.12, 2400),
    "dl_3ph_phase" => (:three, (;), (; extra=ROTATE, applies=(1, 1, 1), steps=false), 0.12, 2400),
    "dl_3ph_initial" => (:three, (; initial_voltage_V=60.0, initial_angle_deg=40.0),
        (; extra=(0.0, 0.0), applies=(1, 1, 1), steps=false), 0.12, 2400),
    "dl_3ph_unbalance" => (:three, (;), (; extra=(-0.5, 0.0), applies=(1, 0, 0), steps=false), 0.12, 2400))

# peak·sin(ωt + φ) + start_s부터 extra·sin(ωt + φ + shift) (60 Hz). 블록 이름 접두어 tag.
function changing_sine!(system, tag, peak, phase_rad, start_s, extra, shift_rad)
    add_block!(system, "main$(tag)", SineWave(; amplitude=peak, frequency_Hz=60, phase_rad=phase_rad))
    add_block!(system, "extra$(tag)", SineWave(; amplitude=1.0, frequency_Hz=60, phase_rad=phase_rad + shift_rad))
    add_block!(system, "gate$(tag)", Step(start_s, 0.0, extra; zero_crossing=true))
    add_block!(system, "product$(tag)", Product(2))
    add_block!(system, "sum$(tag)", Sum([1, 1]))
    connect!(system, ("extra$(tag)", 1), ("product$(tag)", 1))
    connect!(system, ("gate$(tag)", 1), ("product$(tag)", 2))
    connect!(system, ("main$(tag)", 1), ("sum$(tag)", 1))
    connect!(system, ("product$(tag)", 1), ("sum$(tag)", 2))
    return "sum$(tag)"
end

function power_signals!(system, steps, start_s, delay_s)
    if steps
        add_block!(system, "active", Step(start_s, 1000.0, 2000.0; zero_crossing=true))
        add_block!(system, "reactive", Step(start_s + delay_s, 0.0, 800.0; zero_crossing=true))
    else
        add_block!(system, "active", Constant(1000.0))
        add_block!(system, "reactive", Constant(500.0))
    end
    return nothing
end

function load_system(name; keywords...)
    kind, load_keywords, signals, _, _ = LOAD_CASES[name]
    network = PhysicalNetwork()
    system = BlockSystem()
    if kind === :three
        for (k, phase) in enumerate(("a", "b", "c"))
            add_component!(network, "supply_$(phase)", ControlledVoltageSource(), "s$(phase)", "ground")
            add_component!(network, "i_$(phase)", CurrentSensor(), "s$(phase)", phase)
            add_component!(network, "v_$(phase)", VoltageSensor(), phase, "ground")
        end
        add_component!(network, "load", DynamicLoadThreePhase(; load_keywords..., keywords...), "a", "b", "c")
        add_block!(system, "net", NetworkBlock(network))
        for (k, phase) in enumerate(("a", "b", "c"))
            extra = signals.extra[1] * THREE_PHASE_PEAK_V * signals.applies[k]
            source = changing_sine!(system, phase, THREE_PHASE_PEAK_V, -2pi / 3 * (k - 1), 0.05, extra, signals.extra[2])
            connect!(system, (source, 1), ("net", k))
        end
        power_signals!(system, signals.steps, 0.04, 0.04)
        connect!(system, ("active", 1), ("net", 4))
        connect!(system, ("reactive", 1), ("net", 5))
        return system
    end
    add_component!(network, "supply", ControlledVoltageSource(), "s", "ground")
    add_component!(network, "i_load", CurrentSensor(), "s", "p")
    add_component!(network, "v_load", VoltageSensor(), "p", "ground")
    if kind === :dc
        add_component!(network, "load", DynamicLoad(; load_type=:dc, load_keywords..., keywords...), "p", "ground")
        add_block!(system, "net", NetworkBlock(network))
        add_block!(system, "voltage", Ramp(; slope=signals.voltage[2], start_time_s=0.0, initial_output=signals.voltage[1]))
        add_block!(system, "power", Ramp(; slope=signals.power[2], start_time_s=0.0, initial_output=signals.power[1]))
        connect!(system, ("voltage", 1), ("net", 1))
        connect!(system, ("power", 1), ("net", 2))
        return system
    end
    add_component!(network, "load", DynamicLoad(; load_type=:ac, load_keywords..., keywords...), "p", "ground")
    add_block!(system, "net", NetworkBlock(network))
    source = changing_sine!(system, "", AC_PEAK_V, 0.0, 0.1, signals.extra[1] * AC_PEAK_V, signals.extra[2])
    connect!(system, (source, 1), ("net", 1))
    power_signals!(system, signals.steps, 0.1, 0.05)
    connect!(system, ("active", 1), ("net", 2))
    connect!(system, ("reactive", 1), ("net", 3))
    return system
end

function record_load(name)
    lines = readlines(joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_312r_$(name).csv"))
    header = split(lines[1], ',')
    data = reduce(hcat, [parse.(Float64, split(line, ',')) for line in lines[2:end]])
    return Dict(String(header[k]) => data[k, :] for k in eachindex(header))
end

# (기록 열, 회로망 출력 행). 출력 순서는 센서 추가 순서다.
function load_columns(name)
    if LOAD_CASES[name][1] === :three
        return [("ia_A", 1), ("va_V", 2), ("ib_A", 3), ("vb_V", 4), ("ic_A", 5), ("vc_V", 6)]
    end
    return [("i_A", 1), ("v_V", 2)]
end

# 원천 전압과 P, Q가 뛰는 순간은 기록 점과 겹치므로 뺀다 (Nuri 출력은 사건 앞 값, Simscape 기록은 사건 뒤 값).
function load_compare_rows(name, record)
    kind, _, signals, _, _ = LOAD_CASES[name]
    times_s = record["t_s"]
    if kind === :dc
        return collect(eachindex(times_s))
    end
    events_s = kind === :three ? [0.05] : [0.1]
    if signals.steps
        append!(events_s, kind === :three ? [0.04, 0.08] : [0.1, 0.15])
    end
    return [k for k in eachindex(times_s) if minimum(abs.(times_s[k] .- events_s)) > 1e-9]
end

end
