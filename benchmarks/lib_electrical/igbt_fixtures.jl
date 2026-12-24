# 작업 312v: N-Channel IGBT (식 방식) 시험 회로와 PC Simscape 기록 읽기.
#
# 사례는 PC 측정 스크립트 benchmarks/matlab/lib_electrical_312s_probe.m의 igbt_cases와 같다 (docs/problems/312s-pc-probe.md).
# - 정적: 게이트를 0.1 s까지 V_GE로 올리고 컬렉터를 천천히 올린다 (끝 시각 1 s, 기록 [v_ge, v_ce, i_g, i_c]).
# - 스위칭: 300 V 전원, 부하 3 Ω (또는 300 µH + 30 Ω와 환류 다이오드), 게이트 0/15 V를 10 Ω으로 건다.
# - 게이트 전하: 게이트 전류 1 A, 300 V와 3 Ω.
# - 꼬리 전류: TF 1 µs, C_ies 2.64 nF, C_res 0.27 nF.
module ElectricalIGBTFixtures

using NuriNetwork
using NuriSystem

export IGBT_CASES, igbt_system, record_igbt, igbt_errors

const HOT_SAT = (; temperature_K=398.15, temperature_dependence=:ices_vcesat)
const HOT_EG = (; temperature_K=398.15, temperature_dependence=:vcesat_eg)

static(gate_V, collector_times_s, collector_V; keywords=(;)) =
    (; kind=:static, keywords, gate=([0.0, 0.1], [0.0, gate_V]), collector=(collector_times_s, collector_V), stop=1.0,
        steps=400)

# 이름 => (종류, IGBT 키워드, 신호, 끝 시각, 걸음 수)
const IGBT_CASES = Dict{String, NamedTuple}(
    "ig_out_7" => static(7.0, [0.0, 1.0], [0.0, 8.0]),
    "ig_out_10" => static(10.0, [0.0, 1.0], [0.0, 8.0]),
    "ig_out_15" => static(15.0, [0.0, 1.0], [0.0, 8.0]),
    "ig_transfer" => (; kind=:static, keywords=(;), gate=([0.1, 1.0], [0.0, 12.0]), collector=([0.0, 0.1], [0.0, 8.0]),
        stop=1.0, steps=600),
    "ig_leakage" => static(0.0, [0.1, 1.0], [0.0, 700.0]),
    "ig_hot_sat" => static(10.0, [0.0, 1.0], [0.0, 8.0]; keywords=HOT_SAT),
    "ig_hot_eg" => static(10.0, [0.0, 1.0], [0.0, 8.0]; keywords=HOT_EG),
    "ig_gate_charge" => (; kind=:gate_charge, keywords=(;), stop=4e-6, steps=4000),
    "ig_switch_r" => (; kind=:switch, keywords=(;), load=:resistive, gate=([2e-6, 2.2e-6, 22e-6, 22.2e-6],
        [0.0, 15, 15, 0]), bus=nothing, stop=60e-6, steps=4000),
    "ig_switch_l" => (; kind=:switch, keywords=(;), load=:inductive, gate=([2e-6, 2.2e-6, 22e-6, 22.2e-6],
        [0.0, 15, 15, 0]), bus=nothing, stop=60e-6, steps=4000),
    "ig_transit" => (; kind=:switch, keywords=(; Cies_F=2.64e-9, Cres_F=0.27e-9, transit_time_s=1e-6),
        load=:resistive, gate=([2e-6, 2.05e-6, 10e-6, 10.05e-6], [0.0, 15, 15, 0]), bus=([0.0, 1e-6], [0.0, 300]),
        stop=20e-6, steps=4000))

# 시각표 끝 뒤에는 마지막 값을 유지한다 (PiecewiseLinearVoltageSource). 첫 시각 전에는 첫 값이다.
function table_source(times_s, values)
    if first(times_s) > 0
        times_s = vcat(0.0, times_s)
        values = vcat(first(values), values)
    end
    return PiecewiseLinearVoltageSource(; times_s, voltages_V=values)
end

function igbt_system(name; keywords...)
    case = IGBT_CASES[name]
    network = PhysicalNetwork()
    system = BlockSystem()
    if case.kind === :static
        add_component!(network, "gate_source", table_source(case.gate...), "g", "ground")
        add_component!(network, "collector_source", table_source(case.collector...), "c", "ground")
    elseif case.kind === :gate_charge
        add_component!(network, "bus", table_source([0.0, 1e-6], [0.0, 300.0]), "b", "ground")
        add_component!(network, "load", Resistor(; resistance_Ohm=3.0), "b", "c")
        add_component!(network, "gate_source", PiecewiseLinearCurrentSource(; times_s=[0.0, 2e-6, 2.01e-6],
            currents_A=[0.0, 0.0, 1.0]), "g", "ground")
    else
        if case.bus === nothing
            add_component!(network, "bus", DCVoltageSource(; voltage_V=300.0), "b", "ground")
        else
            add_component!(network, "bus", table_source(case.bus...), "b", "ground")
        end
        add_component!(network, "gate_source", table_source(case.gate...), "gg", "ground")
        add_component!(network, "gate_resistor", Resistor(; resistance_Ohm=10.0), "gg", "g")
        if case.load === :resistive
            add_component!(network, "load", Resistor(; resistance_Ohm=3.0), "b", "c")
        else
            add_component!(network, "coil", Inductor(; inductance_H=300e-6, series_resistance_Ohm=0,
                parallel_conductance_S=0), "b", "mid")
            add_component!(network, "load", Resistor(; resistance_Ohm=30.0), "mid", "c")
            add_component!(network, "freewheel", PiecewiseLinearDiode(; forward_voltage_V=0.6, on_resistance_Ohm=0.05,
                off_conductance_S=1e-6), "c", "b")
        end
    end
    add_component!(network, "v_ge", VoltageSensor(), "g", "ground")
    add_component!(network, "v_ce", VoltageSensor(), "c", "ground")
    add_component!(network, "i_g", CurrentSensor(), "g", "gate")
    add_component!(network, "i_c", CurrentSensor(), "c", "collector")
    add_component!(network, "igbt", NChannelIGBT(; case.keywords..., keywords...), "gate", "collector", "ground")
    add_block!(system, "net", NetworkBlock(network))
    return system
end

function record_igbt(name)
    lines = readlines(joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_312s_$(name).csv"))
    header = split(lines[1], ',')
    data = reduce(hcat, [parse.(Float64, split(line, ',')) for line in lines[2:end]])
    return Dict(String(header[k]) => data[k, :] for k in eachindex(header))
end

const IGBT_COLUMNS = [("vge_V", 1), ("vce_V", 2), ("ig_A", 3), ("ic_A", 4)]

# 원천 신호가 꺾이는 시각. 그 기록 점에서 용량 전류는 꺾이기 앞의 기울기를 쓴다 (회로망 출력은 사건 앞 값).
function igbt_kinks_s(name)
    case = IGBT_CASES[name]
    if case.kind === :static
        return vcat(case.gate[1], case.collector[1])
    elseif case.kind === :gate_charge
        return [1e-6, 2e-6, 2.01e-6]
    end
    kinks = copy(case.gate[1])
    if case.bus !== nothing
        append!(kinks, case.bus[1])
    end
    return kinks
end

# 열마다 (최대 차이)/(기록 최대 크기, 1e-6 이상). 원천 신호가 꺾이는 시각의 기록 점은 뺀다.
function igbt_errors(name, solver; keywords...)
    record = record_igbt(name)
    times_s = record["t_s"]
    result = simulate(igbt_system(name; keywords...), solver; t_end=times_s[end], n_steps=length(times_s) - 1)
    values = result.outputs["net"]
    kinks = igbt_kinks_s(name)
    kept = [all(abs(t - kink) > 1e-12 * max(1.0, kink) for kink in kinks) for t in times_s]
    # 기록이 0인 열 (게이트 0 V)은 1e-6 단위로 나눈다.
    errors = Dict(column => maximum(abs, (values[row, :] .- record[column])[kept]) /
                            max(maximum(abs, record[column]), 1e-6) for (column, row) in IGBT_COLUMNS)
    return errors, values, record
end

end
