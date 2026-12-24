# 작업 312y: SPICE NIGBT 시험 회로와 PC Simscape 기록 읽기.
#
# 사례는 PC 측정 스크립트 benchmarks/matlab/lib_electrical_312s_probe.m의 hefner_cases와 같다 (docs/problems/312s-pc-probe.md 4절).
# - 출력 특성: 게이트 상수 전압 (10 Ω), 컬렉터 1 Ω, 전원 0 → 60 V (sn_high는 600 V)를 0 → 1 s에 올린다.
# - 스위칭: 300 V, 게이트 100 Ω, 게이트 0/15 V (1~11 µs 켜짐). 저항 부하 30 Ω, 또는 300 µH + 30 Ω과 환류 다이오드.
# 기록 열 [v_GE, v_CE, i_C].
module ElectricalNIGBTFixtures

using NuriNetwork
using NuriSystem

export NIGBT_CASES, nigbt_system, record_nigbt, nigbt_errors

static_case(gate_V, bus_V) = (; kind=:static, keywords=(;), gate_V, bus_V)
switch_case(load; keywords=(;)) = (; kind=:switch, keywords, load)

const NIGBT_CASES = Dict{String, NamedTuple}(
    "sn_out_6" => static_case(6.0, 60.0),
    "sn_out_8" => static_case(8.0, 60.0),
    "sn_out_10" => static_case(10.0, 60.0),
    "sn_out_15" => static_case(15.0, 60.0),
    "sn_high" => static_case(8.0, 600.0),
    "sn_switch_r" => switch_case(:resistive),
    "sn_switch_tau" => switch_case(:resistive; keywords=(; TAU=2e-6)),
    "sn_switch_l" => switch_case(:inductive))

const NIGBT_GATE_TIMES_S = [1e-6, 1.1e-6, 11e-6, 11.1e-6]

function nigbt_system(name; keywords...)
    case = NIGBT_CASES[name]
    network = PhysicalNetwork()
    system = BlockSystem()
    if case.kind === :static
        add_component!(network, "gate_source", DCVoltageSource(; voltage_V=case.gate_V), "gg", "ground")
        add_component!(network, "gate_resistor", Resistor(; resistance_Ohm=10.0), "gg", "g")
        add_component!(network, "bus", PiecewiseLinearVoltageSource(; times_s=[0.0, 1.0], voltages_V=[0.0, case.bus_V]),
            "b", "ground")
        add_component!(network, "collector_resistor", Resistor(; resistance_Ohm=1.0), "b", "c")
    else
        add_component!(network, "gate_source", PiecewiseLinearVoltageSource(; times_s=vcat(0.0, NIGBT_GATE_TIMES_S),
            voltages_V=[0.0, 0.0, 15.0, 15.0, 0.0]), "gg", "ground")
        add_component!(network, "gate_resistor", Resistor(; resistance_Ohm=100.0), "gg", "g")
        add_component!(network, "bus", DCVoltageSource(; voltage_V=300.0), "b", "ground")
        if case.load === :resistive
            add_component!(network, "load", Resistor(; resistance_Ohm=30.0), "b", "c")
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
    add_component!(network, "i_c", CurrentSensor(), "c", "collector")
    # 스위칭 사례는 Simscape 시작 전하 (기록 t = 0의 Q)에서 시작한다 (Simscape는 시작 때 Q를 따로 맞춘다).
    start = case.kind === :switch ? (; initial_charge_C=record_nigbt(name)["q_base_C"][1]) : (;)
    add_component!(network, "nigbt", SpiceNIGBT(; case.keywords..., start..., keywords...), "g", "collector", "ground")
    add_block!(system, "net", NetworkBlock(network))
    return system
end

function record_nigbt(name)
    lines = readlines(joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_312s_$(name).csv"))
    header = split(lines[1], ',')
    data = reduce(hcat, [parse.(Float64, split(line, ',')) for line in lines[2:end]])
    return Dict(String(header[k]) => data[k, :] for k in eachindex(header))
end

const NIGBT_COLUMNS = [("vge_V", 1), ("vce_V", 2), ("ic_A", 3)]

# 원천이 꺾이는 시각과 t = 0 (Simscape 기록의 t = 0 점은 시작 풀이 값).
function nigbt_kinks_s(name)
    if NIGBT_CASES[name].kind === :static
        return [0.0, 1.0]
    end
    return vcat(0.0, NIGBT_GATE_TIMES_S)
end

# 열마다 (최대 차이)/(기록 최대 크기, 1e-6 이상).
function nigbt_errors(name, solver; keywords...)
    record = record_nigbt(name)
    times_s = record["t_s"]
    result = simulate(nigbt_system(name; keywords...), solver; t_end=times_s[end], n_steps=length(times_s) - 1)
    values = result.outputs["net"]
    kinks = nigbt_kinks_s(name)
    kept = [all(abs(t - kink) > 1e-12 * max(1.0, kink) for kink in kinks) for t in times_s]
    errors = Dict(column => maximum(abs, (values[row, :] .- record[column])[kept]) /
                            max(maximum(abs, record[column][kept]), 1e-6) for (column, row) in NIGBT_COLUMNS)
    return errors, values, record
end

end
