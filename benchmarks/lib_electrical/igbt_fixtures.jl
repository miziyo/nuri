# 작업 312v, 312w: N-Channel IGBT (식 방식, 표 방식) 시험 회로와 PC Simscape 기록 읽기.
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
# V_GE가 움직이는 용량 사례는 R_G를 1 Ω으로 둔다 (Simscape 사례는 기본 1 mΩ). 1 mΩ이면 게이트 전류를 R_G 양단
# 전압 (µV)으로 재게 되어 풀이기 허용 오차 (rtol 1e-8 × 12 V)가 게이트 전류를 수 % 흔든다. 1 Ω의 RC 지연
# (약 3e-8 s)은 전류를 3e-4만큼 바꾼다. V_GE = 0 사례는 허용 오차가 atol이라 기본 1 mΩ 그대로다.
const CAP_GATE = (; gate_resistance_Ohm=1.0)
const CAP_AXIS = (; cap_collector_V=[0, 1, 2, 5, 10, 20, 40])
# 표 방식 사례의 표 (PC 측정 스크립트가 만든 값, 블록 기본 표 아님). 기본 키워드 표와 같다.
const TABLE = (; parameterization=:table)
const TABLE_HOT = (; parameterization=:table, table_temperatures_K=[298.15, 398.15], temperature_K=348.15,
    table_current_A=cat([0 0 0 0 0; 0 5 12 18 20; 0 40 110 160 180; 0 60 190 330 400],
        [0 0 0 0 0; 0 9 16 22 25; 0 30 80 120 140; 0 45 140 250 300]; dims=3))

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
        stop=20e-6, steps=4000),
    "ig_cap_vge0" => (; kind=:sines, keywords=(; capacitance_spec=:input_table, CAP_AXIS...,
        Cies_table_F=1e-9 .* [60, 40, 32, 28, 27, 26, 25], Cres_table_F=1e-9 .* [40, 12, 7, 4, 3, 2, 1.5],
        Coes_table_F=1e-9 .* [48, 22, 14, 9, 6.5, 4.5, 3.5]), gate=nothing, collector=(40.0, 250.0), stop=1e-3,
        steps=1000),
    "ig_cap_two" => (; kind=:sines, keywords=(; CAP_GATE..., capacitance_spec=:terminal_table, CAP_AXIS..., cap_gate_V=[-5, 0, 10],
        Cge_table_F=1e-9 .* [25 31 27 25 24 24 23; 22 28 24 22 21 21 20; 35 41 37 35 34 34 33],
        Cgc_table_F=1e-9 .* [40 12 7 4 3 2 1.5; 50 22 17 14 13 12 11.5; 70 42 37 34 33 32 31.5],
        Cce_table_F=1e-9 .* [8, 10, 7, 5, 3.5, 2.5, 2]), gate=(4.0, 250.0), collector=([0.0, 1e-3], [0.0, 7.0]),
        stop=1e-3, steps=1000),
    "ig_cap_oxide" => (; kind=:sines, keywords=(; CAP_GATE..., capacitance_spec=:terminal, gate_collector_charge=:nonlinear,
        Cce_F=1.5e-9), gate=(12.0, 1000.0), collector=nothing, stop=1e-3, steps=1000),
    "ig_table" => (; static(7.0, [0.1, 0.3, 1.0], [0.0, -3.0, 12.0]; keywords=TABLE)..., inside_V=8.0),
    "ig_table_beyond" => (; static(20.0, [0.1, 1.0], [0.0, 30.0]; keywords=TABLE)..., steps=900, inside_V=8.0),
    "ig_table_tail" => (; kind=:switch, keywords=(; TABLE..., Cies_F=2.64e-9, Cres_F=0.27e-9, table_transit_time_s=2e-6),
        load=:resistive, gate=([2e-6, 2.05e-6, 10e-6, 10.05e-6], [0.0, 15, 15, 0]), bus=([0.0, 1e-6], [0.0, 300]),
        stop=20e-6, steps=4000),
    "ig_table_hot" => static(12.0, [0.1, 1.0], [0.0, 12.0]; keywords=TABLE_HOT))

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
    elseif case.kind === :sines
        # 사인 원천 (진폭, Hz), 또는 시각표, 없으면 0 V.
        for (name, node, signal) in (("gate_source", "g", case.gate), ("collector_source", "c", case.collector))
            if signal === nothing
                add_component!(network, name, DCVoltageSource(; voltage_V=0.0), node, "ground")
            elseif signal[1] isa AbstractVector
                add_component!(network, name, table_source(signal...), node, "ground")
            else
                add_component!(network, name, ACVoltageSource(; amplitude_V=signal[1], frequency_Hz=signal[2]), node,
                    "ground")
            end
        end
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
    elseif case.kind === :sines
        # t = 0: Simscape 기록은 모두 0이다 (사인 원천의 시작 기울기가 기록되지 않음).
        return case.collector isa Tuple{Vector, Vector} ? vcat(0.0, case.collector[1]) : [0.0]
    elseif case.kind === :sines
        # 사인 원천 (진폭, Hz), 또는 시각표, 없으면 0 V.
        for (name, node, signal) in (("gate_source", "g", case.gate), ("collector_source", "c", case.collector))
            if signal === nothing
                add_component!(network, name, DCVoltageSource(; voltage_V=0.0), node, "ground")
            elseif signal[1] isa AbstractVector
                add_component!(network, name, table_source(signal...), node, "ground")
            else
                add_component!(network, name, ACVoltageSource(; amplitude_V=signal[1], frequency_Hz=signal[2]), node,
                    "ground")
            end
        end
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
    # 2차원 표 사례는 표 안 (V_CE ≤ 표 끝)만 본다. 표 밖 Simscape 규칙은 찾지 못했다 (보고서 312w).
    if haskey(IGBT_CASES[name], :inside_V)
        kept .&= record["vce_V"] .<= IGBT_CASES[name].inside_V
    end
    # 기록이 0인 열 (게이트 0 V)은 1e-6 단위로 나눈다.
    errors = Dict(column => maximum(abs, (values[row, :] .- record[column])[kept]) /
                            max(maximum(abs, record[column]), 1e-6) for (column, row) in IGBT_COLUMNS)
    return errors, values, record
end

end
