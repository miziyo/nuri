# 작업 312x: N-Channel, P-Channel LDMOS FET 시험 회로와 PC Simscape 기록 읽기.
#
# 사례는 PC 측정 스크립트 benchmarks/matlab/lib_electrical_312s_probe.m의 ldmos_cases와 같다 (docs/problems/312s-pc-probe.md 3절).
# - 출력 특성: 게이트 R 1 Ω, 드레인 R 1 Ω. 게이트를 0.1 s까지 V_GS로 올리고 전원을 0.1 → 1 s에 올린다 (기록 [v_GS, v_DS, i_G, i_D]).
# - 전달 특성: 전원을 0.1 s까지 올리고 게이트를 0.2 → 1 s에 0 → 12 V로 올린다.
# - 스위칭: 20 V, 10 Ω 부하, 게이트 0/8 V를 10 Ω으로. 역회복: 드레인 −2 V → 5 V (10 ns), 게이트 0 V.
module ElectricalLDMOSFixtures

using NuriNetwork
using NuriSystem

export LDMOS_CASES, ldmos_system, record_ldmos, ldmos_errors

output(gate_V, drain_V; keywords=(;), polarity=:n) =
    (; kind=:static, polarity, keywords, gate=([0.0, 0.1], [0.0, gate_V]), drain=([0.1, 1.0], [0.0, drain_V]))
transfer(drain_V; keywords=(;)) =
    (; kind=:static, polarity=:n, keywords, gate=([0.2, 1.0], [0.0, 12.0]), drain=([0.0, 0.1], [0.0, drain_V]))

# Simscape 사례의 바뀐 매개변수 (betaref [채널 드리프트], Rdref, Rdriftref, Cox [채널 드리프트] pF, Cgso·Cgdo pF).
const CHANNEL_ONLY = (; channel_beta_A_V2=1.0, drift_beta_A_V2=1000.0, drain_resistance_Ohm=1e-3,
    drift_resistance_Ohm=1e-3)
const CHANNEL_CHARGE = (; CHANNEL_ONLY..., gate_source_overlap_F=1e-18, gate_drain_overlap_F=1e-18,
    channel_oxide_F=1600e-12, drift_oxide_F=1e-15)
const DRIFT_ONLY = (; channel_beta_A_V2=1e4, drift_beta_A_V2=0.01, drain_resistance_Ohm=1e-3)

const LDMOS_CASES = Dict{String, NamedTuple}(
    "ln_out_3" => output(3.0, 30.0),
    "ln_out_5" => output(5.0, 30.0),
    "ln_out_8" => output(8.0, 30.0),
    "ln_out_12" => output(12.0, 30.0),
    "lp_out_5" => output(-5.0, -30.0; polarity=:p),
    "ln_transfer" => transfer(10.0),
    "ln_channel" => transfer(5.0; keywords=CHANNEL_ONLY),
    "ln_drift" => output(8.0, 100.0; keywords=DRIFT_ONLY),
    "ln_charge" => transfer(5.0; keywords=CHANNEL_CHARGE),
    "ln_charge0" => transfer(0.0; keywords=CHANNEL_CHARGE),
    "ln_diode" => output(-3.0, -3.0),
    "ln_hot" => (; kind=:hot, polarity=:n, keywords=(; temperature_K=398.15), gate=([0.0], [5.0]),
        drain=([0.0, 1.0], [1.0, 30.0])),
    "ln_switch" => (; kind=:switch, polarity=:n, keywords=(;),
        gate=([1e-7, 1.1e-7, 1.1e-6, 1.11e-6], [0.0, 8, 8, 0]), drain=([0.0], [20.0])),
    "ln_recovery" => (; kind=:static, polarity=:n, keywords=(;), gate=([0.0], [0.0]),
        drain=([5e-7, 5.1e-7], [-2.0, 5.0])))

# 시각표 끝 뒤에는 마지막 값을 유지한다. 첫 시각 전에는 첫 값이다.
function table_source(times_s, values)
    if length(times_s) == 1
        return DCVoltageSource(; voltage_V=values[1])
    end
    if first(times_s) > 0
        times_s = vcat(0.0, times_s)
        values = vcat(first(values), values)
    end
    return PiecewiseLinearVoltageSource(; times_s, voltages_V=values)
end

function ldmos_system(name; keywords...)
    case = LDMOS_CASES[name]
    network = PhysicalNetwork()
    system = BlockSystem()
    add_component!(network, "gate_source", table_source(case.gate...), "gg", "ground")
    if case.kind === :switch
        add_component!(network, "bus", table_source(case.drain...), "dd", "ground")
        add_component!(network, "gate_resistor", Resistor(; resistance_Ohm=10.0), "gg", "g")
        add_component!(network, "load", Resistor(; resistance_Ohm=10.0), "dd", "d")
    else
        add_component!(network, "drain_source", table_source(case.drain...), "dd", "ground")
        gate_Ohm = case.kind === :hot ? 100.0 : 1.0
        add_component!(network, "gate_resistor", Resistor(; resistance_Ohm=gate_Ohm), "gg", "g")
        add_component!(network, "drain_resistor", Resistor(; resistance_Ohm=1.0), "dd", "d")
    end
    add_component!(network, "v_gs", VoltageSensor(), "g", "ground")
    add_component!(network, "v_ds", VoltageSensor(), "d", "ground")
    add_component!(network, "i_g", CurrentSensor(), "g", "gate")
    add_component!(network, "i_d", CurrentSensor(), "d", "drain")
    add_component!(network, "ldmos", LDMOSFET(; polarity=case.polarity, case.keywords..., keywords...), "gate", "drain",
        "ground")
    add_block!(system, "net", NetworkBlock(network))
    return system
end

function record_ldmos(name)
    lines = readlines(joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_312s_$(name).csv"))
    header = split(lines[1], ',')
    data = reduce(hcat, [parse.(Float64, split(line, ',')) for line in lines[2:end]])
    return Dict(String(header[k]) => data[k, :] for k in eachindex(header))
end

const LDMOS_COLUMNS = [("vgs_V", 1), ("vds_V", 2), ("ig_A", 3), ("id_A", 4)]

# 원천이 꺾이는 시각과 t = 0. Simscape 기록의 t = 0 점은 시작 풀이 값이라 (예: V_DS −0.63 V) 뺀다.
function ldmos_kinks_s(name)
    case = LDMOS_CASES[name]
    return vcat(0.0, case.gate[1], case.drain[1])
end

# Simscape 기록이 t = 0에서 다른 시작값 (예: ln_switch V_GS −0.56 V, V_DS −0.49 V)으로 시작하는 사례는
# 그 시작 과도가 끝난 뒤 (첫 게이트·전원 변화 전)부터 본다.
const LDMOS_START_S = Dict("ln_switch" => 1e-7, "ln_recovery" => 4e-7)

# 열마다 (최대 차이)/(기록 최대 크기, 1e-6 이상).
function ldmos_errors(name, solver; keywords...)
    record = record_ldmos(name)
    times_s = record["t_s"]
    result = simulate(ldmos_system(name; keywords...), solver; t_end=times_s[end], n_steps=length(times_s) - 1)
    values = result.outputs["net"]
    kinks = ldmos_kinks_s(name)
    start_s = get(LDMOS_START_S, name, 0.0)
    kept = [t >= start_s && all(abs(t - kink) > 1e-12 * max(1.0, kink) for kink in kinks) for t in times_s]
    errors = Dict(column => maximum(abs, (values[row, :] .- record[column])[kept]) /
                            max(maximum(abs, record[column][kept]), 1e-6) for (column, row) in LDMOS_COLUMNS)
    return errors, values, record
end

end
