# 작업 312z: Average-Value Voltage Source Converter (단상) 시험 회로와 PC Simscape 기록 읽기.
#
# 사례는 PC 측정 스크립트 benchmarks/matlab/lib_electrical_312z_probe.m의 converter_cases와 같다
# (docs/problems/312z-pc-probe.md 1절). 직류 300 V + 직렬 0.1 Ω, − 단자 접지. 부하는 a에서 5 Ω + 10 mH.
# - av_single: 변조파 m = 0.1 + 0.8 sin(2π 60 t), 부하 끝과 b는 접지.
# - av_single_step: m = 0.5 → −0.7 (0.04 s), I_dc0 = 5 A, Time0 = 0.03 s, b 접지.
# - av_single_angle: 크기·각 입력 V_t = 100 V, φ = 0.3 rad, 부하 끝은 b, b는 10 kΩ으로 접지.
# 기록 열 [v_a, v_b, i_ac (a로 들어감), V_dc, i_dc (+로 들어감)].
module ElectricalSinglePhaseVSCFixtures

using NuriNetwork
using NuriSystem

export SINGLE_VSC_CASES, single_vsc_system, record_single_vsc, single_vsc_errors

# 이름 => (변환기 키워드, 변조파 종류, b 단자 접지 방식)
const SINGLE_VSC_CASES = Dict{String, NamedTuple}(
    "av_single" => (; keywords=(;), signal=:sine, b_ground=:direct),
    "av_single_step" => (; keywords=(; initial_dc_current_A=5, averaging_start_s=0.03), signal=:step,
        b_ground=:direct),
    "av_single_angle" => (; keywords=(; input=:magnitude_angle), signal=:angle, b_ground=:resistor))

function single_vsc_system(name; keywords...)
    case = SINGLE_VSC_CASES[name]
    network = PhysicalNetwork()
    add_component!(network, "battery", DCVoltageSource(; voltage_V=300.0), "supply", "ground")
    add_component!(network, "battery_R", Resistor(; resistance_Ohm=0.1), "supply", "p")
    add_component!(network, "v_a", VoltageSensor(), "a", "ground")
    b_node = case.b_ground === :direct ? "ground" : "b"
    add_component!(network, "v_b", VoltageSensor(), b_node, "ground")
    add_component!(network, "i_ac", CurrentSensor(), "a", "a_in")
    add_component!(network, "v_dc", VoltageSensor(), "p", "ground")
    add_component!(network, "i_dc", CurrentSensor(), "p", "p_in")
    add_component!(network, "converter", AverageValueVoltageSourceConverter(; case.keywords..., keywords...), "a_in",
        b_node, "p_in", "ground")
    add_component!(network, "load_R", Resistor(; resistance_Ohm=5.0), "a", "x")
    add_component!(network, "load_L", Inductor(; inductance_H=10e-3), "x", b_node)
    if case.b_ground === :resistor
        add_component!(network, "b_R", Resistor(; resistance_Ohm=1e4), "b", "ground")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    if case.signal === :sine
        add_block!(system, "wave", SineWave(; amplitude=0.8, bias=0.1, frequency_Hz=60))
        connect!(system, ("wave", 1), ("net", 1))
    elseif case.signal === :step
        add_block!(system, "wave", Step(0.04, 0.5, -0.7; zero_crossing=true))
        connect!(system, ("wave", 1), ("net", 1))
    else
        add_block!(system, "size", Constant(100.0))
        add_block!(system, "angle", Constant(0.3))
        connect!(system, ("size", 1), ("net", 1))
        connect!(system, ("angle", 1), ("net", 2))
    end
    return system
end

function record_single_vsc(name)
    lines = readlines(joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_312z_$(name).csv"))
    header = split(lines[1], ',')
    data = reduce(hcat, [parse.(Float64, split(line, ',')) for line in lines[2:end]])
    return Dict(String(header[k]) => data[k, :] for k in eachindex(header))
end

const SINGLE_VSC_COLUMNS = [("va_V", 1), ("vb_V", 2), ("iac_A", 3), ("vdc_V", 4), ("idc_A", 5)]

# 값이 뛰는 시각: 변조파 계단 (0.04 s)과 평균 시작 Time0. Simscape 기록은 그 시각에 뛴 뒤의 값을 적는다.
function single_vsc_jumps_s(name)
    if name == "av_single_step"
        return [0.03, 0.04]
    end
    return [1 / 60]
end

# 열마다 (최대 차이)/(기록 최대 크기, 1 이상). 기록 t = 0 점 (Simscape 시작 풀이 값)과 값이 뛰는 시각의 점은 뺀다.
function single_vsc_errors(name, solver; keywords...)
    record = record_single_vsc(name)
    times_s = record["t_s"]
    result = simulate(single_vsc_system(name; keywords...), solver; t_end=times_s[end], n_steps=length(times_s) - 1)
    values = result.outputs["net"]
    jumps = single_vsc_jumps_s(name)
    kept = [k > 1 && all(abs(times_s[k] - jump) > 1e-9 for jump in jumps) for k in eachindex(times_s)]
    errors = Dict(column => maximum(abs, (values[row, kept] .- record[column][kept])) /
                            max(maximum(abs, record[column]), 1.0) for (column, row) in SINGLE_VSC_COLUMNS)
    return errors, values, record
end

end
