# 작업 312z: Average-Value Voltage Source Converter (Three-Phase)의 크기·각 입력과 손실 표를 PC Simscape 기록과 비교하는
# 시험 회로와 기록 읽기.
#
# 사례는 PC 측정 스크립트 benchmarks/matlab/lib_electrical_312z_probe.m의 converter_cases와 같다 (docs/problems/312z-pc-probe.md
# 1절). 직류 300 V + 직렬 0.1 Ω, − 단자 접지. 부하는 상마다 R (5, 10, 10 Ω) + 10 mH (Y, 별점은 10 kΩ으로 접지).
# - av_three: 변조파 0.8 sin(2π 60 t − (k − 1) 2π/3), 손실 고정 1 W.
# - av_three_angle: 크기·각 입력 V_t = 100 V, φ = 0.3 rad.
# - av_three_loss: 손실 계수 방식 (기본 계수). av_three_profile: 손실 표 방식 (P [28 38 61 77 108] W, I [5 7 10 12 15] A).
# - av_three_step: av_three에 0.03 s에 상마다 10 Ω을 별점에 더한다 (스위치 닫힘 1 mΩ, 열림 1e-8 S).
# 기록 열 [v_a, v_b, v_c, i_a, i_b, i_c (변환기로 들어감), V_dc, I_dc, 손실].
# 변환기 중성점은 떠 있다. Simscape 누설 1e-6 S, Nuri 기본 1e-5 S라 공통 전압이 다르다. 상전압은 세 상 평균을 뺀 값으로
# 비교한다 (PC 측정 문서 9절과 같은 비교).
module ElectricalThreePhaseVSC312zFixtures

using NuriNetwork
using NuriSystem

export THREE_VSC_CASES, three_vsc_system, record_three_vsc, three_vsc_errors

const THREE_VSC_CASES = Dict{String, NamedTuple}(
    "av_three" => (; keywords=(;), signal=:wave, step=false),
    "av_three_angle" => (; keywords=(; input=:magnitude_angle), signal=:angle, step=false),
    "av_three_loss" => (; keywords=(; losses=:coefficients), signal=:wave, step=false),
    "av_three_profile" => (; keywords=(; losses=:table, loss_table_W=[28, 38, 61, 77, 108],
        loss_table_currents_A=[5, 7, 10, 12, 15]), signal=:wave, step=false),
    "av_three_step" => (; keywords=(;), signal=:wave, step=true))

const THREE_VSC_STEP_S = 0.03

function three_vsc_system(name; keywords...)
    case = THREE_VSC_CASES[name]
    network = PhysicalNetwork()
    add_component!(network, "battery", DCVoltageSource(; voltage_V=300.0), "supply", "ground")
    add_component!(network, "battery_R", Resistor(; resistance_Ohm=0.1), "supply", "p")
    phases = ("a", "b", "c")
    for phase in phases
        add_component!(network, "v_$phase", VoltageSensor(), phase, "ground")
    end
    for phase in phases
        add_component!(network, "i_$phase", CurrentSensor(), phase, "c$phase")
    end
    add_component!(network, "v_dc", VoltageSensor(), "p", "ground")
    add_component!(network, "i_dc", CurrentSensor(), "p", "p_in")
    add_component!(network, "converter", AverageValueVoltageSourceConverterThreePhase(; case.keywords..., keywords...),
        "ca", "cb", "cc", "p_in", "ground")
    for (k, phase) in enumerate(phases)
        add_component!(network, "load_R_$phase", Resistor(; resistance_Ohm=(5.0, 10.0, 10.0)[k]), phase, "x$phase")
        add_component!(network, "load_L_$phase", Inductor(; inductance_H=10e-3), "x$phase", "star")
    end
    add_component!(network, "star_R", Resistor(; resistance_Ohm=1e4), "star", "ground")
    if case.step
        for phase in phases
            add_component!(network, "extra_$phase", Resistor(; resistance_Ohm=10.0), phase, "s$phase")
            add_component!(network, "switch_$phase", ElectricalSwitch(; closed_resistance_Ohm=1e-3,
                open_conductance_S=1e-8, threshold=0.5), "s$phase", "star")
        end
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    if case.signal === :wave
        for k in 1:3
            add_block!(system, "wave_$k", SineWave(; amplitude=0.8, frequency_Hz=60, phase_rad=-(k - 1) * 2pi / 3))
            connect!(system, ("wave_$k", 1), ("net", k))
        end
        next_input = 4
    else
        add_block!(system, "size", Constant(100.0))
        add_block!(system, "angle", Constant(0.3))
        connect!(system, ("size", 1), ("net", 1))
        connect!(system, ("angle", 1), ("net", 2))
        next_input = 3
    end
    if case.step
        add_block!(system, "close", Step(THREE_VSC_STEP_S, 0.0, 1.0; zero_crossing=true))
        for k in 0:2
            connect!(system, ("close", 1), ("net", next_input + k))
        end
    end
    return system
end

function record_three_vsc(name)
    lines = readlines(joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_312z_$(name).csv"))
    header = split(lines[1], ',')
    data = reduce(hcat, [parse.(Float64, split(line, ',')) for line in lines[2:end]])
    return Dict(String(header[k]) => data[k, :] for k in eachindex(header))
end

# (기록 열, 회로망 출력 행). 상전압은 따로 (평균을 뺀 값).
const THREE_VSC_COLUMNS = [("i_into_ac_a_A", 4), ("i_into_ac_b_A", 5), ("i_into_ac_c_A", 6), ("vdc_V", 7),
    ("idc_A", 8)]

# 손실 식 검사: 기록의 V_dc와 상 전류를 Nuri 손실 식에 넣은 값과 기록 손실의 최대 차이 / 기록 최대 손실 (1 W 이상).
# (회로 결과의 전력 균형으로 손실을 구하면 1800 W에서 몇 W를 빼는 상쇄라 오차가 크다.)
function three_vsc_loss_error(name, record; keywords...)
    converter = AverageValueVoltageSourceConverterThreePhase(; THREE_VSC_CASES[name].keywords..., keywords...)
    largest = 0.0
    for k in eachindex(record["t_s"])
        currents = -[record["i_into_ac_a_A"][k], record["i_into_ac_b_A"][k], record["i_into_ac_c_A"][k]]
        loss_W = NuriNetwork.average_vsc_loss(converter, record["vdc_V"][k], currents)[1]
        largest = max(largest, abs(loss_W - record["loss_W"][k]))
    end
    return largest / max(maximum(abs, record["loss_W"]), 1.0)
end

# 열마다 (최대 차이)/(기록 최대 크기, 1 이상). 기록 t = 0 점과 스위치 시각의 점은 뺀다.
function three_vsc_errors(name, solver; keywords...)
    record = record_three_vsc(name)
    times_s = record["t_s"]
    result = simulate(three_vsc_system(name; keywords...), solver; t_end=times_s[end], n_steps=length(times_s) - 1)
    values = result.outputs["net"]
    step = THREE_VSC_CASES[name].step
    kept = [k > 1 && (!step || abs(times_s[k] - THREE_VSC_STEP_S) > 1e-9) for k in eachindex(times_s)]
    errors = Dict{String, Float64}()
    for (column, row) in THREE_VSC_COLUMNS
        errors[column] = maximum(abs, values[row, kept] .- record[column][kept]) / max(maximum(abs, record[column]), 1.0)
    end
    recorded_mean = (record["va_V"] .+ record["vb_V"] .+ record["vc_V"]) ./ 3
    computed_mean = vec(sum(values[1:3, :]; dims=1)) ./ 3
    for (k, column) in enumerate(("va_V", "vb_V", "vc_V"))
        recorded = record[column] .- recorded_mean
        computed = values[k, :] .- computed_mean
        errors[column * "_differential"] = maximum(abs, computed[kept] .- recorded[kept]) / maximum(abs, recorded)
    end
    errors["loss_W"] = three_vsc_loss_error(name, record; keywords...)
    return errors, values, record
end

end
