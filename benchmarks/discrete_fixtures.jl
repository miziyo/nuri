# E1, E2의 블록 순서, 기록 출력, 기준해와 Simscape 기록을 공유한다.
module DiscreteFixtures

using NuriSystem: BlockSystem, add_block!, connect!, Constant, Step, Ramp, SineWave,
    Counter, RandomNumber, UniformRandomNumber, RepeatingSequence, AsynchronousSampleHold,
    LimitedIntegrator, TransferFunction

export discrete_fixture, discrete_output_matrix, discrete_reference, discrete_relative_error

const E1_SOURCES = ("rnd", "uni", "cnt", "rsd", "rsc")
const E1_OUTPUTS = ("rnd", "lag_rnd", "uni", "lag_uni", "cnt", "lag_cnt", "rsd", "lag_rsd", "rsc", "lag_rsc")
const E2_OUTPUTS = ("sh1", "sh2", "int_rise", "int_fall", "int_sat", "tf_lag", "tf_ll", "tf_ll_int")

function add_signal!(system, name, block, sources...)
    add_block!(system, name, block)
    for (port, source) in enumerate(sources)
        connect!(system, (source, 1), (name, port))
    end
    return nothing
end

function build_e1()
    system = BlockSystem()
    add_block!(system, "rnd", RandomNumber(; mean=0.5, variance=2, seed=0, sample_time_s=0.1, offset_s=0.03))
    add_block!(system, "uni", UniformRandomNumber(;
        minimum=-1, maximum=3, seed=7, sample_time_s=0.0731, offset_s=0.0123))
    add_block!(system, "cnt", Counter(;
        sample_time_s=0.1, offset_s=0.05, initial_count=3, reset_count=1, maximum_count=6))
    add_block!(system, "rsd", RepeatingSequence(;
        initial_output=-1, offset_s=0.13, durations_s=[0.2, 0.3, 0.1], start_values=[0, 2, 5], end_values=[1, 4, -1]))
    add_block!(system, "rsc", RepeatingSequence(; signal_type=:continuous,
        initial_output=-1, offset_s=0.13, durations_s=[0.2, 0.3, 0.1], start_values=[0, 2, 5], end_values=[1, 4, -1]))
    # 닫힌 꼴의 1차 지연해로 원천의 구간별 상수 및 선형 입력을 검증한다.
    for name in E1_SOURCES
        add_signal!(system, "lag_" * name, TransferFunction(; T=0.2), name)
    end
    return system
end

function build_e2()
    system = BlockSystem()
    add_block!(system, "u", SineWave(; amplitude=1.0, frequency_Hz=1.0))
    add_block!(system, "trig", SineWave(; amplitude=1.0, frequency_Hz=3.0, phase_rad=0.5))
    add_block!(system, "step_up", Step(0.4123, 0.0, 1.0; zero_crossing=true))
    add_block!(system, "step_down", Step(0.7111, 1.0, 0.0; zero_crossing=true))
    add_block!(system, "cosine", SineWave(; amplitude=1.0, frequency_Hz=1.0, phase_rad=pi / 2))
    add_block!(system, "cosine2", SineWave(; amplitude=2.0, frequency_Hz=1.0, phase_rad=pi / 2))
    add_block!(system, "r_rise", SineWave(; amplitude=1.0, frequency_Hz=1.5, phase_rad=0.3))
    add_block!(system, "r_either", SineWave(; amplitude=1.0, frequency_Hz=1.2, phase_rad=0.2))
    add_block!(system, "ramp_ic", Ramp(; slope=0.2, initial_output=0.5, zero_crossing=false))
    add_block!(system, "one", Constant(1.0))
    add_block!(system, "ic_ll", Constant(0.4))
    add_block!(system, "u_ll", SineWave(; amplitude=0.5, bias=1.0, frequency_Hz=1.0))
    add_signal!(system, "sh1", AsynchronousSampleHold(; initial_output=-2), "u", "trig")
    add_signal!(system, "sh2", AsynchronousSampleHold(; initial_output=0.25), "u", "step_up")
    add_signal!(system, "int_rise", LimitedIntegrator(; reset=:rising, initial_condition=:external),
        "cosine", "r_rise", "ramp_ic")
    add_signal!(system, "int_fall", LimitedIntegrator(; x0=0.2, reset=:falling), "one", "step_down")
    add_signal!(system, "int_sat", LimitedIntegrator(; upper=0.25, lower=-0.2, reset=:rising), "cosine2", "step_up")
    add_signal!(system, "tf_lag", TransferFunction(; T=0.3, reset=:either, initial_condition=:external),
        "u", "r_either", "ramp_ic")
    add_signal!(system, "tf_ll", TransferFunction(; type=:leadlag, T1=0.5, T2=0.2, initial_condition=:external),
        "u_ll", "ic_ll")
    add_signal!(system, "tf_ll_int", TransferFunction(; type=:leadlag, T1=0.5, T2=0.2, y0=0.3), "u_ll")
    return system
end

"""
    discrete_fixture(name)

E1, E2의 y(t)를 비교할 모델 생성 함수, 종료 시각 [s], 출력 블록 순서를 반환한다.
"""
function discrete_fixture(name)
    if name == "E1"
        return (build=build_e1, stop_s=2.0, names=E1_OUTPUTS)
    elseif name == "E2"
        return (build=build_e2, stop_s=2.0, names=E2_OUTPUTS)
    end
    throw(ArgumentError("unknown discrete model: $name"))
end

"""
    discrete_output_matrix(result, fixture)

행을 시제품의 출력 순서, 열을 기록 시각 순서로 둔 yᵢ(tⱼ) 행렬을 만든다.
"""
function discrete_output_matrix(result, fixture)
    return reduce(vcat, [result.outputs[name] for name in fixture.names])
end

"""
    discrete_reference(name; simscape=false)

CSV에서 시각 tⱼ [s]와 기준 출력 yᵢ(tⱼ) [출력별 SI 단위]를 읽는다.
"""
function discrete_reference(name; simscape=false)
    prefix = simscape ? "simscape_discrete" : "discrete_reference"
    path = joinpath(@__DIR__, "data", "$(prefix)_$name.csv")
    rows = readlines(path)
    records = reduce(hcat, [parse.(Float64, split(row, ',')) for row in rows[2:end]])
    return (times_s=records[1, :], outputs=records[2:end, :])
end

"""
    discrete_relative_error(outputs, reference)

출력별 eᵢ = maxⱼ |yᵢⱼ − rᵢⱼ| / maxⱼ |rᵢⱼ| 중 최댓값을 반환한다.
항상 0인 기준 출력에는 절대 오차를 쓴다.
"""
function discrete_relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        expected = view(reference, row, :)
        actual = view(outputs, row, :)
        scale = maximum(abs, expected)
        error = maximum(abs, actual .- expected)
        worst = max(worst, scale == 0 ? error : error / scale)
    end
    return worst
end

end
