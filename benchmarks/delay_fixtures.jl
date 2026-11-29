# D1~D3의 블록 순서, 기록 출력, 기준해와 Simscape 기록을 공유한다.
module DelayFixtures

using NuriSystem: BlockSystem, add_block!, connect!, Constant, Step, Ramp, SineWave,
    Integrator, Gain, Sum, ConstantDelay, VariableDelay, ConstantOffsetEstimator, RMSEstimator,
    HarmonicAmplitudePhaseEstimator, HarmonicRealImaginaryEstimator

export delay_fixture, delay_output_matrix, delay_reference, delay_relative_error

function add_signal!(system, name, block, sources...)
    add_block!(system, name, block)
    for (port, source) in enumerate(sources)
        connect!(system, (source, 1), (name, port))
    end
    return nothing
end

# D1은 하나의 사인파를 지연 두 개와 주기 추정기 네 개로 보낸다.
function build_d1(; delay_bias_s=0.15)
    system = BlockSystem()
    frequency_Hz = 1.3
    add_signal!(system, "u", SineWave(; amplitude=1.0, bias=0.3, frequency_Hz, phase_rad=0.4))
    add_signal!(system, "d", SineWave(; amplitude=0.1, bias=delay_bias_s, frequency_Hz=0.5))
    add_signal!(system, "hist", Ramp(; slope=2.0, initial_output=0.5, zero_crossing=false))
    add_signal!(system, "delay", ConstantDelay(; delay_s=0.23, input_history=0.5), "u")
    add_signal!(system, "vdelay", VariableDelay(; maximum_delay_s=1.0), "u", "d", "hist")
    add_signal!(system, "offset", ConstantOffsetEstimator(; f0_Hz=frequency_Hz), "u")
    add_signal!(system, "rms", RMSEstimator(; f0_Hz=frequency_Hz), "u")
    add_signal!(system, "ampphase", HarmonicAmplitudePhaseEstimator(; f0_Hz=frequency_Hz), "u")
    add_signal!(system, "reim", HarmonicRealImaginaryEstimator(; f0_Hz=frequency_Hz), "u")
    return system
end

# D2는 x′ = 1 − 2 y, y = x(t − 0.21 s)를 푼다. 지연 전의 y는 0.5다.
function build_d2()
    system = BlockSystem()
    add_signal!(system, "one", Constant(1.0))
    add_signal!(system, "x", Integrator(0.0))
    add_signal!(system, "y", ConstantDelay(; delay_s=0.21, input_history=0.5), "x")
    add_signal!(system, "twice", Gain(2.0), "y")
    add_signal!(system, "err", Sum([1, -1]), "one", "twice")
    connect!(system, ("err", 1), ("x", 1))
    return system
end

# D3은 계단의 지연, 가변 지연의 h 구간 재진입, 두 고조파를 함께 검증한다.
function build_d3()
    system = BlockSystem()
    frequency_Hz = 1.1
    add_signal!(system, "step", Step(0.3123, 0.0, 1.0; zero_crossing=true))
    add_signal!(system, "delay", ConstantDelay(; delay_s=0.2537, input_history=-0.5), "step")
    add_signal!(system, "integral", Integrator(0.0), "delay")
    add_signal!(system, "v", SineWave(; frequency_Hz=1.7))
    add_signal!(system, "d", SineWave(; amplitude=0.48, bias=0.5, frequency_Hz=1.0, phase_rad=-pi / 2))
    add_signal!(system, "hist", Ramp(; slope=-1.0, initial_output=0.3, zero_crossing=false))
    add_signal!(system, "vdelay", VariableDelay(; maximum_delay_s=1.0), "v", "d", "hist")
    add_signal!(system, "h1", SineWave(; bias=0.2, frequency_Hz))
    add_signal!(system, "h2", SineWave(; amplitude=0.3, frequency_Hz=2 * frequency_Hz, phase_rad=0.7))
    add_signal!(system, "h3", SineWave(; amplitude=0.02, frequency_Hz=3 * frequency_Hz, phase_rad=1.1))
    add_signal!(system, "u", Sum([1, 1, 1]), "h1", "h2", "h3")
    add_signal!(system, "ap2", HarmonicAmplitudePhaseEstimator(; f0_Hz=frequency_Hz, harmonic=2), "u")
    add_signal!(system, "ap3", HarmonicAmplitudePhaseEstimator(;
        f0_Hz=frequency_Hz, harmonic=3, amplitude_minimum=0.05), "u")
    add_signal!(system, "ri2", HarmonicRealImaginaryEstimator(; f0_Hz=frequency_Hz, harmonic=2), "u")
    return system
end

"""
    delay_fixture(name)

D1~D3에서 y(t)를 비교할 모델 생성 함수, 종료 시각 [s], 출력 블록 순서를 반환한다.
"""
function delay_fixture(name)
    if name == "D1"
        return (build=build_d1, stop_s=3.0, names=("delay", "vdelay", "offset", "rms", "ampphase", "reim"))
    elseif name == "D2"
        return (build=build_d2, stop_s=2.0, names=("x", "y"))
    elseif name == "D3"
        return (build=build_d3, stop_s=2.5, names=("delay", "integral", "vdelay", "ap2", "ap3", "ri2"))
    end
    throw(ArgumentError("unknown delay model: $name"))
end

"""
    delay_output_matrix(result, fixture)

행을 시제품의 출력 순서, 열을 기록 시각 순서로 둔 yᵢ(tⱼ) 행렬을 만든다.
"""
function delay_output_matrix(result, fixture)
    return reduce(vcat, [result.outputs[name] for name in fixture.names])
end

"""
    delay_reference(name; simscape=false)

CSV에서 시각 tⱼ [s]와 기준 출력 yᵢ(tⱼ) [출력별 SI 단위]를 읽는다.
"""
function delay_reference(name; simscape=false)
    prefix = simscape ? "simscape_delay" : "delay_reference"
    path = joinpath(@__DIR__, "data", "$(prefix)_$name.csv")
    rows = readlines(path)
    records = reduce(hcat, [parse.(Float64, split(row, ',')) for row in rows[2:end]])
    return (times_s=records[1, :], outputs=records[2:end, :])
end

"""
    delay_relative_error(outputs, reference)

출력별 eᵢ = maxⱼ |yᵢⱼ − rᵢⱼ| / maxⱼ |rᵢⱼ| 중 최댓값을 반환한다.
항상 0인 기준 출력에는 절대 오차를 쓴다.
"""
function delay_relative_error(outputs, reference)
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
