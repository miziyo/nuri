# P1~P4 모델, 출력 순서, 기준해 및 Simscape 기록을 공유한다.
module SignalFixtures

using NuriNetwork: PhysicalNetwork, NetworkBlock, add_component!, VoltageSensor,
    ControlledVoltageSource, Resistor, Capacitor
using NuriSystem: BlockSystem, add_block!, connect!, Constant, Step, Ramp, SineWave,
    Gain, Sum, Product, Bias, Divide, MathFunction, SignalSpecification, Terminator,
    Integrator, TransferFunction, StateSpace, LimitedIntegrator, Abs, Sign, Max, Min,
    Saturation, DeadZone, ThresholdSwitch, RoundingFunction

export signal_fixture, signal_output_matrix, signal_reference, signal_relative_error

function add_signal!(system, name, block, sources...)
    add_block!(system, name, block)
    for (port, source) in enumerate(sources)
        connect!(system, (source, 1), (name, port))
    end
    return nothing
end

const P1_MATH = (:sin, :cos, :exp, :log, :pow10, :log10, :square, :sqrt, :reciprocal, :tanh, :pow)
const P3_BLOCKS = ("abs", "sign", "max", "min", "saturation", "dead_zone", "switch",
    "floor", "ceil", "round", "fix")

# P1은 원천과 대수 함수의 출력을 기록한다.
function build_p1()
    system = BlockSystem()
    add_signal!(system, "step", Step(0.2372, 1.0, 3.0; zero_crossing=true))
    add_signal!(system, "ramp", Ramp(; slope=2.0, start_time_s=0.1013, initial_output=0.5))
    add_signal!(system, "sine", SineWave(; amplitude=2.0, bias=0.5, frequency_Hz=1.5, phase_rad=0.3))
    add_signal!(system, "const", Constant(0.7))
    add_signal!(system, "two", Constant(2.0))
    add_signal!(system, "w", SineWave(; amplitude=0.5, bias=1.5, frequency_Hz=1.0))
    add_signal!(system, "y1", Sum([1, 1]), "step", "ramp")
    add_signal!(system, "y2", Sum([1, -1]), "sine", "const")
    add_signal!(system, "gain", Gain(-3.0), "sine")
    add_signal!(system, "y3", Bias(1.25), "gain")
    add_signal!(system, "prod", Product(2), "sine", "ramp")
    add_signal!(system, "den", Sum([1, 1]), "two", "step")
    add_signal!(system, "y4", Divide(), "prod", "den")
    for choice in P1_MATH
        add_signal!(system, "m_$choice", MathFunction(choice; exponent=1.7), "w")
    end
    add_signal!(system, "y16", SignalSpecification(), "sine")
    add_signal!(system, "term", Terminator(), "ramp")
    return system
end

# P2는 선형 미분식과 포화 적분기를 함께 푼다.
function build_p2()
    system = BlockSystem()
    add_signal!(system, "s1", SineWave(; amplitude=1.3, frequency_Hz=0.75))
    add_signal!(system, "step", Step(0.4123, 0.0, 1.0; zero_crossing=true))
    add_signal!(system, "s2", SineWave(; amplitude=3.0, bias=-0.6, frequency_Hz=1.25))
    add_signal!(system, "o1", Integrator(0.2), "s1")
    add_signal!(system, "o2", TransferFunction(; T=0.3, y0=0.1), "step")
    leadlag = TransferFunction(; type=:leadlag, T1=0.5, T2=0.2, y0=0.05, initial_input=0.0)
    add_signal!(system, "o3", leadlag, "s1")
    state_space = StateSpace([0.0 1.0; -4.0 -0.8], [0.0, 1.0], [1.0, 0.0], 0.5;
        E=[1.0 0.0; 0.0 2.0], x0=[0.1, -0.2])
    add_signal!(system, "o4", state_space, "step")
    add_signal!(system, "o5", LimitedIntegrator(; x0=0.0, upper=0.4, lower=-0.3), "s2")
    return system
end

# P3은 비선형 블록의 구간별 출력을 적분한다.
function build_p3()
    system = BlockSystem()
    add_signal!(system, "u", SineWave(; amplitude=1.65, bias=0.3, frequency_Hz=1.0, phase_rad=0.2))
    add_signal!(system, "v", SineWave(; amplitude=0.9, frequency_Hz=1.6, phase_rad=1.0))
    add_signal!(system, "c", Constant(-0.25))
    add_signal!(system, "abs", Abs(; zero_crossing=true), "u")
    add_signal!(system, "sign", Sign(), "u")
    add_signal!(system, "max", Max(), "u", "v")
    add_signal!(system, "min", Min(), "u", "v")
    add_signal!(system, "saturation", Saturation(; upper=0.8, lower=-0.6), "u")
    add_signal!(system, "dead_zone", DeadZone(; upper=0.5, lower=-0.4), "u")
    add_signal!(system, "switch", ThresholdSwitch(; threshold=0.1), "u", "v", "c")
    for kind in (:floor, :ceil, :round, :fix)
        add_signal!(system, string(kind), RoundingFunction(kind), "u")
    end
    for name in P3_BLOCKS
        add_signal!(system, "int_$name", Integrator(0.0), name)
    end
    return system
end

# P4는 1 kΩ, 1 mF 회로에 오차 e = v_set − v_C [V]의 PI 제어를 건다.
# 전압 명령은 saturation(4 e + z, ±12 V), 적분 상태는 dz/dt = 20 e다.
function build_p4(; linear_solver=:sparse)
    network = PhysicalNetwork()
    add_component!(network, "Sensor", VoltageSensor(), "c", "ground")
    add_component!(network, "Source", ControlledVoltageSource(), "src", "ground")
    add_component!(network, "R", Resistor(1e3), "src", "c")
    capacitor = Capacitor(; capacitance_F=1e-3, series_resistance_Ohm=0)
    add_component!(network, "C", capacitor, "c", "ground")

    system = BlockSystem()
    add_signal!(system, "setpoint", Step(0.05, 0.0, 5.0; zero_crossing=true))
    add_block!(system, "net", NetworkBlock(network; linear_solver))
    add_signal!(system, "error", Sum([1, -1]), "setpoint", "net")
    add_signal!(system, "kp", Gain(4.0), "error")
    add_signal!(system, "ki", Gain(20.0), "error")
    add_signal!(system, "z", Integrator(0.0), "ki")
    add_signal!(system, "sum", Sum([1, 1]), "kp", "z")
    add_signal!(system, "sat", Saturation(; upper=12.0, lower=-12.0), "sum")
    connect!(system, ("sat", 1), ("net", 1))
    return system
end

"""
    signal_fixture(name)

P1~P4의 모델 생성 함수, 종료 시각 t_end [s], 기록 출력 y의 이름 순서를 반환한다.
"""
function signal_fixture(name)
    if name == "P1"
        names = ("y1", "y2", "y3", "y4", ("m_$choice" for choice in P1_MATH)..., "y16")
        return (build=build_p1, stop_s=1.0, names=names)
    elseif name == "P2"
        return (build=build_p2, stop_s=2.0, names=("o1", "o2", "o3", "o4", "o5"))
    elseif name == "P3"
        return (build=build_p3, stop_s=2.0, names=Tuple("int_$name" for name in P3_BLOCKS))
    elseif name == "P4"
        return (build=build_p4, stop_s=3.0, names=("net", "sat", "z"))
    end
    throw(ArgumentError("unknown physical signal model: $name"))
end

"""
    signal_output_matrix(result, fixture)

기록 yᵢ(tⱼ)를 모아 행은 모델의 출력 순서, 열은 기록 시각 순서인 행렬을 만든다.
"""
function signal_output_matrix(result, fixture)
    return reduce(vcat, [result.outputs[name][1:1, :] for name in fixture.names])
end

"""
    signal_reference(name; simscape=false)

CSV의 tⱼ [s]와 yᵢ(tⱼ) [출력별 SI 단위]를 읽어 벡터와 행렬로 반환한다.
"""
function signal_reference(name; simscape=false)
    prefix = simscape ? "simscape_signal" : "signal_reference"
    path = joinpath(@__DIR__, "data", "$(prefix)_$name.csv")
    rows = readlines(path)
    records = reduce(hcat, [parse.(Float64, split(row, ',')) for row in rows[2:end]])
    return (times_s=records[1, :], outputs=records[2:end, :])
end

"""
    signal_relative_error(outputs, reference)

출력마다 eᵢ = maxⱼ |yᵢⱼ − rᵢⱼ| / maxⱼ |rᵢⱼ|를 구해 최대 eᵢ를 반환한다.
"""
function signal_relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        expected = view(reference, row, :)
        actual = view(outputs, row, :)
        scale = maximum(abs, expected)
        worst = max(worst, maximum(abs, actual .- expected) / scale)
    end
    return worst
end

end
