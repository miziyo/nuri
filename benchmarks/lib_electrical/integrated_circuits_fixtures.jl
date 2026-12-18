# 작업 305a: 연산 증폭기, Multiplier, Comparator의 시험 모델 A1~A4와 기준해를 만든다.
#
# 기준해는 블록 코드와 따로 쓴 회로 식이다. 대수 회로는 단조 방정식을 이분법으로, 상태가 있으면 NuriODE DOPRI5
# (rtol 1e-12)로 푼다.
# - A1: Finite-Gain Op-Amp 기본값 반전 증폭기 (R1 1 kΩ, R2 10 kΩ, 부하 1 kΩ), 입력 2 sin(100π t) V → 출력이 ±15 V에서
#       잘린다. 출력 전압. 0.04 s.
# - A2: Band-Limited Op-Amp 열린 루프 (A 10, f 1 kHz, V̇ 5000 V/s, ±8 V, R_out 100 Ω, 부하 1 kΩ), 입력 sin(2000π t) V.
#       기울기 제한과 출력 제한이 모두 걸린다. 출력 전압. 3 ms.
# - A3: Multiplier 곱셈 결선 (Z1 = 출력, Z2 = 기준), A 50, f 100 Hz, X = 5 sin(100π t), Y = 8 sin(40π t), 부하 1 kΩ.
#       출력 전압. 0.1 s.
# - A4: Comparator 기본값, v₊ = sin(100π t), v₋ = 0.2 V, 부하 1 kΩ. 출력 전압. 0.04 s.
module ElectricalIntegratedCircuitsFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export IC_CASE_NAMES, IC_CASES, ic_case_system, ic_reference_outputs, ic_relative_error

const IC_CASE_NAMES = ("A1", "A2", "A3", "A4")
const IC_CASES = Dict("A1" => (stop_s=0.04, steps=400), "A2" => (stop_s=3e-3, steps=300),
    "A3" => (stop_s=0.1, steps=500), "A4" => (stop_s=0.04, steps=400))

const A1 = (R1=1e3, R2=1e4, load=1e3, amplitude=2.0, f=50.0)
const A2 = (A=10.0, f=1e3, slew=5000.0, Vmin=-8.0, Vmax=8.0, Rout=100.0, load=1e3, input_f=1e3)
const A3 = (A=50.0, f=100.0, X=5.0, Xf=50.0, Y=8.0, Yf=20.0, load=1e3)
const A4 = (amplitude=1.0, f=50.0, reference=0.2, load=1e3)

function add_sine_source!(network, system, name, node, amplitude, frequency_Hz)
    add_component!(network, name, ControlledVoltageSource(), node, "ground")
    add_block!(system, name, SineWave(; amplitude=amplitude, frequency_Hz=frequency_Hz))
    return name
end

function ic_case_system(name)
    network = PhysicalNetwork()
    system = BlockSystem()
    sources = String[]
    if name == "A1"
        push!(sources, add_sine_source!(network, system, "input", "s", A1.amplitude, A1.f))
        add_component!(network, "r1", Resistor(; resistance_Ohm=A1.R1), "s", "m")
        add_component!(network, "r2", Resistor(; resistance_Ohm=A1.R2), "m", "out")
        add_component!(network, "amp", FiniteGainOpAmp(), "ground", "m", "out")
    elseif name == "A2"
        push!(sources, add_sine_source!(network, system, "input", "s", 1.0, A2.input_f))
        amp = BandLimitedOpAmp(; gain=A2.A, bandwidth_Hz=A2.f, slew_rate_V_s=A2.slew, minimum_output_V=A2.Vmin,
            maximum_output_V=A2.Vmax, output_resistance_Ohm=A2.Rout)
        add_component!(network, "amp", amp, "s", "ground", "out")
    elseif name == "A3"
        push!(sources, add_sine_source!(network, system, "x", "x", A3.X, A3.Xf))
        push!(sources, add_sine_source!(network, system, "y", "y", A3.Y, A3.Yf))
        multiplier = EEMultiplier(; gain=A3.A, bandwidth_Hz=A3.f)
        add_component!(network, "multiplier", multiplier, "x", "ground", "y", "ground", "out", "ground", "out")
    else
        push!(sources, add_sine_source!(network, system, "input", "s", A4.amplitude, A4.f))
        add_component!(network, "reference", DCVoltageSource(; voltage_V=A4.reference), "r", "ground")
        add_component!(network, "comparator", EEComparator(), "s", "r", "out")
    end
    add_component!(network, "load", Resistor(; resistance_Ohm=1e3), "out", "ground")
    add_component!(network, "voltage", VoltageSensor(), "out", "ground")
    add_block!(system, "net", NetworkBlock(network))
    for (k, source) in enumerate(sources)
        connect!(system, (source, 1), ("net", k))
    end
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해

function bisect(f, low, high)
    for _ in 1:300
        middle = (low + high) / 2
        if f(middle) > 0
            high = middle
        else
            low = middle
        end
        if high - low <= 1e-15 * max(1.0, abs(middle))
            break
        end
    end
    return (low + high) / 2
end

clamp_value(value, low, high) = min(max(value, low), high)

function a1_reference(times_s)
    gain = 1000.0
    input_R = 1e6
    output_R = 100.0
    values = zeros(1, length(times_s))
    for (column, t) in enumerate(times_s)
        source = A1.amplitude * sin(2pi * A1.f * t)
        # 마디 m의 KCL: (v_s − v_m)/R1 + (v_o − v_m)/R2 − v_m/R_in = 0 → v_m = (v_s/R1 + v_o/R2)/(1/R1 + 1/R2 + 1/R_in).
        node(vo) = (source / A1.R1 + vo / A1.R2) / (1 / A1.R1 + 1 / A1.R2 + 1 / input_R)
        function balance(vo)
            vm = node(vo)
            current = (vo - vm) / A1.R2 + vo / A1.load
            return vo - clamp_value(-gain * vm, -15.0, 15.0) + output_R * current
        end
        values[1, column] = bisect(balance, -20.0, 20.0)
    end
    return values
end

function solve_states(rhs!, state, output, times_s)
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-12)
    values = reduce(hcat, [output(state, times_s[1])])
    for k in 2:length(times_s)
        problem = ODEProblem(rhs!, state, (times_s[k - 1], times_s[k]))
        state = solve_ode(problem, method).x[:, end]
        values = hcat(values, output(state, times_s[k]))
    end
    return values
end

function a2_reference(times_s)
    divider = A2.load / (A2.load + A2.Rout)
    function rhs!(dx, x, t)
        demand = A2.A * sin(2pi * A2.input_f * t)
        dx[1] = clamp_value(2pi * A2.f * (demand - x[1]), -A2.slew, A2.slew)
        return nothing
    end
    output(x, t) = [clamp_value(x[1], A2.Vmin, A2.Vmax) * divider]
    return solve_states(rhs!, [0.0], output, times_s)
end

function a3_reference(times_s)
    # 출력 마디 부하: 1 kΩ과 Z 입력 저항 10 MΩ 병렬.
    load = 1 / (1 / A3.load + 1 / 10e6)
    divider = load / (load + 0.1)
    function rhs!(dx, x, t)
        x_V = A3.X * sin(2pi * A3.Xf * t)
        y_V = A3.Y * sin(2pi * A3.Yf * t)
        z_V = clamp_value(clamp_value(x[1], -11.0, 11.0) * divider, -10.0, 10.0)
        demand = A3.A * (x_V * y_V / 10 - z_V)
        dx[1] = clamp_value(2pi * A3.f * (demand - x[1]), -20e6, 20e6)
        return nothing
    end
    output(x, t) = [clamp_value(x[1], -11.0, 11.0) * divider]
    return solve_states(rhs!, [0.0], output, times_s)
end

function a4_reference(times_s)
    divider = A4.load / (A4.load + 50.0)
    values = zeros(1, length(times_s))
    for (column, t) in enumerate(times_s)
        difference = A4.amplitude * sin(2pi * A4.f * t) - A4.reference
        values[1, column] = difference > 5e-3 ? 5.0 * divider : 0.0
    end
    return values
end

function ic_reference_outputs(name, times_s)
    if name == "A1"
        return a1_reference(times_s)
    elseif name == "A2"
        return a2_reference(times_s)
    elseif name == "A3"
        return a3_reference(times_s)
    elseif name == "A4"
        return a4_reference(times_s)
    end
    throw(ArgumentError("unknown case $name"))
end

function ic_relative_error(result, reference)
    scale = max(1e-12, maximum(abs, reference))
    return maximum(abs, result .- reference) / scale
end

end
