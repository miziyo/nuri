# 작업 311k: Push-Pull Output의 시험 모델과 기준해를 만든다.
#
# 기본 매개변수: k = 1 V, c = 0, 레일 [0, 5] V, R_out = 25 Ω, 보호 다이오드 V_f = 0.6 V, R_on = 5 Ω, G_off = 1e-8 S,
# 시작 출력 0 V. 전파 지연만 기본 25 ns 대신 25 µs (C_out = 1 µF)로 두고 주파수도 1000배 낮춘다 (식은 시간 척도에
# 무관하다). 까닭: BDF 최소 걸음은 16 eps(max(|t|, 1)) ≈ 3.6e-15 s라 ns 척도에서 rtol 1e-10의 첫 걸음을 받지 못한다.
# 0.6 ms, 기록 300 구간.
# - U1: X = 2.5 + 4 sin(2π 5 kHz t) (V_g가 두 레일에서 잘림), J에 1 kΩ 부하. 기록: v_J.
# - U2: X = 1 (원천 4 V), J는 20 Ω을 거쳐 외부 원천 9 sin(2π 5 kHz t) → 두 보호 다이오드가 켜진다.
#       기록: v_J, 외부 원천에서 J 쪽으로 흐르는 전류.
#
# 기준해는 블록 코드와 따로 쓴 출력 마디 식
#   C_out dv/dt = (v_s − v)/R_out − i_load + i_D(V₋ − v) − i_D(v − V₊),   v_s = V₊ + V₋ − clamp(X, V₋, V₊)
#   i_D(x) = G_off x (x ≤ V_f),  (x − V_f)/R_on + G_off V_f (x > V_f)
# 를 NuriODE DOPRI5 (rtol 1e-12)로 기록 점 사이마다 푼 것이다.
module ElectricalPushPullOutputFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export PUSH_PULL_CASE_NAMES, PUSH_PULL_CASES, push_pull_case_system, push_pull_reference_outputs,
    push_pull_relative_error

const PUSH_PULL_CASE_NAMES = ("U1", "U2")
const PUSH_PULL_CASES = Dict(name => (stop_s=6e-4, steps=300) for name in PUSH_PULL_CASE_NAMES)

const FREQUENCY_HZ = 5e3
const DELAY_S = 25e-6
const RAILS_V = (0.0, 5.0)
const OUTPUT_OHM = 25.0
const OUTPUT_F = DELAY_S / OUTPUT_OHM
const DIODE = (forward_V=0.6, on_Ohm=5.0, off_S=1e-8)
const LOAD_OHM = 1e3
const EXTERNAL = (amplitude_V=9.0, Ohm=20.0)

"""
    push_pull_case_system(name)

시험 모델의 BlockSystem이다. 회로망 블록 이름은 "net"이고 입력 1은 X다.
"""
function push_pull_case_system(name)
    network = PhysicalNetwork()
    system = BlockSystem()
    add_component!(network, "output", PushPullOutput(; propagation_delay_s=DELAY_S), "j")
    add_component!(network, "voltage", VoltageSensor(), "j", "ground")
    if name == "U1"
        add_component!(network, "load", Resistor(; resistance_Ohm=LOAD_OHM), "j", "ground")
        add_block!(system, "input", SineWave(; amplitude=4, bias=2.5, frequency_Hz=FREQUENCY_HZ))
    else
        add_component!(network, "external", WaveformVoltageSource(SineWaveform(; amplitude=EXTERNAL.amplitude_V,
            frequency_Hz=FREQUENCY_HZ)), "e", "ground")
        add_component!(network, "current", CurrentSensor(), "e", "m")
        add_component!(network, "line", Resistor(; resistance_Ohm=EXTERNAL.Ohm), "m", "j")
        add_block!(system, "input", Constant(1.0))
    end
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("input", 1), ("net", 1))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해

function diode_current(voltage_V)
    if voltage_V <= DIODE.forward_V
        return DIODE.off_S * voltage_V
    end
    return (voltage_V - DIODE.forward_V) / DIODE.on_Ohm + DIODE.off_S * DIODE.forward_V
end

input_signal(name, t) = name == "U1" ? 2.5 + 4 * sin(2pi * FREQUENCY_HZ * t) : 1.0
external_V(t) = EXTERNAL.amplitude_V * sin(2pi * FREQUENCY_HZ * t)

function node_rate(name, v, t)
    source_V = RAILS_V[2] + RAILS_V[1] - clamp(input_signal(name, t), RAILS_V[1], RAILS_V[2])
    current_A = (source_V - v) / OUTPUT_OHM
    current_A += diode_current(RAILS_V[1] - v) - diode_current(v - RAILS_V[2])
    if name == "U1"
        current_A -= v / LOAD_OHM
    else
        current_A += (external_V(t) - v) / EXTERNAL.Ohm
    end
    return current_A / OUTPUT_F
end

function record(name, v, t)
    if name == "U1"
        return [v]
    end
    return [v, (external_V(t) - v) / EXTERNAL.Ohm]
end

# U1에서 X = 0 또는 5가 되는 시각 (sin = ∓0.625) 가운데 (start, stop) 안의 것.
function clamp_kinks(name, start_s, stop_s)
    kinks = Float64[]
    if name != "U1"
        return kinks
    end
    period_s = 1 / FREQUENCY_HZ
    angle = asin(0.625)
    phases = (angle, pi - angle, pi + angle, 2pi - angle)
    for cycle in 0:ceil(Int, stop_s / period_s)
        for phase in phases
            time_s = (cycle + phase / 2pi) * period_s
            if start_s < time_s < stop_s
                push!(kinks, time_s)
            end
        end
    end
    return sort(kinks)
end

function push_pull_reference_outputs(name, times_s)
    function rhs!(dx, x, t)
        dx[1] = node_rate(name, x[1], t)
        return nothing
    end
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    state = [0.0]
    values = reduce(hcat, [record(name, state[1], times_s[1])])
    for k in 2:length(times_s)
        # 입력이 레일에서 잘리기 시작·끝나는 시각 (꺾임)에서 적분을 끊는다.
        points_s = vcat(times_s[k - 1], clamp_kinks(name, times_s[k - 1], times_s[k]), times_s[k])
        for j in 2:length(points_s)
            problem = ODEProblem(rhs!, state, (points_s[j - 1], points_s[j]))
            state = solve_ode(problem, method).x[:, end]
        end
        values = hcat(values, record(name, state[1], times_s[k]))
    end
    return values
end

# 출력마다 따로 최대 크기로 나눈 상대 오차의 최댓값.
function push_pull_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
