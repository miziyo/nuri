# 작업 311t: Tap-Changing Transformer의 시험 모델과 기준해를 만든다 (블록 코드와 따로 씀).
#
# 공통 (PC Simscape 측정과 같은 값): n₀ = 2, L_p 3 mH, L_s 0.5 mH, R_m 900 Ω, L_m 0.8 H, R_p 0.7 Ω, R_s 0.11 Ω,
# G_p 1 mS, G_s 4 mS, 탭당 4 %, 문턱 0.5. 1차는 230 V 실효 60 Hz 이상 사인 전압원, 2차는 부하 10 Ω. 0.2 s, 기록 600 구간.
# - T1: 탭 1차, 시작 0, 범위 −5~3, c = 0.3 + 0.6 sin(2π 25 t) (+0.5를 주기마다 위로 넘음 → 3에서 멈춤).
# - T2: 탭 2차, 시작 1, 범위 −2~5, c = −0.25 − 0.6 sin(2π 25 t) (−0.5를 주기마다 아래로 넘음 → −2에서 멈춤).
# 기록 (출력 순서): 1차 전원 전류, 2차 전압.
# 기준해: 상태 (L_p, L_m, L_s 전류)의 선형 상미분 방정식을 탭이 바뀌는 시각 (c의 교차 시각, 닫힌 식)으로 나눠
# NuriODE DOPRI5 (rtol 1e-12)로 푼다. 같은 등가 회로로 단자 어드미턴스도 만든다 (Simscape 측정과 비교).
module ElectricalTapChangingTransformerFixtures

using NuriNetwork
using NuriSystem
using NuriODE: DormandPrince, ODEProblem, solve_ode

export TAP_CHANGING_CASE_NAMES, TAP_CHANGING_CASES, tap_changing_case_system, tap_changing_reference_outputs,
    tap_changing_relative_error, tap_changing_admittance, tap_changing_block

const TAP_CHANGING_CASE_NAMES = ("T1", "T2")
const TAP_CHANGING_CASES = Dict(name => (stop_s=0.2, steps=600) for name in TAP_CHANGING_CASE_NAMES)
const VALUES = (n0=2.0, Lp=3e-3, Ls=5e-4, Rm=900.0, Lm=0.8, Rp=0.7, Rs=0.11, Gp=1e-3, Gs=4e-3, delta=4.0)
const SOURCE_PEAK_V = 230 * sqrt(2)
const FREQ = 60.0
const LOAD_OHM = 10.0
const CONTROL_HZ = 25.0
const THRESHOLD = 0.5

case_setup(name) = name == "T1" ? (side=:primary, start=0, low=-5, high=3, bias=0.3, amplitude=0.6) :
    (side=:secondary, start=1, low=-2, high=5, bias=-0.25, amplitude=-0.6)

"""
    tap_changing_block(side; initial_tap=0, minimum_tap=-5, maximum_tap=5)

공통 값의 블록이다.
"""
tap_changing_block(side; initial_tap=0, minimum_tap=-5, maximum_tap=5) = TapChangingTransformer(;
    turns_ratio=VALUES.n0, primary_leakage_inductance_H=VALUES.Lp, secondary_leakage_inductance_H=VALUES.Ls,
    core_loss_resistance_Ohm=VALUES.Rm, magnetizing_inductance_H=VALUES.Lm, primary_resistance_Ohm=VALUES.Rp,
    secondary_resistance_Ohm=VALUES.Rs, primary_leakage_conductance_S=VALUES.Gp,
    secondary_leakage_conductance_S=VALUES.Gs, tap_location=side, minimum_tap=minimum_tap, maximum_tap=maximum_tap,
    change_per_tap_percent=VALUES.delta, control_threshold=THRESHOLD, initial_tap=initial_tap)

"""
    tap_changing_case_system(name)

시험 모델의 BlockSystem이다. 회로망 블록 이름은 "net", 제어 신호 블록은 "control"이다.
"""
function tap_changing_case_system(name)
    setup = case_setup(name)
    network = PhysicalNetwork()
    add_component!(network, "source", WaveformVoltageSource(SineWaveform(; amplitude=SOURCE_PEAK_V, frequency_Hz=FREQ)),
        "s", "ground")
    add_component!(network, "current", CurrentSensor(), "s", "p")
    add_component!(network, "transformer", tap_changing_block(setup.side; initial_tap=setup.start,
        minimum_tap=setup.low, maximum_tap=setup.high), "p", "ground", "q", "ground")
    add_component!(network, "load", Resistor(; resistance_Ohm=LOAD_OHM), "q", "ground")
    add_component!(network, "voltage", VoltageSensor(), "q", "ground")
    system = BlockSystem()
    add_block!(system, "control", SineWave(; amplitude=setup.amplitude, bias=setup.bias, frequency_Hz=CONTROL_HZ))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("control", 1), ("net", 1))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해

function circuit_values(side, tap)
    f = 1 + VALUES.delta * tap / 100
    if side === :primary
        return (n=VALUES.n0 * f, Rp=VALUES.Rp * f, Lp=VALUES.Lp * f^2, Rm=VALUES.Rm * f^2, Lm=VALUES.Lm * f^2,
            Rs=VALUES.Rs, Ls=VALUES.Ls)
    end
    return (n=VALUES.n0 / f, Rp=VALUES.Rp, Lp=VALUES.Lp, Rm=VALUES.Rm, Lm=VALUES.Lm, Rs=VALUES.Rs * f,
        Ls=VALUES.Ls * f^2)
end

"""
    tap_changing_admittance(side, tap, frequency_Hz)

단자 (1+, 1−, 2+, 2−) 어드미턴스 행렬 Y [S] (단자로 들어가는 전류 / 단자 전압)이다.
"""
function tap_changing_admittance(side, tap, frequency_Hz)
    c = circuit_values(side, tap)
    omega = 2pi * frequency_Hz
    primary_Z = c.Rp + im * omega * c.Lp
    core_Z = 1 / (1 / c.Rm + 1 / (im * omega * c.Lm))
    secondary_Z = c.Rs + im * omega * c.Ls
    Y = zeros(ComplexF64, 2, 2)
    for (column, (v1, v2)) in enumerate(((1.0, 0.0), (0.0, 1.0)))
        core_V = (v1 / primary_Z + v2 / (c.n * secondary_Z)) / (1 / primary_Z + 1 / core_Z + 1 / (c.n^2 * secondary_Z))
        Y[1, column] = (v1 - core_V) / primary_Z + VALUES.Gp * v1
        Y[2, column] = -(core_V / c.n - v2) / secondary_Z + VALUES.Gs * v2
    end
    return [Y[1, 1] -Y[1, 1] Y[1, 2] -Y[1, 2]; -Y[1, 1] Y[1, 1] -Y[1, 2] Y[1, 2];
        Y[2, 1] -Y[2, 1] Y[2, 2] -Y[2, 2]; -Y[2, 1] Y[2, 1] -Y[2, 2] Y[2, 2]]
end

# 탭이 바뀌는 시각: T1은 c가 +0.5를 위로 (sin = 1/3, 오르는 쪽), T2는 −0.5를 아래로 (sin = 5/12, 오르는 쪽) 넘을 때.
function switch_times(name, stop_s)
    setup = case_setup(name)
    level = (sign(setup.amplitude) * THRESHOLD - setup.bias) / setup.amplitude
    omega = 2pi * CONTROL_HZ
    return [(asin(level) + 2pi * k) / omega for k in 0:100 if (asin(level) + 2pi * k) / omega < stop_s]
end

function tap_changing_reference_outputs(name, times_s)
    times_s = collect(times_s)
    setup = case_setup(name)
    # T1은 위로 넘어 +1, T2는 아래로 넘어 −1.
    step = setup.amplitude > 0 ? 1 : -1
    switches = switch_times(name, times_s[end])
    tap = Ref(setup.start)
    function rhs!(dx, x, t)
        c = circuit_values(setup.side, tap[])
        secondary_V = x[3] / (VALUES.Gs + 1 / LOAD_OHM)
        core_V = c.Rm * (x[1] - x[2] - x[3] / c.n)
        dx[1] = (SOURCE_PEAK_V * sin(2pi * FREQ * t) - c.Rp * x[1] - core_V) / c.Lp
        dx[2] = core_V / c.Lm
        dx[3] = (core_V / c.n - c.Rs * x[3] - secondary_V) / c.Ls
        return nothing
    end
    record(x, t) = [x[1] + VALUES.Gp * SOURCE_PEAK_V * sin(2pi * FREQ * t), x[3] / (VALUES.Gs + 1 / LOAD_OHM)]
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-12)
    state = zeros(3)
    values = reshape(record(state, times_s[1]), :, 1)
    next_switch = 1
    for k in 2:length(times_s)
        t = times_s[k - 1]
        while next_switch <= length(switches) && switches[next_switch] <= times_s[k]
            if switches[next_switch] > t
                state = solve_ode(ODEProblem(rhs!, state, (t, switches[next_switch])), method).x[:, end]
                t = switches[next_switch]
            end
            tap[] = clamp(tap[] + step, setup.low, setup.high)
            next_switch += 1
        end
        if times_s[k] > t
            state = solve_ode(ODEProblem(rhs!, state, (t, times_s[k])), method).x[:, end]
        end
        values = hcat(values, record(state, times_s[k]))
    end
    return values
end

# 출력마다 따로 최대 크기로 나눈 상대 오차의 최댓값.
function tap_changing_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
