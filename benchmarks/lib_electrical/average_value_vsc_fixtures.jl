# 작업 311x: Average-Value Voltage Source Converter (Three-Phase)의 시험 모델과 기준해를 만든다 (블록 코드와 따로 씀).
#
# PC Simscape 측정 (benchmarks/matlab/lib_electrical_311x_probe.m)과 같은 설정: 직류 400 V 전압원 + 직렬 1 Ω (− 접지),
# 상마다 부하 R (10, 15, 25 Ω) + 10 mH를 접지로. 변조파 m_k = A μ(t) sin(2π 60 t − (k − 1) 2π/3),
# μ = 0.5 (t < 40 ms), 0.9 (t > 60 ms), 그 사이 직선. 0.1 s, 기록 1000 구간.
# - V1: 손실 고정 (1 W), A = 1. V2: 손실 계수식 (기본 계수), A = 1.5 (±1에서 잘림).
# 기록 (출력 순서): V_dc, I_dc, v_a, v_b, v_c (접지 기준), i_a, i_b, i_c (변환기에서 나감).
# 기준해: 중성점 누설 (1e-6 S)을 0으로 두면 Σ i_k = 0이고 v_0 = (Σ R_k i_k − Σ e_k)/3, e_k = m_k V_dc/2.
# 직류 쪽 V_dc는 V_dc² − (400 − k_s I − Σ m_k i_k/2) V_dc + (P_fixed + k_c1 I + k_c2 I²) = 0의 큰 근이다.
# 상태 i_a, i_b를 NuriODE DOPRI5 (rtol 1e-12)로 푼다 (자르기 꺾임이 있어 기록 점 사이마다 다시 시작).
module ElectricalAverageValueVSCFixtures

using NuriNetwork
using NuriSystem
using NuriODE: DormandPrince, ODEProblem, solve_ode

export AVERAGE_VSC_CASE_NAMES, AVERAGE_VSC_CASES, AVERAGE_VSC_CSV_NAMES, average_vsc_case_system, average_vsc_reference,
    average_vsc_relative_error

const AVERAGE_VSC_CASE_NAMES = ("V1", "V2")
const AVERAGE_VSC_CASES = Dict(name => (stop_s=0.1, steps=1000) for name in AVERAGE_VSC_CASE_NAMES)
const AVERAGE_VSC_CSV_NAMES = Dict("V1" => "fixed", "V2" => "coefficients")
const SOURCE_V, SOURCE_OHM = 400.0, 1.0
const LOADS_OHM = (10.0, 15.0, 25.0)
const LOAD_H = 1e-2
const FREQ = 60.0
const SHIFTS = (0.0, -2pi / 3, 2pi / 3)
const PFIXED, KS, KC1, KC2 = 1.0, 0.01, 1.7, 0.01

gain(name) = name == "V2" ? 1.5 : 1.0
magnitude(t) = 0.5 + 0.4 * clamp((t - 0.04) / 0.02, 0.0, 1.0)
modulation(name, k, t) = gain(name) * magnitude(t) * sin(2pi * FREQ * t + SHIFTS[k])

"""
    average_vsc_case_system(name)

시험 모델의 BlockSystem이다. 회로망 블록 이름은 "net"이다.
"""
function average_vsc_case_system(name)
    network = PhysicalNetwork()
    add_component!(network, "source", WaveformVoltageSource(ConstantWaveform(SOURCE_V)), "s", "ground")
    add_component!(network, "source_R", Resistor(; resistance_Ohm=SOURCE_OHM), "s", "d")
    add_component!(network, "dc_voltage", VoltageSensor(), "p", "ground")
    add_component!(network, "dc_current", CurrentSensor(), "d", "p")
    converter = AverageValueVoltageSourceConverterThreePhase(; losses=name == "V2" ? :coefficients : :fixed)
    add_component!(network, "converter", converter, "a", "b", "c", "p", "ground")
    for (k, phase) in enumerate(("a", "b", "c"))
        add_component!(network, "voltage_$phase", VoltageSensor(), phase, "ground")
    end
    for (k, phase) in enumerate(("a", "b", "c"))
        add_component!(network, "current_$phase", CurrentSensor(), phase, "l$phase")
        add_component!(network, "load_R_$phase", Resistor(; resistance_Ohm=LOADS_OHM[k]), "l$phase", "m$phase")
        add_component!(network, "load_L_$phase", Inductor(; inductance_H=LOAD_H), "m$phase", "ground")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    # μ(t) = 0.5 + 20 (t − 0.04)⁺ − 20 (t − 0.06)⁺, m_k = A μ sin(...).
    add_block!(system, "base", Constant(0.5))
    add_block!(system, "rise", Ramp(; slope=20, start_time_s=0.04))
    add_block!(system, "stop", Ramp(; slope=20, start_time_s=0.06))
    add_block!(system, "magnitude", Sum([1, 1, -1]))
    connect!(system, ("base", 1), ("magnitude", 1))
    connect!(system, ("rise", 1), ("magnitude", 2))
    connect!(system, ("stop", 1), ("magnitude", 3))
    for k in 1:3
        add_block!(system, "carrier$k", SineWave(; amplitude=gain(name), frequency_Hz=FREQ, phase_rad=SHIFTS[k]))
        add_block!(system, "modulation$k", Product(2))
        connect!(system, ("magnitude", 1), ("modulation$k", 1))
        connect!(system, ("carrier$k", 1), ("modulation$k", 2))
        connect!(system, ("modulation$k", 1), ("net", k))
    end
    return system
end

# 상태 (i_a, i_b)에서 [V_dc, I_dc, v_a, v_b, v_c, i_a, i_b, i_c]와 di/dt.
function average_vsc_point(name, x, t)
    currents = [x[1], x[2], -x[1] - x[2]]
    m = [clamp(modulation(name, k, t), -1.0, 1.0) for k in 1:3]
    if name == "V2"
        mean = sum(currents) / 3
        rms = sqrt(sum((currents .- mean) .^ 2) / 3)
        linear = SOURCE_V - SOURCE_OHM * KS * rms - SOURCE_OHM * sum(m .* currents) / 2
        constant = SOURCE_OHM * (PFIXED + KC1 * rms + KC2 * rms^2)
    else
        linear = SOURCE_V - SOURCE_OHM * sum(m .* currents) / 2
        constant = SOURCE_OHM * PFIXED
    end
    # V_dc = 400 − R I_dc, I_dc V_dc = P_out + P_loss → V_dc² − b V_dc + R c = 0.
    dc_V = (linear + sqrt(linear^2 - 4constant)) / 2
    dc_A = (SOURCE_V - dc_V) / SOURCE_OHM
    emf = m .* dc_V ./ 2
    neutral = (sum(LOADS_OHM .* currents) - sum(emf)) / 3
    voltages = emf .+ neutral
    rates = (voltages .- LOADS_OHM .* currents) ./ LOAD_H
    return vcat(dc_V, dc_A, voltages, currents), rates
end

"""
    average_vsc_reference(name, times_s)

시각마다 [V_dc, I_dc, v_a, v_b, v_c, i_a, i_b, i_c]를 쌓은 행렬이다.
"""
function average_vsc_reference(name, times_s)
    function rhs!(dx, x, t)
        _, rates = average_vsc_point(name, x, t)
        dx[1] = rates[1]
        dx[2] = rates[2]
        return nothing
    end
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    state = zeros(2)
    values = reshape(average_vsc_point(name, state, times_s[1])[1], :, 1)
    for k in 2:length(times_s)
        state = solve_ode(ODEProblem(rhs!, state, (times_s[k - 1], times_s[k])), method).x[:, end]
        values = hcat(values, average_vsc_point(name, state, times_s[k])[1])
    end
    return values
end

# 출력마다 따로 최대 크기로 나눈 상대 오차의 최댓값.
function average_vsc_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
