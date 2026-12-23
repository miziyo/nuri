# 작업 311r: Earthing Transformer의 시험 모델과 기준해를 만든다 (블록 코드와 따로 씀).
#
# 공통: S = 10 kVA, 400 V, 60 Hz. 불평형 접지 사인 전압원 (상 진폭 400·√(2/3)·(1, 0.8, 0.6))을 상마다 전류 센서를 거쳐
# a, b, c에 잇고, 중성점 n은 저항 R_n = 0.5 V²/S로 접지한다. 0.05 s, 기록 300 구간.
# - E1: pu (R_w 0.01, X_l 0.3, R_m 500, X_m 500).
# - E2: SI (R_w 0.5 Ω, L_l 0.01 H, R_m 2000 Ω, L_m 3 H).
# 기록 (출력 순서): 선전류 i_a, i_b, i_c (전원 → 변압기), 중성점 전압 v_n.
# 기준해: 자기 회로 (반권선 6 + 맴돌이 고리 3)에서 고리 인덕턴스 행렬을 수치로 세우고 L di/dt = v(i, t)를
# NuriODE DOPRI5 (rtol 1e-12)로 푼다. 같은 행렬로 단자 어드미턴스 Y(jω)도 만든다 (Simscape 측정과 비교).
module ElectricalEarthingTransformerFixtures

using LinearAlgebra
using NuriNetwork
using NuriSystem
using NuriODE: DormandPrince, ODEProblem, solve_ode

export EARTHING_CASE_NAMES, EARTHING_CASES, earthing_case_system, earthing_reference_outputs, earthing_relative_error,
    earthing_admittance, EARTHING_ADMITTANCE_CASES

const EARTHING_CASE_NAMES = ("E1", "E2")
const EARTHING_CASES = Dict(name => (stop_s=0.05, steps=300) for name in EARTHING_CASE_NAMES)
const POWER, VOLTAGE, FREQ = 10e3, 400.0, 60.0
const OMEGA = 2pi * FREQ
const BASE = VOLTAGE^2 / POWER
const AMPLITUDES = (1.0, 0.8, 0.6)
const PHASES = (0.0, -2pi / 3, 2pi / 3)
const NEUTRAL_OHM = 0.5 * BASE
# Simscape 측정 사례 (benchmarks/data/simscape_lib_electrical_earthing_transformer_admittance.csv)의 SI 값
# (R_w [Ω], L_l [H], R_m [Ω], L_m [H]).
const EARTHING_ADMITTANCE_CASES = Dict(
    "pu" => (0.01BASE, 0.3BASE / OMEGA, 500BASE, 500BASE / OMEGA),
    "pu_low_Rm" => (0.01BASE, 0.3BASE / OMEGA, 100BASE, 500BASE / OMEGA),
    "pu_low_Xm" => (0.01BASE, 0.3BASE / OMEGA, 500BASE, 100BASE / OMEGA),
    "si" => (0.5, 0.01, 2000.0, 3.0))

case_values(name) = name == "E1" ? EARTHING_ADMITTANCE_CASES["pu"] : EARTHING_ADMITTANCE_CASES["si"]

function transformer_block(name)
    if name == "E1"
        return EarthingTransformer(; rated_power_VA=POWER, rated_voltage_V=VOLTAGE, rated_frequency_Hz=FREQ,
            zero_sequence_resistance_pu=0.01, zero_sequence_reactance_pu=0.3, magnetizing_resistance_pu=500,
            magnetizing_reactance_pu=500)
    end
    return EarthingTransformer(; rated_power_VA=POWER, rated_voltage_V=VOLTAGE, rated_frequency_Hz=FREQ, units=:si,
        zero_sequence_resistance_Ohm=0.5, zero_sequence_inductance_H=0.01, magnetizing_resistance_Ohm=2000,
        magnetizing_inductance_H=3)
end

source_voltage(k, t) = VOLTAGE * sqrt(2 / 3) * AMPLITUDES[k] * sin(OMEGA * t + PHASES[k])

"""
    earthing_case_system(name)

시험 모델의 BlockSystem이다. 회로망 블록 이름은 "net"이다.
"""
function earthing_case_system(name)
    network = PhysicalNetwork()
    for (k, phase) in enumerate(("a", "b", "c"))
        add_component!(network, "source_$phase", WaveformVoltageSource(SineWaveform(;
            amplitude=VOLTAGE * sqrt(2 / 3) * AMPLITUDES[k], frequency_Hz=FREQ, phase_rad=PHASES[k])),
            "s$phase", "ground")
        add_component!(network, "current_$phase", CurrentSensor(), "s$phase", "p$phase")
    end
    add_component!(network, "transformer", transformer_block(name), "pa", "pb", "pc", "pn")
    add_component!(network, "neutral", Resistor(; resistance_Ohm=NEUTRAL_OHM), "pn", "ground")
    add_component!(network, "voltage_n", VoltageSensor(), "pn", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해

# 자기 회로망을 풀어 원천 가지 (권선) 자속 φ = P F를 주는 P를 만든다.
# 가지: (a, b, 릴럭턴스) 또는 (a, b, :source, s). 마디 0은 기준 (아래 요크).
function flux_matrix(node_count, branches, source_count)
    n = node_count + source_count
    A = zeros(n, n)
    B = zeros(n, source_count)
    for branch in branches
        a, b = branch[1], branch[2]
        if branch[3] === :source
            row = node_count + branch[4]
            for (x, sign) in ((a, 1.0), (b, -1.0))
                if x > 0
                    A[x, row] += sign
                    A[row, x] += sign
                end
            end
            B[row, branch[4]] = 1
        else
            g = 1 / branch[3]
            for (x, y) in ((a, b), (b, a))
                if x > 0
                    A[x, x] += g
                    if y > 0
                        A[x, y] -= g
                    end
                end
            end
        end
    end
    return (A \ B)[(node_count + 1):end, :]
end

"""
    loop_matrices(winding_resistance_Ohm, leakage_H, magnetizing_resistance_Ohm, magnetizing_H)

고리 (상 a, b, c 전류, 맴돌이 고리 3)의 인덕턴스 행렬 L과 저항 r을 돌려준다.
"""
function loop_matrices(winding_resistance_Ohm, leakage_H, magnetizing_resistance_Ohm, magnetizing_H)
    n = VOLTAGE / sqrt(3)
    leakage_reluctance = 2n^2 / leakage_H
    magnetizing_reluctance = 9n^2 / magnetizing_H
    conductance_S = 9n^2 / magnetizing_resistance_Ohm
    # 마디: t_k = k, x_k = 3 + k, d_k = 6 + k. 원천: (+) 반권선 k, (−) 반권선 3 + k (다리 k+1), 맴돌이 6 + k.
    branches = Any[]
    for k in 1:3
        next = mod1(k + 1, 3)
        push!(branches, (k, 3 + k, :source, k), (3 + next, 0, :source, 3 + k), (3 + k, k, leakage_reluctance),
            (0, 3 + k, leakage_reluctance), (k, 6 + k, magnetizing_reluctance), (6 + k, next, :source, 6 + k))
    end
    P = flux_matrix(9, branches, 9)
    N = Diagonal(vcat(fill(n, 6), ones(3)))
    half_L = -N * P * N
    # 반권선 전류: (+) 반권선 = i_k, (−) 반권선 = −i_k.
    C = zeros(9, 6)
    for k in 1:3
        C[k, k] = 1
        C[3 + k, k] = -1
        C[6 + k, 3 + k] = 1
    end
    return C' * half_L * C, vcat(fill(winding_resistance_Ohm, 3), fill(1 / conductance_S, 3))
end

"""
    earthing_admittance(values, frequency_Hz)

단자 (a, b, c, n) 어드미턴스 행렬 Y [S] (단자로 들어가는 전류 / 단자 전압)이다. values는 (R_w, L_l, R_m, L_m)이다.
"""
function earthing_admittance(values, frequency_Hz)
    L, r = loop_matrices(values...)
    phase_Y = inv(Diagonal(r) + im * 2pi * frequency_Hz * L)[1:3, 1:3]
    ones3 = ones(3)
    return [phase_Y -phase_Y * ones3; -(ones3' * phase_Y) ones3' * phase_Y * ones3]
end

function earthing_reference_outputs(name, times_s)
    times_s = collect(times_s)
    L, r = loop_matrices(case_values(name)...)
    factor = lu(L)
    function voltages(i, t)
        neutral_V = NEUTRAL_OHM * sum(i[1:3])
        v = -r .* i
        for k in 1:3
            v[k] += source_voltage(k, t) - neutral_V
        end
        return v, vcat(i[1:3], neutral_V)
    end
    function rhs!(di, i, t)
        di .= factor \ voltages(i, t)[1]
        return nothing
    end
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-12)
    state = zeros(6)
    values = reshape(voltages(state, times_s[1])[2], :, 1)
    for k in 2:length(times_s)
        state = solve_ode(ODEProblem(rhs!, state, (times_s[k - 1], times_s[k])), method).x[:, end]
        values = hcat(values, voltages(state, times_s[k])[2])
    end
    return values
end

# 출력마다 따로 최대 크기로 나눈 상대 오차의 최댓값.
function earthing_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
