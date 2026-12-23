# 작업 311x: 3상 변압기 (2권선·3권선) 포화 선택지의 시험 모델과 기준해를 만든다 (블록 코드와 따로 씀).
#
# PC Simscape 측정 (benchmarks/matlab/lib_electrical_311x_probe.m)과 같은 설정: 311p X1·311q W1 모델 (10 kVA, 60 Hz,
# 400/200(/100) V, Yg 결선, 누설 0.02 pu, R_m 100 pu, X_0 0.5 pu, 권선 저항 0.01 pu)에서 부하를 떼고 포화 (기본 표
# i = [0, .002, 1, 2] pu, φ = [0, 1.2, 1.5, 1.51] pu)를 켠다. 1차 상 전압은 배율·400·√(2/3)·sin(ωt + (0, −120°, 120°)).
# - S1·S2: 2권선 3다리, 배율 1.0·1.3. S3·S4: 2권선 5다리, 1.0·1.3. S5: 3권선 3다리, 1.3.
# 0.1 s, 기록 1000 구간. 기록 (출력 순서): 1차 선전류 i_a1, i_b1, i_c1 (전원 → 변압기), 2차 상 전압 v_a2, v_b2, v_c2.
# 기준해: 2차 (3차)가 열려 있으면 그 누설 가지에는 자속이 없다. 상태는 다리 자속 φ_k와 1차 권선 자속 ψ_k (= φ_k + 누설 자속)다.
#   i_k = R_l1 (ψ_k − φ_k)/n₁,  dψ_k/dt = (v_k − r i_k)/n₁,
#   G dφ_k/dt + G₀ Σ dφ_j/dt = n₁ i_k − F(φ_k) − F₀(Σφ_j)   (G = n₁²/R_m, 맴돌이 고리),
#   F(φ) = n₁ i_b 표(φ/φ_b) (선형 보간, 끝 구간 기울기 연장, 원점 대칭), i_b = √2 (S/3)/V_w1, φ_b = √2 V_w1/(ω n₁).
#   3다리: F₀ = R₀ φ (R₀ = n₁²/(3(L₀ − L_p))), G₀ = 0. 5다리: F₀ = F (같은 표), G₀ = G (귀환 다리 맴돌이 고리).
#   2차 상 전압 v_2k = n₂ dφ_k/dt. NuriODE DOPRI5 (rtol 1e-12)로 기록 점 사이마다 푼다.
module ElectricalTransformerSaturationFixtures

using LinearAlgebra
using NuriNetwork
using NuriSystem
using NuriODE: DormandPrince, ODEProblem, solve_ode

export SATURATION_CASE_NAMES, SATURATION_CASES, SATURATION_CSV_NAMES, saturation_case_system, saturation_reference,
    saturation_relative_error

const SATURATION_CASE_NAMES = ("S1", "S2", "S3", "S4", "S5")
const SATURATION_CASES = Dict(name => (stop_s=0.1, steps=1000) for name in SATURATION_CASE_NAMES)
const SATURATION_CSV_NAMES = Dict("S1" => "two_winding_transformer_saturation_three_limb_100",
    "S2" => "two_winding_transformer_saturation_three_limb_130", "S3" => "two_winding_transformer_saturation_five_limb_100",
    "S4" => "two_winding_transformer_saturation_five_limb_130",
    "S5" => "three_winding_transformer_saturation_three_limb_130")
const POWER, FREQ = 10e3, 60.0
const OMEGA = 2pi * FREQ
const VOLTAGES = (400.0, 200.0, 100.0)
const LEAK_PU, LM_PU, RM_PU, R_PU, X0_PU = 0.02, 50.0, 100.0, 0.01, 0.5
const PHASES = (0.0, -2pi / 3, 2pi / 3)
const TABLE_I = [0, 0.002, 1, 2]
const TABLE_PHI = [0, 1.2, 1.5, 1.51]

scale(name) = name in ("S1", "S3") ? 1.0 : 1.3
five_limb(name) = name in ("S3", "S4")
three_winding(name) = name == "S5"

function transformer_block(name)
    common = (; rated_power_VA=POWER, rated_frequency_Hz=FREQ, winding1=:wye_grounded, primary_voltage_V=VOLTAGES[1],
        winding2=:wye_grounded, secondary_voltage_V=VOLTAGES[2], core=five_limb(name) ? :five_limb : :three_limb,
        leakage=true, primary_leakage_pu=LEAK_PU, secondary_leakage_pu=LEAK_PU, magnetizing_resistance=true,
        magnetizing_resistance_pu=RM_PU, magnetizing_reactance=true, magnetizing_reactance_pu=LM_PU,
        zero_sequence_reactance_pu=X0_PU, saturation=true)
    if three_winding(name)
        return ThreeWindingTransformerThreePhase(; common..., winding3=:wye_grounded, tertiary_voltage_V=VOLTAGES[3],
            tertiary_leakage_pu=LEAK_PU)
    end
    return TwoWindingTransformerThreePhase(; common...)
end

source_voltage(name, k, t) = scale(name) * VOLTAGES[1] * sqrt(2 / 3) * sin(OMEGA * t + PHASES[k])

"""
    saturation_case_system(name)

시험 모델의 BlockSystem이다. 회로망 블록 이름은 "net"이다. 2차 (3차)는 열려 있다.
"""
function saturation_case_system(name)
    network = PhysicalNetwork()
    for (k, phase) in enumerate(("a", "b", "c"))
        add_component!(network, "source_$phase", WaveformVoltageSource(SineWaveform(;
            amplitude=scale(name) * VOLTAGES[1] * sqrt(2 / 3), frequency_Hz=FREQ, phase_rad=PHASES[k])), "s$phase", "ground")
        add_component!(network, "current_$phase", CurrentSensor(), "s$phase", "p$phase")
    end
    nodes = ["pa", "pb", "pc", "qa", "qb", "qc"]
    if three_winding(name)
        append!(nodes, ["ra", "rb", "rc"])
    end
    add_component!(network, "transformer", transformer_block(name), nodes...)
    for phase in ("a", "b", "c")
        add_component!(network, "voltage_$phase", VoltageSensor(), "q$phase", "ground")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해

# 표 (양수, 원점 대칭으로 펼침)의 선형 보간, 끝 구간 기울기 연장.
function table_interpolate(x_table, y_table, x)
    xs = vcat(-reverse(x_table[2:end]), x_table)
    ys = vcat(-reverse(y_table[2:end]), y_table)
    k = clamp(searchsortedlast(xs, x), 1, length(xs) - 1)
    return ys[k] + (ys[k + 1] - ys[k]) / (xs[k + 1] - xs[k]) * (x - xs[k])
end

"""
    saturation_reference(name, times_s)

시각마다 [i_a1, i_b1, i_c1, v_a2, v_b2, v_c2, φ_a, φ_b, φ_c (Wb)]를 쌓은 행렬이다.
"""
function saturation_reference(name, times_s)
    times_s = collect(times_s)
    n1 = VOLTAGES[1] / sqrt(3)
    n2 = VOLTAGES[2] / sqrt(3)
    base1 = n1^2 / (POWER / 3)
    resistance = R_PU * base1
    leakage_H = LEAK_PU * base1 / OMEGA
    leakage_reluctance = n1^2 / leakage_H
    eddy = n1^2 / (RM_PU * base1)
    current_base = sqrt(2) * (POWER / 3) / n1
    flux_base = sqrt(2) * n1 / (OMEGA * n1)
    limb_mmf(flux) = n1 * current_base * table_interpolate(TABLE_PHI, TABLE_I, flux / flux_base)
    zero_reluctance = n1^2 / (3 * (X0_PU * base1 / OMEGA - leakage_H))
    zero_mmf(flux) = five_limb(name) ? limb_mmf(flux) : zero_reluctance * flux
    zero_eddy = five_limb(name) ? eddy : 0.0
    coupling = eddy * I(3) + zero_eddy * ones(3, 3)
    currents(x) = leakage_reluctance .* (x[4:6] .- x[1:3]) ./ n1
    function rates(x, t)
        i = currents(x)
        total = sum(x[1:3])
        drive = [n1 * i[k] - limb_mmf(x[k]) - zero_mmf(total) for k in 1:3]
        limb_rate = coupling \ drive
        winding_rate = [(source_voltage(name, k, t) - resistance * i[k]) / n1 for k in 1:3]
        return limb_rate, winding_rate, i
    end
    function rhs!(dx, x, t)
        limb_rate, winding_rate, _ = rates(x, t)
        dx[1:3] .= limb_rate
        dx[4:6] .= winding_rate
        return nothing
    end
    function record(x, t)
        limb_rate, _, i = rates(x, t)
        return vcat(i, n2 .* limb_rate, x[1:3])
    end
    state = zeros(6)
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    values = reshape(record(state, times_s[1]), :, 1)
    for k in 2:length(times_s)
        state = solve_ode(ODEProblem(rhs!, state, (times_s[k - 1], times_s[k])), method).x[:, end]
        values = hcat(values, record(state, times_s[k]))
    end
    return values
end

# 출력마다 따로 최대 크기로 나눈 상대 오차의 최댓값.
function saturation_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale_value = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale_value)
    end
    return error
end

end
