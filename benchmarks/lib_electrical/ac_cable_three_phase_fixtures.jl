# 작업 312m: AC Cable (Three-Phase) 시험 모델과 기준해.
#
# 시험 모델 (PC Simscape 측정 lib_electrical_312m_probe.m과 같음, 블록 기본값):
# - 계단 사례 step_<a|b|c|sa|sb|sc>, step_a_distance, step_a_flat: 끝 1의 한 단자에만 1 V (1 ms부터 0.1 ms 동안 직선으로
#   올림), 나머지 단자 (g1, g2 포함)는 접지. 50 ms, 5000 걸음.
# - 부하 사례 load, flat, distance: 3상 원천 (선간 11 kV 실효값, 60 Hz, 상마다 1 Ω + 10 mH, 5 ms 동안 0에서 올림)
#   → a1, b1, c1. a2, b2, c2에 100 Ω (Y, 접지). 시스와 g는 양 끝 접지. 0.1 s, 5000 걸음.
# 출력: 끝 1, 끝 2의 상·시스 전류 (케이블로 들어가는 방향) 12개 [A]. g 단자 전류는 비교하지 않는다
# (Simscape g 단자 용량 전류는 키르히호프 전류 법칙에 맞지 않는다, docs/problems/312m-pc-probe.md).
#
# 기준해: 블록 코드와 따로 쓴 MathWorks 문서 식 (부분 인덕턴스, 귀로, 용량)과 PC 측정의 회로 (π 한 구간, M_asa = L_s).
# 상태는 직렬 전류 J (6개)이고, 부하 사례는 원천 전류와 상 끝 전압이 더 있다. NuriODE DOPRI5 rtol 1e-12로 기록 점
# 사이마다 푼다 (경사 꺾이는 시각은 구간 끝).
module ElectricalACCableFixtures

using LinearAlgebra
using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export AC_CABLE_CASES, ac_cable_case_system, ac_cable_reference_outputs, ac_cable_record_outputs, ac_cable_error,
       AC_CABLE_COLUMNS

const EPS0 = 8.8541878128e-12
const STEP_START_S = 1e-3
const STEP_RISE_S = 1e-4
const LOAD_RISE_S = 5e-3
const LINE_V = 11e3
const SOURCE_OHM = 1.0
const SOURCE_H = 10e-3
const LOAD_OHM = 100.0
const STEP_DRIVEN = Dict("step_a" => 1, "step_b" => 2, "step_c" => 3, "step_sa" => 4, "step_sb" => 5, "step_sc" => 6,
    "step_a_distance" => 1, "step_a_flat" => 1)
const AC_CABLE_CASES = Dict(
    "step_a" => (;), "step_b" => (;), "step_c" => (;), "step_sa" => (;), "step_sb" => (;), "step_sc" => (;),
    "step_a_distance" => (; return_parameterization=:distance), "step_a_flat" => (; formation=:flat),
    "load" => (;), "flat" => (; formation=:flat), "distance" => (; return_parameterization=:distance))
# 블록 출력 순서 (a, b, c, sa, sb, sc) × 끝 (1, 2)에 해당하는 기록 열.
const AC_CABLE_COLUMNS = ["i_a1_A", "i_b1_A", "i_c1_A", "i_sa1_A", "i_sb1_A", "i_sc1_A", "i_a2_A", "i_b2_A", "i_c2_A",
    "i_sa2_A", "i_sb2_A", "i_sc2_A"]
const TERMINALS = ("a1", "b1", "c1", "sa1", "sb1", "sc1", "g1", "a2", "b2", "c2", "sa2", "sb2", "sc2", "g2")

# 단자 k의 바깥 마디에 전류계를 두고 케이블을 잇는다. 출력 순서는 AC_CABLE_COLUMNS와 같다.
function ac_cable_case_system(name)
    network = PhysicalNetwork()
    system = BlockSystem()
    outside = Dict(terminal => "ground" for terminal in TERMINALS)
    load = !startswith(name, "step")
    if load
        for (k, phase) in enumerate(("a", "b", "c"))
            outside["$(phase)1"] = "$(phase)1"
            outside["$(phase)2"] = "$(phase)2"
            add_component!(network, "source_$phase", ControlledVoltageSource(), "e$phase", "ground")
            add_component!(network, "source_r_$phase", Resistor(; resistance_Ohm=SOURCE_OHM), "e$phase", "m$phase")
            add_component!(network, "source_l_$phase", Inductor(; inductance_H=SOURCE_H, parallel_conductance_S=0),
                "m$phase", "$(phase)1")
            add_component!(network, "load_$phase", Resistor(; resistance_Ohm=LOAD_OHM), "$(phase)2", "ground")
        end
    else
        outside[TERMINALS[STEP_DRIVEN[name]]] = "driven"
        add_component!(network, "source", ControlledVoltageSource(), "driven", "ground")
    end
    for terminal in TERMINALS
        if terminal in ("g1", "g2")
            continue
        end
        add_component!(network, "sensor_$terminal", CurrentSensor(), outside[terminal], "in_$terminal")
    end
    ports = [terminal in ("g1", "g2") ? "ground" : "in_$terminal" for terminal in TERMINALS]
    add_component!(network, "cable", ACCableThreePhase(; AC_CABLE_CASES[name]...), ports...)
    add_block!(system, "net", NetworkBlock(network))
    if load
        add_block!(system, "ramp", Ramp(; slope=1 / LOAD_RISE_S))
        add_block!(system, "envelope", Saturation(; upper=1.0, lower=0.0))
        connect!(system, ("ramp", 1), ("envelope", 1))
        for (k, phase) in enumerate(("a", "b", "c"))
            add_block!(system, "sine_$phase", SineWave(; amplitude=LINE_V * sqrt(2 / 3), frequency_Hz=60,
                phase_rad=-2pi / 3 * (k - 1)))
            add_block!(system, "product_$phase", Product(2))
            connect!(system, ("sine_$phase", 1), ("product_$phase", 1))
            connect!(system, ("envelope", 1), ("product_$phase", 2))
            connect!(system, ("product_$phase", 1), ("net", k))
        end
    else
        add_block!(system, "ramp", Ramp(; slope=1 / STEP_RISE_S, start_time_s=STEP_START_S))
        add_block!(system, "envelope", Saturation(; upper=1.0, lower=0.0))
        connect!(system, ("ramp", 1), ("envelope", 1))
        connect!(system, ("envelope", 1), ("net", 1))
    end
    return system
end

# 블록 출력 (단자마다 전류계)을 AC_CABLE_COLUMNS 순서로 바꾼다. 전류계 순서는 TERMINALS에서 g를 뺀 것이다.
function ac_cable_record_outputs(name)
    lines = readlines(joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_312m_$(name).csv"))
    header = split(lines[1], ',')
    rows = reduce(hcat, [parse.(Float64, split(line, ',')) for line in lines[2:end]])
    columns = Dict(String(header[k]) => k for k in eachindex(header))
    return rows[1, :], rows[[columns[column] for column in AC_CABLE_COLUMNS], :]
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해 (문서 식으로 따로 세운 행렬).

function reference_matrices(name)
    keywords = AC_CABLE_CASES[name]
    flat = get(keywords, :formation, :trefoil) == :flat
    distance = get(keywords, :return_parameterization, :earth) == :distance
    length_m = 120e3
    k = 2e-7 * length_m
    gmr_m = 5e-3
    sheath_m = 10e-3
    outer_m = 20e-3
    spacing_m = flat ? 25e-3 * 2^(1 / 3) : 25e-3
    return_m = distance ? 1000.0 : 1650 * sqrt(100 / (2pi * 60))
    return_Ohm = distance ? 0.1 * 120 : pi^2 * 1e-7 * 60 * length_m
    # 고리 인덕턴스 (PC 측정 표): 상 자기 k ln(D_e/GMR), 시스 자기와 상–자기 시스 k ln(D_e/(r_s e^{−1/4})), 나머지 k ln(D_e/D_m).
    phase_H = k * log(return_m / gmr_m)
    sheath_H = k * log(return_m / (sheath_m * exp(-0.25)))
    other_H = k * log(return_m / spacing_m)
    L = fill(other_H, 6, 6)
    R = fill(return_Ohm, 6, 6)
    for cable in 1:3
        L[cable, cable] = phase_H
        L[cable + 3, cable + 3] = sheath_H
        L[cable, cable + 3] = sheath_H
        L[cable + 3, cable] = sheath_H
        R[cable, cable] += 1.0 * 120
        R[cable + 3, cable + 3] += 10.0 * 120
    end
    phase_sheath_F = 2pi * EPS0 * 2.4 * length_m / log(sheath_m / (gmr_m * exp(0.25)))
    sheath_return_F = 2pi * EPS0 * 1.0 * length_m / log(outer_m / sheath_m)
    # 단자 용량 행렬 (g 접지): 상–자기 시스 C_ps, 시스–g C_sg. 양 끝에 반씩.
    C = zeros(6, 6)
    for cable in 1:3
        C[cable, cable] = phase_sheath_F
        C[cable + 3, cable + 3] = phase_sheath_F + sheath_return_F
        C[cable, cable + 3] = -phase_sheath_F
        C[cable + 3, cable] = -phase_sheath_F
    end
    return R, L, C ./ 2
end

step_voltage(t) = clamp((t - STEP_START_S) / STEP_RISE_S, 0.0, 1.0)
step_rate(t) = STEP_START_S < t < STEP_START_S + STEP_RISE_S ? 1 / STEP_RISE_S : 0.0
source_voltage(t, k) = min(t / LOAD_RISE_S, 1.0) * LINE_V * sqrt(2 / 3) * sin(2pi * 60 * t - 2pi / 3 * (k - 1))

"""
    ac_cable_reference_outputs(name, times_s)

계단 사례: 단자 전압 v₁ (구동 단자만 경사), v₂ = 0이 정해져 있다. L dJ/dt = v₁ − v₂ − R J,
i₁ = J + (C/2) dv₁/dt, i₂ = −J.
부하 사례: 상태 [J (6), I_s (3), v_a1..v_c1, v_a2..v_c2] (시스 전압 0):
L dJ/dt = v₁ − v₂ − R J,  L_s dI_s/dt = e − R_s I_s − v₁,  (C/2)_pp dv₁/dt = I_s − J_p,  (C/2)_pp dv₂/dt = J_p − v₂/R_L.
"""
function ac_cable_reference_outputs(name, times_s)
    R, L, half_C = reference_matrices(name)
    inverse_L = inv(L)
    phase_C = half_C[1, 1]
    load = !startswith(name, "step")
    driven = load ? 0 : STEP_DRIVEN[name]
    function rhs!(dx, x, t)
        drop = zeros(6)
        if load
            drop[1:3] .= x[10:12] .- x[13:15]
        else
            drop[driven] = step_voltage(t)
        end
        dx[1:6] .= inverse_L * (drop .- R * x[1:6])
        if load
            for k in 1:3
                dx[6 + k] = (source_voltage(t, k) - SOURCE_OHM * x[6 + k] - x[9 + k]) / SOURCE_H
                dx[9 + k] = (x[6 + k] - x[k]) / phase_C
                dx[12 + k] = (x[k] - x[12 + k] / LOAD_OHM) / phase_C
            end
        end
        return nothing
    end
    count = load ? 15 : 6
    function outputs(x, t)
        values = zeros(12)
        values[1:6] .= x[1:6]
        values[7:12] .= -x[1:6]
        if load
            # 상 끝 1: i = J + C/2 dv₁/dt = I_s (원천 전류), 끝 2: −J + C/2 dv₂/dt = −v₂/R_L. 시스: −C_ps/2 dv_p/dt 더함.
            for k in 1:3
                rate_1 = (x[6 + k] - x[k]) / phase_C
                rate_2 = (x[k] - x[12 + k] / LOAD_OHM) / phase_C
                values[k] = x[6 + k]
                values[6 + k] = -x[12 + k] / LOAD_OHM
                values[3 + k] += half_C[k + 3, k] * rate_1
                values[9 + k] += half_C[k + 3, k] * rate_2
            end
        else
            rates = zeros(6)
            rates[driven] = step_rate(t)
            values[1:6] .+= half_C * rates
        end
        return values
    end
    solver = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-12)
    result = zeros(12, length(times_s))
    state = zeros(count)
    result[:, 1] = outputs(state, times_s[1])
    for j in 2:length(times_s)
        problem = ODEProblem(rhs!, state, (times_s[j - 1], times_s[j]))
        state = solve_ode(problem, solver).x[:, end]
        result[:, j] = outputs(state, times_s[j])
    end
    return result
end

# 출력마다 최대 크기로 나눈 최대 오차. 계단 경사가 꺾이는 두 시각 (1 ms, 1.1 ms)은 용량 전류가 뛰므로 뺀다.
function ac_cable_error(name, times_s, values, reference)
    keep = collect(eachindex(times_s))
    if startswith(name, "step")
        corners = (STEP_START_S, STEP_START_S + STEP_RISE_S)
        keep = [j for j in eachindex(times_s) if minimum(abs.(times_s[j] .- corners)) > 1e-9]
    end
    worst = 0.0
    for k in 1:size(reference, 1)
        scale = maximum(abs, reference[k, keep])
        worst = max(worst, maximum(abs, values[k, keep] .- reference[k, keep]) / scale)
    end
    return worst
end

end
