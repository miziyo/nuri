# 작업 311u: Phase-Shifting Transformer (다펄스 정류기용 단권 위상 이동 변압기). 자기 회로 합성 부품이다.
#
# 식 출처: MathWorks 문서 (phaseshiftingtransformer)는 매개변수와 2차 포트 사이 위상 관계뿐이다. 권선 배치, 권수,
# pu 기준, 저항·누설 배분, 자화 가지는 PC Simscape (R2026a) 단자 어드미턴스 측정 (60·600 Hz)으로 정했다
# (12·18·24펄스 6e-11 이하, 48펄스는 측정 자체의 비대칭 5e-6 크기).

const EE_PHASE_SHIFT_PULSES = (12, 18, 24, 48)

"""
    PhaseShiftingTransformer(; pulses=12, rated_power_VA=100e6, rated_frequency_Hz=60, primary_voltage_V=4160,
        primary_resistance_pu=0.01, primary_leakage_pu=0.05, secondary_resistance_pu=0.01, secondary_leakage_pu=0.05,
        magnetizing_resistance_pu=500, magnetizing_reactance_pu=500)

Simscape Phase-Shifting Transformer (단권 변압기: 1차와 2차 단자가 권선으로 이어짐)다. 포트는 1차 (a1, b1, c1)와
2차 포트마다 (a, b, c)다. 2차 위상 (1차 상전압 기준): 12펄스 +15°, −15°; 18펄스 +20°, 0°, −20°;
24펄스 +22.5°, +7.5°, −7.5°, −22.5°; 48펄스 +26.25°부터 7.5° 간격으로 −26.25°까지.
V = 1차 선간 전압, V_f = V/√3. 다리 k의 주권선은 Δ (상 k → k+1, 권수 V)이고 18펄스만 Y (상 k → 떠 있는 중성점, 권수 V_f)다.

- 12펄스: 상 k의 ±15° 출력은 1차 단자 k에서 다리 k+1의 보조 권선 (권수 ±V tan15°/√3)을 거친다.
- 18펄스: s = 2 sin10°. +20° = V_k + s V_{k−1} (다리 k−1, 권수 −s V_f), 0° = V_k − s² V_k (다리 k, 권수 s² V_f),
  −20° = V_k + s V_{k+1} (다리 k+1, 권수 −s V_f).
- 24·48펄스: Δ 변마다 각 크기 θ에 대해 양 끝에서 변 길이의 x = 2(1 − cosθ)/3 위치에 탭이 있다. 보조 권선 권수
  y = V_f [sinθ − (1 − cosθ)/√3], 다리 k+1. −θ 출력은 변 k (k → k+1)의 k 쪽 탭에서 권수 −y, +θ 출력은 변 k−1의 k 쪽
  탭에서 권수 +y.

pu 기준: Z_b1 = 3V²/S (Δ) 또는 V²/S (Y), Z_b2 = (ΣN)²/(S/3) (ΣN = 한 다리 보조 권선 권수 합). 저항은 R N_i/ΣN,
누설은 L N_i²/ΣN_j² (1차 구간끼리, 보조 권선끼리 따로)로 나누고 누설 릴럭턴스 N_i²/L_i는 권선마다 병렬이다.
다리마다 독립 자기 고리: 권선 사슬 → R = N²/L_m → 맴돌이 고리 (G = N²/R_m) (N = 주권선 전체 권수, Z_b1 기준).
공통 영상 자로와 중성점 포트는 없다.
"""
struct PhaseShiftingTransformer <: CompositeComponent
    pulses::Int
    rated_power_VA::Float64
    rated_frequency_Hz::Float64
    primary_voltage_V::Float64
    primary_resistance_pu::Float64
    primary_leakage_pu::Float64
    secondary_resistance_pu::Float64
    secondary_leakage_pu::Float64
    magnetizing_resistance_pu::Float64
    magnetizing_reactance_pu::Float64
end

function PhaseShiftingTransformer(; pulses=12, rated_power_VA=100e6, rated_frequency_Hz=60, primary_voltage_V=4160,
        primary_resistance_pu=0.01, primary_leakage_pu=0.05, secondary_resistance_pu=0.01, secondary_leakage_pu=0.05,
        magnetizing_resistance_pu=500, magnetizing_reactance_pu=500)
    if pulses ∉ EE_PHASE_SHIFT_PULSES
        throw(ArgumentError("pulses must be one of $(EE_PHASE_SHIFT_PULSES)"))
    end
    return PhaseShiftingTransformer(pulses, ee_positive_parameter(rated_power_VA, :rated_power_VA),
        ee_positive_parameter(rated_frequency_Hz, :rated_frequency_Hz),
        ee_positive_parameter(primary_voltage_V, :primary_voltage_V),
        ee_nonnegative_parameter(primary_resistance_pu, :primary_resistance_pu),
        ee_positive_parameter(primary_leakage_pu, :primary_leakage_pu),
        ee_nonnegative_parameter(secondary_resistance_pu, :secondary_resistance_pu),
        ee_positive_parameter(secondary_leakage_pu, :secondary_leakage_pu),
        ee_positive_parameter(magnetizing_resistance_pu, :magnetizing_resistance_pu),
        ee_positive_parameter(magnetizing_reactance_pu, :magnetizing_reactance_pu))
end

"""
    phase_shift_angles_deg(pulses)

2차 포트 차례의 위상 이동 [°] (1차 상전압 기준, 앞섬이 양)이다.
"""
phase_shift_angles_deg(pulses) = pulses == 12 ? [15.0, -15.0] : pulses == 18 ? [20.0, 0.0, -20.0] :
    pulses == 24 ? [22.5, 7.5, -7.5, -22.5] : [26.25, 18.75, 11.25, 3.75, -3.75, -11.25, -18.75, -26.25]

composite_port_domains(transformer::PhaseShiftingTransformer) =
    ntuple(_ -> Electrical, 3 * (1 + length(phase_shift_angles_deg(transformer.pulses))))

"""
    phase_shift_windings(transformer)

권선 목록 [(이름, 시작 마디, 끝 마디, 부호 있는 권수, 다리, 주권선 여부)]과 주권선 전체 권수다.
"""
function phase_shift_windings(transformer::PhaseShiftingTransformer)
    line_V = transformer.primary_voltage_V
    phase_V = line_V / sqrt(3)
    phases = ("a", "b", "c")
    angles = phase_shift_angles_deg(transformer.pulses)
    output(k, port) = 3port + k
    windings = Tuple{String, Any, Any, Float64, Int, Bool}[]
    if transformer.pulses == 18
        s = 2sind(10)
        for k in 1:3
            push!(windings, ("main_$(phases[k])", k, "neutral", phase_V, k, true))
        end
        for k in 1:3
            push!(windings, ("aux_$(phases[k])1", k, output(k, 1), -s * phase_V, mod1(k - 1, 3), false))
            push!(windings, ("aux_$(phases[k])2", k, output(k, 2), s^2 * phase_V, k, false))
            push!(windings, ("aux_$(phases[k])3", k, output(k, 3), -s * phase_V, mod1(k + 1, 3), false))
        end
        return windings, phase_V
    end
    if transformer.pulses == 12
        turns = line_V * tand(15) / sqrt(3)
        for k in 1:3
            push!(windings, ("main_$(phases[k])", k, mod1(k + 1, 3), line_V, k, true))
        end
        for k in 1:3
            push!(windings, ("aux_$(phases[k])1", k, output(k, 1), turns, mod1(k + 1, 3), false))
            push!(windings, ("aux_$(phases[k])2", k, output(k, 2), -turns, mod1(k + 1, 3), false))
        end
        return windings, line_V
    end
    magnitudes = sort(unique(abs.(angles)))
    tap_fraction(theta) = 2(1 - cosd(theta)) / 3
    aux_turns(theta) = phase_V * (sind(theta) - (1 - cosd(theta)) / sqrt(3))
    fractions = sort(vcat(tap_fraction.(magnitudes), 1 .- tap_fraction.(magnitudes)))
    tap_node(side, fraction) = "tap$(side)_$(findfirst(value -> isapprox(value, fraction), fractions))"
    for k in 1:3
        points = vcat(0.0, fractions, 1.0)
        nodes = vcat(Any[k], Any["tap$(k)_$j" for j in eachindex(fractions)], Any[mod1(k + 1, 3)])
        for j in 1:(length(points) - 1)
            push!(windings, ("main_$(phases[k])$j", nodes[j], nodes[j + 1], line_V * (points[j + 1] - points[j]), k,
                true))
        end
    end
    for k in 1:3, (port, theta) in enumerate(angles)
        if theta < 0
            push!(windings, ("aux_$(phases[k])$port", tap_node(k, tap_fraction(-theta)), output(k, port),
                -aux_turns(-theta), mod1(k + 1, 3), false))
        else
            push!(windings, ("aux_$(phases[k])$port", tap_node(mod1(k - 1, 3), 1 - tap_fraction(theta)),
                output(k, port), aux_turns(theta), mod1(k + 1, 3), false))
        end
    end
    return windings, line_V
end

function composite_parts(transformer::PhaseShiftingTransformer)
    parts = Tuple{String, Component, Tuple}[]
    windings, main_turns = phase_shift_windings(transformer)
    omega = 2pi * transformer.rated_frequency_Hz
    power_VA = transformer.rated_power_VA
    base1 = transformer.pulses == 18 ? transformer.primary_voltage_V^2 / power_VA :
        3transformer.primary_voltage_V^2 / power_VA
    on_limb(main) = [w for w in windings if w[5] == 1 && w[6] == main]
    main_sum = sum(abs(w[4]) for w in on_limb(true))
    main_squares = sum(w[4]^2 for w in on_limb(true))
    aux_sum = sum(abs(w[4]) for w in on_limb(false))
    aux_squares = sum(w[4]^2 for w in on_limb(false))
    base2 = aux_sum^2 / (power_VA / 3)
    for limb in 1:3
        upper = "core"
        for (name, start, finish, turns, winding_limb, main) in windings
            if winding_limb == limb
                resistance_Ohm = main ? transformer.primary_resistance_pu * base1 * abs(turns) / main_sum :
                    transformer.secondary_resistance_pu * base2 * abs(turns) / aux_sum
                leakage_H = main ? transformer.primary_leakage_pu * base1 / omega * turns^2 / main_squares :
                    transformer.secondary_leakage_pu * base2 / omega * turns^2 / aux_squares
                coil_start = start
                if resistance_Ohm > 0
                    coil_start = "r_$name"
                    push!(parts, ("$(name)_resistor", Resistor(; resistance_Ohm=resistance_Ohm), (start, coil_start)))
                end
                lower = "m_$name"
                push!(parts, (name, ElectromagneticConverter(; turns=turns), (coil_start, finish, upper, lower)))
                push!(parts, ("$(name)_leakage", FundamentalReluctance(; reluctance_1_H=turns^2 / leakage_H),
                    (lower, upper)))
                upper = lower
            end
        end
        magnetizing_H = transformer.magnetizing_reactance_pu * base1 / omega
        push!(parts, ("limb_$limb", FundamentalReluctance(; reluctance_1_H=main_turns^2 / magnetizing_H),
            (upper, "e$limb")))
        push!(parts, ("eddy_$limb", EddyCurrent(; conductance_S=main_turns^2 / (transformer.magnetizing_resistance_pu * base1),
            series_reluctance_1_H=0, parallel_permeance_H=0), ("e$limb", "core")))
    end
    push!(parts, ("core_reference", EECoreReference(), ("core",)))
    return parts
end
