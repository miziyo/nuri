# 작업 309a: Center-Tapped Transformer, Transmission Line (집중 정수 L·π 구간).
#
# 식 출처는 MathWorks 문서 (ee_lib 원본은 암호화 .sscp)다. 문서에 없는 것 (가정)은 부품 docstring에 적는다.

"""
    ElectricalShort()

두 포트를 0 Ω으로 잇는다 (v₁ = v₂). 내부 미지수는 포트 1로 들어가는 전류다. 합성 부품 안에서 포트끼리 이을 때 쓴다.
"""
struct ElectricalShort <: Component end

port_domains(::ElectricalShort) = (Electrical, Electrical)
component_internals(::ElectricalShort) = 1

@inline function evaluate!(residual, jacobian, ::ElectricalShort, view, point, mode)
    ee_stamp_short!(residual, jacobian, view, point, 1, 2, 1)
    return nothing
end

"""
    IdealMultiWindingTransformer(; turns=(1, 1, 1))

권선 m개의 이상 변압기다. 포트 (1+, 1−, 2+, 2−, …). 권선 k의 감은 수 N_k:

    v_k/N_k = v₁/N₁ (k ≥ 2),   Σ_k N_k i_k = 0

i_k는 권선 k의 + 포트로 들어가는 전류다. 내부 미지수는 i₂ … i_m이다.
"""
struct IdealMultiWindingTransformer <: Component
    turns::Vector{Float64}

    function IdealMultiWindingTransformer(; turns=(1, 1, 1))
        if length(turns) < 2
            throw(ArgumentError("turns needs at least two windings"))
        end
        return new([positive_electrical_parameter(value, :turns) for value in turns])
    end
end

port_domains(component::IdealMultiWindingTransformer) = ntuple(_ -> Electrical, 2 * length(component.turns))
component_internals(component::IdealMultiWindingTransformer) = length(component.turns) - 1

@inline function evaluate!(residual, jacobian, component::IdealMultiWindingTransformer, view, point, mode)
    turns = component.turns
    primary_V = across(point, view, 1) - across(point, view, 2)
    for k in 2:length(turns)
        j = k - 1
        current_A = internal(point, view, j)
        ratio = turns[k] / turns[1]
        # 권선 k: + 포트로 i_k, − 포트에서 i_k가 나간다. 권선 1에는 −(N_k/N₁) i_k.
        add_flow!(residual, view, 2k - 1, current_A)
        add_flow!(residual, view, 2k, -current_A)
        add_flow!(residual, view, 1, -ratio * current_A)
        add_flow!(residual, view, 2, ratio * current_A)
        stamp_internal_flow!(jacobian, view, 2k - 1, 2k, j, 1.0)
        stamp_internal_flow!(jacobian, view, 1, 2, j, -ratio)
        # v_k − (N_k/N₁) v₁ = 0.
        add_equation!(residual, view, j, across(point, view, 2k - 1) - across(point, view, 2k) - ratio * primary_V)
        row = view.internals[j]
        add_jacobian!(jacobian, row, port_node(view, 2k - 1), 1.0)
        add_jacobian!(jacobian, row, port_node(view, 2k), -1.0)
        add_jacobian!(jacobian, row, port_node(view, 1), -ratio)
        add_jacobian!(jacobian, row, port_node(view, 2), ratio)
    end
    return nothing
end

"""
    CenterTappedTransformer(; modeling=:ideal, winding_ratio=1, center_tap=0.5, primary_resistance_Ohm=0.01,
        primary_leakage_H=1e-4, secondary_resistance_Ohm=0.01, secondary_leakage_H=1e-4,
        magnetizing_resistance_Ohm=100, magnetizing_inductance_H=0.04)

Center-Tapped Transformer 합성 부품이다. 포트 (1+, 1−, 2+, 2−, c). 1차 감은 수 n, 2차 위쪽 (2+ – c) 1 − T,
아래쪽 (c – 2−) T이다. :ideal이면 이상 변압기만 있다:

    v₂₊ − v_c = (1 − T) v₁/n,   v_c − v₂₋ = T v₁/n

:non_ideal이면 문서의 자기 등가 회로 (R₁ = n²/L₁, R = n²/L_m, L_eddy = n²/R_m, R₂ = ((1 − T)² + T²)/L₂,
R_w2p = R_w2 (1 − T), R_w2n = R_w2 T)를 전기 등가 회로로 바꾼다: 1차 R_w1 + L₁ 직렬, 철심 전압 e에 L_m ∥ R_m,
이상 변압기, 2차 위쪽 R_w2p + L₂ (1 − T)²/((1 − T)² + T²), 아래쪽 R_w2n + L₂ T²/((1 − T)² + T²).

가정: 2차 두 쪽은 각자 누설 자기 저항 R₂의 경로를 가진다 (누설 인덕턴스 N² /R₂의 합이 L₂). 처음 전류는 0이다.
하위 부품 이름: "core" (이상 변압기), "rw1", "l1", "lm", "rm", "rw2p", "l2p", "rw2n", "l2n"; 안쪽 마디 "e", "a", "b".
"""
struct CenterTappedTransformer <: CompositeComponent
    non_ideal::Bool
    winding_ratio::Float64
    center_tap::Float64
    primary_resistance_Ohm::Float64
    primary_leakage_H::Float64
    secondary_resistance_Ohm::Float64
    secondary_leakage_H::Float64
    magnetizing_resistance_Ohm::Float64
    magnetizing_inductance_H::Float64

    function CenterTappedTransformer(; modeling=:ideal, winding_ratio=1, center_tap=0.5, primary_resistance_Ohm=0.01,
            primary_leakage_H=1e-4, secondary_resistance_Ohm=0.01, secondary_leakage_H=1e-4,
            magnetizing_resistance_Ohm=100, magnetizing_inductance_H=0.04)
        if modeling != :ideal && modeling != :non_ideal
            throw(ArgumentError("modeling must be :ideal or :non_ideal"))
        end
        tap = finite_electrical_parameter(center_tap, :center_tap)
        if tap <= 0 || tap >= 1
            throw(ArgumentError("center_tap must lie in (0, 1)"))
        end
        return new(modeling == :non_ideal, positive_electrical_parameter(winding_ratio, :winding_ratio), tap,
            positive_electrical_parameter(primary_resistance_Ohm, :primary_resistance_Ohm),
            positive_electrical_parameter(primary_leakage_H, :primary_leakage_H),
            positive_electrical_parameter(secondary_resistance_Ohm, :secondary_resistance_Ohm),
            positive_electrical_parameter(secondary_leakage_H, :secondary_leakage_H),
            positive_electrical_parameter(magnetizing_resistance_Ohm, :magnetizing_resistance_Ohm),
            positive_electrical_parameter(magnetizing_inductance_H, :magnetizing_inductance_H))
    end
end

composite_port_domains(::CenterTappedTransformer) = ntuple(_ -> Electrical, 5)

function composite_parts(composite::CenterTappedTransformer)
    parts = Tuple{String, Component, Tuple}[]
    T = composite.center_tap
    core = IdealMultiWindingTransformer(; turns=(composite.winding_ratio, 1 - T, T))
    if !composite.non_ideal
        push!(parts, ("core", core, (1, 2, 3, 5, 5, 4)))
        return parts
    end
    share = (1 - T)^2 + T^2
    push!(parts, ("rw1", Resistor(; resistance_Ohm=composite.primary_resistance_Ohm), (1, "p")))
    push!(parts, ("l1", Inductor(; inductance_H=composite.primary_leakage_H, parallel_conductance_S=0), ("p", "e")))
    push!(parts, ("lm", Inductor(; inductance_H=composite.magnetizing_inductance_H, parallel_conductance_S=0),
        ("e", 2)))
    push!(parts, ("rm", Resistor(; resistance_Ohm=composite.magnetizing_resistance_Ohm), ("e", 2)))
    push!(parts, ("core", core, ("e", 2, "a", 5, 5, "b")))
    push!(parts, ("l2p", Inductor(; inductance_H=composite.secondary_leakage_H * (1 - T)^2 / share,
        parallel_conductance_S=0), ("a", "ap")))
    push!(parts, ("rw2p", Resistor(; resistance_Ohm=composite.secondary_resistance_Ohm * (1 - T)), ("ap", 3)))
    push!(parts, ("l2n", Inductor(; inductance_H=composite.secondary_leakage_H * T^2 / share,
        parallel_conductance_S=0), ("b", "bp")))
    push!(parts, ("rw2n", Resistor(; resistance_Ohm=composite.secondary_resistance_Ohm * T), ("bp", 4)))
    return parts
end

"""
    TransmissionLine(; model=:pi_section, parameterization=:impedance, characteristic_impedance_Ohm=50,
        inductance_H_m=220e-6, capacitance_F_m=90e-12, resistance_Ohm_m=0.3, conductance_S_m=5e-6, length_m=1,
        segments=1)

Transmission Line 합성 부품 (집중 정수 모델)이다. 포트 (p1, n1, p2, n2). n1과 n2 (차폐 도체)는 0 Ω으로 잇는다.
:impedance이면 L = C Z₀² (문서 식 3), :inductance이면 L을 그대로 쓴다. 구간 N개, 구간 값은

    r = R LEN/N,   l = L LEN/N,   c = C LEN/N,   g = G LEN/N

이다. :l_section은 구간마다 내부 도체에 r, l 직렬, 그 끝 마디와 차폐 사이에 c ∥ g다. :pi_section은 구간 양 끝에
c/2 ∥ g/2를 두고 (이웃 구간의 반쪽은 한 축전기로 합침) 가운데 r, l 직렬이다.

가정: 문서가 나누는 식을 주지 않아 위의 고른 나눔을 쓴다. 축전기는 Foundation `Capacitor` (직렬 저항 1e-6 Ω)다.
빠진 모델: 지연 기반 (무손실, 손실), 분포 정수 선로 (회로망 부품은 지연을 다루지 못함).
하위 부품 이름: "series_k" (r, l), "shunt_j" (마디 j의 c, g), "shield"; 안쪽 마디 "node_j".
"""
struct TransmissionLine <: CompositeComponent
    pi_section::Bool
    segment_resistance_Ohm::Float64
    segment_inductance_H::Float64
    segment_capacitance_F::Float64
    segment_conductance_S::Float64
    segments::Int

    function TransmissionLine(; model=:pi_section, parameterization=:impedance, characteristic_impedance_Ohm=50,
            inductance_H_m=220e-6, capacitance_F_m=90e-12, resistance_Ohm_m=0.3, conductance_S_m=5e-6, length_m=1,
            segments=1)
        if model != :pi_section && model != :l_section
            throw(ArgumentError("model must be :pi_section or :l_section (delay-based models are not available)"))
        end
        capacitance = positive_electrical_parameter(capacitance_F_m, :capacitance_F_m)
        if parameterization == :impedance
            inductance = capacitance * positive_electrical_parameter(characteristic_impedance_Ohm,
                :characteristic_impedance_Ohm)^2
        elseif parameterization == :inductance
            inductance = positive_electrical_parameter(inductance_H_m, :inductance_H_m)
        else
            throw(ArgumentError("parameterization must be :impedance or :inductance"))
        end
        count = Int(positive_electrical_parameter(segments, :segments))
        scale = positive_electrical_parameter(length_m, :length_m) / count
        return new(model == :pi_section, ee_nonnegative_parameter(resistance_Ohm_m, :resistance_Ohm_m) * scale,
            inductance * scale, capacitance * scale, ee_nonnegative_parameter(conductance_S_m, :conductance_S_m) * scale,
            count)
    end
end

composite_port_domains(::TransmissionLine) = ntuple(_ -> Electrical, 4)

# 마디 j (0 = p1, N = p2)의 이름 또는 포트.
ee_line_node(line::TransmissionLine, j) = j == 0 ? 1 : (j == line.segments ? 3 : "node_$j")

function composite_parts(composite::TransmissionLine)
    parts = Tuple{String, Component, Tuple}[]
    push!(parts, ("shield", ElectricalShort(), (2, 4)))
    for k in 1:composite.segments
        push!(parts, ("series_$k", Inductor(; inductance_H=composite.segment_inductance_H,
            series_resistance_Ohm=composite.segment_resistance_Ohm, parallel_conductance_S=0),
            (ee_line_node(composite, k - 1), ee_line_node(composite, k))))
    end
    for j in 0:composite.segments
        # 마디 j의 병렬 용량 비: L 구간은 끝 마디 (j ≥ 1)마다 1, π 구간은 양 끝 1/2, 안쪽 1.
        if composite.pi_section
            share = (j == 0 || j == composite.segments) ? 0.5 : 1.0
        else
            share = j == 0 ? 0.0 : 1.0
        end
        if share > 0
            push!(parts, ("shunt_$j", Capacitor(; capacitance_F=share * composite.segment_capacitance_F,
                parallel_conductance_S=share * composite.segment_conductance_S), (ee_line_node(composite, j), 2)))
        end
    end
    return parts
end
