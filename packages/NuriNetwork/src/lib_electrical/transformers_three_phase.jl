# 작업 311p: Two-Winding Transformer (Three-Phase). 자기 회로 합성 부품이다.
#
# 식 출처: MathWorks 문서 (twowindingtransformerthreephase)의 자기 회로 식 (릴럭턴스와 맴돌이 전류 고리)을 글로 따른다.

const EE_WINDING_CONNECTIONS = (:wye_floating, :wye_neutral, :wye_grounded, :delta1, :delta11)

"""
    TwoWindingTransformerThreePhase(; rated_power_VA=100e6, rated_frequency_Hz=60, winding1=:wye_floating,
        primary_voltage_V=4160, winding2=:wye_floating, secondary_voltage_V=24e3, core=:three_limb,
        primary_resistance_pu=0.01, secondary_resistance_pu=0.01, leakage=false, primary_leakage_pu=0.001,
        secondary_leakage_pu=0.001, magnetizing_resistance=false, magnetizing_resistance_pu=500,
        magnetizing_reactance=false, magnetizing_reactance_pu=500, zero_sequence_reactance_pu=0.5)

Simscape Two-Winding Transformer (Three-Phase)의 선형 모델 (회로 임피던스 매개변수화, 포화 없음)이다.
포트는 (a1, b1, c1, [n1], a2, b2, c2, [n2])다. n은 결선이 `:wye_neutral`일 때만 있다.
결선: `:wye_floating` (내부 중성점), `:wye_neutral` (중성점 포트), `:wye_grounded` (접지), `:delta1` (권선 k가 상 k → 다음 상,
Y보다 30° 늦음), `:delta11` (권선 k가 상 k → 앞 상, 30° 빠름). 전압은 선간 실효값이다.

권선 기준: V_w = V/√3 (Y) 또는 V (Δ), Z_b = V_w²/(S/3), 권선 수 n = V_w. 리액턴스 pu x는 L = x Z_b/ω다.
자기 회로 (상 k의 다리, 위 요크 T에서 아래 요크 (기준)로):

    T → 1차 변환기 (n₁) → m_k → 2차 변환기 (n₂) → l_k → R = n₁²/L_m → e_k → 맴돌이 G = n₁²/R_m → 아래 요크 (기준)
    누설: R_l1 = n₁²/L_p (m_k–T, 1차 변환기와 병렬), R_l2 = n₂²/L_s (l_k–m_k, 2차와 병렬)
    영상: T → 기준 R_0 = (1/3) n₁²/(L_0 − L_p) (3다리), R_0 = n₁²/L_m (5다리, R_m이 있으면 맴돌이 고리가 직렬로 더 있음)

Exclude인 항목은 빠진다: 누설이 없으면 R_l 가지가 없고, L_m이 없으면 R = 0 (5다리는 R_0 = 0), R_m이 없으면 맴돌이 고리가 없다.
L_m, L_p, L_s, R_m은 1차 (L_s는 2차) 기준값이다. 권선 저항 r Z_b는 권선과 직렬이다.
"""
struct TwoWindingTransformerThreePhase <: CompositeComponent
    rated_power_VA::Float64
    rated_frequency_Hz::Float64
    winding1::Symbol
    primary_voltage_V::Float64
    winding2::Symbol
    secondary_voltage_V::Float64
    core::Symbol
    primary_resistance_pu::Float64
    secondary_resistance_pu::Float64
    leakage::Bool
    primary_leakage_pu::Float64
    secondary_leakage_pu::Float64
    magnetizing_resistance::Bool
    magnetizing_resistance_pu::Float64
    magnetizing_reactance::Bool
    magnetizing_reactance_pu::Float64
    zero_sequence_reactance_pu::Float64
end

function ee_winding_connection(value, name)
    if value in EE_WINDING_CONNECTIONS
        return value
    end
    throw(ArgumentError("$name must be one of $(EE_WINDING_CONNECTIONS)"))
end

function TwoWindingTransformerThreePhase(; rated_power_VA=100e6, rated_frequency_Hz=60, winding1=:wye_floating,
        primary_voltage_V=4160, winding2=:wye_floating, secondary_voltage_V=24e3, core=:three_limb,
        primary_resistance_pu=0.01, secondary_resistance_pu=0.01, leakage=false, primary_leakage_pu=0.001,
        secondary_leakage_pu=0.001, magnetizing_resistance=false, magnetizing_resistance_pu=500,
        magnetizing_reactance=false, magnetizing_reactance_pu=500, zero_sequence_reactance_pu=0.5)
    if core ∉ (:three_limb, :five_limb)
        throw(ArgumentError("core must be :three_limb or :five_limb"))
    end
    transformer = TwoWindingTransformerThreePhase(ee_positive_parameter(rated_power_VA, :rated_power_VA),
        ee_positive_parameter(rated_frequency_Hz, :rated_frequency_Hz), ee_winding_connection(winding1, :winding1),
        ee_positive_parameter(primary_voltage_V, :primary_voltage_V), ee_winding_connection(winding2, :winding2),
        ee_positive_parameter(secondary_voltage_V, :secondary_voltage_V), core,
        ee_nonnegative_parameter(primary_resistance_pu, :primary_resistance_pu),
        ee_nonnegative_parameter(secondary_resistance_pu, :secondary_resistance_pu), Bool(leakage),
        ee_positive_parameter(primary_leakage_pu, :primary_leakage_pu),
        ee_positive_parameter(secondary_leakage_pu, :secondary_leakage_pu), Bool(magnetizing_resistance),
        ee_positive_parameter(magnetizing_resistance_pu, :magnetizing_resistance_pu), Bool(magnetizing_reactance),
        ee_positive_parameter(magnetizing_reactance_pu, :magnetizing_reactance_pu),
        ee_positive_parameter(zero_sequence_reactance_pu, :zero_sequence_reactance_pu))
    leakage_pu = transformer.leakage ? transformer.primary_leakage_pu : 0.0
    if core === :three_limb && transformer.zero_sequence_reactance_pu <= leakage_pu
        throw(ArgumentError("zero_sequence_reactance_pu must exceed primary_leakage_pu"))
    end
    return transformer
end

"""
    EECoreReference()

자기 포트 하나의 mmf를 0 [A]로 묶는다 (합성 변압기 안의 아래 요크 기준점).
"""
struct EECoreReference <: Component end

port_domains(::EECoreReference) = (Magnetic,)
component_internals(::EECoreReference) = 1

@inline function evaluate!(residual, jacobian, ::EECoreReference, view, point, mode)
    ee_stamp_ground_short!(residual, jacobian, view, point, 1, 1)
    return nothing
end

ee_is_delta(connection) = connection === :delta1 || connection === :delta11

"""
    transformer_winding_voltage_V(line_voltage_V, connection)

권선 정격 전압 V_w [V]: Y는 V/√3, Δ는 V.
"""
transformer_winding_voltage_V(line_voltage_V, connection) =
    ee_is_delta(connection) ? line_voltage_V : line_voltage_V / sqrt(3)

"""
    transformer_base_impedance_Ohm(transformer, side)

권선 기준 임피던스 Z_b = V_w²/(S/3) [Ω] (side 1 또는 2).
"""
function transformer_base_impedance_Ohm(transformer::TwoWindingTransformerThreePhase, side)
    connection = side == 1 ? transformer.winding1 : transformer.winding2
    voltage_V = side == 1 ? transformer.primary_voltage_V : transformer.secondary_voltage_V
    return transformer_winding_voltage_V(voltage_V, connection)^2 / (transformer.rated_power_VA / 3)
end

function composite_port_domains(transformer::TwoWindingTransformerThreePhase)
    count = 6 + (transformer.winding1 === :wye_neutral) + (transformer.winding2 === :wye_neutral)
    return ntuple(_ -> Electrical, count)
end

# 권선 k의 (시작, 끝) 마디. phases는 상 포트 번호, neutral은 Y 중성점 마디.
function ee_winding_nodes(connection, phases, neutral, k)
    if connection === :delta1
        return phases[k], phases[mod1(k + 1, 3)]
    elseif connection === :delta11
        return phases[k], phases[mod1(k - 1, 3)]
    end
    return phases[k], neutral
end

function composite_parts(transformer::TwoWindingTransformerThreePhase)
    parts = Tuple{String, Component, Tuple}[]
    omega = 2pi * transformer.rated_frequency_Hz
    base1 = transformer_base_impedance_Ohm(transformer, 1)
    base2 = transformer_base_impedance_Ohm(transformer, 2)
    turns1 = transformer_winding_voltage_V(transformer.primary_voltage_V, transformer.winding1)
    turns2 = transformer_winding_voltage_V(transformer.secondary_voltage_V, transformer.winding2)
    phases1 = (1, 2, 3)
    neutral1 = transformer.winding1 === :wye_neutral ? 4 : (transformer.winding1 === :wye_grounded ? "earth" : "n1")
    first2 = transformer.winding1 === :wye_neutral ? 5 : 4
    phases2 = (first2, first2 + 1, first2 + 2)
    neutral2 = transformer.winding2 === :wye_neutral ? first2 + 3 :
        (transformer.winding2 === :wye_grounded ? "earth" : "n2")
    primary_leakage_H = transformer.leakage ? transformer.primary_leakage_pu * base1 / omega : 0.0
    magnetizing_H = transformer.magnetizing_reactance_pu * base1 / omega
    limb_reluctance = transformer.magnetizing_reactance ? turns1^2 / magnetizing_H : 0.0
    for (k, phase) in enumerate(("a", "b", "c"))
        for (side, connection, phases, neutral, turns, resistance_pu, base, upper, lower) in
                ((1, transformer.winding1, phases1, neutral1, turns1, transformer.primary_resistance_pu, base1, "T",
                    "m$phase"),
                 (2, transformer.winding2, phases2, neutral2, turns2, transformer.secondary_resistance_pu, base2,
                    "m$phase", "l$phase"))
            start, finish = ee_winding_nodes(connection, phases, neutral, k)
            coil_start = start
            if resistance_pu > 0
                coil_start = "w$(side)$(phase)"
                push!(parts, ("winding$(side)_resistor_$phase", Resistor(; resistance_Ohm=resistance_pu * base),
                    (start, coil_start)))
            end
            push!(parts, ("winding$(side)_$phase", ElectromagneticConverter(; turns=turns),
                (coil_start, finish, upper, lower)))
        end
        if transformer.leakage
            push!(parts, ("leakage1_$phase", FundamentalReluctance(; reluctance_1_H=turns1^2 / primary_leakage_H),
                ("m$phase", "T")))
            secondary_leakage_H = transformer.secondary_leakage_pu * base2 / omega
            push!(parts, ("leakage2_$phase", FundamentalReluctance(; reluctance_1_H=turns2^2 / secondary_leakage_H),
                ("l$phase", "m$phase")))
        end
        bottom = transformer.magnetizing_resistance ? "e$phase" : "core"
        push!(parts, ("limb_$phase", FundamentalReluctance(; reluctance_1_H=limb_reluctance), ("l$phase", bottom)))
        if transformer.magnetizing_resistance
            conductance_S = turns1^2 / (transformer.magnetizing_resistance_pu * base1)
            push!(parts, ("eddy_$phase", EddyCurrent(; conductance_S=conductance_S, series_reluctance_1_H=0,
                parallel_permeance_H=0), ("e$phase", "core")))
        end
    end
    if transformer.core === :three_limb
        zero_sequence_H = transformer.zero_sequence_reactance_pu * base1 / omega
        zero_reluctance = turns1^2 / (3 * (zero_sequence_H - primary_leakage_H))
    else
        zero_reluctance = limb_reluctance
    end
    # 5다리 철심은 귀환 다리에도 같은 맴돌이 고리가 직렬로 있다 (PC Simscape 비교로 확인).
    return_eddy = transformer.core === :five_limb && transformer.magnetizing_resistance
    zero_bottom = return_eddy ? "e0" : "core"
    push!(parts, ("zero_sequence", FundamentalReluctance(; reluctance_1_H=zero_reluctance), ("T", zero_bottom)))
    if return_eddy
        conductance_S = turns1^2 / (transformer.magnetizing_resistance_pu * base1)
        push!(parts, ("eddy_return", EddyCurrent(; conductance_S=conductance_S, series_reluctance_1_H=0,
            parallel_permeance_H=0), ("e0", "core")))
    end
    push!(parts, ("core_reference", EECoreReference(), ("core",)))
    if :wye_grounded in (transformer.winding1, transformer.winding2)
        push!(parts, ("earth", ElectricalReference(), ("earth",)))
    end
    return parts
end
