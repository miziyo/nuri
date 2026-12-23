# 작업 311p: Two-Winding Transformer (Three-Phase). 자기 회로 합성 부품이다.
#
# 식 출처: MathWorks 문서 (twowindingtransformerthreephase)의 자기 회로 식 (릴럭턴스와 맴돌이 전류 고리)을 글로 따른다.

const EE_WINDING_CONNECTIONS = (:wye_floating, :wye_neutral, :wye_grounded, :delta1, :delta11)

"""
    TwoWindingTransformerThreePhase(; rated_power_VA=100e6, rated_frequency_Hz=60, winding1=:wye_floating,
        primary_voltage_V=4160, winding2=:wye_floating, secondary_voltage_V=24e3, core=:three_limb,
        primary_resistance_pu=0.01, secondary_resistance_pu=0.01, leakage=false, primary_leakage_pu=0.001,
        secondary_leakage_pu=0.001, magnetizing_resistance=false, magnetizing_resistance_pu=500,
        magnetizing_reactance=false, magnetizing_reactance_pu=500, zero_sequence_reactance_pu=0.5, saturation=false,
        saturation_currents_pu=[0, 0.002, 1, 2], saturation_fluxes_pu=[0, 1.2, 1.5, 1.51])

Simscape Two-Winding Transformer (Three-Phase)다 (회로 임피던스 매개변수화, 선택적 포화).
포트는 (a1, b1, c1, [n1], a2, b2, c2, [n2])다. n은 결선이 `:wye_neutral`일 때만 있다.
결선: `:wye_floating` (내부 중성점), `:wye_neutral` (중성점 포트), `:wye_grounded` (접지), `:delta1` (권선 k가 상 k → 다음 상,
Y보다 30° 늦음), `:delta11` (권선 k가 상 k → 앞 상, 30° 빠름). 전압은 선간 실효값이다.

권선 기준: V_w = V/√3 (Y) 또는 V (Δ), Z_b = V_w²/(S/3), 권선 수 n = V_w. 리액턴스 pu x는 L = x Z_b/ω다.
자기 회로 (상 k의 다리, 위 요크 T에서 아래 요크 (기준)로):

    T → 1차 변환기 (n₁) → m_k → 2차 변환기 (n₂) → l_k → R = n₁²/L_m → e_k → 맴돌이 G = n₁²/R_m → 아래 요크 (기준)
    누설: R_l1 = n₁²/L_p (m_k–T, 1차 변환기와 병렬), R_l2 = n₂²/L_s (l_k–m_k, 2차와 병렬)
    영상: T → 기준 R_0 = (1/3) n₁²/(L_0 − L_p) (3다리), R_0 = n₁²/L_m (5다리, R_m이 있으면 맴돌이 고리가 직렬로 더 있음)

포화 (`saturation=true`, 작업 311x, PC Simscape 측정으로 정함): 다리 릴럭턴스 R = n₁²/L_m 자리를 표 φ/φ_b → i/i_b로
바꾼다. 기자력 F = n₁ i_b 표(φ/φ_b), i_b = √2 (S/3)/V_w1, φ_b = √2 V_w1/(ω n₁). 표는 선형 보간, 밖은 끝 구간 기울기,
원점 대칭이다. 이때 L_m은 쓰지 않는다. 5다리 귀환 다리도 같은 표로 포화하고, 3다리 영상 가지는 선형 그대로다.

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
    # 포화 표 φ(i) (pu, 원점 대칭으로 펼침). 비어 있으면 포화 없음.
    saturation_currents_pu::Vector{Float64}
    saturation_fluxes_pu::Vector{Float64}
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
        magnetizing_reactance=false, magnetizing_reactance_pu=500, zero_sequence_reactance_pu=0.5, saturation=false,
        saturation_currents_pu=[0, 0.002, 1, 2], saturation_fluxes_pu=[0, 1.2, 1.5, 1.51])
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
        ee_positive_parameter(zero_sequence_reactance_pu, :zero_sequence_reactance_pu),
        ee_saturation_table(saturation, saturation_currents_pu, saturation_fluxes_pu)...)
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
    winding = ee_transformer_windings(transformer)[side]
    return transformer_winding_voltage_V(winding.voltage_V, winding.connection)^2 / (transformer.rated_power_VA / 3)
end

# 권선 목록: 결선, 정격 선간 전압, 저항 pu, 누설 pu (1차부터 자기 회로 사슬 순서).
ee_transformer_windings(transformer::TwoWindingTransformerThreePhase) = (
    (connection=transformer.winding1, voltage_V=transformer.primary_voltage_V,
        resistance_pu=transformer.primary_resistance_pu, leakage_pu=transformer.primary_leakage_pu),
    (connection=transformer.winding2, voltage_V=transformer.secondary_voltage_V,
        resistance_pu=transformer.secondary_resistance_pu, leakage_pu=transformer.secondary_leakage_pu))

ee_transformer_port_count(windings) = sum(3 + (winding.connection === :wye_neutral) for winding in windings)

composite_port_domains(transformer::TwoWindingTransformerThreePhase) =
    ntuple(_ -> Electrical, ee_transformer_port_count(ee_transformer_windings(transformer)))

# 권선 k의 (시작, 끝) 마디. phases는 상 포트 번호, neutral은 Y 중성점 마디.
function ee_winding_nodes(connection, phases, neutral, k)
    if connection === :delta1
        return phases[k], phases[mod1(k + 1, 3)]
    elseif connection === :delta11
        return phases[k], phases[mod1(k - 1, 3)]
    end
    return phases[k], neutral
end

# 다리의 자기 마디 사슬: T (위 요크) → 권선 1 → m → 권선 2 → l → 권선 3 → s → 다리 릴럭턴스.
const EE_LIMB_NODES = ("T", "m", "l", "s")
ee_limb_node(index, phase) = index == 1 ? "T" : EE_LIMB_NODES[index] * phase

composite_parts(transformer::TwoWindingTransformerThreePhase) =
    ee_transformer_parts(transformer, ee_transformer_windings(transformer))

# 포화 표 (pu) 검사: 꺼져 있으면 빈 표.
function ee_saturation_table(saturation, currents_pu, fluxes_pu)
    if Bool(saturation)
        currents = Float64.(collect(currents_pu))
        fluxes = Float64.(collect(fluxes_pu))
        if length(currents) != length(fluxes) || length(currents) < 2 || currents[1] != 0 || fluxes[1] != 0
            throw(ArgumentError("saturation tables need the same length (at least 2) and must start at 0"))
        end
        if any(diff(currents) .<= 0) || any(diff(fluxes) .<= 0)
            throw(ArgumentError("saturation tables must be strictly increasing"))
        end
        return currents, fluxes
    end
    return Float64[], Float64[]
end

"""
    EESaturableEddyLimb(flux_table_Wb, mmf_table_A, conductance_S)

포화 다리 릴럭턴스와 맴돌이 고리를 직렬로 묶은 자기 부품 (포트 N, S)이다. 상태는 다리 자속 φ다:

    F = G dφ/dt + F_sat(φ),   F_sat = 표 (선형 보간, 끝 구간 기울기 연장)

자속이 상태라서 회로망 Newton은 선형 식만 푼다 (포화 표의 급한 꺾임에서 기자력으로 푸는 Newton이 수렴하지 않는 것을 피함).
"""
struct EESaturableEddyLimb <: Component
    flux_table_Wb::Vector{Float64}
    mmf_table_A::Vector{Float64}
    conductance_S::Float64
end

port_domains(::EESaturableEddyLimb) = (Magnetic, Magnetic)
component_states(::EESaturableEddyLimb) = 1
initial_states(::EESaturableEddyLimb) = [0.0]

@inline function evaluate!(residual, jacobian, component::EESaturableEddyLimb, view, point, mode)
    ee_stamp_branch!(residual, jacobian, view, point, 1, 2, 0.0, state(point, view, 1))
    return nothing
end

@inline function state_derivatives!(dx, component::EESaturableEddyLimb, view, point, mode)
    mmf_A = across(point, view, 1) - across(point, view, 2)
    saturation_A = ee_linear_extrapolate(component.flux_table_Wb, component.mmf_table_A, state(point, view, 1))
    dx[view.states[1]] = (mmf_A - saturation_A) / component.conductance_S
    return nothing
end

# 포화 표를 자속 [Wb]·기자력 [A] 표로 바꾼다: F = n₁ i_b 표(φ/φ_b), 원점 대칭.
function ee_saturation_mmf_table(transformer, turns1, winding_voltage_V)
    omega = 2pi * transformer.rated_frequency_Hz
    current_base_A = sqrt(2) * (transformer.rated_power_VA / 3) / winding_voltage_V
    flux_base_Wb = sqrt(2) * winding_voltage_V / (omega * turns1)
    return ee_symmetric_table(transformer.saturation_currents_pu .* (turns1 * current_base_A),
        transformer.saturation_fluxes_pu .* flux_base_Wb)
end

# 다리 (릴럭턴스 + 맴돌이 고리)를 parts에 넣는다. 포화이고 맴돌이 고리가 있으면 한 부품 (자속 상태)으로 묶는다.
function ee_push_limb!(parts, transformer, name, linear_reluctance, eddy_conductance_S, top, middle, bottom, turns1)
    saturated = !isempty(transformer.saturation_currents_pu)
    if saturated && eddy_conductance_S > 0
        mmf, flux = ee_saturation_mmf_table(transformer, turns1, turns1)
        push!(parts, (name, EESaturableEddyLimb(flux, mmf, eddy_conductance_S), (top, bottom)))
        return parts
    end
    lower = eddy_conductance_S > 0 ? middle : bottom
    if saturated
        mmf, flux = ee_saturation_mmf_table(transformer, turns1, turns1)
        push!(parts, (name, NonlinearReluctance(mmf, flux), (top, lower)))
    else
        push!(parts, (name, FundamentalReluctance(; reluctance_1_H=linear_reluctance), (top, lower)))
    end
    if eddy_conductance_S > 0
        push!(parts, ("eddy_" * name, EddyCurrent(; conductance_S=eddy_conductance_S, series_reluctance_1_H=0,
            parallel_permeance_H=0), (middle, bottom)))
    end
    return parts
end

function ee_transformer_parts(transformer, windings)
    parts = Tuple{String, Component, Tuple}[]
    omega = 2pi * transformer.rated_frequency_Hz
    power_VA = transformer.rated_power_VA
    turns = [transformer_winding_voltage_V(w.voltage_V, w.connection) for w in windings]
    bases = [turns[side]^2 / (power_VA / 3) for side in eachindex(windings)]
    phase_ports = Tuple{Int, Int, Int}[]
    neutrals = Any[]
    next_port = 1
    for (side, winding) in enumerate(windings)
        push!(phase_ports, (next_port, next_port + 1, next_port + 2))
        next_port += 3
        if winding.connection === :wye_neutral
            push!(neutrals, next_port)
            next_port += 1
        else
            push!(neutrals, winding.connection === :wye_grounded ? "earth" : "n$side")
        end
    end
    base1 = bases[1]
    primary_leakage_H = transformer.leakage ? windings[1].leakage_pu * base1 / omega : 0.0
    magnetizing_H = transformer.magnetizing_reactance_pu * base1 / omega
    limb_reluctance = transformer.magnetizing_reactance ? turns[1]^2 / magnetizing_H : 0.0
    last = length(windings) + 1
    for (k, phase) in enumerate(("a", "b", "c"))
        for (side, winding) in enumerate(windings)
            upper = ee_limb_node(side, phase)
            lower = ee_limb_node(side + 1, phase)
            start, finish = ee_winding_nodes(winding.connection, phase_ports[side], neutrals[side], k)
            coil_start = start
            if winding.resistance_pu > 0
                coil_start = "w$(side)$(phase)"
                push!(parts, ("winding$(side)_resistor_$phase",
                    Resistor(; resistance_Ohm=winding.resistance_pu * bases[side]), (start, coil_start)))
            end
            push!(parts, ("winding$(side)_$phase", ElectromagneticConverter(; turns=turns[side]),
                (coil_start, finish, upper, lower)))
            if transformer.leakage
                leakage_H = winding.leakage_pu * bases[side] / omega
                push!(parts, ("leakage$(side)_$phase", FundamentalReluctance(; reluctance_1_H=turns[side]^2 / leakage_H),
                    (lower, upper)))
            end
        end
        eddy_S = transformer.magnetizing_resistance ? turns[1]^2 / (transformer.magnetizing_resistance_pu * base1) : 0.0
        ee_push_limb!(parts, transformer, "limb_$phase", limb_reluctance, eddy_S, ee_limb_node(last, phase), "e$phase",
            "core", turns[1])
    end
    if transformer.core === :three_limb
        zero_sequence_H = transformer.zero_sequence_reactance_pu * base1 / omega
        zero_reluctance = turns[1]^2 / (3 * (zero_sequence_H - primary_leakage_H))
    else
        zero_reluctance = limb_reluctance
    end
    if transformer.core === :three_limb
        push!(parts, ("zero_sequence", FundamentalReluctance(; reluctance_1_H=zero_reluctance), ("T", "core")))
    else
        # 5다리 철심은 귀환 다리에도 같은 맴돌이 고리가 직렬로 있다 (PC Simscape 비교로 확인). 포화도 같은 표다.
        eddy_S = transformer.magnetizing_resistance ? turns[1]^2 / (transformer.magnetizing_resistance_pu * base1) : 0.0
        ee_push_limb!(parts, transformer, "zero_sequence", zero_reluctance, eddy_S, "T", "e0", "core", turns[1])
    end
    push!(parts, ("core_reference", EECoreReference(), ("core",)))
    if any(winding -> winding.connection === :wye_grounded, windings)
        push!(parts, ("earth", ElectricalReference(), ("earth",)))
    end
    return parts
end

# 작업 311q: Three-Winding Transformer (Three-Phase). 2권선 변압기와 같은 자기 회로에 권선 하나를 사슬로 더한다.

"""
    ThreeWindingTransformerThreePhase(; rated_power_VA=100e6, rated_frequency_Hz=60, winding1=:wye_floating,
        primary_voltage_V=4160, winding2=:wye_floating, secondary_voltage_V=24e3, winding3=:wye_floating,
        tertiary_voltage_V=24e3, core=:three_limb, primary_resistance_pu=0.01, secondary_resistance_pu=0.01,
        tertiary_resistance_pu=0.01, leakage=false, primary_leakage_pu=0.001, secondary_leakage_pu=0.001,
        tertiary_leakage_pu=0.001, magnetizing_resistance=false, magnetizing_resistance_pu=500,
        magnetizing_reactance=false, magnetizing_reactance_pu=500, zero_sequence_reactance_pu=0.5, saturation=false,
        saturation_currents_pu=[0, 0.002, 1, 2], saturation_fluxes_pu=[0, 1.2, 1.5, 1.51])

Simscape Three-Winding Transformer (Three-Phase)다. 포화 (`saturation`)는 2권선과 같다. 포트는 (a1, b1, c1, [n1], a2, b2, c2, [n2],
a3, b3, c3, [n3])다. 결선, pu 기준, 권선 수는 [`TwoWindingTransformerThreePhase`](@ref)와 같다 (권선마다 자기 기준).
다리 자기 회로는 T → 1차 (n₁) → m_k → 첫 2차 (n₂) → l_k → 둘째 2차 (n₃) → s_k → R = n₁²/L_m → (맴돌이) → 기준이다.
누설 R_lj = n_j²/L_j는 권선 j 변환기와 병렬이다. 영상 가지와 5다리 귀환 다리는 2권선과 같다.
가정: 누설 가지가 사슬 꼴이다 (문서 그림을 못 읽음, Simscape 비교로 확인할 것).
"""
struct ThreeWindingTransformerThreePhase <: CompositeComponent
    rated_power_VA::Float64
    rated_frequency_Hz::Float64
    winding1::Symbol
    primary_voltage_V::Float64
    winding2::Symbol
    secondary_voltage_V::Float64
    winding3::Symbol
    tertiary_voltage_V::Float64
    core::Symbol
    primary_resistance_pu::Float64
    secondary_resistance_pu::Float64
    tertiary_resistance_pu::Float64
    leakage::Bool
    primary_leakage_pu::Float64
    secondary_leakage_pu::Float64
    tertiary_leakage_pu::Float64
    magnetizing_resistance::Bool
    magnetizing_resistance_pu::Float64
    magnetizing_reactance::Bool
    magnetizing_reactance_pu::Float64
    zero_sequence_reactance_pu::Float64
    # 포화 표 φ(i) (pu, 원점 대칭으로 펼침). 비어 있으면 포화 없음.
    saturation_currents_pu::Vector{Float64}
    saturation_fluxes_pu::Vector{Float64}
end

function ThreeWindingTransformerThreePhase(; rated_power_VA=100e6, rated_frequency_Hz=60, winding1=:wye_floating,
        primary_voltage_V=4160, winding2=:wye_floating, secondary_voltage_V=24e3, winding3=:wye_floating,
        tertiary_voltage_V=24e3, core=:three_limb, primary_resistance_pu=0.01, secondary_resistance_pu=0.01,
        tertiary_resistance_pu=0.01, leakage=false, primary_leakage_pu=0.001, secondary_leakage_pu=0.001,
        tertiary_leakage_pu=0.001, magnetizing_resistance=false, magnetizing_resistance_pu=500,
        magnetizing_reactance=false, magnetizing_reactance_pu=500, zero_sequence_reactance_pu=0.5, saturation=false,
        saturation_currents_pu=[0, 0.002, 1, 2], saturation_fluxes_pu=[0, 1.2, 1.5, 1.51])
    if core ∉ (:three_limb, :five_limb)
        throw(ArgumentError("core must be :three_limb or :five_limb"))
    end
    transformer = ThreeWindingTransformerThreePhase(ee_positive_parameter(rated_power_VA, :rated_power_VA),
        ee_positive_parameter(rated_frequency_Hz, :rated_frequency_Hz), ee_winding_connection(winding1, :winding1),
        ee_positive_parameter(primary_voltage_V, :primary_voltage_V), ee_winding_connection(winding2, :winding2),
        ee_positive_parameter(secondary_voltage_V, :secondary_voltage_V), ee_winding_connection(winding3, :winding3),
        ee_positive_parameter(tertiary_voltage_V, :tertiary_voltage_V), core,
        ee_nonnegative_parameter(primary_resistance_pu, :primary_resistance_pu),
        ee_nonnegative_parameter(secondary_resistance_pu, :secondary_resistance_pu),
        ee_nonnegative_parameter(tertiary_resistance_pu, :tertiary_resistance_pu), Bool(leakage),
        ee_positive_parameter(primary_leakage_pu, :primary_leakage_pu),
        ee_positive_parameter(secondary_leakage_pu, :secondary_leakage_pu),
        ee_positive_parameter(tertiary_leakage_pu, :tertiary_leakage_pu), Bool(magnetizing_resistance),
        ee_positive_parameter(magnetizing_resistance_pu, :magnetizing_resistance_pu), Bool(magnetizing_reactance),
        ee_positive_parameter(magnetizing_reactance_pu, :magnetizing_reactance_pu),
        ee_positive_parameter(zero_sequence_reactance_pu, :zero_sequence_reactance_pu),
        ee_saturation_table(saturation, saturation_currents_pu, saturation_fluxes_pu)...)
    leakage_pu = transformer.leakage ? transformer.primary_leakage_pu : 0.0
    if core === :three_limb && transformer.zero_sequence_reactance_pu <= leakage_pu
        throw(ArgumentError("zero_sequence_reactance_pu must exceed primary_leakage_pu"))
    end
    return transformer
end

ee_transformer_windings(transformer::ThreeWindingTransformerThreePhase) = (
    (connection=transformer.winding1, voltage_V=transformer.primary_voltage_V,
        resistance_pu=transformer.primary_resistance_pu, leakage_pu=transformer.primary_leakage_pu),
    (connection=transformer.winding2, voltage_V=transformer.secondary_voltage_V,
        resistance_pu=transformer.secondary_resistance_pu, leakage_pu=transformer.secondary_leakage_pu),
    (connection=transformer.winding3, voltage_V=transformer.tertiary_voltage_V,
        resistance_pu=transformer.tertiary_resistance_pu, leakage_pu=transformer.tertiary_leakage_pu))

function transformer_base_impedance_Ohm(transformer::ThreeWindingTransformerThreePhase, side)
    winding = ee_transformer_windings(transformer)[side]
    return transformer_winding_voltage_V(winding.voltage_V, winding.connection)^2 / (transformer.rated_power_VA / 3)
end

composite_port_domains(transformer::ThreeWindingTransformerThreePhase) =
    ntuple(_ -> Electrical, ee_transformer_port_count(ee_transformer_windings(transformer)))

composite_parts(transformer::ThreeWindingTransformerThreePhase) =
    ee_transformer_parts(transformer, ee_transformer_windings(transformer))
