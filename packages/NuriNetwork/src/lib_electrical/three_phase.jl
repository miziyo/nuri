# 작업 306b: 3상 원천, 3상 RLC·부하, 3상 연결 블록.
#
# Simscape의 합성 3상 포트 (~)는 상마다 따로 포트 (a, b, c)로 펼친다 (Expanded three-phase ports와 같다).
# 상 순서는 a, b, c이고 b는 −2π/3, c는 +2π/3만큼 앞선다 (문서 식).

# 포트 하나를 기준 전압 0에 묶는다. 내부 미지수 k는 그 포트로 들어가는 전류다.
@inline function ee_stamp_ground_short!(residual, jacobian, view, point, port, k)
    current_A = internal(point, view, k)
    add_flow!(residual, view, port, current_A)
    add_jacobian!(jacobian, port_node(view, port), view.internals[k], 1.0)
    add_equation!(residual, view, k, across(point, view, port))
    add_jacobian!(jacobian, view.internals[k], port_node(view, port), 1.0)
    return current_A
end

# 포트에서 기준으로 흐르는 누설 전류 G v를 더한다.
@inline function ee_stamp_ground_conductance!(residual, jacobian, view, point, port, conductance_S)
    add_flow!(residual, view, port, conductance_S * across(point, view, port))
    add_jacobian!(jacobian, port_node(view, port), port_node(view, port), conductance_S)
    return nothing
end

# 상 k (1 = a, 2 = b, 3 = c)의 위상 지연 [rad]: a 0, b −2π/3, c +2π/3.
@inline ee_phase_offset_rad(phase) = phase == 1 ? 0.0 : (phase == 2 ? -2pi / 3 : 2pi / 3)

"""
    ElectricalReference()

포트 하나의 전압을 0 [V]로 묶는다 (Simscape Electrical Electrical Reference). 케이스 파일의 "ground" 절점과 같다.
"""
struct ElectricalReference <: Component end

port_domains(::ElectricalReference) = (Electrical,)
component_internals(::ElectricalReference) = 1

@inline function evaluate!(residual, jacobian, ::ElectricalReference, view, point, mode)
    ee_stamp_ground_short!(residual, jacobian, view, point, 1, 1)
    return nothing
end

"""
    OpenCircuitThreePhase()

포트 (a, b, c)이고 어느 상으로도 전류가 흐르지 않는다 (Open Circuit (Three-Phase)).
"""
struct OpenCircuitThreePhase <: Component end

port_domains(::OpenCircuitThreePhase) = ntuple(_ -> Electrical, 3)
evaluate!(residual, jacobian, ::OpenCircuitThreePhase, view, point, mode) = nothing

"""
    GroundedNeutral()

포트 (a, b, c)이고 세 상을 모두 기준 (0 V)에 묶는다 (Grounded Neutral (Three-Phase)).
"""
struct GroundedNeutral <: Component end

port_domains(::GroundedNeutral) = ntuple(_ -> Electrical, 3)
component_internals(::GroundedNeutral) = 3

@inline function evaluate!(residual, jacobian, ::GroundedNeutral, view, point, mode)
    for phase in 1:3
        ee_stamp_ground_short!(residual, jacobian, view, point, phase, phase)
    end
    return nothing
end

"""
    FloatingNeutral(; parasitic_conductance_S=1e-12)

포트 (a, b, c)를 한 중성점으로 잇는다 (v_a = v_b = v_c). 중성점에서 기준으로 누설 G v_a가 흐른다
(Floating Neutral (Three-Phase)).
"""
struct FloatingNeutral <: Component
    parasitic_conductance_S::Float64
end

FloatingNeutral(; parasitic_conductance_S=1e-12) =
    FloatingNeutral(ee_nonnegative_parameter(parasitic_conductance_S, :parasitic_conductance_S))

port_domains(::FloatingNeutral) = ntuple(_ -> Electrical, 3)
component_internals(::FloatingNeutral) = 2

@inline function evaluate!(residual, jacobian, component::FloatingNeutral, view, point, mode)
    ee_stamp_short!(residual, jacobian, view, point, 2, 1, 1)
    ee_stamp_short!(residual, jacobian, view, point, 3, 1, 2)
    ee_stamp_ground_conductance!(residual, jacobian, view, point, 1, component.parasitic_conductance_S)
    return nothing
end

"""
    NeutralPort(; parasitic_conductance_S=1e-12)

포트 (a, b, c, n)이고 세 상을 중성점 포트 n에 잇는다. n에서 기준으로 누설 G v_n이 흐른다
(Neutral Port (Three-Phase)).
"""
struct NeutralPort <: Component
    parasitic_conductance_S::Float64
end

NeutralPort(; parasitic_conductance_S=1e-12) =
    NeutralPort(ee_nonnegative_parameter(parasitic_conductance_S, :parasitic_conductance_S))

port_domains(::NeutralPort) = ntuple(_ -> Electrical, 4)
component_internals(::NeutralPort) = 3

@inline function evaluate!(residual, jacobian, component::NeutralPort, view, point, mode)
    for phase in 1:3
        ee_stamp_short!(residual, jacobian, view, point, phase, 4, phase)
    end
    ee_stamp_ground_conductance!(residual, jacobian, view, point, 4, component.parasitic_conductance_S)
    return nothing
end

"""
    DeltaReference()

포트 (a, b, c)이고 선간 전압 삼각형의 중심을 기준으로 둔다: v_a + v_b + v_c = 0.
같은 전류 i가 각 상에서 부품으로 들어가 기준으로 나간다 (기준과 떨어진 삼각 결선에서는 i = 0).
문서에 식이 없어 이렇게 가정한다 (Delta Reference (Three-Phase)).
"""
struct DeltaReference <: Component end

port_domains(::DeltaReference) = ntuple(_ -> Electrical, 3)
component_internals(::DeltaReference) = 1

@inline function evaluate!(residual, jacobian, ::DeltaReference, view, point, mode)
    current_A = internal(point, view, 1)
    voltage_sum_V = 0.0
    for phase in 1:3
        add_flow!(residual, view, phase, current_A)
        add_jacobian!(jacobian, port_node(view, phase), view.internals[1], 1.0)
        voltage_sum_V += across(point, view, phase)
        add_jacobian!(jacobian, view.internals[1], port_node(view, phase), 1.0)
    end
    add_equation!(residual, view, 1, voltage_sum_V)
    return nothing
end

"""
    PhaseSplitter()

포트 (~a, ~b, ~c, a, b, c)이고 합성 포트의 각 상을 단상 포트에 단락으로 잇는다 (Phase Splitter).
"""
struct PhaseSplitter <: Component end

port_domains(::PhaseSplitter) = ntuple(_ -> Electrical, 6)
component_internals(::PhaseSplitter) = 3

@inline function evaluate!(residual, jacobian, ::PhaseSplitter, view, point, mode)
    for phase in 1:3
        ee_stamp_short!(residual, jacobian, view, point, phase, phase + 3, phase)
    end
    return nothing
end

"""
    PhasePermute()

포트 (a1, b1, c1, a2, b2, c2)이고 상 순서를 돌린다: a1 → c2, b1 → a2, c1 → b2 (Phase Permute).
"""
struct PhasePermute <: Component end

port_domains(::PhasePermute) = ntuple(_ -> Electrical, 6)
component_internals(::PhasePermute) = 3

@inline function evaluate!(residual, jacobian, ::PhasePermute, view, point, mode)
    ee_stamp_short!(residual, jacobian, view, point, 1, 6, 1)
    ee_stamp_short!(residual, jacobian, view, point, 2, 4, 2)
    ee_stamp_short!(residual, jacobian, view, point, 3, 5, 3)
    return nothing
end

"""
    three_phase_source_impedance(impedance, line_voltage_rms_V, frequency_Hz, short_circuit_power_VA, xr_ratio,
                                 resistance_Ohm, inductance_H)

3상 원천의 직렬 임피던스 (R [Ω], L [H])를 돌려준다. `:xr_ratio`는 단락 용량 S_sc와 X/R 비 φ로
R = V²/(S_sc √(1 + φ²)), X = φ R, L = X/(2π f)다. `:none`, `:series_r`, `:series_l`, `:series_rl`은 주어진 값을 쓴다.
"""
function three_phase_source_impedance(impedance, line_voltage_rms_V, frequency_Hz, short_circuit_power_VA, xr_ratio,
        resistance_Ohm, inductance_H)
    if impedance == :none
        return 0.0, 0.0
    elseif impedance == :xr_ratio
        power_VA = positive_electrical_parameter(short_circuit_power_VA, :short_circuit_power_VA)
        ratio = ee_nonnegative_parameter(xr_ratio, :xr_ratio)
        resistance = line_voltage_rms_V^2 / (power_VA * sqrt(1 + ratio^2))
        return resistance, ratio * resistance / (2pi * frequency_Hz)
    elseif impedance == :series_r
        return positive_electrical_parameter(resistance_Ohm, :resistance_Ohm), 0.0
    elseif impedance == :series_l
        return 0.0, positive_electrical_parameter(inductance_H, :inductance_H)
    elseif impedance == :series_rl
        return positive_electrical_parameter(resistance_Ohm, :resistance_Ohm),
            positive_electrical_parameter(inductance_H, :inductance_H)
    end
    throw(ArgumentError("impedance must be :none, :xr_ratio, :series_r, :series_l or :series_rl"))
end

"""
    ThreePhaseVoltageSource(; line_voltage_rms_V=√3·100/√2, phase_shift_rad=0, frequency_Hz=60, impedance=:xr_ratio,
                            short_circuit_power_VA=1e6, xr_ratio=15, resistance_Ohm=0.01, inductance_H=3.97e-4,
                            parasitic_conductance_S=0, harmonic_orders=Float64[], harmonic_ratios=Float64[])

Voltage Source (Three-Phase)다. 포트 (a, b, c, n). 상 k의 원천 전압 (n 기준)은

    v_k = V₀ [sin(2π f t + φ + θ_k) + Σ_h r_h sin(h (2π f t + φ) + h θ_k)],   V₀ = √2 V_LL/√3

이고 θ_a = 0, θ_b = −2π/3, θ_c = +2π/3다 (고조파 차수 h, 비 r_h는 Source harmonics 선택지).
원천 뒤에 직렬 R, L이 붙고 (`three_phase_source_impedance`), L에는 병렬 누설 G가 있다.
"""
struct ThreePhaseVoltageSource <: CompositeComponent
    phase_waveforms::Vector{Waveform}
    resistance_Ohm::Float64
    inductance_H::Float64
    parasitic_conductance_S::Float64
end

function ThreePhaseVoltageSource(; line_voltage_rms_V=sqrt(3) * 100 / sqrt(2), phase_shift_rad=0, frequency_Hz=60,
        impedance=:xr_ratio, short_circuit_power_VA=1e6, xr_ratio=15, resistance_Ohm=0.01, inductance_H=3.97e-4,
        parasitic_conductance_S=0, harmonic_orders=Float64[], harmonic_ratios=Float64[])
    voltage_V = ee_nonnegative_parameter(line_voltage_rms_V, :line_voltage_rms_V)
    frequency_Hz = positive_electrical_parameter(frequency_Hz, :frequency_Hz)
    phase_shift_rad = finite_electrical_parameter(phase_shift_rad, :phase_shift_rad)
    if length(harmonic_orders) != length(harmonic_ratios)
        throw(ArgumentError("harmonic_orders and harmonic_ratios need the same length"))
    end
    peak_V = sqrt(2) * voltage_V / sqrt(3)
    waveforms = Waveform[]
    for phase in 1:3
        offset_rad = ee_phase_offset_rad(phase)
        waveform = SineWaveform(; amplitude=peak_V, frequency_Hz=frequency_Hz, phase_rad=phase_shift_rad + offset_rad)
        for (order, ratio) in zip(harmonic_orders, harmonic_ratios)
            order = positive_electrical_parameter(order, :harmonic_orders)
            harmonic = SineWaveform(; amplitude=peak_V * finite_electrical_parameter(ratio, :harmonic_ratios),
                frequency_Hz=order * frequency_Hz, phase_rad=order * (phase_shift_rad + offset_rad))
            waveform = SumWaveform(waveform, harmonic)
        end
        push!(waveforms, waveform)
    end
    resistance, inductance = three_phase_source_impedance(impedance, voltage_V, frequency_Hz, short_circuit_power_VA,
        xr_ratio, resistance_Ohm, inductance_H)
    return ThreePhaseVoltageSource(waveforms, resistance, inductance,
        ee_nonnegative_parameter(parasitic_conductance_S, :parasitic_conductance_S))
end

composite_port_domains(::ThreePhaseVoltageSource) = ntuple(_ -> Electrical, 4)

function composite_parts(composite::ThreePhaseVoltageSource)
    parts = Tuple{String, Component, Tuple}[]
    names = ("a", "b", "c")
    for phase in 1:3
        name = names[phase]
        # 원천 (n → 원천 마디), 직렬 R (원천 마디 → R 마디), 직렬 L (→ 상 포트). 없는 소자는 건너뛴다.
        source_node = composite.resistance_Ohm > 0 || composite.inductance_H > 0 ? "source_$name" : phase
        push!(parts, ("source_$name", WaveformVoltageSource(composite.phase_waveforms[phase]), (source_node, 4)))
        if composite.resistance_Ohm > 0
            resistor_node = composite.inductance_H > 0 ? "resistor_$name" : phase
            push!(parts, ("resistance_$name", Resistor(; resistance_Ohm=composite.resistance_Ohm),
                (source_node, resistor_node)))
        else
            resistor_node = source_node
        end
        if composite.inductance_H > 0
            push!(parts, ("inductance_$name", Inductor(; inductance_H=composite.inductance_H,
                parallel_conductance_S=composite.parasitic_conductance_S), (resistor_node, phase)))
        end
    end
    return parts
end

"""
    ThreePhaseCurrentSource(; current_rms_A=100/√2, phase_shift_rad=0, frequency_Hz=60)

Current Source (Three-Phase)다. 포트 (a, b, c, n). 상 k의 전류는 n에서 원천을 지나 상 포트로 나간다:
i_k = √2 I sin(2π f t + φ + θ_k), θ_a = 0, θ_b = −2π/3, θ_c = +2π/3.
"""
struct ThreePhaseCurrentSource <: CompositeComponent
    phase_waveforms::Vector{SineWaveform}
end

function ThreePhaseCurrentSource(; current_rms_A=100 / sqrt(2), phase_shift_rad=0, frequency_Hz=60)
    peak_A = sqrt(2) * finite_electrical_parameter(current_rms_A, :current_rms_A)
    phase_shift_rad = finite_electrical_parameter(phase_shift_rad, :phase_shift_rad)
    waveforms = [SineWaveform(; amplitude=peak_A, frequency_Hz=frequency_Hz,
        phase_rad=phase_shift_rad + ee_phase_offset_rad(phase)) for phase in 1:3]
    return ThreePhaseCurrentSource(waveforms)
end

composite_port_domains(::ThreePhaseCurrentSource) = ntuple(_ -> Electrical, 4)

function composite_parts(composite::ThreePhaseCurrentSource)
    parts = Tuple{String, Component, Tuple}[]
    names = ("a", "b", "c")
    for phase in 1:3
        push!(parts, ("source_$(names[phase])", WaveformCurrentSource(composite.phase_waveforms[phase]), (phase, 4)))
    end
    return parts
end

"""
    ControlledThreePhaseSource(; quantity=:voltage, input_type=:instantaneous, frequency_Hz=60,
                               parasitic_conductance_S=0)

Controlled Voltage Source (Three-Phase) (`quantity=:voltage`)와 Controlled Current Source (Three-Phase)
(`:current`)다. 포트 (a, b, c, n).

- `input_type=:instantaneous`: 입력 3개 [u_a, u_b, u_c]가 상 값이다.
- `:sinusoidal`: 입력 2개 [크기, φ]. 전압은 크기 = 선간 실효값 V_t, 상 값 √2 V_t/√3 sin(2π f t + φ + θ_k).
  전류는 크기 = 상 실효값 I, 상 값 √2 I sin(2π f t + φ + θ_k).

전압 원천은 v_k − v_n = 상 값이다 (내부 미지수는 원천을 지나 상 포트로 나가는 전류). 전류 원천은 상 값의 전류를
n에서 상 포트로 내보내고, 상과 n 사이에 병렬 누설 G가 있다.
"""
struct ControlledThreePhaseSource <: Component
    voltage::Bool
    sinusoidal::Bool
    angular_frequency_rad_s::Float64
    parasitic_conductance_S::Float64
end

function ControlledThreePhaseSource(; quantity=:voltage, input_type=:instantaneous, frequency_Hz=60,
        parasitic_conductance_S=0)
    if quantity != :voltage && quantity != :current
        throw(ArgumentError("quantity must be :voltage or :current"))
    end
    if input_type != :instantaneous && input_type != :sinusoidal
        throw(ArgumentError("input_type must be :instantaneous or :sinusoidal"))
    end
    return ControlledThreePhaseSource(quantity == :voltage, input_type == :sinusoidal,
        2pi * positive_electrical_parameter(frequency_Hz, :frequency_Hz),
        ee_nonnegative_parameter(parasitic_conductance_S, :parasitic_conductance_S))
end

port_domains(::ControlledThreePhaseSource) = ntuple(_ -> Electrical, 4)
component_internals(component::ControlledThreePhaseSource) = component.voltage ? 3 : 0
component_inputs(component::ControlledThreePhaseSource) = component.sinusoidal ? 2 : 3

# 상 값 (전압 [V] 또는 전류 [A])과 그 시간 편미분 (입력은 고정).
@inline function controlled_phase_value(component::ControlledThreePhaseSource, point, view, phase)
    if !component.sinusoidal
        return input(point, view, phase), 0.0
    end
    magnitude = input(point, view, 1)
    peak = component.voltage ? sqrt(2) * magnitude / sqrt(3) : sqrt(2) * magnitude
    angle_rad = component.angular_frequency_rad_s * point.t + input(point, view, 2) + ee_phase_offset_rad(phase)
    return peak * sin(angle_rad), peak * component.angular_frequency_rad_s * cos(angle_rad)
end

@inline function evaluate!(residual, jacobian, component::ControlledThreePhaseSource, view, point, mode)
    for phase in 1:3
        value, _ = controlled_phase_value(component, point, view, phase)
        if component.voltage
            # 원천 전류 i_k는 상 포트로 나간다: 상 포트로 들어가는 흐름량 −i_k, n으로 +i_k.
            current_A = internal(point, view, phase)
            add_flow!(residual, view, phase, -current_A)
            add_flow!(residual, view, 4, current_A)
            stamp_internal_flow!(jacobian, view, phase, 4, phase, -1.0)
            add_equation!(residual, view, phase, across(point, view, phase) - across(point, view, 4) - value)
            stamp_across_difference!(jacobian, view, phase, phase, 4)
        else
            add_flow!(residual, view, phase, -value)
            add_flow!(residual, view, 4, value)
            if component.parasitic_conductance_S > 0
                ee_stamp_branch!(residual, jacobian, view, point, phase, 4, component.parasitic_conductance_S)
            end
        end
    end
    return nothing
end

@inline function time_derivative!(rate, component::ControlledThreePhaseSource, view, point, mode)
    for phase in 1:3
        _, value_rate = controlled_phase_value(component, point, view, phase)
        if component.voltage
            add_equation!(rate, view, phase, -value_rate)
        else
            add_flow!(rate, view, phase, -value_rate)
            add_flow!(rate, view, 4, value_rate)
        end
    end
    return nothing
end

const EE_RLC_STRUCTURES = (:R, :L, :C, :series_RL, :series_RC, :series_LC, :series_RLC, :parallel_RL, :parallel_RC,
    :parallel_LC, :parallel_RLC)

# 구조 이름에 소자 글자 (R, L, C)가 있는지.
ee_structure_has(structure, element) = occursin(element, last(split(String(structure), '_')))
ee_structure_is_series(structure) = startswith(String(structure), "series")

"""
    RLCBranch

R, L, C를 직렬 또는 병렬로 묶은 가지 하나의 값이다 (3상 RLC·부하 공통). `structure`는 `:R`, `:L`, `:C`,
`:series_RL`, `:series_RC`, `:series_LC`, `:series_RLC`, `:parallel_RL`, `:parallel_RC`, `:parallel_LC`,
`:parallel_RLC`다. 축전기 직렬 기생 저항 r은 `:C`, `:parallel_RC`, `:parallel_LC`에서, 인덕터 병렬 기생 컨덕턴스 G는
`:L`, `:series_RL`, `:series_LC`, `:series_RLC`에서만 쓴다 (문서의 매개변수 활성 조건).

`bundle_series_resistance=true` (기본, Simscape, docs/problems/176)면 병렬 구조 (`:parallel_RC`, `:parallel_LC`)의 r은
병렬 묶음 전체 앞에 직렬로 놓인다. false면 예전처럼 축전기에만 직렬이다. Delta-Connected Load (T2),
Wye-Connected Load, RLC (Three-Phase)의 병렬 RC·LC에서 Simscape와 맞음을 확인했다 (docs/problems/176, 178).
"""
struct RLCBranch
    structure::Symbol
    resistance_Ohm::Float64
    inductance_H::Float64
    capacitance_F::Float64
    capacitor_series_resistance_Ohm::Float64
    inductor_parallel_conductance_S::Float64
    bundle_series_resistance::Bool

    function RLCBranch(structure::Symbol, resistance_Ohm, inductance_H, capacitance_F, capacitor_series_resistance_Ohm,
            inductor_parallel_conductance_S, bundle_series_resistance=true)
        if structure ∉ EE_RLC_STRUCTURES
            throw(ArgumentError("structure must be one of $(EE_RLC_STRUCTURES)"))
        end
        resistance = ee_structure_has(structure, "R") ? positive_electrical_parameter(resistance_Ohm, :resistance_Ohm) : 0.0
        inductance = ee_structure_has(structure, "L") ? positive_electrical_parameter(inductance_H, :inductance_H) : 0.0
        capacitance = ee_structure_has(structure, "C") ? positive_electrical_parameter(capacitance_F, :capacitance_F) : 0.0
        series_Ohm = 0.0
        if structure == :C || structure == :parallel_RC || structure == :parallel_LC
            series_Ohm = ee_nonnegative_parameter(capacitor_series_resistance_Ohm, :capacitor_series_resistance_Ohm)
        end
        conductance = 0.0
        if structure == :L || structure == :series_RL || structure == :series_LC || structure == :series_RLC
            conductance = ee_nonnegative_parameter(inductor_parallel_conductance_S, :inductor_parallel_conductance_S)
        end
        return new(structure, resistance, inductance, capacitance, series_Ohm, conductance, Bool(bundle_series_resistance))
    end
end

# 가지 하나를 from → to 사이에 부품 목록으로 더한다. 직렬은 R, L, C 순서로 중간 마디를 둔다.
function ee_push_branch_parts!(parts, branch::RLCBranch, prefix, from, to, inductor_current_A=0.0,
        capacitor_voltage_V=0.0)
    elements = Tuple{String, Component}[]
    # 병렬 묶음 앞의 r: from → 묶음 마디에 r을 두고 묶음은 그 마디에서 to로 잇는다.
    bundle = !ee_structure_is_series(branch.structure) && branch.structure != :C && branch.bundle_series_resistance &&
             branch.capacitor_series_resistance_Ohm > 0
    capacitor_series_Ohm = bundle ? 0.0 : branch.capacitor_series_resistance_Ohm
    if bundle
        bundle_node = "$(prefix)_bundle"
        push!(parts, ("$(prefix)_r", Resistor(; resistance_Ohm=branch.capacitor_series_resistance_Ohm), (from, bundle_node)))
        from = bundle_node
    end
    if branch.resistance_Ohm > 0
        push!(elements, ("$(prefix)_R", Resistor(; resistance_Ohm=branch.resistance_Ohm)))
    end
    if branch.inductance_H > 0
        push!(elements, ("$(prefix)_L", Inductor(; inductance_H=branch.inductance_H,
            parallel_conductance_S=branch.inductor_parallel_conductance_S, initial_current_A=inductor_current_A)))
    end
    if branch.capacitance_F > 0
        push!(elements, ("$(prefix)_C", Capacitor(; capacitance_F=branch.capacitance_F,
            series_resistance_Ohm=capacitor_series_Ohm, initial_voltage_V=capacitor_voltage_V)))
    end
    if ee_structure_is_series(branch.structure)
        count = length(elements)
        for (k, (name, element)) in enumerate(elements)
            left = k == 1 ? from : "$(prefix)_node_$k"
            right = k == count ? to : "$(prefix)_node_$(k + 1)"
            push!(parts, (name, element, (left, right)))
        end
    else
        for (name, element) in elements
            push!(parts, (name, element, (from, to)))
        end
    end
    return parts
end

"""
    RLCThreePhase(; structure=:R, resistance_Ohm=1, inductance_H=1e-3, capacitance_F=1e-6,
                  capacitor_series_resistance_Ohm=0, inductor_parallel_conductance_S=0, bundle_series_resistance=true)

RLC (Three-Phase)다. 포트 (a1, b1, c1, a2, b2, c2). 상마다 같은 `RLCBranch`를 k1 → k2 사이에 둔다.
처음 인덕터 전류와 축전기 전압은 0이다. 고장 선택지는 없다.
"""
struct RLCThreePhase <: CompositeComponent
    branch::RLCBranch
end

function RLCThreePhase(; structure=:R, resistance_Ohm=1, inductance_H=1e-3, capacitance_F=1e-6,
        capacitor_series_resistance_Ohm=0, inductor_parallel_conductance_S=0, bundle_series_resistance=true)
    return RLCThreePhase(RLCBranch(structure, resistance_Ohm, inductance_H, capacitance_F,
        capacitor_series_resistance_Ohm, inductor_parallel_conductance_S, bundle_series_resistance))
end

composite_port_domains(::RLCThreePhase) = ntuple(_ -> Electrical, 6)

function composite_parts(composite::RLCThreePhase)
    parts = Tuple{String, Component, Tuple}[]
    names = ("a", "b", "c")
    for phase in 1:3
        ee_push_branch_parts!(parts, composite.branch, names[phase], phase, phase + 3)
    end
    return parts
end

"""
    three_phase_load_branch(connection, parameterization, structure, rated_voltage_V, real_power_W, frequency_Hz,
                            inductive_power_var, capacitive_power_var, resistance_Ohm, inductance_H, capacitance_F,
                            capacitor_series_resistance_Ohm, inductor_parallel_conductance_S; bundle_series_resistance=true)

3상 부하 가지 값을 만든다. `parameterization=:rated_power`는 선간 정격 전압 V와 3상 합 전력으로 구한다.
가지 전압은 Y 결선 V/√3, Δ 결선 V이고 가지 전력은 1/3이라

    R = V_b²/P_b,   L = V_b²/(ω Q_L,b),   C = −Q_C,b/(ω V_b²)   (Q_C < 0)

다 (Y: V_b² /(P/3) = V²/P, Δ: 3V²/P). 병렬 구조와 단일 소자에서만 쓴다 (직렬 구조의 전력 정의는 문서에 없다).
"""
function three_phase_load_branch(connection, parameterization, structure, rated_voltage_V, real_power_W, frequency_Hz,
        inductive_power_var, capacitive_power_var, resistance_Ohm, inductance_H, capacitance_F,
        capacitor_series_resistance_Ohm, inductor_parallel_conductance_S; bundle_series_resistance=true)
    if parameterization == :values
        return RLCBranch(structure, resistance_Ohm, inductance_H, capacitance_F, capacitor_series_resistance_Ohm,
            inductor_parallel_conductance_S, bundle_series_resistance)
    end
    if parameterization != :rated_power
        throw(ArgumentError("parameterization must be :rated_power or :values"))
    end
    if ee_structure_is_series(structure)
        throw(ArgumentError("rated power parameterization needs a single element or a parallel structure"))
    end
    voltage_V = positive_electrical_parameter(rated_voltage_V, :rated_voltage_V)
    # 가지 전압의 제곱 / 가지 전력 = 계수 × V²/(3상 전력).
    factor = connection == :wye ? 1.0 : 3.0
    angular_rad_s = 2pi * positive_electrical_parameter(frequency_Hz, :frequency_Hz)
    resistance = 0.0
    inductance = 0.0
    capacitance = 0.0
    if ee_structure_has(structure, "R")
        resistance = factor * voltage_V^2 / positive_electrical_parameter(real_power_W, :real_power_W)
    end
    if ee_structure_has(structure, "L")
        inductance = factor * voltage_V^2 / (angular_rad_s * positive_electrical_parameter(inductive_power_var,
            :inductive_power_var))
    end
    if ee_structure_has(structure, "C")
        capacitive = finite_electrical_parameter(capacitive_power_var, :capacitive_power_var)
        if capacitive >= 0
            throw(ArgumentError("capacitive_power_var must be negative"))
        end
        capacitance = -capacitive / (factor * angular_rad_s * voltage_V^2)
    end
    return RLCBranch(structure, resistance, inductance, capacitance, capacitor_series_resistance_Ohm,
        inductor_parallel_conductance_S, bundle_series_resistance)
end

"""
    ThreePhaseLoad(; connection=:wye, parameterization=:rated_power, structure=:R, rated_voltage_V=24e3,
                   real_power_W=1e3, frequency_Hz=60, inductive_power_var=1e2, capacitive_power_var=-1e2,
                   resistance_Ohm=1, inductance_H=1e-3, capacitance_F=1e-6, capacitor_series_resistance_Ohm=0,
                   inductor_parallel_conductance_S=0, bundle_series_resistance=true)

Wye-Connected Load (`connection=:wye`, 포트 a, b, c, n)와 Delta-Connected Load (`:delta`, 포트 a, b, c)다.
Y는 가지를 상 → n에, Δ는 a → b, b → c, c → a에 둔다. 가지 값은 `three_phase_load_branch`다.
처음 인덕터 전류와 축전기 전압은 0이다 (Simscape 정격 전력 모드는 정격 단자 전압의 정상 상태에서 시작한다).
"""
struct ThreePhaseLoad <: CompositeComponent
    wye::Bool
    branch::RLCBranch
end

function ThreePhaseLoad(; connection=:wye, parameterization=:rated_power, structure=:R, rated_voltage_V=24e3,
        real_power_W=1e3, frequency_Hz=60, inductive_power_var=1e2, capacitive_power_var=-1e2, resistance_Ohm=1,
        inductance_H=1e-3, capacitance_F=1e-6, capacitor_series_resistance_Ohm=0, inductor_parallel_conductance_S=0,
        bundle_series_resistance=true)
    if connection != :wye && connection != :delta
        throw(ArgumentError("connection must be :wye or :delta"))
    end
    branch = three_phase_load_branch(connection, parameterization, structure, rated_voltage_V, real_power_W,
        frequency_Hz, inductive_power_var, capacitive_power_var, resistance_Ohm, inductance_H, capacitance_F,
        capacitor_series_resistance_Ohm, inductor_parallel_conductance_S; bundle_series_resistance)
    return ThreePhaseLoad(connection == :wye, branch)
end

composite_port_domains(composite::ThreePhaseLoad) = ntuple(_ -> Electrical, composite.wye ? 4 : 3)

function composite_parts(composite::ThreePhaseLoad)
    parts = Tuple{String, Component, Tuple}[]
    names = ("a", "b", "c")
    for phase in 1:3
        if composite.wye
            ee_push_branch_parts!(parts, composite.branch, names[phase], phase, 4)
        else
            next_phase = phase == 3 ? 1 : phase + 1
            ee_push_branch_parts!(parts, composite.branch, "$(names[phase])$(names[next_phase])", phase, next_phase)
        end
    end
    return parts
end
