# 작업 312s: Modular Multilevel Converter Arm, Leg, (Three-Phase).
#
# 식 출처: MathWorks 문서 (modularmultilevelconverterarm, …leg, …threephase). 문서는 포트, 매개변수, 기본값만 주고 회로는
# 그림이고 등가 모델 식은 없다. 그래서 아래는 표준 MMC 회로 가정이다 (docs/reports/312s, PC Simscape 확인 전):
# - 하프 브리지 부분 모듈 (위 단자 x, 아래 단자 y, 커패시터 P–y): S1 = P → x (컬렉터 P), S2 = x → y. 게이트 순서 [S1, S2].
#   S1이 켜지면 삽입 (v_xy = v_c), S2가 켜지면 우회 (v_xy = 0).
# - 풀 브리지 (커패시터 P–Q, x = 다리 A 가운데, y = 다리 B 가운데): S1 = P → x, S2 = x → Q, S3 = P → y, S4 = y → Q.
#   게이트 순서 [S1, S2, S3, S4]. S1·S4면 v_xy = v_c, S2·S3이면 −v_c.
# - 팔: + 단자 → 부분 모듈 1 → … → N → − 단자. 게이트는 모듈 순서로 이어 붙인다.
# - 다리: + → 위 팔 → 팔 인덕터 (R 직렬) → a → 팔 인덕터 → 아래 팔 → −. 게이트·ref·vc는 위 팔 다음 아래 팔.
# - 3상: 포트 (a, b, c, +, −), 다리 a, b, c 순서.
# 충실도:
# - `:detailed`: 스위칭 소자 (`SwitchingDevice`)와 보호 다이오드 (`PiecewiseLinearDiode`), 커패시터 (ESR 직렬)로 펼친다.
# - `:pwm_equivalent`: 부분 모듈마다 이상 스위칭 함수 v_xy = s v_c, C dv_c/dt = s i (`EEMMCSubmodule`). 게이트가 없는 다리는
#   이상 다이오드처럼 전류 방향으로 위치가 정해지고, 두 방향 모두 막히면 꺼짐 (i = G_off v_xy).
# - `:waveform_equivalent`: 팔마다 ref m을 삽입 비율로 본다 (하프 [0, 1], 풀 [−1, 1]로 자름): v = m Σ v_k,
#   C_k dv_k/dt = m i (`EEMMCArmAverage`).

const EE_MMC_FIDELITIES = (:detailed, :pwm_equivalent, :waveform_equivalent)

"""
    EEMMCSubmodule(; topology=:half_bridge, capacitance_F=1e-7, initial_voltage_V=500, threshold_V=6,
                   off_conductance_S=1e-5, instrumented=true)

MMC 부분 모듈의 PWM 등가 모델이다 (`ModularMultilevelConverterArm`의 `:pwm_equivalent`). 포트 (x, y), 입력은 게이트
(하프 2개, 풀 4개) [V], 상태는 커패시터 전압 v_c, 내부 미지수는 x로 들어가는 전류 i다. 출력은 v_c (instrumented일 때).
다리마다 위치 (P = v_c, Q = 0): 위 스위치만 켜지면 P, 아래 스위치가 켜지면 Q, 둘 다 꺼지면 다이오드가 전류 방향으로 정한다
(i > 0이면 x 다리는 P, y 다리는 Q). 하프 브리지의 y 다리는 늘 Q다. 모드 = 3 × (게이트 비트) + 다이오드 상태
(0 꺼짐, 1 i > 0 도통, 2 i < 0 도통).
"""
struct EEMMCSubmodule <: Component
    full_bridge::Bool
    capacitance_F::Float64
    initial_voltage_V::Float64
    threshold_V::Float64
    off_conductance_S::Float64
    instrumented::Bool
end

function EEMMCSubmodule(; topology=:half_bridge, capacitance_F=1e-7, initial_voltage_V=500, threshold_V=6,
                        off_conductance_S=1e-5, instrumented=true)
    if topology ∉ (:half_bridge, :full_bridge)
        throw(ArgumentError("topology must be :half_bridge or :full_bridge"))
    end
    return EEMMCSubmodule(topology === :full_bridge, ee_positive_parameter(capacitance_F, :capacitance_F),
        finite_electrical_parameter(initial_voltage_V, :initial_voltage_V),
        finite_electrical_parameter(threshold_V, :threshold_V),
        ee_positive_parameter(off_conductance_S, :off_conductance_S), Bool(instrumented))
end

ee_mmc_gates(component::EEMMCSubmodule) = component.full_bridge ? 4 : 2

port_domains(::EEMMCSubmodule) = (Electrical, Electrical)
component_states(::EEMMCSubmodule) = 1
component_internals(::EEMMCSubmodule) = 1
component_inputs(component::EEMMCSubmodule) = ee_mmc_gates(component)
component_outputs(component::EEMMCSubmodule) = component.instrumented ? 1 : 0
initial_states(component::EEMMCSubmodule) = [component.initial_voltage_V]
component_guards(component::EEMMCSubmodule) = ee_mmc_gates(component) + 1
guard_directions(component::EEMMCSubmodule) = ntuple(_ -> 1, ee_mmc_gates(component) + 1)
crosses_from_rest(::EEMMCSubmodule) = true
initial_mode(::EEMMCSubmodule) = 0

# 다리 위치: 1 = P, 0 = Q, -1 = 막힘 (다이오드가 정함). 아래 스위치가 켜지면 Q로 본다 (위아래 동시 켜짐은 가정).
@inline function ee_mmc_leg_position(upper_on, lower_on)
    if lower_on
        return 0
    end
    return upper_on ? 1 : -1
end

# 게이트 비트에서 (i > 0일 때 s, i < 0일 때 s). 막힌 다리가 없으면 두 값이 같다.
function ee_mmc_switching(component::EEMMCSubmodule, bits)
    on(k) = (bits >> (k - 1)) & 1 == 1
    leg_x = ee_mmc_leg_position(on(1), on(2))
    x_plus = leg_x == -1 ? 1 : leg_x
    x_minus = leg_x == -1 ? 0 : leg_x
    if component.full_bridge
        leg_y = ee_mmc_leg_position(on(3), on(4))
        # i > 0이면 전류가 y에서 나간다: y 다리는 Q 쪽 다이오드 (D4)로 Q. i < 0이면 D3로 P.
        y_plus = leg_y == -1 ? 0 : leg_y
        y_minus = leg_y == -1 ? 1 : leg_y
        return x_plus - y_plus, x_minus - y_minus
    end
    return x_plus, x_minus
end

# 지금 모드의 s (꺼짐이면 nothing).
function ee_mmc_mode_switching(component::EEMMCSubmodule, mode)
    bits, diode = divrem(mode, 3)
    s_plus, s_minus = ee_mmc_switching(component, bits)
    if s_plus == s_minus
        return s_plus
    end
    if diode == 0
        return nothing
    end
    return diode == 1 ? s_plus : s_minus
end

@inline function evaluate!(residual, jacobian, component::EEMMCSubmodule, view, point, mode)
    current_A = internal(point, view, 1)
    evaluate_through_source!(residual, view, current_A)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, 1.0)
    s = ee_mmc_mode_switching(component, mode)
    voltage_V = across_difference(point, view)
    if isnothing(s)
        add_equation!(residual, view, 1, current_A - component.off_conductance_S * voltage_V)
        add_jacobian!(jacobian, view.internals[1], view.internals[1], 1.0)
        add_jacobian!(jacobian, view.internals[1], port_node(view, 1), -component.off_conductance_S)
        add_jacobian!(jacobian, view.internals[1], port_node(view, 2), component.off_conductance_S)
        return nothing
    end
    add_equation!(residual, view, 1, voltage_V - s * state(point, view, 1))
    stamp_across_difference!(jacobian, view, 1, 1, 2)
    return nothing
end

@inline function state_derivatives!(dx, component::EEMMCSubmodule, view, point, mode)
    s = ee_mmc_mode_switching(component, mode)
    dx[view.states[1]] = isnothing(s) ? 0.0 : s * internal(point, view, 1) / component.capacitance_F
    return nothing
end

@inline function guards!(values, component::EEMMCSubmodule, view, point, mode)
    bits, diode = divrem(mode, 3)
    gates = ee_mmc_gates(component)
    for k in 1:gates
        gate_V = input(point, view, k)
        on = (bits >> (k - 1)) & 1 == 1
        values[view.guards[k]] = on ? component.threshold_V - gate_V : gate_V - component.threshold_V
    end
    s_plus, s_minus = ee_mmc_switching(component, bits)
    guard = -1.0
    if s_plus != s_minus
        current_A = internal(point, view, 1)
        if diode == 0
            capacitor_V = state(point, view, 1)
            voltage_V = across_difference(point, view)
            guard = max(voltage_V - s_plus * capacitor_V, s_minus * capacitor_V - voltage_V)
        else
            guard = diode == 1 ? -current_A : current_A
        end
    end
    values[view.guards[gates + 1]] = guard
    return nothing
end

function next_mode(component::EEMMCSubmodule, mode, guard, view, point)
    bits, diode = divrem(mode, 3)
    gates = ee_mmc_gates(component)
    current_A = internal(point, view, 1)
    if guard <= gates
        bits = xor(bits, 1 << (guard - 1))
        # 막힌 다리가 생기면 흐르던 전류 방향의 다이오드가 이어받는다.
        diode = current_A > 0 ? 1 : current_A < 0 ? 2 : 0
        return 3 * bits + diode
    end
    if diode != 0
        return 3 * bits
    end
    s_plus, _ = ee_mmc_switching(component, bits)
    return 3 * bits + (across_difference(point, view) > s_plus * state(point, view, 1) ? 1 : 2)
end

next_mode(component::EEMMCSubmodule, mode, guard) = mode

@inline function component_outputs!(y, component::EEMMCSubmodule, view, point, mode)
    if component.instrumented
        y[view.outputs[1]] = state(point, view, 1)
    end
    return nothing
end

"""
    EEMMCArmAverage(; topology=:half_bridge, capacitances_F=[1e-7], initial_voltages_V=[500], instrumented=true)

MMC 팔의 파형 제어 등가 모델이다 (`ModularMultilevelConverterArm`의 `:waveform_equivalent`). 포트 (+, −), 입력 ref m,
상태는 부분 모듈 커패시터 전압 v_k, 내부 미지수는 +로 들어가는 전류 i다. m을 하프 브리지는 [0, 1], 풀 브리지는 [−1, 1]로
자르고 v₊ − v₋ = m Σ v_k, C_k dv_k/dt = m i. 출력은 v_k (instrumented일 때).
"""
struct EEMMCArmAverage <: Component
    full_bridge::Bool
    capacitances_F::Vector{Float64}
    initial_voltages_V::Vector{Float64}
    instrumented::Bool
end

ee_mmc_insertion(component::EEMMCArmAverage, reference) = clamp(reference, component.full_bridge ? -1.0 : 0.0, 1.0)

port_domains(::EEMMCArmAverage) = (Electrical, Electrical)
component_states(component::EEMMCArmAverage) = length(component.capacitances_F)
component_internals(::EEMMCArmAverage) = 1
component_inputs(::EEMMCArmAverage) = 1
component_outputs(component::EEMMCArmAverage) = component.instrumented ? length(component.capacitances_F) : 0
initial_states(component::EEMMCArmAverage) = copy(component.initial_voltages_V)

@inline function evaluate!(residual, jacobian, component::EEMMCArmAverage, view, point, mode)
    evaluate_through_source!(residual, view, internal(point, view, 1))
    stamp_internal_flow!(jacobian, view, 1, 2, 1, 1.0)
    insertion = ee_mmc_insertion(component, input(point, view, 1))
    total_V = sum(k -> state(point, view, k), eachindex(component.capacitances_F))
    add_equation!(residual, view, 1, across_difference(point, view) - insertion * total_V)
    stamp_across_difference!(jacobian, view, 1, 1, 2)
    return nothing
end

@inline function state_derivatives!(dx, component::EEMMCArmAverage, view, point, mode)
    flow_A = ee_mmc_insertion(component, input(point, view, 1)) * internal(point, view, 1)
    for (k, capacitance_F) in enumerate(component.capacitances_F)
        dx[view.states[k]] = flow_A / capacitance_F
    end
    return nothing
end

@inline function component_outputs!(y, component::EEMMCArmAverage, view, point, mode)
    if component.instrumented
        for k in eachindex(component.capacitances_F)
            y[view.outputs[k]] = state(point, view, k)
        end
    end
    return nothing
end

"""
    ModularMultilevelConverter

MMC 팔·다리·3상의 합성 부품이다. `ModularMultilevelConverterArm`, `ModularMultilevelConverterLeg`,
`ModularMultilevelConverterThreePhase`로 만든다.
"""
struct ModularMultilevelConverter <: CompositeComponent
    arrangement::Symbol
    parts::Vector{Tuple{String, Component, Tuple}}
end

function composite_port_domains(converter::ModularMultilevelConverter)
    count = converter.arrangement === :arm ? 2 : converter.arrangement === :leg ? 3 : 5
    return ntuple(_ -> Electrical, count)
end
composite_parts(converter::ModularMultilevelConverter) = converter.parts

# 스칼라나 길이 count 벡터를 길이 count 벡터로.
function ee_mmc_vector(value, count, name)
    values = value isa Number ? fill(Float64(value), count) : Float64.(collect(value))
    if length(values) != count
        throw(ArgumentError("$name must be a scalar or a vector of length $count"))
    end
    return values
end

function ee_mmc_settings(; topology, fidelity, submodules, capacitor_voltages, switching_device, on_resistance_Ohm,
                         off_conductance_S, threshold_V, forward_voltage_V, gate_trigger_voltage_V,
                         gate_turn_off_voltage_V, holding_current_A, diode_forward_voltage_V, diode_on_resistance_Ohm,
                         diode_off_conductance_S, snubber, snubber_resistance_Ohm, snubber_capacitance_F)
    if topology ∉ (:half_bridge, :full_bridge)
        throw(ArgumentError("topology must be :half_bridge or :full_bridge"))
    end
    if fidelity ∉ EE_MMC_FIDELITIES
        throw(ArgumentError("fidelity must be :detailed, :pwm_equivalent or :waveform_equivalent"))
    end
    if capacitor_voltages ∉ (:instrumented, :none)
        throw(ArgumentError("capacitor_voltages must be :instrumented or :none"))
    end
    count = Int(submodules)
    if count < 1
        throw(ArgumentError("submodules must be at least 1"))
    end
    devices = chopper_settings(; switching_device, on_resistance_Ohm, off_conductance_S, threshold_V,
        forward_voltage_V, gate_trigger_voltage_V, gate_turn_off_voltage_V, holding_current_A, diode_forward_voltage_V,
        diode_on_resistance_Ohm, diode_off_conductance_S, snubber, snubber_resistance_Ohm, snubber_capacitance_F)
    return (; topology, fidelity, submodules=count, instrumented=capacitor_voltages === :instrumented, devices,
        diode_off_conductance_S)
end

# 팔 하나를 parts에 펼친다 (top → bottom). 커패시터 값은 길이 N 벡터.
function push_mmc_arm!(parts, settings, prefix, top, bottom, capacitances_F, esr_Ohm, voltages_V)
    count = settings.submodules
    full_bridge = settings.topology === :full_bridge
    if settings.fidelity === :waveform_equivalent
        push!(parts, ("$(prefix)average", EEMMCArmAverage(full_bridge, capacitances_F, voltages_V, settings.instrumented),
            (top, bottom)))
        return parts
    end
    node(k) = k == 0 ? top : k == count ? bottom : "$(prefix)node_$k"
    sensors = Tuple{String, Component, Tuple}[]
    for k in 1:count
        x = node(k - 1)
        y = node(k)
        name = "$(prefix)sm_$k"
        if settings.fidelity === :pwm_equivalent
            push!(parts, (name, EEMMCSubmodule(; topology=settings.topology, capacitance_F=capacitances_F[k],
                initial_voltage_V=voltages_V[k], threshold_V=settings.devices.threshold_V,
                off_conductance_S=settings.diode_off_conductance_S, instrumented=settings.instrumented), (x, y)))
            continue
        end
        positive = "$(name)_p"
        negative = full_bridge ? "$(name)_q" : y
        devices = settings.devices
        push_converter_switch!(parts, devices, "$(name)_s1", positive, x, true)
        push_converter_switch!(parts, devices, "$(name)_s2", x, negative, true)
        if full_bridge
            push_converter_switch!(parts, devices, "$(name)_s3", positive, y, true)
            push_converter_switch!(parts, devices, "$(name)_s4", y, negative, true)
        end
        # 커패시터 (ESR 직렬). vc는 단자 전압이다 (ESR 강하 포함, 가정).
        push!(parts, ("$(name)_capacitor", Capacitor(; capacitance_F=capacitances_F[k], series_resistance_Ohm=esr_Ohm[k],
            initial_voltage_V=voltages_V[k]), (positive, negative)))
        if settings.instrumented
            push!(sensors, ("$(name)_vc", VoltageSensor(), (positive, negative)))
        end
    end
    append!(parts, sensors)
    return parts
end

const EE_MMC_KEYWORD_DOC = """
공통 키워드: topology (:half_bridge, :full_bridge), fidelity (:detailed, :pwm_equivalent, :waveform_equivalent),
capacitor_voltages (:instrumented, :none), submodules N, capacitance_F, capacitor_esr_Ohm, initial_capacitor_voltage_V
(스칼라 또는 부분 모듈마다 벡터), 스위칭 소자 키워드는 `BuckConverter`와 같다 (switching_device=:ideal, on_resistance_Ohm=1e-3,
off_conductance_S=1e-5, threshold_V=6, …, diode_off_conductance_S=1e-5, snubber=:none). 기본값은 Simscape 블록 기본값이다."""

function ee_mmc_build(arrangement; topology=:half_bridge, fidelity=:detailed, capacitor_voltages=:instrumented,
                      submodules=1, capacitance_F=1e-7, capacitor_esr_Ohm=1e-6, initial_capacitor_voltage_V=500,
                      arm_inductance_H=1e-6, arm_resistance_Ohm=0, switching_device=:ideal, on_resistance_Ohm=1e-3,
                      off_conductance_S=1e-5, threshold_V=6, forward_voltage_V=0.8, gate_trigger_voltage_V=1,
                      gate_turn_off_voltage_V=-1, holding_current_A=1, diode_forward_voltage_V=0.8,
                      diode_on_resistance_Ohm=1e-3, diode_off_conductance_S=1e-5, snubber=:none,
                      snubber_resistance_Ohm=0.1, snubber_capacitance_F=1e-7)
    settings = ee_mmc_settings(; topology, fidelity, submodules, capacitor_voltages, switching_device,
        on_resistance_Ohm, off_conductance_S, threshold_V, forward_voltage_V, gate_trigger_voltage_V,
        gate_turn_off_voltage_V, holding_current_A, diode_forward_voltage_V, diode_on_resistance_Ohm,
        diode_off_conductance_S, snubber, snubber_resistance_Ohm, snubber_capacitance_F)
    arms = arrangement === :arm ? 1 : arrangement === :leg ? 2 : 6
    total = arms * settings.submodules
    capacitances = ee_mmc_vector(capacitance_F, total, :capacitance_F)
    esr = ee_mmc_vector(capacitor_esr_Ohm, total, :capacitor_esr_Ohm)
    voltages = ee_mmc_vector(initial_capacitor_voltage_V, total, :initial_capacitor_voltage_V)
    for value in capacitances
        ee_positive_parameter(value, :capacitance_F)
    end
    for value in esr
        ee_nonnegative_parameter(value, :capacitor_esr_Ohm)
    end
    for value in voltages
        finite_electrical_parameter(value, :initial_capacitor_voltage_V)
    end
    parts = Tuple{String, Component, Tuple}[]
    range_of(arm) = ((arm - 1) * settings.submodules + 1):(arm * settings.submodules)
    push_arm!(arm, prefix, top, bottom) = push_mmc_arm!(parts, settings, prefix, top, bottom,
        capacitances[range_of(arm)], esr[range_of(arm)], voltages[range_of(arm)])
    if arrangement === :arm
        push_arm!(1, "", 1, 2)
        return ModularMultilevelConverter(:arm, parts)
    end
    ee_positive_parameter(arm_inductance_H, :arm_inductance_H)
    ee_nonnegative_parameter(arm_resistance_Ohm, :arm_resistance_Ohm)
    inductor() = Inductor(; inductance_H=arm_inductance_H, series_resistance_Ohm=arm_resistance_Ohm,
        parallel_conductance_S=0)
    # 다리: 포트 (+, −, a). 3상: 포트 (a, b, c, +, −).
    phases = arrangement === :leg ? (("", 3),) : (("a_", 1), ("b_", 2), ("c_", 3))
    positive = arrangement === :leg ? 1 : 4
    negative = arrangement === :leg ? 2 : 5
    for (k, (phase, terminal)) in enumerate(phases)
        upper_node = "$(phase)upper_end"
        lower_node = "$(phase)lower_end"
        push_arm!(2k - 1, "$(phase)upper_", positive, upper_node)
        push!(parts, ("$(phase)upper_inductor", inductor(), (upper_node, terminal)))
        push!(parts, ("$(phase)lower_inductor", inductor(), (terminal, lower_node)))
        push_arm!(2k, "$(phase)lower_", lower_node, negative)
    end
    return ModularMultilevelConverter(arrangement === :leg ? :leg : :three_phase, parts)
end

"""
    ModularMultilevelConverterArm(; topology=:half_bridge, fidelity=:detailed, submodules=1, capacitance_F=1e-7, …)

Modular Multilevel Converter Arm이다. 포트 (+, −). 입력은 게이트 (하프 2N, 풀 4N, 모듈 순서) [V] 또는 ref 1개
(`:waveform_equivalent`), 출력은 커패시터 전압 N개 (`capacitor_voltages=:instrumented`).
$EE_MMC_KEYWORD_DOC
"""
ModularMultilevelConverterArm(; keywords...) = ee_mmc_build(:arm; keywords...)

"""
    ModularMultilevelConverterLeg(; arm_inductance_H=1e-6, arm_resistance_Ohm=0, …)

Modular Multilevel Converter Leg이다. 포트 (+, −, a). 위 팔 (+ → 인덕터 → a)과 아래 팔 (a → 인덕터 → −). 입력·출력은
위 팔 다음 아래 팔 (ref 2개). $EE_MMC_KEYWORD_DOC
"""
ModularMultilevelConverterLeg(; keywords...) = ee_mmc_build(:leg; keywords...)

"""
    ModularMultilevelConverterThreePhase(; arm_inductance_H=1e-6, arm_resistance_Ohm=0, …)

Modular Multilevel Converter (Three-Phase)이다. 포트 (a, b, c, +, −). 입력·출력은 a 위, a 아래, b 위, … 순서
(ref 6개). $EE_MMC_KEYWORD_DOC
"""
ModularMultilevelConverterThreePhase(; keywords...) = ee_mmc_build(:three_phase; keywords...)
