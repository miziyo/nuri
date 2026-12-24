# 작업 312s·312t: Modular Multilevel Converter Arm, Leg, (Three-Phase).
#
# 식 출처: MathWorks 문서 (포트, 매개변수, 기본값)와 PC Simscape 측정 docs/problems/312t-pc-probe.md (블록 원본은 열지 않음).
# - 하프 브리지 부분 모듈 (위 단자 x, 아래 단자 y, 커패시터 P–y): S1 = P → x, S2 = x → y. 게이트 [S1, S2]: S1 삽입, S2 우회.
# - 풀 브리지 (커패시터 P–Q, x = + 쪽 다리, y = − 쪽 다리): S1 = P → x, S2 = x → Q, S3 = P → y, S4 = y → Q.
#   [1 0 0 1]이면 +v_c, [0 1 1 0]이면 −v_c. 게이트·vc는 모듈 순서로 이어 붙인다.
# - 다리: + → 위 팔 → 팔 인덕터 (R 직렬) → a → 팔 인덕터 → 아래 팔 → −. 신호는 위 팔 다음 아래 팔. 3상: 포트
#   (a, b, c, +, −), 신호 a 위, a 아래, b 위, … (팔과 인덕터의 앞뒤 순서는 결과에 영향이 없다, PC 측정).
# 충실도:
# - `:detailed`: 스위칭 소자 (`SwitchingDevice`)와 보호 다이오드 (`PiecewiseLinearDiode`), 커패시터와 ESR로 펼친다.
#   vc는 ESR 강하를 뺀 커패시터 전압이다.
# - `:pwm_equivalent`, `:waveform_equivalent`: 팔마다 `EEMMCArmEquivalent` (커패시터 상태 하나, 다이오드 강하).

const EE_MMC_FIDELITIES = (:detailed, :pwm_equivalent, :waveform_equivalent)

"""
    EEMMCArmEquivalent(; topology=:half_bridge, fidelity=:pwm_equivalent, submodules=1, capacitance_F=1e-7,
                       initial_voltage_V=500, diode_forward_voltage_V=0.8, diode_on_resistance_Ohm=1e-3,
                       diode_off_conductance_S=1e-5, instrumented=true, zero_reference=:block)

MMC 팔의 등가 모델이다 (PC 측정 docs/problems/312t-pc-probe.md 2·3절). 포트 (+, −), 입력은 게이트 (`:pwm_equivalent`,
하프 2N, 풀 4N, 0~1 값) 또는 ref 1개 (`:waveform_equivalent`), 상태는 팔 전체 커패시터 전압 V = N v_c (용량 C/N),
내부 미지수는 +로 들어가는 전류 i다. 출력은 v_c = V/N을 N번 (instrumented일 때).

    삽입 비율 s: PWM 하프 s = 평균(G_k1) (음의 G는 i > 0이면 |G|), 풀 s = 평균(G_k1 − G_k3) (게이트를 자르지 않는다)
                파형 하프 s = (1 + ref)/2, 풀 s = ref (자르지 않는다)
    v = s V + sign(i) n (V_f + R_d |i|),   (C/N) dV/dt = s i,   n = 1 (하프), 2 (풀)

막힘 (PWM: 게이트가 모두 1e-3 이하, 파형: ref가 정확히 0이고 `zero_reference=:block`)이면 다이오드가 정한다:
i > 0이면 s = 1, i < 0이면 s = 0 (하프) 또는 −1 (풀). 모드: 1 = i > 0 도통, 2 = i < 0 도통, 0 = 꺼짐
(두 도통 전압 사이, i = G_off (v − s̄ V), s̄는 두 s의 평균).
"""
struct EEMMCArmEquivalent <: Component
    full_bridge::Bool
    waveform::Bool
    submodules::Int
    capacitance_F::Float64
    initial_voltage_V::Float64
    diode_forward_voltage_V::Float64
    diode_on_resistance_Ohm::Float64
    diode_off_conductance_S::Float64
    instrumented::Bool
    zero_blocks::Bool
end

const EE_MMC_BLOCK_GATE = 1e-3

function EEMMCArmEquivalent(; topology=:half_bridge, fidelity=:pwm_equivalent, submodules=1, capacitance_F=1e-7,
                            initial_voltage_V=500, diode_forward_voltage_V=0.8, diode_on_resistance_Ohm=1e-3,
                            diode_off_conductance_S=1e-5, instrumented=true, zero_reference=:block)
    if topology ∉ (:half_bridge, :full_bridge)
        throw(ArgumentError("topology must be :half_bridge or :full_bridge"))
    end
    if fidelity ∉ (:pwm_equivalent, :waveform_equivalent)
        throw(ArgumentError("fidelity must be :pwm_equivalent or :waveform_equivalent"))
    end
    if zero_reference ∉ (:block, :half)
        throw(ArgumentError("zero_reference must be :block or :half"))
    end
    count = Int(submodules)
    if count < 1
        throw(ArgumentError("submodules must be at least 1"))
    end
    return EEMMCArmEquivalent(topology === :full_bridge, fidelity === :waveform_equivalent, count,
        ee_positive_parameter(capacitance_F, :capacitance_F),
        finite_electrical_parameter(initial_voltage_V, :initial_voltage_V),
        ee_nonnegative_parameter(diode_forward_voltage_V, :diode_forward_voltage_V),
        ee_nonnegative_parameter(diode_on_resistance_Ohm, :diode_on_resistance_Ohm),
        ee_positive_parameter(diode_off_conductance_S, :diode_off_conductance_S), Bool(instrumented),
        zero_reference === :block)
end

ee_mmc_gates(component::EEMMCArmEquivalent) = component.waveform ? 1 :
    (component.full_bridge ? 4 : 2) * component.submodules
ee_mmc_diodes(component::EEMMCArmEquivalent) = component.full_bridge ? 2 : 1

port_domains(::EEMMCArmEquivalent) = (Electrical, Electrical)
component_states(::EEMMCArmEquivalent) = 1
component_internals(::EEMMCArmEquivalent) = 1
component_inputs(component::EEMMCArmEquivalent) = ee_mmc_gates(component)
component_outputs(component::EEMMCArmEquivalent) = component.instrumented ? component.submodules : 0
initial_states(component::EEMMCArmEquivalent) = [component.submodules * component.initial_voltage_V]
component_guards(::EEMMCArmEquivalent) = 1
guard_directions(::EEMMCArmEquivalent) = (1,)
crosses_from_rest(::EEMMCArmEquivalent) = true
initial_mode(::EEMMCArmEquivalent) = 0

# (i > 0일 때 s, i < 0일 때 s). 막히지 않았으면 두 값이 같다.
function ee_mmc_insertion(component::EEMMCArmEquivalent, view, point)
    lower = component.full_bridge ? -1.0 : 0.0
    if component.waveform
        reference = input(point, view, 1)
        if reference == 0 && component.zero_blocks
            return 1.0, lower
        end
        s = component.full_bridge ? reference : (1 + reference) / 2
        return s, s
    end
    per_module = component.full_bridge ? 4 : 2
    blocked = true
    total_plus = 0.0
    total_minus = 0.0
    for k in 1:component.submodules
        base = (k - 1) * per_module
        for g in 1:per_module
            if abs(input(point, view, base + g)) > EE_MMC_BLOCK_GATE
                blocked = false
            end
        end
        if component.full_bridge
            s = input(point, view, base + 1) - input(point, view, base + 3)
            total_plus += s
            total_minus += s
        else
            # Simscape 기록 (mm_pwm_half_p/m): 음의 게이트 G는 i > 0이면 |G|, i < 0이면 G로 삽입한다.
            gate = input(point, view, base + 1)
            total_plus += abs(gate)
            total_minus += gate
        end
    end
    if blocked
        return 1.0, lower
    end
    return total_plus / component.submodules, total_minus / component.submodules
end

# 지금 모드의 (s, 다이오드 강하 방향 ±1), 꺼짐이면 (s̄, 0).
function ee_mmc_mode_insertion(component::EEMMCArmEquivalent, mode, view, point)
    s_plus, s_minus = ee_mmc_insertion(component, view, point)
    if mode == 1
        return s_plus, 1.0
    elseif mode == 2
        return s_minus, -1.0
    end
    return (s_plus + s_minus) / 2, 0.0
end

@inline function evaluate!(residual, jacobian, component::EEMMCArmEquivalent, view, point, mode)
    current_A = internal(point, view, 1)
    evaluate_through_source!(residual, view, current_A)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, 1.0)
    s, direction = ee_mmc_mode_insertion(component, mode, view, point)
    voltage_V = across_difference(point, view)
    capacitor_V = state(point, view, 1)
    row = view.internals[1]
    if direction == 0
        conductance_S = component.diode_off_conductance_S
        add_equation!(residual, view, 1, current_A - conductance_S * (voltage_V - s * capacitor_V))
        add_jacobian!(jacobian, row, row, 1.0)
        add_jacobian!(jacobian, row, port_node(view, 1), -conductance_S)
        add_jacobian!(jacobian, row, port_node(view, 2), conductance_S)
        return nothing
    end
    n = ee_mmc_diodes(component)
    drop_V = n * (direction * component.diode_forward_voltage_V + component.diode_on_resistance_Ohm * current_A)
    add_equation!(residual, view, 1, voltage_V - s * capacitor_V - drop_V)
    stamp_across_difference!(jacobian, view, 1, 1, 2)
    add_jacobian!(jacobian, row, row, -n * component.diode_on_resistance_Ohm)
    return nothing
end

@inline function state_derivatives!(dx, component::EEMMCArmEquivalent, view, point, mode)
    s, direction = ee_mmc_mode_insertion(component, mode, view, point)
    flow_A = direction == 0 ? 0.0 : s * internal(point, view, 1)
    dx[view.states[1]] = flow_A * component.submodules / component.capacitance_F
    return nothing
end

@inline function guards!(values, component::EEMMCArmEquivalent, view, point, mode)
    current_A = internal(point, view, 1)
    if mode == 1
        values[view.guards[1]] = -current_A
    elseif mode == 2
        values[view.guards[1]] = current_A
    else
        s_plus, s_minus = ee_mmc_insertion(component, view, point)
        capacitor_V = state(point, view, 1)
        voltage_V = across_difference(point, view)
        threshold_V = ee_mmc_diodes(component) * component.diode_forward_voltage_V
        values[view.guards[1]] = max(voltage_V - s_plus * capacitor_V - threshold_V,
            s_minus * capacitor_V - threshold_V - voltage_V)
    end
    return nothing
end

function next_mode(component::EEMMCArmEquivalent, mode, guard, view, point)
    if mode != 0
        return 0
    end
    s_plus, _ = ee_mmc_insertion(component, view, point)
    return across_difference(point, view) > s_plus * state(point, view, 1) ? 1 : 2
end

next_mode(component::EEMMCArmEquivalent, mode, guard) = mode

@inline function component_outputs!(y, component::EEMMCArmEquivalent, view, point, mode)
    if component.instrumented
        module_V = state(point, view, 1) / component.submodules
        for k in 1:component.submodules
            y[view.outputs[k]] = module_V
        end
    end
    return nothing
end

"""
    EEMMCCapacitor(capacitance_F, esr_Ohm, initial_voltage_V, instrumented)

상세 모델 부분 모듈의 커패시터다 (`Capacitor`와 같은 식, ESR 직렬). 출력은 커패시터 전압 상태 (ESR 강하 뺌).
커패시터와 ESR을 따로 두면 모듈 둘 이상에서 시작 상태 검사가 실패해서 한 부품으로 둔다.
"""
struct EEMMCCapacitor <: Component
    capacitance_F::Float64
    esr_Ohm::Float64
    initial_voltage_V::Float64
    instrumented::Bool
end

port_domains(::EEMMCCapacitor) = (Electrical, Electrical)
component_states(::EEMMCCapacitor) = 1
component_internals(::EEMMCCapacitor) = 1
component_outputs(component::EEMMCCapacitor) = component.instrumented ? 1 : 0
initial_states(component::EEMMCCapacitor) = [component.initial_voltage_V]

@inline function evaluate!(residual, jacobian, component::EEMMCCapacitor, view, point, mode)
    return evaluate_across_store!(residual, jacobian, view, point, component.esr_Ohm)
end

@inline function state_derivatives!(dx, component::EEMMCCapacitor, view, point, mode)
    dx[view.states[1]] = internal(point, view, 1) / component.capacitance_F
    return nothing
end

@inline function component_outputs!(y, component::EEMMCCapacitor, view, point, mode)
    if component.instrumented
        y[view.outputs[1]] = state(point, view, 1)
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
                         diode_off_conductance_S, snubber, snubber_resistance_Ohm, snubber_capacitance_F,
                         zero_reference)
    if zero_reference ∉ (:block, :half)
        throw(ArgumentError("zero_reference must be :block or :half"))
    end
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
        diode_off_conductance_S, zero_reference)
end

# 팔 하나를 parts에 펼친다 (top → bottom). 커패시터 값은 길이 N 벡터.
function push_mmc_arm!(parts, settings, prefix, top, bottom, capacitances_F, esr_Ohm, voltages_V)
    count = settings.submodules
    full_bridge = settings.topology === :full_bridge
    if settings.fidelity !== :detailed
        # 등가 모델: 팔 용량 C/N = 직렬 합성, 처음 전압은 모듈 평균 (Simscape는 스칼라만 받는다).
        series_F = 1 / sum(1 ./ capacitances_F) * count
        push!(parts, ("$(prefix)equivalent", EEMMCArmEquivalent(; topology=settings.topology, fidelity=settings.fidelity,
            submodules=count, capacitance_F=series_F, initial_voltage_V=sum(voltages_V) / count,
            diode_forward_voltage_V=settings.devices.diode.forward_voltage_V,
            diode_on_resistance_Ohm=settings.devices.diode.on_resistance_Ohm,
            diode_off_conductance_S=settings.diode_off_conductance_S, instrumented=settings.instrumented,
            zero_reference=settings.zero_reference), (top, bottom)))
        return parts
    end
    node(k) = k == 0 ? top : k == count ? bottom : "$(prefix)node_$k"
    for k in 1:count
        x = node(k - 1)
        y = node(k)
        name = "$(prefix)sm_$k"
        positive = "$(name)_p"
        negative = full_bridge ? "$(name)_q" : y
        devices = settings.devices
        push_converter_switch!(parts, devices, "$(name)_s1", positive, x, true)
        push_converter_switch!(parts, devices, "$(name)_s2", x, negative, true)
        if full_bridge
            push_converter_switch!(parts, devices, "$(name)_s3", positive, y, true)
            push_converter_switch!(parts, devices, "$(name)_s4", y, negative, true)
        end
        # 커패시터 (ESR 직렬). vc 출력은 ESR 강하를 뺀 커패시터 전압 (상태)이다 (PC 측정).
        push!(parts, ("$(name)_capacitor", EEMMCCapacitor(capacitances_F[k], esr_Ohm[k], voltages_V[k],
            settings.instrumented), (positive, negative)))
    end
    return parts
end

const EE_MMC_KEYWORD_DOC = """
공통 키워드: topology (:half_bridge, :full_bridge), fidelity (:detailed, :pwm_equivalent, :waveform_equivalent),
capacitor_voltages (:instrumented, :none), submodules N, capacitance_F, capacitor_esr_Ohm, initial_capacitor_voltage_V
(스칼라 또는 부분 모듈마다 벡터), 스위칭 소자 키워드는 `BuckConverter`와 같다 (switching_device=:ideal, on_resistance_Ohm=1e-3,
off_conductance_S=1e-5, threshold_V=6, …, diode_forward_voltage_V=0.8, diode_on_resistance_Ohm=1e-3,
diode_off_conductance_S=1e-5, snubber=:none). 기본값은 Simscape 블록 기본값이다. 등가 모델은 다이오드 값만 쓰고
(`EEMMCArmEquivalent`), PWM 등가의 게이트는 0~1 값이다 (Simscape처럼 자르지 않는다: 10을 넣으면 전압이 10배).
`zero_reference=:block` (Simscape): 파형 등가 ref가 정확히 0이면 팔을 막는다. `:half`면 하프 브리지 삽입 비율 1/2.
다리·3상의 `initial_arm_current_A` (스칼라 또는 팔마다, 팔 순서, 위 팔은 + → a, 아래 팔은 a → −)는 Nuri 확장이다."""

function ee_mmc_build(arrangement; topology=:half_bridge, fidelity=:detailed, capacitor_voltages=:instrumented,
                      submodules=1, capacitance_F=1e-7, capacitor_esr_Ohm=1e-6, initial_capacitor_voltage_V=500,
                      arm_inductance_H=1e-6, arm_resistance_Ohm=0, switching_device=:ideal, on_resistance_Ohm=1e-3,
                      off_conductance_S=1e-5, threshold_V=6, forward_voltage_V=0.8, gate_trigger_voltage_V=1,
                      gate_turn_off_voltage_V=-1, holding_current_A=1, diode_forward_voltage_V=0.8,
                      diode_on_resistance_Ohm=1e-3, diode_off_conductance_S=1e-5, snubber=:none,
                      snubber_resistance_Ohm=0.1, snubber_capacitance_F=1e-7, zero_reference=:block,
                      initial_arm_current_A=0)
    settings = ee_mmc_settings(; topology, fidelity, submodules, capacitor_voltages, switching_device,
        on_resistance_Ohm, off_conductance_S, threshold_V, forward_voltage_V, gate_trigger_voltage_V,
        gate_turn_off_voltage_V, holding_current_A, diode_forward_voltage_V, diode_on_resistance_Ohm,
        diode_off_conductance_S, snubber, snubber_resistance_Ohm, snubber_capacitance_F, zero_reference)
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
    currents = ee_mmc_vector(initial_arm_current_A, arms, :initial_arm_current_A)
    inductor(arm) = Inductor(; inductance_H=arm_inductance_H, series_resistance_Ohm=arm_resistance_Ohm,
        parallel_conductance_S=0, initial_current_A=currents[arm])
    # 다리: 포트 (+, −, a). 3상: 포트 (a, b, c, +, −).
    phases = arrangement === :leg ? (("", 3),) : (("a_", 1), ("b_", 2), ("c_", 3))
    positive = arrangement === :leg ? 1 : 4
    negative = arrangement === :leg ? 2 : 5
    for (k, (phase, terminal)) in enumerate(phases)
        upper_node = "$(phase)upper_end"
        lower_node = "$(phase)lower_end"
        push_arm!(2k - 1, "$(phase)upper_", positive, upper_node)
        push!(parts, ("$(phase)upper_inductor", inductor(2k - 1), (upper_node, terminal)))
        push!(parts, ("$(phase)lower_inductor", inductor(2k), (terminal, lower_node)))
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
