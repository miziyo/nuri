# 작업 310a: Average-Value DC-DC Converter (Behavioral), Average-Value Rectifier (Three-Phase),
# Average-Value Inverter (Three-Phase).
#
# 식 출처는 MathWorks 문서 (ee_lib 원본은 암호화 .sscp)다. 문서에 없는 것 (가정)은 부품 docstring에 적는다.

# 0 나누기를 막는 전압 (Newton 시작점의 0 V 등). 크기가 floor_V보다 작으면 같은 부호의 floor_V로 둔다.
@inline function ee_safe_voltage(voltage_V, floor_V=1e-6)
    if abs(voltage_V) >= floor_V
        return voltage_V
    end
    return voltage_V < 0 ? -floor_V : floor_V
end

# 효율 표 (출력 전류 |i₂| [A] → 효율 비)의 선형 보간과 기울기. 표 밖은 가장 가까운 값 (기울기 0).
function ee_efficiency_with_slope(currents, efficiencies, current_A)
    magnitude = abs(current_A)
    if magnitude <= currents[1]
        return efficiencies[1], 0.0
    elseif magnitude >= currents[end]
        return efficiencies[end], 0.0
    end
    k = searchsortedlast(currents, magnitude)
    slope = (efficiencies[k + 1] - efficiencies[k]) / (currents[k + 1] - currents[k])
    return efficiencies[k] + slope * (magnitude - currents[k]), slope * sign(current_A)
end

"""
    AverageValueDCDCConverter(; converter_type=:buck, control=:duty_cycle, efficiency=:constant,
        efficiency_percent=100, output_currents_A=[0, 2, 5], efficiencies_percent=[90, 95, 98])

Average-Value DC-DC Converter (Behavioral 구현)다. 포트 (1+, 1−, 2+, 2−)와 입력 신호 하나 (DutyCycle D, Iref 또는
Vref). v₁ = v₁₊ − v₁₋, v₂ = v₂₊ − v₂₋, i₂는 2+에서 나가는 전류, i₁은 1+로 들어가는 전류다.

    :duty_cycle  v₂ = f(D) v₁,  i₁ = f(D) i₂ / η (v₂ i₂ ≥ 0) 또는 f(D) i₂ η (그 밖)
                 f = D (:buck), 1/(1 − D) (:boost), D/(1 − D) (:buck_boost)
    :current_reference  i₂ = I_ref,  i₁ = v₂ i₂/(v₁ η) (v₂ i₂ ≥ 0) 또는 v₂ i₂ η / v₁
    :voltage_reference  v₂ = V_ref,  i₁는 위와 같다

η는 상수 또는 |i₂|에 대한 표 (선형 보간, 표 밖은 끝값)다.

가정: 문서에 손실 식이 없어 효율은 전력이 1 → 2로 흐를 때 입력 전력 = 출력 전력/η, 반대이면 = 출력 전력 η로 둔다.
빠진 선택지: Average value 구현 (LC 동특성).
"""
struct AverageValueDCDCConverter <: Component
    converter_type::Symbol
    control::Symbol
    tabulated::Bool
    efficiency::Float64
    output_currents_A::Vector{Float64}
    efficiencies::Vector{Float64}

    function AverageValueDCDCConverter(; converter_type=:buck, control=:duty_cycle, efficiency=:constant,
            efficiency_percent=100, output_currents_A=[0, 2, 5], efficiencies_percent=[90, 95, 98])
        if converter_type ∉ (:buck, :boost, :buck_boost)
            throw(ArgumentError("converter_type must be :buck, :boost or :buck_boost"))
        end
        if control ∉ (:duty_cycle, :current_reference, :voltage_reference)
            throw(ArgumentError("control must be :duty_cycle, :current_reference or :voltage_reference"))
        end
        if efficiency != :constant && efficiency != :tabulated
            throw(ArgumentError("efficiency must be :constant or :tabulated"))
        end
        currents = Float64.(collect(output_currents_A))
        values = Float64.(collect(efficiencies_percent)) ./ 100
        if efficiency == :tabulated
            if length(currents) < 2 || length(currents) != length(values)
                throw(ArgumentError("output_currents_A and efficiencies_percent need the same length ≥ 2"))
            end
            for k in 2:length(currents)
                if currents[k] <= currents[k - 1]
                    throw(ArgumentError("output_currents_A must be strictly increasing"))
                end
            end
            for value in values
                if value <= 0 || value > 1
                    throw(ArgumentError("efficiencies_percent must lie in (0, 100]"))
                end
            end
        end
        constant = positive_electrical_parameter(efficiency_percent, :efficiency_percent) / 100
        if constant > 1
            throw(ArgumentError("efficiency_percent must not exceed 100"))
        end
        return new(converter_type, control, efficiency == :tabulated, constant, currents, values)
    end
end

port_domains(::AverageValueDCDCConverter) = (Electrical, Electrical, Electrical, Electrical)
component_inputs(::AverageValueDCDCConverter) = 1
component_internals(component::AverageValueDCDCConverter) = component.control == :current_reference ? 0 : 1
is_linear(::AverageValueDCDCConverter) = false

"""
    dcdc_voltage_ratio(component, duty)

Average-Value DC-DC Converter의 전압비 f(D) = v₂/v₁ (= 전류비 i₁/i₂, 손실 없음)다.
"""
function dcdc_voltage_ratio(component::AverageValueDCDCConverter, duty)
    if component.converter_type == :buck
        return duty
    elseif component.converter_type == :boost
        return 1 / (1 - duty)
    end
    return duty / (1 - duty)
end

function ee_dcdc_efficiency(component::AverageValueDCDCConverter, current_A)
    if component.tabulated
        return ee_efficiency_with_slope(component.output_currents_A, component.efficiencies, current_A)
    end
    return component.efficiency, 0.0
end

@inline function evaluate!(residual, jacobian, component::AverageValueDCDCConverter, view, point, mode)
    command = input(point, view, 1)
    input_V = across(point, view, 1) - across(point, view, 2)
    output_V = across(point, view, 3) - across(point, view, 4)
    if component.control == :current_reference
        output_A = command
    else
        output_A = internal(point, view, 1)
        row = view.internals[1]
        stamp_internal_flow!(jacobian, view, 3, 4, 1, -1.0)
        if component.control == :duty_cycle
            ratio = dcdc_voltage_ratio(component, command)
            add_equation!(residual, view, 1, output_V - ratio * input_V)
            stamp_across_difference!(jacobian, view, 1, 3, 4)
            add_jacobian!(jacobian, row, port_node(view, 1), -ratio)
            add_jacobian!(jacobian, row, port_node(view, 2), ratio)
        else
            add_equation!(residual, view, 1, output_V - command)
            stamp_across_difference!(jacobian, view, 1, 3, 4)
        end
    end
    # 2+에서 i₂가 나가고 2−로 들어온다.
    add_flow!(residual, view, 3, -output_A)
    add_flow!(residual, view, 4, output_A)

    efficiency, efficiency_slope = ee_dcdc_efficiency(component, output_A)
    forward = output_V * output_A >= 0
    # 손실 인자 λ = 1/η (1 → 2) 또는 η (2 → 1)와 i₂에 대한 기울기.
    if forward
        loss = 1 / efficiency
        loss_slope = -efficiency_slope / efficiency^2
    else
        loss = efficiency
        loss_slope = efficiency_slope
    end
    if component.control == :duty_cycle
        ratio = dcdc_voltage_ratio(component, command)
        input_A = ratio * output_A * loss
        add_flow!(residual, view, 1, input_A)
        add_flow!(residual, view, 2, -input_A)
        stamp_internal_flow!(jacobian, view, 1, 2, 1, ratio * (loss + output_A * loss_slope))
        return nothing
    end
    # 전력 균형 i₁ = v₂ i₂ λ / v₁ (v₁은 0 나누기를 막아 자른다).
    input_V = ee_safe_voltage(input_V)
    input_A = output_V * output_A * loss / input_V
    add_flow!(residual, view, 1, input_A)
    add_flow!(residual, view, 2, -input_A)
    by_output_V = output_A * loss / input_V
    by_input_V = -input_A / input_V
    for (port, sign) in ((1, 1.0), (2, -1.0))
        node = port_node(view, port)
        add_jacobian!(jacobian, node, port_node(view, 3), sign * by_output_V)
        add_jacobian!(jacobian, node, port_node(view, 4), -sign * by_output_V)
        add_jacobian!(jacobian, node, port_node(view, 1), sign * by_input_V)
        add_jacobian!(jacobian, node, port_node(view, 2), -sign * by_input_V)
    end
    if component.control == :voltage_reference
        stamp_internal_flow!(jacobian, view, 1, 2, 1, output_V * (loss + output_A * loss_slope) / input_V)
    end
    return nothing
end

"""
    AverageValueRectifier(; rated_voltage_V=4160, fixed_loss_W=1e3, minimum_rms_V=1e-6)

Average-Value Rectifier (Three-Phase)다. 포트 (a, b, c, +, −).

    v_ref = (v_a + v_b + v_c)/3,   V_RMS = √(((v_a − v_b)² + (v_b − v_c)² + (v_c − v_a)²)/3)
    v_DC = (3√2/π) V_RMS,   v_p = v_ref + v_DC/2,   v_n = v_ref − v_DC/2
    R_fixed = V_rated²/P_fixed,   P_DC = max(−v_p i_p − v_n i_n, 0),   R_AC = V_RMS²/(P_DC + V_RMS²/R_fixed)
    i_k = (v_k − v_ref)/R_AC   (k = a, b, c)

i_p, i_n은 +, − 포트로 들어가는 전류 (내부 미지수), i_k는 상 포트로 들어가는 전류다. AC frequency 선택지는
시간 모의에서 식이 같다. 가정: V_RMS가 0에 가까우면 minimum_rms_V로 자른다 (0 나누기 방지).
"""
struct AverageValueRectifier <: Component
    fixed_conductance_S::Float64
    minimum_rms_V::Float64

    function AverageValueRectifier(; rated_voltage_V=4160, fixed_loss_W=1e3, minimum_rms_V=1e-6)
        rated = positive_electrical_parameter(rated_voltage_V, :rated_voltage_V)
        return new(ee_nonnegative_parameter(fixed_loss_W, :fixed_loss_W) / rated^2,
            positive_electrical_parameter(minimum_rms_V, :minimum_rms_V))
    end
end

port_domains(::AverageValueRectifier) = ntuple(_ -> Electrical, 5)
component_internals(::AverageValueRectifier) = 2
is_linear(::AverageValueRectifier) = false

const EE_RECTIFIER_GAIN = 3 * sqrt(2) / pi

@inline function evaluate!(residual, jacobian, component::AverageValueRectifier, view, point, mode)
    phase_V = (across(point, view, 1), across(point, view, 2), across(point, view, 3))
    reference_V = (phase_V[1] + phase_V[2] + phase_V[3]) / 3
    sum_squares = (phase_V[1] - phase_V[2])^2 + (phase_V[2] - phase_V[3])^2 + (phase_V[3] - phase_V[1])^2
    rms_V = max(sqrt(sum_squares / 3), component.minimum_rms_V)
    dc_V = EE_RECTIFIER_GAIN * rms_V
    positive_A = internal(point, view, 1)
    negative_A = internal(point, view, 2)
    positive_V = across(point, view, 4)
    negative_V = across(point, view, 5)

    # 직류 쪽: v_p − v_ref − v_DC/2 = 0, v_n − v_ref + v_DC/2 = 0. ∂V_RMS/∂v_k = (v_k − v_ref)/V_RMS.
    add_flow!(residual, view, 4, positive_A)
    add_flow!(residual, view, 5, negative_A)
    add_jacobian!(jacobian, port_node(view, 4), view.internals[1], 1.0)
    add_jacobian!(jacobian, port_node(view, 5), view.internals[2], 1.0)
    add_equation!(residual, view, 1, positive_V - reference_V - dc_V / 2)
    add_equation!(residual, view, 2, negative_V - reference_V + dc_V / 2)
    add_jacobian!(jacobian, view.internals[1], port_node(view, 4), 1.0)
    add_jacobian!(jacobian, view.internals[2], port_node(view, 5), 1.0)
    for k in 1:3
        rms_slope = (phase_V[k] - reference_V) / rms_V
        add_jacobian!(jacobian, view.internals[1], port_node(view, k), -1 / 3 - EE_RECTIFIER_GAIN * rms_slope / 2)
        add_jacobian!(jacobian, view.internals[2], port_node(view, k), -1 / 3 + EE_RECTIFIER_GAIN * rms_slope / 2)
    end

    # 교류 쪽: i_k = (v_k − v_ref) Y, Y = 1/R_AC = P_DC/V_RMS² + G_fixed.
    dc_power_W = -positive_V * positive_A - negative_V * negative_A
    power_active = dc_power_W > 0
    dc_power_W = max(dc_power_W, 0.0)
    admittance_S = dc_power_W / rms_V^2 + component.fixed_conductance_S
    for k in 1:3
        deviation_V = phase_V[k] - reference_V
        node = port_node(view, k)
        add_flow!(residual, view, k, deviation_V * admittance_S)
        for j in 1:3
            # ∂Y/∂v_j = −2 P_DC (v_j − v_ref)/V_RMS⁴.
            admittance_slope = -2 * dc_power_W * (phase_V[j] - reference_V) / rms_V^4
            direct = (k == j ? 1.0 : 0.0) - 1 / 3
            add_jacobian!(jacobian, node, port_node(view, j), direct * admittance_S + deviation_V * admittance_slope)
        end
        if power_active
            add_jacobian!(jacobian, node, port_node(view, 4), -deviation_V * positive_A / rms_V^2)
            add_jacobian!(jacobian, node, port_node(view, 5), -deviation_V * negative_A / rms_V^2)
            add_jacobian!(jacobian, node, view.internals[1], -deviation_V * positive_V / rms_V^2)
            add_jacobian!(jacobian, node, view.internals[2], -deviation_V * negative_V / rms_V^2)
        end
    end
    return nothing
end

"""
    AverageValueInverter(; frequency_Hz=60, phase_shift_deg=0, voltage_ratio=sqrt(6)/pi, fixed_loss_W=1e3,
                         turn_on_V=100, turn_off_V=75, off_state_conductance=true)

Average-Value Inverter (Three-Phase)다. 포트 (+, −, a, b, c).

    v_DC = v_p − v_n,   v_ref = (v_p + v_n)/2,   V₀ = (√2/√3) v_ratio v_DC
    v_a = V₀ sin(2π f t + φ) + v_ref,   v_b, v_c는 −120°, +120°
    P_AC = max(−v_a i_a − v_b i_b − v_c i_c, 0),   i = (P_AC + P_fixed)/v_DC

i_k는 상 포트로 들어가는 전류 (내부 미지수), i는 +로 들어가 −로 나오는 직류 전류다. 상 전압은 기준 (0 V)에 대한
값이다. 모드 1 (켜짐)은 v_DC가 turn_on_V 위로 오를 때, 모드 0 (꺼짐)은 turn_off_V 아래로 내릴 때 바뀐다.

꺼지면 상 전류는 0 (상 포트 열림)이다. `off_state_conductance=true` (기본, Simscape, docs/problems/173 24번)면 직류 쪽은
컨덕턴스 P_fixed/V_on²로 전류 i = v_DC P_fixed/V_on²를 받는다. `false`면 예전처럼 직류 전류도 0이다.
처음 모드는 꺼짐이고 시작 정리에서 v_DC > turn_on_V이면 켜진다.
"""
struct AverageValueInverter <: Component
    angular_frequency_rad_s::Float64
    phase_shift_rad::Float64
    peak_gain::Float64
    fixed_loss_W::Float64
    turn_on_V::Float64
    turn_off_V::Float64
    off_state_conductance::Bool

    function AverageValueInverter(; frequency_Hz=60, phase_shift_deg=0, voltage_ratio=sqrt(6) / pi, fixed_loss_W=1e3,
            turn_on_V=100, turn_off_V=75, off_state_conductance=true)
        on_V = positive_electrical_parameter(turn_on_V, :turn_on_V)
        off_V = positive_electrical_parameter(turn_off_V, :turn_off_V)
        if off_V >= on_V
            throw(ArgumentError("turn_off_V must be less than turn_on_V"))
        end
        return new(2pi * positive_electrical_parameter(frequency_Hz, :frequency_Hz),
            deg2rad(finite_electrical_parameter(phase_shift_deg, :phase_shift_deg)),
            sqrt(2 / 3) * positive_electrical_parameter(voltage_ratio, :voltage_ratio),
            ee_nonnegative_parameter(fixed_loss_W, :fixed_loss_W), on_V, off_V, Bool(off_state_conductance))
    end
end

port_domains(::AverageValueInverter) = ntuple(_ -> Electrical, 5)
component_internals(::AverageValueInverter) = 3
component_guards(::AverageValueInverter) = 2
guard_directions(::AverageValueInverter) = (1, 1)
initial_mode(::AverageValueInverter) = 0
next_mode(::AverageValueInverter, mode, guard) = guard == 1 ? 1 : 0
is_linear(::AverageValueInverter) = false

@inline ee_inverter_angle(component::AverageValueInverter, t, k) =
    component.angular_frequency_rad_s * t + component.phase_shift_rad + ee_phase_offset_rad(k)

@inline function guards!(values, component::AverageValueInverter, view, point, mode)
    dc_V = across(point, view, 1) - across(point, view, 2)
    values[view.guards[1]] = dc_V - component.turn_on_V
    values[view.guards[2]] = component.turn_off_V - dc_V
    return nothing
end

@inline function evaluate!(residual, jacobian, component::AverageValueInverter, view, point, mode)
    for k in 1:3
        current_A = internal(point, view, k)
        add_flow!(residual, view, k + 2, current_A)
        add_jacobian!(jacobian, port_node(view, k + 2), view.internals[k], 1.0)
    end
    if mode != 1
        # 꺼짐: 상 전류 0. 직류 쪽은 컨덕턴스 P_fixed/V_on² (off_state_conductance) 또는 열림.
        for k in 1:3
            add_equation!(residual, view, k, internal(point, view, k))
            add_jacobian!(jacobian, view.internals[k], view.internals[k], 1.0)
        end
        if component.off_state_conductance
            conductance_S = component.fixed_loss_W / component.turn_on_V^2
            dc_A = conductance_S * (across(point, view, 1) - across(point, view, 2))
            add_flow!(residual, view, 1, dc_A)
            add_flow!(residual, view, 2, -dc_A)
            stamp_conductance!(jacobian, view, 1, 2, conductance_S)
        end
        return nothing
    end
    positive_V = across(point, view, 1)
    negative_V = across(point, view, 2)
    dc_V = ee_safe_voltage(positive_V - negative_V)
    reference_V = (positive_V + negative_V) / 2
    power_W = 0.0
    for k in 1:3
        sine = sin(ee_inverter_angle(component, point.t, k))
        phase_V = across(point, view, k + 2)
        row = view.internals[k]
        add_equation!(residual, view, k, phase_V - component.peak_gain * dc_V * sine - reference_V)
        add_jacobian!(jacobian, row, port_node(view, k + 2), 1.0)
        add_jacobian!(jacobian, row, port_node(view, 1), -component.peak_gain * sine - 0.5)
        add_jacobian!(jacobian, row, port_node(view, 2), component.peak_gain * sine - 0.5)
        power_W -= phase_V * internal(point, view, k)
    end
    power_active = power_W > 0
    demand_W = max(power_W, 0.0) + component.fixed_loss_W
    dc_A = demand_W / dc_V
    add_flow!(residual, view, 1, dc_A)
    add_flow!(residual, view, 2, -dc_A)
    for (port, sign) in ((1, 1.0), (2, -1.0))
        node = port_node(view, port)
        # ∂i/∂v_p = −i/v_DC, ∂i/∂v_n = +i/v_DC.
        add_jacobian!(jacobian, node, port_node(view, 1), -sign * dc_A / dc_V)
        add_jacobian!(jacobian, node, port_node(view, 2), sign * dc_A / dc_V)
        if power_active
            for k in 1:3
                add_jacobian!(jacobian, node, port_node(view, k + 2), -sign * internal(point, view, k) / dc_V)
                add_jacobian!(jacobian, node, view.internals[k], -sign * across(point, view, k + 2) / dc_V)
            end
        end
    end
    return nothing
end

@inline function time_derivative!(rate, component::AverageValueInverter, view, point, mode)
    if mode != 1
        return nothing
    end
    dc_V = across(point, view, 1) - across(point, view, 2)
    for k in 1:3
        cosine = cos(ee_inverter_angle(component, point.t, k))
        add_equation!(rate, view, k, -component.peak_gain * dc_V * cosine * component.angular_frequency_rad_s)
    end
    return nothing
end
