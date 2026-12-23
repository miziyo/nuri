# 작업 311x: Average-Value Voltage Source Converter (Three-Phase).
#
# 식 출처: MathWorks 문서 (averagevaluevoltagesourceconverterthreephase)의 전력 균형 식과 PC Simscape (R2026a) 측정
# (benchmarks/matlab/lib_electrical_311x_probe.m). 문서에 없는 변조파 자르기 (±1)와 떠 있는 중성점 (누설 1e-6 S)은
# PC가 기록으로 찾았다.

"""
    AverageValueVoltageSourceConverterThreePhase(; losses=:fixed, fixed_loss_W=1, switching_coefficient=0.01,
        conduction_coefficient_V=1.7, conduction_coefficient_Ohm=0.01, neutral_conductance_S=1e-5)

Simscape Average-Value Voltage Source Converter (Three-Phase), 변조파 입력, 펼친 3상 포트다. 포트 (a, b, c, +, −),
입력 (m_a, m_b, m_c). V_dc = v₊ − v₋ > 0이면

    v_k − v_0 = clamp(m_k, −1, 1) V_dc/2,   Σ i_k = −G₀ v_0 (떠 있는 중성점 v_0의 접지 누설 G₀),
    I_dc = (Σ (v_k − v_0) i_k + P_loss)/V_dc   (i_k는 변환기에서 나가는 교류 전류, I_dc는 +로 들어감)

P_loss는 `:fixed`이면 P_fixed, `:coefficients`이면 P_fixed + k_s V_dc I + k_c1 I + k_c2 I²,
I = √(Σ (i_k − ī)²/3)이다. V_dc ≤ 0이면 교류 전압과 I_dc가 0이다. 직류 − 단자 전위는 교류 쪽에 영향을 주지 않는다.
크기·위상 입력, ENA (정류기) 모드, 손실 표, 열 포트는 없다.
Simscape의 G₀는 1e-6 S다. Nuri 기본값은 1e-5 S다: 1e-6이면 v_0 = Σ j/G₀의 반올림 잡음이 회로망 Newton 수렴 문턱
(1e-12 상대)보다 커서 수렴하지 않는다. 차이는 부하가 불평형일 때 상대 1e-5 정도다.
"""
struct AverageValueVoltageSourceConverterThreePhase <: Component
    coefficients::Bool
    fixed_loss_W::Float64
    switching_coefficient::Float64
    conduction_coefficient_V::Float64
    conduction_coefficient_Ohm::Float64
    neutral_conductance_S::Float64
end

function AverageValueVoltageSourceConverterThreePhase(; losses=:fixed, fixed_loss_W=1, switching_coefficient=0.01,
        conduction_coefficient_V=1.7, conduction_coefficient_Ohm=0.01, neutral_conductance_S=1e-5)
    if losses ∉ (:fixed, :coefficients)
        throw(ArgumentError("losses must be :fixed or :coefficients"))
    end
    return AverageValueVoltageSourceConverterThreePhase(losses === :coefficients,
        ee_nonnegative_parameter(fixed_loss_W, :fixed_loss_W),
        ee_nonnegative_parameter(switching_coefficient, :switching_coefficient),
        ee_nonnegative_parameter(conduction_coefficient_V, :conduction_coefficient_V),
        ee_nonnegative_parameter(conduction_coefficient_Ohm, :conduction_coefficient_Ohm),
        ee_positive_parameter(neutral_conductance_S, :neutral_conductance_S))
end

port_domains(::AverageValueVoltageSourceConverterThreePhase) = ntuple(_ -> Electrical, 5)
component_inputs(::AverageValueVoltageSourceConverterThreePhase) = 3
# 내부 미지수: 상마다 포트로 들어가는 전류 j_k (= −i_k), 중성점 전압 v_0.
component_internals(::AverageValueVoltageSourceConverterThreePhase) = 4
is_linear(::AverageValueVoltageSourceConverterThreePhase) = false

"""
    average_vsc_loss(component, dc_voltage_V, currents_A)

손실 P_loss [W], ∂P/∂V_dc, ∂P/∂i_k (i_k는 나가는 교류 전류)다.
"""
function average_vsc_loss(component::AverageValueVoltageSourceConverterThreePhase, dc_voltage_V, currents_A)
    if component.coefficients
        mean_A = sum(currents_A) / 3
        rms_A = sqrt(sum((currents_A .- mean_A) .^ 2) / 3)
        rms_gradient = rms_A > 0 ? (currents_A .- mean_A) ./ (3rms_A) : zeros(3)
        per_current = component.switching_coefficient * dc_voltage_V + component.conduction_coefficient_V +
            2 * component.conduction_coefficient_Ohm * rms_A
        loss_W = component.fixed_loss_W + (component.switching_coefficient * dc_voltage_V +
            component.conduction_coefficient_V) * rms_A + component.conduction_coefficient_Ohm * rms_A^2
        return loss_W, component.switching_coefficient * rms_A, per_current .* rms_gradient
    end
    return component.fixed_loss_W, 0.0, zeros(3)
end

@inline function evaluate!(residual, jacobian, component::AverageValueVoltageSourceConverterThreePhase, view, point, mode)
    dc_voltage_V = across(point, view, 4) - across(point, view, 5)
    active = dc_voltage_V > 0
    neutral_V = internal(point, view, 4)
    neutral_column = view.internals[4]
    inflow = [internal(point, view, k) for k in 1:3]
    modulation = [clamp(input(point, view, k), -1.0, 1.0) for k in 1:3]
    for k in 1:3
        # 상 전류가 포트 k로 들어간다.
        add_flow!(residual, view, k, inflow[k])
        add_jacobian!(jacobian, port_node(view, k), view.internals[k], 1.0)
        # 전압 식 v_k − v_0 − m_k V_dc/2 = 0.
        gain = active ? modulation[k] / 2 : 0.0
        add_equation!(residual, view, k, across(point, view, k) - neutral_V - gain * dc_voltage_V)
        row = view.internals[k]
        add_jacobian!(jacobian, row, port_node(view, k), 1.0)
        add_jacobian!(jacobian, row, neutral_column, -1.0)
        add_jacobian!(jacobian, row, port_node(view, 4), -gain)
        add_jacobian!(jacobian, row, port_node(view, 5), gain)
    end
    # 중성점: Σ j_k − G₀ v_0 = 0.
    add_equation!(residual, view, 4, sum(inflow) - component.neutral_conductance_S * neutral_V)
    for k in 1:3
        add_jacobian!(jacobian, neutral_column, view.internals[k], 1.0)
    end
    add_jacobian!(jacobian, neutral_column, neutral_column, -component.neutral_conductance_S)
    if active
        # I_dc = (P_out + P_loss)/V_dc, P_out = −(V_dc/2) Σ m_k j_k.
        loss_W, loss_voltage_slope, loss_current_slope = average_vsc_loss(component, dc_voltage_V, -inflow)
        dc_A = -sum(modulation .* inflow) / 2 + loss_W / dc_voltage_V
        add_flow!(residual, view, 4, dc_A)
        add_flow!(residual, view, 5, -dc_A)
        voltage_slope = loss_voltage_slope / dc_voltage_V - loss_W / dc_voltage_V^2
        stamp_conductance!(jacobian, view, 4, 5, voltage_slope)
        for k in 1:3
            # ∂I_dc/∂j_k = −m_k/2 − (∂P/∂i_k)/V_dc.
            slope = -modulation[k] / 2 - loss_current_slope[k] / dc_voltage_V
            stamp_internal_flow!(jacobian, view, 4, 5, k, slope)
        end
    end
    return nothing
end
