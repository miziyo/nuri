# 작업 311x: Average-Value Voltage Source Converter (Three-Phase). 작업 312z: 크기·각 입력, 손실 표 (docs/problems/312z-pc-probe.md 1절).
#
# 식 출처: MathWorks 문서 (averagevaluevoltagesourceconverterthreephase)의 전력 균형 식과 PC Simscape (R2026a) 측정
# (benchmarks/matlab/lib_electrical_311x_probe.m). 문서에 없는 변조파 자르기 (±1)와 떠 있는 중성점 (누설 1e-6 S)은
# PC가 기록으로 찾았다.

"""
    AverageValueVoltageSourceConverterThreePhase(; losses=:fixed, fixed_loss_W=1, switching_coefficient=0.01,
        conduction_coefficient_V=1.7, conduction_coefficient_Ohm=0.01, neutral_conductance_S=1e-5, input=:modulation,
        rated_frequency_Hz=60, loss_table_W=[28, 38, 61, 77, 108], loss_table_currents_A=[5, 7, 10, 12, 15],
        nominal_dc_voltage_V=300)

Simscape Average-Value Voltage Source Converter (Three-Phase), 펼친 3상 포트다. 포트 (a, b, c, +, −).
`input=:modulation`이면 입력 (m_a, m_b, m_c), `input=:magnitude_angle`이면 입력 (V_t, φ) (주파수 고정 방식, 작업 312z).
V_dc = v₊ − v₋ > 0이면

    변조파:   v_k − v_0 = clamp(m_k, −1, 1) V_dc/2
    크기·각:  v_k − v_0 = √(2/3) V_t sin(ω t + φ − (k − 1) 2π/3),   ω = 2π f₀ (V_t는 선간 실효값 [V], φ [rad])
    Σ i_k = −G₀ v_0 (떠 있는 중성점 v_0의 접지 누설 G₀),
    I_dc = (Σ (v_k − v_0) i_k + P_loss)/V_dc   (i_k는 변환기에서 나가는 교류 전류, I_dc는 +로 들어감)

P_loss는 `:fixed`이면 P_fixed, `:coefficients`이면 P_fixed + k_s V_dc I + k_c1 I + k_c2 I²,
`:table`이면 c₀ + c₁ (V_dc/V_nom) I + c₂ I²다 (작업 312z). 표 방식의 (c₀, c₁, c₂)는 표의 모든 점 (I, P)에 2차식
c₀ + c₁ I + c₂ I²를 최소제곱으로 맞춘 값이다 (보간하지 않는다, 범위 밖에도 같은 식, PC 측정). c₀ ≤ 0이거나 c₁ < 0이면 오류다.
기본 표는 PC 측정 스크립트의 표다 (Simscape 기본 표가 아니다).
I = √(Σ (i_k − ī)²/3)이다. V_dc ≤ 0이면 교류 전압과 I_dc가 0이다. 직류 − 단자 전위는 교류 쪽에 영향을 주지 않는다.
펄스 막힘 (정류기) 입력과 열 포트는 없다.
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
    magnitude_angle::Bool
    angular_frequency_rad_s::Float64
    table::Bool
    # 표 방식 2차식 계수 (c₀ [W], c₁ [V], c₂ [Ω])와 V_nom [V].
    table_coefficients::NTuple{3, Float64}
    nominal_dc_voltage_V::Float64
end

"""
    average_vsc_loss_fit(currents_A, losses_W)

손실 표의 점 (I, P)에 P = c₀ + c₁ I + c₂ I²를 최소제곱으로 맞춘 (c₀, c₁, c₂)다. 정규 방정식 (AᵀA) c = Aᵀ P,
A의 행은 (1, I, I²)다. 점은 셋 이상이어야 하고, c₀ > 0, c₁ ≥ 0이어야 한다.
"""
function average_vsc_loss_fit(currents_A, losses_W)
    currents = Float64.(collect(currents_A))
    losses = Float64.(collect(losses_W))
    if length(currents) != length(losses) || length(currents) < 3
        throw(ArgumentError("loss table needs at least three (current, loss) points of the same length"))
    end
    if !all(isfinite, currents) || !all(isfinite, losses)
        throw(ArgumentError("loss table values must be finite"))
    end
    design = hcat(ones(length(currents)), currents, currents .^ 2)
    fitted = (design' * design) \ (design' * losses)
    if fitted[1] <= 0
        throw(ArgumentError("loss table fit gives a nonpositive constant term"))
    end
    if fitted[2] < 0
        throw(ArgumentError("loss table fit gives a negative linear term"))
    end
    return (fitted[1], fitted[2], fitted[3])
end

function AverageValueVoltageSourceConverterThreePhase(; losses=:fixed, fixed_loss_W=1, switching_coefficient=0.01,
        conduction_coefficient_V=1.7, conduction_coefficient_Ohm=0.01, neutral_conductance_S=1e-5, input=:modulation,
        rated_frequency_Hz=60, loss_table_W=[28, 38, 61, 77, 108], loss_table_currents_A=[5, 7, 10, 12, 15],
        nominal_dc_voltage_V=300)
    if losses ∉ (:fixed, :coefficients, :table)
        throw(ArgumentError("losses must be :fixed, :coefficients or :table"))
    end
    if input != :modulation && input != :magnitude_angle
        throw(ArgumentError("input must be :modulation or :magnitude_angle"))
    end
    table_coefficients = (0.0, 0.0, 0.0)
    if losses === :table
        table_coefficients = average_vsc_loss_fit(loss_table_currents_A, loss_table_W)
    end
    return AverageValueVoltageSourceConverterThreePhase(losses === :coefficients,
        ee_nonnegative_parameter(fixed_loss_W, :fixed_loss_W),
        ee_nonnegative_parameter(switching_coefficient, :switching_coefficient),
        ee_nonnegative_parameter(conduction_coefficient_V, :conduction_coefficient_V),
        ee_nonnegative_parameter(conduction_coefficient_Ohm, :conduction_coefficient_Ohm),
        ee_positive_parameter(neutral_conductance_S, :neutral_conductance_S), input === :magnitude_angle,
        2pi * ee_positive_parameter(rated_frequency_Hz, :rated_frequency_Hz), losses === :table, table_coefficients,
        ee_positive_parameter(nominal_dc_voltage_V, :nominal_dc_voltage_V))
end

port_domains(::AverageValueVoltageSourceConverterThreePhase) = ntuple(_ -> Electrical, 5)
component_inputs(component::AverageValueVoltageSourceConverterThreePhase) = component.magnitude_angle ? 2 : 3
# 내부 미지수: 상마다 포트로 들어가는 전류 j_k (= −i_k), 중성점 전압 v_0.
component_internals(::AverageValueVoltageSourceConverterThreePhase) = 4
is_linear(::AverageValueVoltageSourceConverterThreePhase) = false

"""
    average_vsc_loss(component, dc_voltage_V, currents_A)

손실 P_loss [W], ∂P/∂V_dc, ∂P/∂i_k (i_k는 나가는 교류 전류)다.
"""
function average_vsc_loss(component::AverageValueVoltageSourceConverterThreePhase, dc_voltage_V, currents_A)
    if component.coefficients || component.table
        mean_A = sum(currents_A) / 3
        rms_A = sqrt(sum((currents_A .- mean_A) .^ 2) / 3)
        rms_gradient = rms_A > 0 ? (currents_A .- mean_A) ./ (3rms_A) : zeros(3)
    end
    if component.table
        # c₀ + c₁ (V_dc/V_nom) I + c₂ I².
        constant_W, linear_V, quadratic_Ohm = component.table_coefficients
        voltage_ratio = dc_voltage_V / component.nominal_dc_voltage_V
        loss_W = constant_W + linear_V * voltage_ratio * rms_A + quadratic_Ohm * rms_A^2
        per_current = linear_V * voltage_ratio + 2 * quadratic_Ohm * rms_A
        return loss_W, linear_V * rms_A / component.nominal_dc_voltage_V, per_current .* rms_gradient
    end
    if component.coefficients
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
    # 변조파 방식은 e_k = m_k V_dc/2 (m_k를 V_dc/2에 곱할 gain으로 둔다), 크기·각 방식은 e_k가 V_dc와 무관하다.
    modulation = component.magnitude_angle ? zeros(3) : [clamp(input(point, view, k), -1.0, 1.0) for k in 1:3]
    phase_V = component.magnitude_angle ? ee_average_vsc_phase_V(component, view, point)[1] : zeros(3)
    for k in 1:3
        # 상 전류가 포트 k로 들어간다.
        add_flow!(residual, view, k, inflow[k])
        add_jacobian!(jacobian, port_node(view, k), view.internals[k], 1.0)
        # 전압 식 v_k − v_0 − e_k = 0.
        gain = active ? modulation[k] / 2 : 0.0
        source_V = active ? phase_V[k] : 0.0
        add_equation!(residual, view, k, across(point, view, k) - neutral_V - gain * dc_voltage_V - source_V)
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
        # I_dc = (P_out + P_loss)/V_dc, P_out = −Σ e_k j_k (변조파: −(V_dc/2) Σ m_k j_k).
        loss_W, loss_voltage_slope, loss_current_slope = average_vsc_loss(component, dc_voltage_V, -inflow)
        source_W = sum(phase_V .* inflow)
        dc_A = -sum(modulation .* inflow) / 2 + (loss_W - source_W) / dc_voltage_V
        add_flow!(residual, view, 4, dc_A)
        add_flow!(residual, view, 5, -dc_A)
        voltage_slope = loss_voltage_slope / dc_voltage_V - (loss_W - source_W) / dc_voltage_V^2
        stamp_conductance!(jacobian, view, 4, 5, voltage_slope)
        for k in 1:3
            # ∂I_dc/∂j_k = −m_k/2 − e_k/V_dc − (∂P/∂i_k)/V_dc (크기·각 방식은 m_k = 0, 변조파 방식은 e_k 항이 없다).
            slope = -modulation[k] / 2 - (phase_V[k] + loss_current_slope[k]) / dc_voltage_V
            stamp_internal_flow!(jacobian, view, 4, 5, k, slope)
        end
    end
    return nothing
end

# 크기·각 방식의 상전압 e_k = √(2/3) V_t sin(ωt + φ − (k − 1)2π/3)과 시간 미분 de_k/dt.
function ee_average_vsc_phase_V(component::AverageValueVoltageSourceConverterThreePhase, view, point)
    amplitude_V = sqrt(2 / 3) * input(point, view, 1)
    omega = component.angular_frequency_rad_s
    angle = omega * point.t + input(point, view, 2)
    values = [amplitude_V * sin(angle - (k - 1) * 2pi / 3) for k in 1:3]
    slopes = [amplitude_V * omega * cos(angle - (k - 1) * 2pi / 3) for k in 1:3]
    return values, slopes
end

@inline function time_derivative!(rate, component::AverageValueVoltageSourceConverterThreePhase, view, point, mode)
    if component.magnitude_angle && across(point, view, 4) - across(point, view, 5) > 0
        slopes = ee_average_vsc_phase_V(component, view, point)[2]
        for k in 1:3
            add_equation!(rate, view, k, -slopes[k])
        end
    end
    return nothing
end
