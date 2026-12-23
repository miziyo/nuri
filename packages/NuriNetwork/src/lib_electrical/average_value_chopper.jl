# 작업 311m: Average-Value Chopper.
#
# 식 출처: MathWorks 문서 (averagevaluechopper)는 class마다 식 두 쌍을 주지만 i₂ 부호와의 대응 표가 깨져 있다.
# 대응, 경계 0.1 mA, 듀티 비 자르기, 효율 규칙은 PC Simscape (R2026a) 블랙박스 측정으로 정했다 (자기 말로 정리).

const EE_CHOPPER_CLASSES = (:class_a, :class_b, :class_c, :class_d, :class_e)
# 식이 바뀌는 i₂ 경계 [A] (PC 측정).
const EE_CHOPPER_THRESHOLD_A = 1e-4

"""
    AverageValueChopper(; chopper_class=:class_a, efficiency=:constant, efficiency_percent=100,
        output_currents_A=[0, 2, 5], efficiencies_percent=[90, 95, 98])

Average-Value Chopper다. 포트 (1+, 1−, 2+, 2−)와 입력 듀티 비 D (0~1로 자름). v₁ = v₁₊ − v₁₋, v₂ = v₂₊ − v₂₋,
i₂는 2+에서 나가는 전류 (내부 미지수), i₁은 1+로 들어가는 전류다. I_th = 0.1 mA.

| class | 기본 (모드 0) | 역방향 (모드 1) |
|---|---|---|
| A (1사분면) | i₂ > −I_th: v₂ = D v₁, i₁ = D i₂ | i₂ < −I_th: v₂ = v₁, i₁ = i₂ |
| B (2사분면) | i₂ > I_th: v₂ = 0, i₁ = 0 | i₂ < I_th: v₂ = (1 − D) v₁, i₁ = (1 − D) i₂ |
| C (1·2사분면) | v₂ = D v₁, i₁ = D i₂ | 없음 |
| D (1·4사분면) | i₂ > −I_th: v₂ = (2D − 1) v₁, i₁ = (2D − 1) i₂ | i₂ < −I_th: v₂ = v₁, i₁ = i₂ |
| E (4사분면) | v₂ = (2D − 1) v₁, i₁ = (2D − 1) i₂ | 없음 |

효율 η (상수 또는 부호 있는 i₂에 대한 표, 선형 보간, 표 밖은 끝값): v₂ i₂ ≥ 0 (1 → 2)이면 i₁을 η로 나누고, 그 밖
(2 → 1)이면 η를 곱한다. 예외: A와 D의 모드 1은 늘 η로 나눈다 (블록 동작 그대로).
모드는 감시 함수 g = i₂ + I_th (A, D) 또는 i₂ − I_th (B)의 양쪽 교차로 바뀐다.
"""
struct AverageValueChopper <: Component
    chopper_class::Symbol
    tabulated::Bool
    efficiency::Float64
    output_currents_A::Vector{Float64}
    efficiencies::Vector{Float64}
end

function AverageValueChopper(; chopper_class=:class_a, efficiency=:constant, efficiency_percent=100,
        output_currents_A=[0, 2, 5], efficiencies_percent=[90, 95, 98])
    if chopper_class ∉ EE_CHOPPER_CLASSES
        throw(ArgumentError("chopper_class must be :class_a, :class_b, :class_c, :class_d or :class_e"))
    end
    # 효율 검사는 Average-Value DC-DC Converter와 같다.
    check = AverageValueDCDCConverter(; efficiency, efficiency_percent, output_currents_A, efficiencies_percent)
    return AverageValueChopper(chopper_class, check.tabulated, check.efficiency, check.output_currents_A,
        check.efficiencies)
end

port_domains(::AverageValueChopper) = (Electrical, Electrical, Electrical, Electrical)
component_inputs(::AverageValueChopper) = 1
component_internals(::AverageValueChopper) = 1
is_linear(::AverageValueChopper) = false
ee_chopper_switches(component::AverageValueChopper) = component.chopper_class ∈ (:class_a, :class_b, :class_d)
component_guards(component::AverageValueChopper) = ee_chopper_switches(component) ? 1 : 0
guard_directions(component::AverageValueChopper) = ee_chopper_switches(component) ? (0,) : ()
next_mode(::AverageValueChopper, mode, guard) = 1 - mode

# 감시 함수: A, D는 i₂ + I_th, B는 i₂ − I_th. 음수이면 모드 1이다.
@inline function ee_chopper_guard(component::AverageValueChopper, current_A)
    if component.chopper_class === :class_b
        return current_A - EE_CHOPPER_THRESHOLD_A
    end
    return current_A + EE_CHOPPER_THRESHOLD_A
end

function settled_mode(component::AverageValueChopper, view, point, mode)
    if !ee_chopper_switches(component)
        return 0
    end
    return ee_chopper_guard(component, internal(point, view, 1)) < 0 ? 1 : 0
end

@inline function guards!(values, component::AverageValueChopper, view, point, mode)
    if ee_chopper_switches(component)
        values[view.guards[1]] = ee_chopper_guard(component, internal(point, view, 1))
    end
    return nothing
end

"""
    chopper_ratio(component, duty, mode)

v₂/v₁ (= i₁/i₂, 손실 없음) 비 f다. B의 모드 0은 0이다.
"""
function chopper_ratio(component::AverageValueChopper, duty, mode)
    class = component.chopper_class
    if class === :class_a
        return mode == 1 ? 1.0 : duty
    elseif class === :class_b
        return mode == 1 ? 1 - duty : 0.0
    elseif class === :class_c
        return duty
    elseif class === :class_d
        return mode == 1 ? 1.0 : 2 * duty - 1
    end
    return 2 * duty - 1
end

# 부호 있는 i₂에 대한 효율과 기울기 (표 밖은 끝값).
function ee_chopper_efficiency(component::AverageValueChopper, current_A)
    if !component.tabulated
        return component.efficiency, 0.0
    end
    currents = component.output_currents_A
    values = component.efficiencies
    if current_A <= currents[1]
        return values[1], 0.0
    elseif current_A >= currents[end]
        return values[end], 0.0
    end
    k = searchsortedlast(currents, current_A)
    slope = (values[k + 1] - values[k]) / (currents[k + 1] - currents[k])
    return values[k] + slope * (current_A - currents[k]), slope
end

@inline function evaluate!(residual, jacobian, component::AverageValueChopper, view, point, mode)
    duty = clamp(input(point, view, 1), 0.0, 1.0)
    ratio = chopper_ratio(component, duty, mode)
    output_A = internal(point, view, 1)
    input_V = across(point, view, 1) - across(point, view, 2)
    output_V = across(point, view, 3) - across(point, view, 4)
    row = view.internals[1]
    # 전압 식 v₂ − f v₁ = 0.
    add_equation!(residual, view, 1, output_V - ratio * input_V)
    stamp_across_difference!(jacobian, view, 1, 3, 4)
    add_jacobian!(jacobian, row, port_node(view, 1), -ratio)
    add_jacobian!(jacobian, row, port_node(view, 2), ratio)
    # 2+에서 i₂가 나가고 2−로 들어온다.
    add_flow!(residual, view, 3, -output_A)
    add_flow!(residual, view, 4, output_A)
    stamp_internal_flow!(jacobian, view, 3, 4, 1, -1.0)
    # 손실 인자 λ = 1/η (1 → 2 또는 A·D 모드 1) 또는 η (2 → 1).
    efficiency, slope = ee_chopper_efficiency(component, output_A)
    bypass = mode == 1 && component.chopper_class ∈ (:class_a, :class_d)
    if bypass || output_V * output_A >= 0
        loss = 1 / efficiency
        loss_slope = -slope / efficiency^2
    else
        loss = efficiency
        loss_slope = slope
    end
    input_A = ratio * output_A * loss
    add_flow!(residual, view, 1, input_A)
    add_flow!(residual, view, 2, -input_A)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, ratio * (loss + output_A * loss_slope))
    return nothing
end
