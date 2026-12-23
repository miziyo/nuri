# 작업 311t: Tap-Changing Transformer (단상, 제어 입력 c로 탭을 바꿈).
#
# 식 출처: MathWorks 문서 (tapchangingtransformer)의 탭 비 n = n₀(1 + δp/100) (1차) 또는 그 역수 (2차)와 문턱 규칙.
# 등가 회로 위치, 탭에 따른 R·L 비례, 탭 논리 세부는 PC Simscape (R2026a) 측정 (단자 어드미턴스 8e-16, 제어 펄스 열)으로 정했다.

"""
    TapChangingTransformer(; turns_ratio=1, primary_leakage_inductance_H=1e-6, secondary_leakage_inductance_H=1e-6,
        core_loss_resistance_Ohm=1e6, magnetizing_inductance_H=100e-6, primary_resistance_Ohm=0,
        secondary_resistance_Ohm=0, primary_leakage_conductance_S=0, secondary_leakage_conductance_S=0,
        tap_location=:primary, minimum_tap=-5, maximum_tap=5, change_per_tap_percent=1, control_threshold=0.5,
        initial_tap=0)

Simscape Tap-Changing Transformer (단상)다. 포트는 (1+, 1−, 2+, 2−), 입력은 제어 신호 c 하나다.
f = 1 + δp/100 (p = 탭 위치)이다. 등가 회로:

    1+ (G_p 병렬) → R_p + L_p → 자화 가지 R_m ∥ L_m (1차 쪽) → 이상 변압기 n : 1 → L_s + R_s → 2+ (G_s 병렬)

탭이 1차면 n = n₀f, R_p f, L_p f², R_m f², L_m f²이고, 2차면 n = n₀/f, R_s f, L_s f²이다. 나머지는 그대로다.
c가 +t를 넘어 올라가는 순간 p가 1 커지고, −t 아래로 내려가는 순간 1 작아진다 (지연 없음, 최소·최대에서 멈춤).
c = t는 넘은 것이 아니다. 시작할 때 이미 넘어 있으면 바뀌지 않는다.
상태는 L_p, L_m, L_s 전류이고 탭이 바뀌어도 이어진다 (가정: Simscape 측정은 정상 상태 어드미턴스와 탭 시각뿐).
"""
struct TapChangingTransformer <: Component
    turns_ratio::Float64
    primary_leakage_inductance_H::Float64
    secondary_leakage_inductance_H::Float64
    core_loss_resistance_Ohm::Float64
    magnetizing_inductance_H::Float64
    primary_resistance_Ohm::Float64
    secondary_resistance_Ohm::Float64
    primary_leakage_conductance_S::Float64
    secondary_leakage_conductance_S::Float64
    tap_location::Symbol
    minimum_tap::Int
    maximum_tap::Int
    change_per_tap_percent::Float64
    control_threshold::Float64
    initial_tap::Int
end

function ee_integer_parameter(value, name)
    if value isa Real && isfinite(value) && isinteger(value)
        return Int(value)
    end
    throw(ArgumentError("$name must be an integer"))
end

function TapChangingTransformer(; turns_ratio=1, primary_leakage_inductance_H=1e-6,
        secondary_leakage_inductance_H=1e-6, core_loss_resistance_Ohm=1e6, magnetizing_inductance_H=100e-6,
        primary_resistance_Ohm=0, secondary_resistance_Ohm=0, primary_leakage_conductance_S=0,
        secondary_leakage_conductance_S=0, tap_location=:primary, minimum_tap=-5, maximum_tap=5,
        change_per_tap_percent=1, control_threshold=0.5, initial_tap=0)
    if tap_location ∉ (:primary, :secondary)
        throw(ArgumentError("tap_location must be :primary or :secondary"))
    end
    low = ee_integer_parameter(minimum_tap, :minimum_tap)
    high = ee_integer_parameter(maximum_tap, :maximum_tap)
    start = ee_integer_parameter(initial_tap, :initial_tap)
    if low > 0 || high < 0 || start < low || start > high
        throw(ArgumentError("minimum_tap ≤ 0 ≤ maximum_tap and minimum_tap ≤ initial_tap ≤ maximum_tap are required"))
    end
    step_percent = ee_positive_parameter(change_per_tap_percent, :change_per_tap_percent)
    if step_percent * max(-low, high) >= 100
        throw(ArgumentError("the tap change at the limits must stay below 100 %"))
    end
    return TapChangingTransformer(ee_positive_parameter(turns_ratio, :turns_ratio),
        ee_positive_parameter(primary_leakage_inductance_H, :primary_leakage_inductance_H),
        ee_positive_parameter(secondary_leakage_inductance_H, :secondary_leakage_inductance_H),
        ee_positive_parameter(core_loss_resistance_Ohm, :core_loss_resistance_Ohm),
        ee_positive_parameter(magnetizing_inductance_H, :magnetizing_inductance_H),
        ee_nonnegative_parameter(primary_resistance_Ohm, :primary_resistance_Ohm),
        ee_nonnegative_parameter(secondary_resistance_Ohm, :secondary_resistance_Ohm),
        ee_nonnegative_parameter(primary_leakage_conductance_S, :primary_leakage_conductance_S),
        ee_nonnegative_parameter(secondary_leakage_conductance_S, :secondary_leakage_conductance_S), tap_location,
        low, high, step_percent, ee_positive_parameter(control_threshold, :control_threshold), start)
end

port_domains(::TapChangingTransformer) = ntuple(_ -> Electrical, 4)
component_inputs(::TapChangingTransformer) = 1
component_states(::TapChangingTransformer) = 3
initial_states(::TapChangingTransformer) = zeros(3)
component_guards(::TapChangingTransformer) = 2
guard_directions(::TapChangingTransformer) = (1, 1)

# 모드 = p − p_min (0 이상).
initial_mode(transformer::TapChangingTransformer) = transformer.initial_tap - transformer.minimum_tap

function next_mode(transformer::TapChangingTransformer, mode, guard)
    if guard == 1
        return min(mode + 1, transformer.maximum_tap - transformer.minimum_tap)
    end
    return max(mode - 1, 0)
end

"""
    tap_changing_values(transformer, mode)

탭 위치 (모드)에서 (n, R_p, L_p, R_m, L_m, R_s, L_s)를 돌려준다.
"""
function tap_changing_values(transformer::TapChangingTransformer, mode)
    factor = 1 + transformer.change_per_tap_percent * (mode + transformer.minimum_tap) / 100
    if transformer.tap_location === :primary
        return (transformer.turns_ratio * factor, transformer.primary_resistance_Ohm * factor,
            transformer.primary_leakage_inductance_H * factor^2, transformer.core_loss_resistance_Ohm * factor^2,
            transformer.magnetizing_inductance_H * factor^2, transformer.secondary_resistance_Ohm,
            transformer.secondary_leakage_inductance_H)
    end
    return (transformer.turns_ratio / factor, transformer.primary_resistance_Ohm,
        transformer.primary_leakage_inductance_H, transformer.core_loss_resistance_Ohm,
        transformer.magnetizing_inductance_H, transformer.secondary_resistance_Ohm * factor,
        transformer.secondary_leakage_inductance_H * factor^2)
end

@inline function guards!(values, transformer::TapChangingTransformer, view, point, mode)
    control = input(point, view, 1)
    values[view.guards[1]] = control - transformer.control_threshold
    values[view.guards[2]] = -transformer.control_threshold - control
    return nothing
end

@inline function evaluate!(residual, jacobian, transformer::TapChangingTransformer, view, point, mode)
    primary_V = (across(point, view, 1) - across(point, view, 2))
    secondary_V = (across(point, view, 3) - across(point, view, 4))
    primary_A = state(point, view, 1) + transformer.primary_leakage_conductance_S * primary_V
    secondary_A = -state(point, view, 3) + transformer.secondary_leakage_conductance_S * secondary_V
    add_flow!(residual, view, 1, primary_A)
    add_flow!(residual, view, 2, -primary_A)
    add_flow!(residual, view, 3, secondary_A)
    add_flow!(residual, view, 4, -secondary_A)
    stamp_conductance!(jacobian, view, 1, 2, transformer.primary_leakage_conductance_S)
    stamp_conductance!(jacobian, view, 3, 4, transformer.secondary_leakage_conductance_S)
    return nothing
end

@inline function state_derivatives!(dx, transformer::TapChangingTransformer, view, point, mode)
    ratio, primary_Ohm, primary_H, core_Ohm, magnetizing_H, secondary_Ohm, secondary_H =
        tap_changing_values(transformer, mode)
    primary_A = state(point, view, 1)
    magnetizing_A = state(point, view, 2)
    secondary_A = state(point, view, 3)
    # 자화 마디 전압: KCL i_p = i_m + v_m/R_m + i_s/n.
    core_V = core_Ohm * (primary_A - magnetizing_A - secondary_A / ratio)
    dx[view.states[1]] = ((across(point, view, 1) - across(point, view, 2)) - primary_Ohm * primary_A - core_V) / primary_H
    dx[view.states[2]] = core_V / magnetizing_H
    dx[view.states[3]] = (core_V / ratio - secondary_Ohm * secondary_A - (across(point, view, 3) - across(point, view, 4))) /
        secondary_H
    return nothing
end
