# 접합부 (Simscape Fluids Pipes & Fittings): Y-Junction (IL).
# 압력 식, 흐름 모드, K의 τ 필터는 T-Junction (IL) (fluid_junctions.jl)과 같다. 목표 손실 계수만 흐름 비에 따라 바뀐다.
# B가 공통 포트다 (A, C → B 모임과 B → A, C 나뉨만 유효). 내부 미지수는 T-Junction과 같다.

const Y_JUNCTION_MODELS = (:idelchik, :custom)


"""
    YJunctionIL(; area_main_m2=0.01, area_branch_m2=0.004, angle_deg=45, loss_model=:idelchik,
        main_converging_loss=1.12, main_diverging_loss=1.12, branch_converging_loss=1.12,
        branch_diverging_loss=1.12, saturation_ratio=0.2, smoothing_factor=0.01, critical_reynolds=150,
        zero_flow_reynolds=10, time_constant_s=1e-4, initial_configuration=nothing)

등온 액체 Y 접합부다. A, B는 주관 (S_main), C는 비스듬한 가지 (S_side, 각도 α)다.
압력 식과 모드 판정은 `TJunctionIL`과 같다. 목표 계수 K*는 B 공통 모드에서만 흐름에 따라 정한다.
a = S_B/S_C이고, 흐름 비 x = |ṁ_C|/|ṁ_B| 또는 |ṁ_A|/|ṁ_B|를 s = `saturation_ratio`, f = `smoothing_factor`로
x′ = clamp(½ + (x − ½)/(1 − f/2), s, 1 − s)로 바꾼다 (PC 탐침으로 찾은 식, f = 0이면 단순 자르기).
r = |ṁ_C|/|ṁ_B|′, q = |ṁ_A|/|ṁ_B|′일 때 `:idelchik`은

| 모드 | K*_A | K*_B | K*_C |
|---|---|---|---|
| B로 모임 (A, C → B) | [1 − (1−r)² − 2 cos α · a r²]/(1−r)² | 0 | [1 + (ra)² − 2(1−r)² − 2 cos α · a r²]/(ra)² |
| B에서 나뉨 (B → A, C) | 0.4 (1 − q S_B/S_A)²/q² | 0 | A′ [1 + (ra)² − 2 cos α · ra]/(ra)² |
| A에서 나뉨, A로 모임 | 0 | 1 | 1 |
| C로 모임, C에서 나뉨 | 1 | 1 | 0 |

A′ = ½[1 + tanh(4(r − 0.8)/0.8)] + 0.45 [1 − tanh(4(r − 0.8)/0.8)]다 (r은 바꾼 비). 정체는 K* = 1이다.
`:custom`은 B 공통 모드에서 (K_main, 0, K_side) (모임·나뉨 계수), 나머지 모드는 `:idelchik`과 같다.
`initial_configuration`은 `:converging_to_b` 또는 `:diverging_from_b`이고, 처음 K는 r = q = 0.5의 값이다.
검사: 면적, Re_c, Re_0, τ > 0; 0 < α < 90; 0 < s < 0.5; 0 ≤ f < 1; 사용자 계수 ≥ 0.
"""
struct YJunctionIL <: Component
    base::TJunctionIL
    idelchik::Bool
    angle_rad::Float64
    saturation_ratio::Float64
    smoothing_factor::Float64
end

function YJunctionIL(; area_main_m2=0.01, area_branch_m2=0.004, angle_deg=45, loss_model=:idelchik,
        main_converging_loss=1.12, main_diverging_loss=1.12, branch_converging_loss=1.12,
        branch_diverging_loss=1.12, saturation_ratio=0.2, smoothing_factor=0.01, critical_reynolds=150,
        zero_flow_reynolds=10, time_constant_s=1e-4, initial_configuration=nothing)
    model = liquid_choice(loss_model, :loss_model, Y_JUNCTION_MODELS)
    angle_deg = positive_liquid_parameter(angle_deg, :angle_deg)
    if angle_deg >= 90
        throw(ArgumentError("angle_deg must be less than 90"))
    end
    saturation_ratio = positive_liquid_parameter(saturation_ratio, :saturation_ratio)
    if saturation_ratio >= 0.5
        throw(ArgumentError("saturation_ratio must be less than 0.5"))
    end
    smoothing_factor = Float64(smoothing_factor)
    if smoothing_factor < 0 || smoothing_factor >= 1
        throw(ArgumentError("smoothing_factor must be in [0, 1)"))
    end
    if initial_configuration !== nothing && Symbol(initial_configuration) ∉ (:converging_to_b, :diverging_from_b)
        throw(ArgumentError("initial_configuration must be :converging_to_b or :diverging_from_b"))
    end
    base = TJunctionIL(; area_main_m2, area_branch_m2, loss_model=:custom, main_converging_loss,
        main_diverging_loss, branch_converging_loss, branch_diverging_loss, critical_reynolds, zero_flow_reynolds,
        time_constant_s, initial_configuration)
    return YJunctionIL(base, model === :idelchik, deg2rad(angle_deg), saturation_ratio, smoothing_factor)
end

function with_domain_parameters(component::YJunctionIL, port_parameters)
    return YJunctionIL(with_domain_parameters(component.base, port_parameters), component.idelchik,
        component.angle_rad, component.saturation_ratio, component.smoothing_factor)
end

port_domains(component::YJunctionIL) = port_domains(component.base)
component_internals(::YJunctionIL) = 4
is_linear(::YJunctionIL) = false
junction_has_modes(::YJunctionIL) = true
component_states(::YJunctionIL) = 3
component_guards(::YJunctionIL) = 6
guard_directions(::YJunctionIL) = (0, 0, 0, 0, 0, 0)
initial_mode(component::YJunctionIL) = component.base.initial_mode
initial_internals(component::YJunctionIL) = initial_internals(component.base)
initial_states(component::YJunctionIL) = collect(y_junction_target_losses(component, component.base.initial_mode,
    0.5, 0.5))

"""
    y_junction_target_losses(component, mode, side_ratio, main_ratio)

흐름 모드 mode의 목표 손실 계수 (K*_A, K*_B, K*_C)다. side_ratio = |ṁ_C|/|ṁ_B|, main_ratio = |ṁ_A|/|ṁ_B|다.
"""
function y_junction_target_losses(component::YJunctionIL, mode, side_ratio, main_ratio)
    base = component.base
    if mode == JUNCTION_DIVERGING_FROM_A || mode == JUNCTION_CONVERGING_TO_A
        return (0.0, 1.0, 1.0)
    elseif mode == JUNCTION_CONVERGING_TO_C || mode == JUNCTION_DIVERGING_FROM_C
        return (1.0, 1.0, 0.0)
    elseif mode == JUNCTION_STAGNANT
        return (1.0, 1.0, 1.0)
    end
    converging = mode == JUNCTION_CONVERGING_TO_B
    if !component.idelchik
        if converging
            return (base.main_converging_loss, 0.0, base.branch_converging_loss)
        end
        return (base.main_diverging_loss, 0.0, base.branch_diverging_loss)
    end
    r = y_junction_saturated_ratio(component, side_ratio)
    area_ratio = base.area_main_m2 / base.area_branch_m2
    cosine = cos(component.angle_rad)
    side_velocity = r * area_ratio
    if converging
        main_loss = (1 - (1 - r)^2 - 2 * cosine * area_ratio * r^2) / (1 - r)^2
        side_loss = (1 + side_velocity^2 - 2 * (1 - r)^2 - 2 * cosine * area_ratio * r^2) / side_velocity^2
        return (main_loss, 0.0, side_loss)
    end
    q = y_junction_saturated_ratio(component, main_ratio)
    main_loss = 0.4 * (1 - q)^2 / q^2
    blend = tanh(4 * (r - 0.8) / 0.8)
    correction = (1 + blend) / 2 + 0.45 * (1 - blend)
    side_loss = correction * (1 + side_velocity^2 - 2 * cosine * side_velocity) / side_velocity^2
    return (main_loss, 0.0, side_loss)
end

# 흐름 비 x를 ½ 둘레로 1/(1 − f/2)배 늘이고 [s, 1 − s]로 자른다.
function y_junction_saturated_ratio(component::YJunctionIL, ratio)
    stretched = 0.5 + (ratio - 0.5) / (1 - component.smoothing_factor / 2)
    return clamp(stretched, component.saturation_ratio, 1 - component.saturation_ratio)
end

# 현재 점의 흐름 비 (|ṁ_C|/|ṁ_B|, |ṁ_A|/|ṁ_B|). ṁ_B가 0에 가까우면 문턱으로 나눈다.
function y_junction_flow_ratios(view, point, threshold)
    flow_b = max(abs(internal(point, view, 2)), threshold)
    return abs(internal(point, view, 3)) / flow_b, abs(internal(point, view, 1)) / flow_b
end

junction_point_mode(component::YJunctionIL, view, point, mode) = junction_point_mode(component.base, view, point, mode)
settled_mode(component::YJunctionIL, view, point, mode) = junction_point_mode(component.base, view, point, mode)
next_mode(component::YJunctionIL, mode, guard, view, point) = junction_point_mode(component.base, view, point, mode)
guards!(values, component::YJunctionIL, view, point, mode) = guards!(values, component.base, view, point, mode)
evaluate!(residual, jacobian, component::YJunctionIL, view, point, mode) =
    evaluate!(residual, jacobian, component.base, view, point, mode)
limit_newton_step!(component::YJunctionIL, view, point, step) = limit_newton_step!(component.base, view, point, step)

junction_base(law::YJunctionIL) = law.base
junction_port_count(::YJunctionIL) = 3
junction_port_areas(law::YJunctionIL) = junction_port_areas(law.base)
junction_critical_reynolds(law::YJunctionIL) = law.base.critical_reynolds
junction_zero_flow_reynolds(law::YJunctionIL) = law.base.zero_flow_reynolds
junction_time_constant(law::YJunctionIL) = law.base.time_constant_s
junction_mode_from_flows(::YJunctionIL, flows, threshold, mode) = junction_flow_mode(flows, threshold, mode)

function junction_loss_targets(law::YJunctionIL, mode, view, point, threshold)
    return y_junction_target_losses(law, mode, y_junction_flow_ratios(view, point, threshold)...)
end

@inline function state_derivatives!(dx, component::YJunctionIL, view, point, mode)
    base = component.base
    threshold = junction_threshold_flow(base, junction_mean_density(base, view, point), base.zero_flow_reynolds)
    write_junction_loss_derivatives!(dx, component, view, point, mode, threshold)
    return nothing
end
