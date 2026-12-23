# 접합부 (Simscape Fluids Pipes & Fittings): Cross-Junction (IL).
# 포트 A, C는 주관 (S_main), B, D는 가지 (S_side)다. 순환 순서는 A → B → C → D이고 X의 맞은편은 X + 2다.
# 압력 식과 τ 필터는 T-Junction (IL) (fluid_junctions.jl)과 같다. 내부 미지수: (1–4) ṁ_A, ṁ_B, ṁ_C, ṁ_D, (5) p_I.
# 모드와 계수 배정은 PC Simscape 탐침 (benchmarks/data/probe_509c_cross_il_custom.csv)으로 확인했다.
# Idelchik 꼴 (C 공통 모임·나뉨)의 흐름 비 처리는 probe_509c_cross_il_idelchik.csv로 맞췄다.

# 모드 번호: 1–4 나뉨 (X에서), 5–8 모임 (X로), 9–12 수직 (X와 다음 포트로 들어옴), 13 주관 부딪힘 (A, C 들어옴),
# 14 가지 부딪힘 (B, D 들어옴). 0은 정체다.
const CROSS_JUNCTION_MODE_SIGNS = (
    (1, -1, -1, -1), (-1, 1, -1, -1), (-1, -1, 1, -1), (-1, -1, -1, 1),
    (-1, 1, 1, 1), (1, -1, 1, 1), (1, 1, -1, 1), (1, 1, 1, -1),
    (1, 1, -1, -1), (-1, 1, 1, -1), (-1, -1, 1, 1), (1, -1, -1, 1),
    (1, -1, 1, -1), (-1, 1, -1, 1),
)

const CROSS_JUNCTION_MODE_NAMES = (:diverging_from_a, :diverging_from_b, :diverging_from_c, :diverging_from_d,
    :converging_to_a, :converging_to_b, :converging_to_c, :converging_to_d, :perpendicular_a_in_first,
    :perpendicular_b_in_first, :perpendicular_c_in_first, :perpendicular_d_in_first, :colliding_to_branch,
    :colliding_to_main)

"""
    CrossJunctionIL(; area_main_m2=0.01, area_side_m2=0.01, loss_model=:custom, enable_diverging=true, enable_converging=true,
        enable_perpendicular=false, enable_colliding=false, diverging_straight_loss=1.12, diverging_turning_loss=1.12,
        converging_straight_loss=1.12, converging_turning_loss=1.12, perpendicular_straight_loss=1.12,
        perpendicular_turning_in_loss=1.12, perpendicular_turning_out_loss=1.12, colliding_straight_loss=1.12,
        colliding_turning_loss=1.12, saturation_ratio=0.2, smoothing_factor=0.01, critical_reynolds=150,
        zero_flow_reynolds=10, time_constant_s=1e-4, initial_configuration=nothing)

등온 액체 십자 접합부 (Simscape Cross-Junction (IL)의 Custom 꼴)다. ṁ_A + ṁ_B + ṁ_C + ṁ_D = 0.
포트 X마다 p_X − p_I = K_X/(2ρ̄S_X²) ṁ_X √(ṁ_X² + ṁ_th²), ρ̄는 네 포트 밀도의 평균, ṁ_th와 모드 문턱 ṁ_0은
`TJunctionIL`과 같다 (S_min = min(S_main, S_side)). 모드마다 기준 포트 R은 K = 0이다.

| 모드 | 부호 꼴 | R | 맞은편 | 나머지 |
|---|---|---|---|---|
| X에서 나뉨 | X만 들어옴 | X | 나뉨 직진 | 나뉨 꺾임 |
| X로 모임 | X만 나감 | X | 모임 직진 | 모임 꺾임 |
| 수직 (X, X+1 들어옴) | X, X+1 들어옴 | X | 수직 직진 (X+2) | X+1 수직 꺾여 들어옴, X+3 수직 꺾여 나감 |
| 주관 부딪힘 (A, C 들어옴) | A, C 들어옴 | A | 부딪힘 직진 (C) | 부딪힘 꺾임 |
| 가지 부딪힘 (B, D 들어옴) | B, D 들어옴 | B | 부딪힘 직진 (D) | 부딪힘 꺾임 |

`enable_*`이 꺼진 모드는 판정에서 뺀다 (맞는 모드가 없으면 앞 모드 유지, 처음은 K = 1).
계수는 수 또는 두 원소 벡터 [주관, 가지]다. Simscape 탐침에서는 모든 모드가 첫 원소만 썼으므로 첫 원소를 쓴다.

`loss_model=:idelchik`은 C가 공통인 두 모드만 유효하다 (나머지 모드는 K = 1). a = S_C/S_B (= S_main/S_side).
흐름 비 x는 x′ = clamp(½ + (x − ½)/(1 − f/2), s, 1 − s)로 바꾼다 (s = `saturation_ratio`, f = `smoothing_factor`).
- C로 모임: q = x′(|ṁ_A|/|ṁ_C|), K_A = [1 + q² − q²(1 + q)/(0.75 + 0.25q)²]/q².
  y = x′(|ṁ_D|/|ṁ_B|), K_B = G(x′(|ṁ_B|/|ṁ_C|), 1 + y), K_D = G(x′(|ṁ_D|/|ṁ_C|), 1 + 1/y),
  G(r, g) = [1 + (r a)² − 8r²(1/r − g)²/(4 − g r)]/(r a)².
- C에서 나뉨: K_A = 0.4 (1/q − 1)², K_X = A′(R)(1 + R²)/R², R = x′(|ṁ_X|/|ṁ_C|) a (X = B, D),
  A′(R) = ½[1 + tanh(4(R − 0.8)/0.8)] + 0.45[1 − tanh(4(R − 0.8)/0.8)].
(y와 나뉨 꼴은 문서 식과 다르다. Simscape 탐침으로 찾은 꼴이다.)
검사: 면적, Re_c, Re_0, τ > 0; 계수 ≥ 0; 0 < s < 0.5; 0 ≤ f < 1.
"""
struct CrossJunctionIL <: Component
    area_main_m2::Float64
    area_side_m2::Float64
    idelchik::Bool
    enabled::NTuple{4, Bool}
    losses::NamedTuple{(:diverging_straight, :diverging_turning, :converging_straight, :converging_turning,
        :perpendicular_straight, :perpendicular_turning_in, :perpendicular_turning_out, :colliding_straight,
        :colliding_turning), NTuple{9, Float64}}
    saturation_ratio::Float64
    smoothing_factor::Float64
    critical_reynolds::Float64
    zero_flow_reynolds::Float64
    time_constant_s::Float64
    initial_mode::Int
    fluid::IsothermalLiquidFluid
end

const CROSS_JUNCTION_MODELS = (:custom, :idelchik)

function CrossJunctionIL(; area_main_m2=0.01, area_side_m2=0.01, loss_model=:custom, enable_diverging=true, enable_converging=true,
        enable_perpendicular=false, enable_colliding=false, diverging_straight_loss=1.12, diverging_turning_loss=1.12,
        converging_straight_loss=1.12, converging_turning_loss=1.12, perpendicular_straight_loss=1.12,
        perpendicular_turning_in_loss=1.12, perpendicular_turning_out_loss=1.12, colliding_straight_loss=1.12,
        colliding_turning_loss=1.12, saturation_ratio=0.2, smoothing_factor=0.01, critical_reynolds=150,
        zero_flow_reynolds=10, time_constant_s=1e-4, initial_configuration=nothing)
    model = liquid_choice(loss_model, :loss_model, CROSS_JUNCTION_MODELS)
    saturation_ratio = positive_liquid_parameter(saturation_ratio, :saturation_ratio)
    if saturation_ratio >= 0.5
        throw(ArgumentError("saturation_ratio must be less than 0.5"))
    end
    smoothing_factor = Float64(smoothing_factor)
    if smoothing_factor < 0 || smoothing_factor >= 1
        throw(ArgumentError("smoothing_factor must be in [0, 1)"))
    end
    area_main_m2 = positive_liquid_parameter(area_main_m2, :area_main_m2)
    area_side_m2 = positive_liquid_parameter(area_side_m2, :area_side_m2)
    enabled = (liquid_flag(enable_diverging, :enable_diverging), liquid_flag(enable_converging, :enable_converging),
        liquid_flag(enable_perpendicular, :enable_perpendicular), liquid_flag(enable_colliding, :enable_colliding))
    values = (diverging_straight_loss, diverging_turning_loss, converging_straight_loss, converging_turning_loss,
        perpendicular_straight_loss, perpendicular_turning_in_loss, perpendicular_turning_out_loss,
        colliding_straight_loss, colliding_turning_loss)
    names = (:diverging_straight_loss, :diverging_turning_loss, :converging_straight_loss, :converging_turning_loss,
        :perpendicular_straight_loss, :perpendicular_turning_in_loss, :perpendicular_turning_out_loss,
        :colliding_straight_loss, :colliding_turning_loss)
    losses = NamedTuple{(:diverging_straight, :diverging_turning, :converging_straight, :converging_turning,
        :perpendicular_straight, :perpendicular_turning_in, :perpendicular_turning_out, :colliding_straight,
        :colliding_turning)}(ntuple(k -> cross_junction_loss(values[k], names[k]), 9))
    initial_mode = 0
    if initial_configuration !== nothing
        index = findfirst(==(Symbol(initial_configuration)), CROSS_JUNCTION_MODE_NAMES)
        if index === nothing
            throw(ArgumentError("initial_configuration must be one of $(CROSS_JUNCTION_MODE_NAMES)"))
        end
        initial_mode = index
    end
    return CrossJunctionIL(area_main_m2, area_side_m2, model === :idelchik, enabled, losses, saturation_ratio,
        smoothing_factor, positive_liquid_parameter(critical_reynolds, :critical_reynolds),
        positive_liquid_parameter(zero_flow_reynolds, :zero_flow_reynolds),
        positive_liquid_parameter(time_constant_s, :time_constant_s), initial_mode, DEFAULT_ISOTHERMAL_LIQUID)
end

# 수 또는 두 원소 벡터 [주관, 가지]의 첫 원소 (탐침에서 쓰인 값).
function cross_junction_loss(value, name)
    if isa(value, AbstractVector)
        if length(value) != 2
            throw(ArgumentError("$name must be a number or a two-element vector"))
        end
        nonnegative_junction_loss(value[2], name)
        return nonnegative_junction_loss(value[1], name)
    end
    return nonnegative_junction_loss(value, name)
end

function with_domain_parameters(component::CrossJunctionIL, port_parameters)
    return CrossJunctionIL(component.area_main_m2, component.area_side_m2, component.idelchik, component.enabled,
        component.losses, component.saturation_ratio, component.smoothing_factor, component.critical_reynolds, component.zero_flow_reynolds, component.time_constant_s,
        component.initial_mode, port_parameters[1])
end

port_domains(::CrossJunctionIL) = (IsothermalLiquid, IsothermalLiquid, IsothermalLiquid, IsothermalLiquid)
component_internals(::CrossJunctionIL) = 5
is_linear(::CrossJunctionIL) = false
component_states(::CrossJunctionIL) = 4
component_guards(::CrossJunctionIL) = 8
guard_directions(::CrossJunctionIL) = (0, 0, 0, 0, 0, 0, 0, 0)
initial_mode(component::CrossJunctionIL) = component.initial_mode
initial_internals(component::CrossJunctionIL) = [0.0, 0.0, 0.0, 0.0, component.fluid.atmospheric_pressure_Pa]
# Idelchik 꼴은 흐름이 정해지기 전이라 K = 1에서 시작한다.
function initial_states(component::CrossJunctionIL)
    if component.idelchik
        return [1.0, 1.0, 1.0, 1.0]
    end
    return collect(cross_junction_target_losses(component, component.initial_mode))
end
cross_junction_areas(component::CrossJunctionIL) = (component.area_main_m2, component.area_side_m2,
    component.area_main_m2, component.area_side_m2)

junction_has_modes(::CrossJunctionIL) = true
junction_port_count(::CrossJunctionIL) = 4
junction_port_areas(law::CrossJunctionIL) = cross_junction_areas(law)
junction_critical_reynolds(law::CrossJunctionIL) = law.critical_reynolds
junction_zero_flow_reynolds(law::CrossJunctionIL) = law.zero_flow_reynolds
junction_time_constant(law::CrossJunctionIL) = law.time_constant_s
junction_mode_from_flows(law::CrossJunctionIL, flows, threshold, mode) =
    cross_junction_flow_mode(law, flows, threshold, mode)
function junction_loss_targets(law::CrossJunctionIL, mode, view, point, threshold)
    if law.idelchik
        flows = ntuple(port -> internal(point, view, port), 4)
        return cross_junction_idelchik_losses(law, mode, flows, threshold)
    end
    return cross_junction_target_losses(law, mode)
end

# 모드 무리 (1 나뉨, 2 모임, 3 수직, 4 부딪힘).
cross_junction_mode_group(mode) = mode <= 8 ? (mode - 1) ÷ 4 + 1 : (mode <= 12 ? 3 : 4)

"""
    cross_junction_target_losses(component, mode)

모드 mode의 목표 손실 계수 (K*_A, K*_B, K*_C, K*_D)다. 정체 (0)는 (1, 1, 1, 1)이다.
"""
function cross_junction_target_losses(component::CrossJunctionIL, mode)
    if mode == JUNCTION_STAGNANT
        return (1.0, 1.0, 1.0, 1.0)
    end
    losses = component.losses
    group = cross_junction_mode_group(mode)
    if group <= 2
        reference = (mode - 1) % 4 + 1
        straight = group == 1 ? losses.diverging_straight : losses.converging_straight
        turning = group == 1 ? losses.diverging_turning : losses.converging_turning
        return cross_junction_assign(reference, (straight, turning, turning))
    elseif group == 3
        reference = mode - 8
        # 다음 포트 (다른 입구), 맞은편, 그 다음 포트.
        return cross_junction_assign(reference, (losses.perpendicular_straight, losses.perpendicular_turning_in,
            losses.perpendicular_turning_out))
    end
    reference = mode == 13 ? 1 : 2
    return cross_junction_assign(reference, (losses.colliding_straight, losses.colliding_turning,
        losses.colliding_turning))
end

# 기준 포트 R의 K = 0, 맞은편 R + 2는 straight, R + 1은 next, R + 3은 previous다.
function cross_junction_assign(reference, (straight, next, previous))
    values = zeros(4)
    values[mod1(reference + 2, 4)] = straight
    values[mod1(reference + 1, 4)] = next
    values[mod1(reference + 3, 4)] = previous
    return (values[1], values[2], values[3], values[4])
end

# 흐름 비 x를 x′ = clamp(½ + (x − ½)/(1 − f/2), s, 1 − s)로 바꾼다 (Y-Junction과 같은 꼴).
function cross_junction_saturated_ratio(component::CrossJunctionIL, ratio)
    stretched = 0.5 + (ratio - 0.5) / (1 - component.smoothing_factor / 2)
    return clamp(stretched, component.saturation_ratio, 1 - component.saturation_ratio)
end

# Idelchik 모임 가지 계수 G(r, g) = [1 + (r a)² − 8r²(1/r − g)²/(4 − g r)]/(r a)².
function cross_junction_converging_side_loss(ratio, flow_sum_ratio, area_ratio)
    velocity_ratio = ratio * area_ratio
    numerator = 1 + velocity_ratio^2 - 8 * ratio^2 * (1 / ratio - flow_sum_ratio)^2 / (4 - flow_sum_ratio * ratio)
    return numerator / velocity_ratio^2
end

# Idelchik 나뉨 가지 계수 A′(R)(1 + R²)/R², R = 속도 비.
function cross_junction_diverging_side_loss(velocity_ratio)
    blend = tanh(4 * (velocity_ratio - 0.8) / 0.8)
    correction = 0.5 * (1 + blend) + 0.45 * (1 - blend)
    return correction * (1 + velocity_ratio^2) / velocity_ratio^2
end

"""
    cross_junction_idelchik_losses(component, mode, flows, threshold)

Idelchik 꼴의 목표 손실 계수 (K*_A, K*_B, K*_C, K*_D)다. 유효한 모드는 C로 모임 (7), C에서 나뉨 (3)이다.
흐름 비의 분모는 max(|ṁ|, threshold)로 0을 피한다. 식은 `CrossJunctionIL` 설명에 있다.
"""
function cross_junction_idelchik_losses(component::CrossJunctionIL, mode, flows, threshold)
    if mode != 3 && mode != 7
        return (1.0, 1.0, 1.0, 1.0)
    end
    area_ratio = component.area_main_m2 / component.area_side_m2
    common_flow = max(abs(flows[3]), threshold)
    main_ratio = cross_junction_saturated_ratio(component, abs(flows[1]) / common_flow)
    ratio_b = cross_junction_saturated_ratio(component, abs(flows[2]) / common_flow)
    ratio_d = cross_junction_saturated_ratio(component, abs(flows[4]) / common_flow)
    if mode == 7
        # C로 모임. 주관 A는 문서 식, 가지는 D/B 비 y 하나를 B, D가 함께 쓴다 (탐침으로 확인).
        main_loss = (1 + main_ratio^2 - main_ratio^2 * (1 + main_ratio) / (0.75 + 0.25 * main_ratio)^2) / main_ratio^2
        side_ratio = cross_junction_saturated_ratio(component, abs(flows[4]) / max(abs(flows[2]), threshold))
        loss_b = cross_junction_converging_side_loss(ratio_b, 1 + side_ratio, area_ratio)
        loss_d = cross_junction_converging_side_loss(ratio_d, 1 + 1 / side_ratio, area_ratio)
        return (main_loss, loss_b, 0.0, loss_d)
    end
    # C에서 나뉨.
    main_loss = 0.4 * (1 / main_ratio - 1)^2
    loss_b = cross_junction_diverging_side_loss(ratio_b * area_ratio)
    loss_d = cross_junction_diverging_side_loss(ratio_d * area_ratio)
    return (main_loss, loss_b, 0.0, loss_d)
end

function cross_junction_mean_density(component::CrossJunctionIL, view, point)
    total = 0.0
    for port in 1:4
        total += liquid_density(component.fluid, across(point, view, port))
    end
    return total / 4
end

function cross_junction_threshold(component::CrossJunctionIL, mean_density, reynolds)
    minimum_area = min(component.area_main_m2, component.area_side_m2)
    return reynolds * component.fluid.kinematic_viscosity_m2_s * mean_density * sqrt(π * minimum_area / 4)
end

function cross_junction_flow_mode(component::CrossJunctionIL, flows, threshold, mode)
    signs = map(flow -> flow > threshold ? 1 : (flow < -threshold ? -1 : 0), flows)
    for candidate in eachindex(CROSS_JUNCTION_MODE_SIGNS)
        if component.enabled[cross_junction_mode_group(candidate)] && CROSS_JUNCTION_MODE_SIGNS[candidate] == signs
            return candidate
        end
    end
    return mode
end

function cross_junction_point_mode(component::CrossJunctionIL, view, point, mode)
    threshold = cross_junction_threshold(component, cross_junction_mean_density(component, view, point),
        component.zero_flow_reynolds)
    flows = ntuple(port -> internal(point, view, port), 4)
    return cross_junction_flow_mode(component, flows, threshold, mode)
end

settled_mode(component::CrossJunctionIL, view, point, mode) = cross_junction_point_mode(component, view, point, mode)
next_mode(component::CrossJunctionIL, mode, guard, view, point) =
    cross_junction_point_mode(component, view, point, mode)

@inline function guards!(values, component::CrossJunctionIL, view, point, mode)
    threshold = cross_junction_threshold(component, cross_junction_mean_density(component, view, point),
        component.zero_flow_reynolds)
    write_junction_guards!(values, view, point, threshold, 4)
    return nothing
end

@inline function state_derivatives!(dx, component::CrossJunctionIL, view, point, mode)
    threshold = cross_junction_threshold(component, cross_junction_mean_density(component, view, point),
        component.zero_flow_reynolds)
    write_junction_loss_derivatives!(dx, component, view, point, mode, threshold)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::CrossJunctionIL, view, point, mode)
    fluid = component.fluid
    duals = seed_duals((across(point, view, 1), across(point, view, 2), across(point, view, 3),
        across(point, view, 4), internal(point, view, 1), internal(point, view, 2), internal(point, view, 3),
        internal(point, view, 4), internal(point, view, 5)))
    pressures = (duals[1], duals[2], duals[3], duals[4])
    flows = (duals[5], duals[6], duals[7], duals[8])
    center_pressure = duals[9]
    areas = cross_junction_areas(component)
    mean_density = (liquid_density_dual(fluid, pressures[1]) + liquid_density_dual(fluid, pressures[2]) +
        liquid_density_dual(fluid, pressures[3]) + liquid_density_dual(fluid, pressures[4])) / 4
    threshold = cross_junction_threshold(component, mean_density, component.critical_reynolds)
    momentum = ntuple(4) do port
        loss = state(point, view, port)
        flow = flows[port]
        pressures[port] - center_pressure - loss / (2 * mean_density * areas[port]^2) * flow * sqrt(flow^2 + threshold^2)
    end
    mass_balance = flows[1] + flows[2] + flows[3] + flows[4]
    for port in 1:4
        add_flow!(residual, view, port, internal(point, view, port))
        add_jacobian!(jacobian, port_node(view, port), view.internals[port], 1.0)
    end
    columns = (port_node(view, 1), port_node(view, 2), port_node(view, 3), port_node(view, 4), view.internals...)
    stamp_dual_rows!(residual, jacobian, view.internals, columns, (momentum..., mass_balance))
    return nothing
end

function limit_newton_step!(component::CrossJunctionIL, view, point, step)
    mean_density = cross_junction_mean_density(component, view, point)
    threshold = cross_junction_threshold(component, mean_density, component.critical_reynolds)
    pressures = ntuple(port -> across(point, view, port), 4)
    pressure_steps = ntuple(port -> node_value(step, view, port), 4)
    limit_junction_flow_steps!(step, view, point, cross_junction_areas(component), mean_density, threshold,
        pressures, pressure_steps)
    return nothing
end
