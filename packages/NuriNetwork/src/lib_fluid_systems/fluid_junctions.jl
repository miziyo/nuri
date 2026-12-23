# 접합부 (Simscape Fluids Pipes & Fittings): T-Junction (IL). 열액체는 fluid_junctions_tl.jl이다.
# 포트 A, B는 주관 (면적 S_main), C는 옆관 (S_side)이다. 흐름은 부품으로 들어가는 쪽이 양이다.
# 내부 미지수: (1) ṁ_A, (2) ṁ_B, (3) ṁ_C, (4) 중심 압력 p_I.
# 원본은 암호화되어 있다. 식은 MathWorks 문서와 PC Simscape 탐침 (benchmarks/data/probe_509_*.csv)으로 맞췄다.

# 흐름 모드 번호. 0은 정체 (처음 시작에만), 1–6은 문서의 흐름 모드다.
const JUNCTION_STAGNANT = 0
const JUNCTION_DIVERGING_FROM_A = 1
const JUNCTION_DIVERGING_FROM_B = 2
const JUNCTION_CONVERGING_TO_A = 3
const JUNCTION_CONVERGING_TO_B = 4
const JUNCTION_CONVERGING_TO_C = 5
const JUNCTION_DIVERGING_FROM_C = 6

# 모드마다 (ṁ_A, ṁ_B, ṁ_C)의 부호. +1은 ṁ > ṁ_th, −1은 ṁ < −ṁ_th다.
const JUNCTION_MODE_SIGNS = (
    (1, -1, -1),
    (-1, 1, -1),
    (-1, 1, 1),
    (1, -1, 1),
    (1, 1, -1),
    (-1, -1, 1),
)

const JUNCTION_MODE_NAMES = (:diverging_from_a, :diverging_from_b, :converging_to_a, :converging_to_b,
    :converging_to_c, :diverging_from_c)

const T_JUNCTION_MODELS = (:crane, :custom, :constant)

"""
    TJunctionIL(; area_main_m2=0.01, area_branch_m2=0.01, loss_model=:crane,
        main_converging_loss=1.12, main_diverging_loss=1.12, branch_converging_loss=1.12,
        branch_diverging_loss=1.12, loss_coefficient_a=1, loss_coefficient_b=1, loss_coefficient_c=1,
        critical_reynolds=150, zero_flow_reynolds=10, time_constant_s=1e-4, initial_configuration=nothing)

등온 액체 T 접합부다. 내부 체적은 없다: ṁ_A + ṁ_B + ṁ_C = 0.

`:crane`, `:custom`: 포트 X마다 p_X − p_I = K_X/(2 ρ̄ S_X²) ṁ_X √(ṁ_X² + ṁ_th²)이다 (S_A = S_B = S_main, S_C = S_side).
ρ̄는 세 포트 밀도의 평균, ṁ_th = Re_c ν ρ̄ √(π S_min/4), S_min = min(S_main, S_side)다.
K_X는 상태이고 τ dK_X/dt = K*_X − K_X로 흐름 모드의 값 K*_X에 간다. 모드는 부호 (ṁ > ṁ_0, ṁ < −ṁ_0)로 정한다.
ṁ_0 = Re_0 ν ρ̄ √(π S_min/4)이다 (Re_0: 정체 문턱 레이놀즈 수):

| 모드 | (ṁ_A, ṁ_B, ṁ_C) | K*_A | K*_B | K*_C |
|---|---|---|---|---|
| A에서 나뉨 | (+, −, −) | 0 | K_main,div | K_side,div |
| B에서 나뉨 | (−, +, −) | K_main,div | 0 | K_side,div |
| A로 모임 | (−, +, +) | 0 | K_main,conv | K_side,conv |
| B로 모임 | (+, −, +) | K_main,conv | 0 | K_side,conv |
| C로 모임 | (+, +, −) | (K_main,conv + K_side,conv)/2 | 같음 | 0 |
| C에서 나뉨 | (−, −, +) | (K_main,div + K_side,div)/2 | 같음 | 0 |

어느 모드에도 맞지 않으면 앞 모드를 유지한다. 처음 (정체)은 K* = 1이고, 한 번 떠나면 돌아가지 않는다.
`:crane`은 K_main = 20 f_T(d_main), K_side = 60 f_T(d_side) (모임·나뉨 같음), d = √(4S/π), f_T는 Crane 표다.
`:custom`은 네 계수를 받는다. `initial_configuration` (모드 이름)을 주면 그 모드와 K에서 시작한다.

`:constant`: 중심 마디 둘레의 국부 저항 세 개다 (`LocalResistanceIL` 상수 꼴, K = K_A, K_B, K_C, 면적은 포트 면적).
ṁ_X = S_X √(2ρ̄_X/K_X) Δp_X/(Δp_X² + Δp_cr,X²)^(1/4), Δp_X = p_X − p_I, ρ̄_X = (ρ(p_X) + ρ(p_I))/2,
Δp_cr,X = ρ̄_X/2 · K_X (ν Re_c/D_X)², D_X = √(4S_X/π).
검사: 면적, Re_c, τ, 상수 계수 > 0; 사용자 계수 ≥ 0.
"""
struct TJunctionIL <: Component
    model::Symbol
    area_main_m2::Float64
    area_branch_m2::Float64
    main_converging_loss::Float64
    main_diverging_loss::Float64
    branch_converging_loss::Float64
    branch_diverging_loss::Float64
    constant_losses::NTuple{3, Float64}
    critical_reynolds::Float64
    zero_flow_reynolds::Float64
    time_constant_s::Float64
    initial_mode::Int
    fluid::IsothermalLiquidFluid
end

function TJunctionIL(; area_main_m2=0.01, area_branch_m2=0.01, loss_model=:crane,
        main_converging_loss=1.12, main_diverging_loss=1.12, branch_converging_loss=1.12,
        branch_diverging_loss=1.12, loss_coefficient_a=1, loss_coefficient_b=1, loss_coefficient_c=1,
        critical_reynolds=150, zero_flow_reynolds=10, time_constant_s=1e-4, initial_configuration=nothing)
    model = liquid_choice(loss_model, :loss_model, T_JUNCTION_MODELS)
    area_main_m2 = positive_liquid_parameter(area_main_m2, :area_main_m2)
    area_branch_m2 = positive_liquid_parameter(area_branch_m2, :area_branch_m2)
    critical_reynolds = positive_liquid_parameter(critical_reynolds, :critical_reynolds)
    zero_flow_reynolds = positive_liquid_parameter(zero_flow_reynolds, :zero_flow_reynolds)
    time_constant_s = positive_liquid_parameter(time_constant_s, :time_constant_s)
    constant_losses = (positive_liquid_parameter(loss_coefficient_a, :loss_coefficient_a),
        positive_liquid_parameter(loss_coefficient_b, :loss_coefficient_b),
        positive_liquid_parameter(loss_coefficient_c, :loss_coefficient_c))
    if model === :crane
        # Crane: 모임과 나뉨이 같은 계수다.
        main_loss = 20 * crane_friction_factor(sqrt(4 * area_main_m2 / π))
        branch_loss = 60 * crane_friction_factor(sqrt(4 * area_branch_m2 / π))
        losses = (main_loss, main_loss, branch_loss, branch_loss)
    else
        losses = (nonnegative_junction_loss(main_converging_loss, :main_converging_loss),
            nonnegative_junction_loss(main_diverging_loss, :main_diverging_loss),
            nonnegative_junction_loss(branch_converging_loss, :branch_converging_loss),
            nonnegative_junction_loss(branch_diverging_loss, :branch_diverging_loss))
    end
    initial_mode = junction_initial_mode(initial_configuration)
    return TJunctionIL(model, area_main_m2, area_branch_m2, losses..., constant_losses, critical_reynolds,
        zero_flow_reynolds, time_constant_s, initial_mode, DEFAULT_ISOTHERMAL_LIQUID)
end

function nonnegative_junction_loss(value, name)
    value = Float64(value)
    if value < 0 || !isfinite(value)
        throw(ArgumentError("$name must be finite and nonnegative"))
    end
    return value
end

# 모드 이름 (또는 nothing)을 모드 번호로 바꾼다.
function junction_initial_mode(configuration)
    if configuration === nothing
        return JUNCTION_STAGNANT
    end
    index = findfirst(==(Symbol(configuration)), JUNCTION_MODE_NAMES)
    if index === nothing
        throw(ArgumentError("initial_configuration must be one of $(JUNCTION_MODE_NAMES)"))
    end
    return index
end

function with_domain_parameters(component::TJunctionIL, port_parameters)
    return TJunctionIL(component.model, component.area_main_m2, component.area_branch_m2,
        component.main_converging_loss, component.main_diverging_loss, component.branch_converging_loss,
        component.branch_diverging_loss, component.constant_losses, component.critical_reynolds,
        component.zero_flow_reynolds, component.time_constant_s, component.initial_mode, port_parameters[1])
end

port_domains(::TJunctionIL) = (IsothermalLiquid, IsothermalLiquid, IsothermalLiquid)
component_internals(::TJunctionIL) = 4
is_linear(::TJunctionIL) = false
junction_has_modes(component::TJunctionIL) = component.model !== :constant
component_states(component::TJunctionIL) = junction_has_modes(component) ? 3 : 0
component_guards(component::TJunctionIL) = junction_has_modes(component) ? 6 : 0
guard_directions(component::TJunctionIL) = junction_has_modes(component) ? (0, 0, 0, 0, 0, 0) : ()
initial_mode(component::TJunctionIL) = component.initial_mode
initial_internals(component::TJunctionIL) = [0.0, 0.0, 0.0, component.fluid.atmospheric_pressure_Pa]

function initial_states(component::TJunctionIL)
    if junction_has_modes(component)
        return collect(junction_target_losses(component, component.initial_mode))
    end
    return Float64[]
end

junction_port_areas(component::TJunctionIL) = (component.area_main_m2, component.area_main_m2, component.area_branch_m2)

"""
    junction_target_losses(component, mode)

흐름 모드 mode의 목표 손실 계수 (K*_A, K*_B, K*_C)다. 정체 (0)는 (1, 1, 1)이다.
"""
function junction_target_losses(component::TJunctionIL, mode)
    main_conv = component.main_converging_loss
    main_div = component.main_diverging_loss
    branch_conv = component.branch_converging_loss
    branch_div = component.branch_diverging_loss
    if mode == JUNCTION_DIVERGING_FROM_A
        return (0.0, main_div, branch_div)
    elseif mode == JUNCTION_DIVERGING_FROM_B
        return (main_div, 0.0, branch_div)
    elseif mode == JUNCTION_CONVERGING_TO_A
        return (0.0, main_conv, branch_conv)
    elseif mode == JUNCTION_CONVERGING_TO_B
        return (main_conv, 0.0, branch_conv)
    elseif mode == JUNCTION_CONVERGING_TO_C
        mean_loss = (main_conv + branch_conv) / 2
        return (mean_loss, mean_loss, 0.0)
    elseif mode == JUNCTION_DIVERGING_FROM_C
        mean_loss = (main_div + branch_div) / 2
        return (mean_loss, mean_loss, 0.0)
    end
    return (1.0, 1.0, 1.0)
end

# 세 포트 밀도의 평균 ρ̄ [kg/m³] (값만).
function junction_mean_density(component::TJunctionIL, view, point)
    fluid = component.fluid
    total = 0.0
    for port in 1:3
        total += liquid_density(fluid, across(point, view, port))
    end
    return total / 3
end

# 레이놀즈 수 Re의 문턱 유량 Re ν ρ̄ √(π S_min/4) [kg/s]. Re_c는 손실 식의 ṁ_th, Re_0은 모드 문턱 ṁ_0이다.
function junction_reynolds_flow(law::TJunctionIL, mean_density, kinematic_viscosity, reynolds)
    minimum_area = min(law.area_main_m2, law.area_branch_m2)
    return reynolds * kinematic_viscosity * mean_density * sqrt(π * minimum_area / 4)
end

function junction_threshold_flow(component::TJunctionIL, mean_density, reynolds)
    return junction_reynolds_flow(component, mean_density, component.fluid.kinematic_viscosity_m2_s, reynolds)
end

"""
    junction_flow_mode(flows, threshold, mode)

세 포트 유량 (ṁ_A, ṁ_B, ṁ_C)의 부호가 맞는 흐름 모드를 반환한다. 맞는 모드가 없으면 mode를 그대로 반환한다.
"""
function junction_flow_mode(flows, threshold, mode)
    signs = map(flow -> flow > threshold ? 1 : (flow < -threshold ? -1 : 0), flows)
    for candidate in eachindex(JUNCTION_MODE_SIGNS)
        if JUNCTION_MODE_SIGNS[candidate] == signs
            return candidate
        end
    end
    return mode
end

function junction_point_mode(component::TJunctionIL, view, point, mode)
    threshold = junction_threshold_flow(component, junction_mean_density(component, view, point),
        component.zero_flow_reynolds)
    flows = (internal(point, view, 1), internal(point, view, 2), internal(point, view, 3))
    return junction_flow_mode(flows, threshold, mode)
end

settled_mode(component::TJunctionIL, view, point, mode) = junction_point_mode(component, view, point, mode)
next_mode(component::TJunctionIL, mode, guard, view, point) = junction_point_mode(component, view, point, mode)

# 감시 함수 ṁ_X − ṁ_0, ṁ_X + ṁ_0 (포트 port_count개). 내부 미지수 1–port_count가 포트 유량이다.
@inline function write_junction_guards!(values, view, point, threshold, port_count=3)
    for port in 1:port_count
        flow = internal(point, view, port)
        values[view.guards[2 * port - 1]] = flow - threshold
        values[view.guards[2 * port]] = flow + threshold
    end
    return nothing
end

# 접합부 법칙 (T, Y)의 공통 매개변수 (면적, Re, τ, 물성)를 가진 T-Junction (IL) 값이다.
junction_base(law::TJunctionIL) = law

# 접합부 법칙 (T, Y, Cross)의 공통 접근 함수. TL·MA 틀 (`JunctionTL`, `JunctionMA`)이 쓴다.
junction_port_count(::TJunctionIL) = 3
junction_critical_reynolds(law::TJunctionIL) = law.critical_reynolds
junction_zero_flow_reynolds(law::TJunctionIL) = law.zero_flow_reynolds
junction_time_constant(law::TJunctionIL) = law.time_constant_s
junction_mode_from_flows(::TJunctionIL, flows, threshold, mode) = junction_flow_mode(flows, threshold, mode)

# 레이놀즈 수 Re의 문턱 유량 Re ν ρ̄ √(π S_min/4) [kg/s] (S_min은 포트 면적의 최솟값).
function junction_law_reynolds_flow(law, mean_density, kinematic_viscosity, reynolds)
    return reynolds * kinematic_viscosity * mean_density * sqrt(π * minimum(junction_port_areas(law)) / 4)
end

# 모드 mode의 목표 손실 계수. T는 모드만, Y는 흐름 비 (threshold는 ṁ_B가 0에 가까울 때의 분모 하한)도 쓴다.
junction_loss_targets(law::TJunctionIL, mode, view, point, threshold) = junction_target_losses(law, mode)

# τ dK_X/dt = K*_X − K_X. 상태 1–3이 K_A, K_B, K_C다.
@inline function write_junction_loss_derivatives!(dx, law, view, point, mode, threshold=0.0)
    targets = junction_loss_targets(law, mode, view, point, threshold)
    time_constant_s = junction_time_constant(law)
    for port in 1:junction_port_count(law)
        dx[view.states[port]] = (targets[port] - state(point, view, port)) / time_constant_s
    end
    return nothing
end

@inline function guards!(values, component::TJunctionIL, view, point, mode)
    if !junction_has_modes(component)
        return nothing
    end
    threshold = junction_threshold_flow(component, junction_mean_density(component, view, point),
        component.zero_flow_reynolds)
    write_junction_guards!(values, view, point, threshold)
    return nothing
end

@inline function state_derivatives!(dx, component::TJunctionIL, view, point, mode)
    if junction_has_modes(component)
        write_junction_loss_derivatives!(dx, component, view, point, mode)
    end
    return nothing
end

@inline function evaluate!(residual, jacobian, component::TJunctionIL, view, point, mode)
    fluid = component.fluid
    duals = seed_duals((across(point, view, 1), across(point, view, 2), across(point, view, 3),
        internal(point, view, 1), internal(point, view, 2), internal(point, view, 3), internal(point, view, 4)))
    pressures = (duals[1], duals[2], duals[3])
    flows = (duals[4], duals[5], duals[6])
    center_pressure = duals[7]
    areas = junction_port_areas(component)
    # 질량 보존: 부품으로 들어가는 포트 유량의 합 = 0 (p_I 행).
    mass_balance = flows[1] + flows[2] + flows[3]
    if junction_has_modes(component)
        momentum = junction_mode_momentum(component, view, point, pressures, flows, center_pressure, areas)
    else
        momentum = junction_constant_momentum(component, pressures, flows, center_pressure, areas)
    end
    for port in 1:3
        add_flow!(residual, view, port, internal(point, view, port))
        add_jacobian!(jacobian, port_node(view, port), view.internals[port], 1.0)
    end
    columns = (port_node(view, 1), port_node(view, 2), port_node(view, 3), view.internals...)
    rows = (view.internals[1], view.internals[2], view.internals[3], view.internals[4])
    stamp_dual_rows!(residual, jacobian, rows, columns, (momentum..., mass_balance))
    return nothing
end

# 모드 꼴: p_X − p_I − K_X/(2 ρ̄ S_X²) ṁ_X √(ṁ_X² + ṁ_th²) = 0.
@inline function junction_mode_momentum(component::TJunctionIL, view, point, pressures, flows, center_pressure, areas)
    fluid = component.fluid
    mean_density = (liquid_density_dual(fluid, pressures[1]) + liquid_density_dual(fluid, pressures[2]) +
        liquid_density_dual(fluid, pressures[3])) / 3
    minimum_area = min(component.area_main_m2, component.area_branch_m2)
    threshold = component.critical_reynolds * fluid.kinematic_viscosity_m2_s * mean_density * sqrt(π * minimum_area / 4)
    return ntuple(3) do port
        loss = state(point, view, port)
        flow = flows[port]
        loss_pressure = loss / (2 * mean_density * areas[port]^2) * flow * sqrt(flow^2 + threshold^2)
        pressures[port] - center_pressure - loss_pressure
    end
end

# 상수 계수 꼴: 포트마다 국부 저항 ṁ_X − ṁ(Δp_X) = 0.
@inline function junction_constant_momentum(component::TJunctionIL, pressures, flows, center_pressure, areas)
    fluid = component.fluid
    center_density = liquid_density_dual(fluid, center_pressure)
    return ntuple(3) do port
        loss = component.constant_losses[port]
        mean_density = (liquid_density_dual(fluid, pressures[port]) + center_density) / 2
        diameter_m = sqrt(4 * areas[port] / π)
        difference = pressures[port] - center_pressure
        critical_pressure = fitting_critical_pressure(mean_density, loss, fluid.kinematic_viscosity_m2_s,
            component.critical_reynolds, diameter_m)
        flows[port] - fitting_mass_flow(difference, mean_density, areas[port], loss, critical_pressure)
    end
end

# 모드 꼴은 ṁ = 0 근처 기울기가 작아 첫 Newton 걸음이 아주 크다.
# 새 |ṁ_X|을 max(2|ṁ_X|, 2 S_X √(2 ρ |Δp_X|/K_X), ṁ_th)로 자른다. Δp_X는 걸음 전후 중 큰 값이다.
# pressures, pressure_steps는 포트 (n = length(areas)개)의 p_X와 그 걸음, 내부 미지수 1–n은 ṁ_X, n + 1은 p_I다.
function limit_junction_flow_steps!(step, view, point, areas, mean_density, threshold, pressures, pressure_steps)
    center = length(areas) + 1
    old_center = internal(point, view, center)
    new_center = old_center - step[view.internals[center]]
    for port in eachindex(areas)
        loss = state(point, view, port)
        if loss <= 0
            continue
        end
        old_drop = pressures[port] - old_center
        new_drop = pressures[port] - pressure_steps[port] - new_center
        drop = max(abs(old_drop), abs(new_drop))
        flow = internal(point, view, port)
        flow_limit = max(2 * abs(flow), 2 * areas[port] * sqrt(2 * mean_density * drop / loss), threshold)
        limit_flow_magnitude!(step, view.internals[port], flow, flow_limit)
    end
    return nothing
end

function limit_newton_step!(component::TJunctionIL, view, point, step)
    if !junction_has_modes(component)
        return nothing
    end
    mean_density = junction_mean_density(component, view, point)
    threshold = junction_threshold_flow(component, mean_density, component.critical_reynolds)
    pressures = (across(point, view, 1), across(point, view, 2), across(point, view, 3))
    pressure_steps = (node_value(step, view, 1), node_value(step, view, 2), node_value(step, view, 3))
    limit_junction_flow_steps!(step, view, point, junction_port_areas(component), mean_density, threshold, pressures,
        pressure_steps)
    return nothing
end
