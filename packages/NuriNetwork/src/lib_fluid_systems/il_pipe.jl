# 등온 액체 관 (Simscape Fluids Pipe (IL)): 분할, 단면 모양, 높이 차, 마찰 3방식, 국부 저항, 유체 관성, 강체 벽.
# 원본 .ssc는 암호화되어 있다. 식은 MathWorks 문서 (Pipe (IL))를 따른다. 문서에 없는 부분은 docs/tasks/501c-il-pipe.md에 적었다.
# 유연 벽은 다음 단계 (501d)에서 한다.

const FLUIDS_PIPE_GEOMETRIES = (:circular, :annular, :rectangular, :elliptical, :triangular, :custom)
const FLUIDS_PIPE_FRICTIONS = (:haaland, :nominal, :tabulated)
const FLUIDS_PIPE_LOCAL_SPECS = (:equivalent_length, :loss_coefficient)

"""
    fluids_pipe_cross_section(geometry; diameter_m, inner_diameter_m, outer_diameter_m, width_m, height_m,
        major_axis_m, minor_axis_m, side_length_m, vertex_angle_deg, hydraulic_diameter_m, area_m2) -> (S, D_h)

단면적 S [m²]와 수력 직경 D_h [m]다.
- 원: S = π d²/4, D_h = d. 고리: S = π (d_o² − d_i²)/4, D_h = d_o − d_i. 직사각형: S = w h, D_h = 2 w h/(w + h).
- 타원 (지름 a, b): S = π a b/4, D_h = 4S/P, P = π (3(A + B) − √((3A + B)(A + 3B))), A = a/2, B = b/2 (Ramanujan 둘레).
- 이등변 삼각형 (빗변 l, 꼭지각 θ): S = l² sin θ/2, D_h = l sin θ/(1 + sin(θ/2)). 사용자: 주어진 S, D_h.
"""
function fluids_pipe_cross_section(geometry; diameter_m=0.1, inner_diameter_m=0.05, outer_diameter_m=0.1, width_m=0.1,
        height_m=0.1, major_axis_m=0.1, minor_axis_m=0.05, side_length_m=0.1, vertex_angle_deg=30,
        hydraulic_diameter_m=0.1128, area_m2=0.01)
    if geometry === :circular
        d = positive_liquid_parameter(diameter_m, :diameter_m)
        return π * d^2 / 4, d
    elseif geometry === :annular
        inner = positive_liquid_parameter(inner_diameter_m, :inner_diameter_m)
        outer = positive_liquid_parameter(outer_diameter_m, :outer_diameter_m)
        if outer <= inner
            throw(ArgumentError("outer_diameter_m must be greater than inner_diameter_m"))
        end
        return π * (outer^2 - inner^2) / 4, outer - inner
    elseif geometry === :rectangular
        w = positive_liquid_parameter(width_m, :width_m)
        h = positive_liquid_parameter(height_m, :height_m)
        return w * h, 2 * w * h / (w + h)
    elseif geometry === :elliptical
        a = positive_liquid_parameter(major_axis_m, :major_axis_m) / 2
        b = positive_liquid_parameter(minor_axis_m, :minor_axis_m) / 2
        area = π * a * b
        perimeter = π * (3 * (a + b) - sqrt((3a + b) * (a + 3b)))
        return area, 4 * area / perimeter
    elseif geometry === :triangular
        l = positive_liquid_parameter(side_length_m, :side_length_m)
        angle = positive_liquid_parameter(vertex_angle_deg, :vertex_angle_deg)
        if angle >= 180
            throw(ArgumentError("vertex_angle_deg must be less than 180"))
        end
        θ = deg2rad(angle)
        return l^2 * sin(θ) / 2, l * sin(θ) / (1 + sin(θ / 2))
    end
    return positive_liquid_parameter(area_m2, :area_m2), positive_liquid_parameter(hydraulic_diameter_m, :hydraulic_diameter_m)
end

"""
    FluidsPipeIL(; segments=1, length_m=5, geometry=:circular, diameter_m=0.1, …, elevation_gain_m=0, gravity_m_s2=9.81,
        friction=:haaland, local_resistance=:equivalent_length, added_length_m=1, loss_coefficient=0.1,
        roughness_m=1.52e-6, laminar_reynolds=2000, turbulent_reynolds=4000, shape_factor=64,
        nominal_mass_flow_kg_s=[0.1, 1], nominal_pressure_drop_Pa=[1e3, 1e4], reversal_mass_flow_kg_s=1e-6,
        reynolds_table=[…], friction_factor_table=[…], dynamic_compressibility=true, fluid_inertia=false,
        initial_pressure_Pa=101325, initial_mass_flow_kg_s=0)

Simscape Fluids Pipe (IL)이다. 단면은 `fluids_pipe_cross_section` (S, D_h), 길이 L을 N개 분할로 나눈다 (분할 체적 V/N, 강체 벽).
분할 i의 압력 p_i (상태)와 밀도 ρ_i = ρ(p_i). 경계 k (0 = 포트 A, N = 포트 B)의 유량 q_k는 A에서 B 방향이고 ṁ_A = q_0, ṁ_B = −q_N이다.
반 분할의 손실 δ(q, ρ)와 높이 δz = Δz/(2N)으로
- 경계 0: p_A − p_1 = δ(q_0, ρ_1) + ρ_1 g δz, 경계 N: p_N − p_B = δ(q_N, ρ_N) + ρ_N g δz,
- 안쪽 경계 k: p_k − p_{k+1} = δ(q_k, ρ_k) + δ(q_k, ρ_{k+1}) + (ρ_k + ρ_{k+1}) g δz,
- 분할 질량: (V/N) ρ′(p_i) ṗ_i = q_{i−1} − q_i.
관성이 있으면 q_k가 상태이고 (L_k/S) q̇_k = (경계 식의 좌변 − 우변), L_k = L/(2N) (양 끝), L/N (안쪽)이다.
압축성이 없으면 분할이 없고 q_A = −q_B = q, p_A − p_B = 2N δ(q, ρ̄) + ρ̄ g Δz, ρ̄ = ρ((p_A + p_B)/2)다.
반 분할 손실 δ (ν는 유체 동점성 계수, Re = |q| D_h/(S ν ρ)):
- Haaland: 층류 ν λ L_h q/(2 D_h² S), 난류 (f L_h/(2 D_h) + C_h) q|q|/(2ρS²), f = Haaland, Re_lam~Re_tur는 3차 이음.
  국부 저항이 등가 길이이면 L_h = (L + L_add)/(2N), C_h = 0, 손실 계수이면 L_h = L/(2N), C_h = C_loss/(2N).
- 공칭: δ = K_p/(2N) q √(q² + ṁ_th²), K_p = Σ Δp_N ṁ_N²/Σ ṁ_N⁴ (최소 제곱).
- 표: Haaland와 같되 난류 f는 표 f(Re)의 선형 보간 (끝값 연장)이다.
검사: L, S, D_h, ε, λ, Re_lam > 0, Re_tur > Re_lam, L_add, C_loss ≥ 0, N ≥ 1, 표는 Re 증가, 관성은 압축성이 있을 때만.
`initial_pressure_Pa`는 스칼라 또는 길이 N 벡터다.
"""
struct FluidsPipeIL <: Component
    segments::Int
    length_m::Float64
    area_m2::Float64
    hydraulic_diameter_m::Float64
    elevation_gain_m::Float64
    gravity_m_s2::Float64
    friction::Symbol
    half_length_m::Float64
    half_loss_coefficient::Float64
    roughness_term::Float64
    laminar_reynolds::Float64
    turbulent_reynolds::Float64
    shape_factor::Float64
    half_nominal_coefficient::Float64
    reversal_mass_flow_kg_s::Float64
    reynolds_table::Vector{Float64}
    friction_factor_table::Vector{Float64}
    dynamic_compressibility::Bool
    fluid_inertia::Bool
    initial_pressures_Pa::Vector{Float64}
    initial_mass_flow_kg_s::Float64
    fluid::IsothermalLiquidFluid
end

function FluidsPipeIL(; segments=1, length_m=5, geometry=:circular, diameter_m=0.1, inner_diameter_m=0.05,
        outer_diameter_m=0.1, width_m=0.1, height_m=0.1, major_axis_m=0.1, minor_axis_m=0.05, side_length_m=0.1,
        vertex_angle_deg=30, hydraulic_diameter_m=0.1128, area_m2=0.01, elevation_gain_m=0, gravity_m_s2=9.81,
        friction=:haaland, local_resistance=:equivalent_length, added_length_m=1, loss_coefficient=0.1,
        roughness_m=1.52e-6, laminar_reynolds=2000, turbulent_reynolds=4000, shape_factor=64,
        nominal_mass_flow_kg_s=[0.1, 1], nominal_pressure_drop_Pa=[1e3, 1e4], reversal_mass_flow_kg_s=1e-6,
        reynolds_table=[400, 1000, 1500, 3000, 4000, 6000, 10000, 20000, 40000, 60000, 100000, 1e8],
        friction_factor_table=[0.264, 0.112, 0.071, 0.0417, 0.0387, 0.0268, 0.025, 0.0232, 0.0226, 0.022, 0.0214, 0.0214],
        dynamic_compressibility=true, fluid_inertia=false, initial_pressure_Pa=101325, initial_mass_flow_kg_s=0)
    valid_segments = segments isa Integer && segments >= 1
    valid_segments || throw(ArgumentError("segments must be a positive integer"))
    length_m = positive_liquid_parameter(length_m, :length_m)
    geometry = liquid_choice(geometry, :geometry, FLUIDS_PIPE_GEOMETRIES)
    area, diameter = fluids_pipe_cross_section(geometry; diameter_m, inner_diameter_m, outer_diameter_m, width_m,
        height_m, major_axis_m, minor_axis_m, side_length_m, vertex_angle_deg, hydraulic_diameter_m, area_m2)
    elevation_gain_m = liquid_parameter(elevation_gain_m, :elevation_gain_m)
    gravity_m_s2 = liquid_parameter(gravity_m_s2, :gravity_m_s2)
    if gravity_m_s2 < 0
        throw(ArgumentError("gravity_m_s2 must be nonnegative"))
    end
    friction = liquid_choice(friction, :friction, FLUIDS_PIPE_FRICTIONS)
    local_resistance = liquid_choice(local_resistance, :local_resistance, FLUIDS_PIPE_LOCAL_SPECS)
    added_length_m = liquid_parameter(added_length_m, :added_length_m)
    loss_coefficient = liquid_parameter(loss_coefficient, :loss_coefficient)
    if added_length_m < 0 || loss_coefficient < 0
        throw(ArgumentError("added_length_m and loss_coefficient must be nonnegative"))
    end
    if local_resistance === :equivalent_length
        half_length_m = (length_m + added_length_m) / (2 * segments)
        half_loss_coefficient = 0.0
    else
        half_length_m = length_m / (2 * segments)
        half_loss_coefficient = loss_coefficient / (2 * segments)
    end
    roughness_m = positive_liquid_parameter(roughness_m, :roughness_m)
    laminar_reynolds = positive_liquid_parameter(laminar_reynolds, :laminar_reynolds)
    turbulent_reynolds = liquid_parameter(turbulent_reynolds, :turbulent_reynolds)
    if turbulent_reynolds <= laminar_reynolds
        throw(ArgumentError("turbulent_reynolds must be greater than laminar_reynolds"))
    end
    shape_factor = positive_liquid_parameter(shape_factor, :shape_factor)
    flows = Float64.(collect(nominal_mass_flow_kg_s))
    drops = Float64.(collect(nominal_pressure_drop_Pa))
    if isempty(flows) || length(flows) != length(drops) || any(<=(0), flows) || any(<=(0), drops)
        throw(ArgumentError("nominal_mass_flow_kg_s and nominal_pressure_drop_Pa must be positive vectors of equal length"))
    end
    nominal_coefficient = sum(drops .* flows .^ 2) / sum(flows .^ 4)
    reversal_mass_flow_kg_s = positive_liquid_parameter(reversal_mass_flow_kg_s, :reversal_mass_flow_kg_s)
    reynolds_table = Float64.(collect(reynolds_table))
    friction_factor_table = Float64.(collect(friction_factor_table))
    if length(reynolds_table) < 2 || length(reynolds_table) != length(friction_factor_table) ||
            any(diff(reynolds_table) .<= 0) || any(<=(0), friction_factor_table)
        throw(ArgumentError("reynolds_table must increase and match friction_factor_table (positive)"))
    end
    dynamic_compressibility = liquid_flag(dynamic_compressibility, :dynamic_compressibility)
    fluid_inertia = liquid_flag(fluid_inertia, :fluid_inertia)
    if fluid_inertia && !dynamic_compressibility
        throw(ArgumentError("fluid_inertia needs dynamic_compressibility"))
    end
    pressures = initial_pressure_Pa isa Number ? fill(Float64(initial_pressure_Pa), segments) :
        Float64.(collect(initial_pressure_Pa))
    if length(pressures) != segments || any(<=(0), pressures)
        throw(ArgumentError("initial_pressure_Pa must be positive, scalar or one value per segment"))
    end
    initial_mass_flow_kg_s = liquid_parameter(initial_mass_flow_kg_s, :initial_mass_flow_kg_s)
    roughness_term = (roughness_m / diameter / 3.7)^1.11
    return FluidsPipeIL(Int(segments), length_m, area, diameter, elevation_gain_m, gravity_m_s2, friction,
        half_length_m, half_loss_coefficient, roughness_term, laminar_reynolds, turbulent_reynolds, shape_factor,
        nominal_coefficient / (2 * segments), reversal_mass_flow_kg_s, reynolds_table, friction_factor_table,
        dynamic_compressibility, fluid_inertia, pressures, initial_mass_flow_kg_s, DEFAULT_ISOTHERMAL_LIQUID)
end

function with_domain_parameters(component::FluidsPipeIL, port_parameters)
    fluid = port_parameters[1]
    if component.dynamic_compressibility && any(<(fluid.minimum_pressure_Pa), component.initial_pressures_Pa)
        throw(ArgumentError("FluidsPipeIL initial_pressure_Pa must be at least the minimum valid pressure"))
    end
    fields = ntuple(k -> getfield(component, k), fieldcount(FluidsPipeIL) - 1)
    return FluidsPipeIL(fields..., fluid)
end

port_domains(::FluidsPipeIL) = (IsothermalLiquid, IsothermalLiquid)

function component_states(component::FluidsPipeIL)
    if !component.dynamic_compressibility
        return 0
    end
    return component.fluid_inertia ? 2 * component.segments + 1 : component.segments
end

function component_internals(component::FluidsPipeIL)
    if !component.dynamic_compressibility
        return 1
    end
    return component.fluid_inertia ? 0 : component.segments + 1
end

is_linear(component::FluidsPipeIL) = component.fluid_inertia
has_state_dependent_coefficients(component::FluidsPipeIL) = component.dynamic_compressibility && !component.fluid_inertia

function initial_states(component::FluidsPipeIL)
    if !component.dynamic_compressibility
        return Float64[]
    end
    if component.fluid_inertia
        return [component.initial_pressures_Pa; fill(component.initial_mass_flow_kg_s, component.segments + 1)]
    end
    return copy(component.initial_pressures_Pa)
end

initial_internals(component::FluidsPipeIL) = zeros(component_internals(component))

function limit_newton_step!(component::FluidsPipeIL, view, p, step)
    if component.fluid_inertia
        return nothing
    end
    # 암시 꼴 Δp − δ(q)는 q = 0 근처 기울기가 작다. 새 |q|를 max(2|q|, S √(2ρ|Δp|), Re_lam 유량)로 자른다.
    fluid = component.fluid
    density = fluid.density_kg_m3
    critical_flow = component.laminar_reynolds * fluid.kinematic_viscosity_m2_s * density * component.area_m2 /
        component.hydraulic_diameter_m
    drop = abs(across(p, view, 1) - across(p, view, 2)) +
        abs(node_value(step, view, 1)) + abs(node_value(step, view, 2))
    if component.dynamic_compressibility
        pressures = (state(p, view, k) for k in 1:component.segments)
        drop += maximum(abs(across(p, view, 1) - q) for q in pressures) + maximum(abs(across(p, view, 2) - q) for q in pressures)
    end
    for k in eachindex(view.internals)
        flow = internal(p, view, k)
        flow_limit = max(2 * abs(flow), component.area_m2 * sqrt(2 * density * drop), critical_flow)
        limit_flow_magnitude!(step, view.internals[k], flow, flow_limit)
    end
    return nothing
end

# 표 마찰 계수 f(Re): 선형 보간, 끝값 연장. Re는 실수 또는 이중수다.
@inline function fluids_pipe_table_friction(component::FluidsPipeIL, reynolds)
    table = component.reynolds_table
    values = component.friction_factor_table
    if reynolds <= table[1]
        return zero(reynolds) + values[1]
    elseif reynolds >= table[end]
        return zero(reynolds) + values[end]
    end
    k = 1
    while reynolds >= table[k + 1]
        k += 1
    end
    return values[k] + (values[k + 1] - values[k]) * (reynolds - table[k]) / (table[k + 1] - table[k])
end

"""
    fluids_pipe_half_loss(component, mass_flow, density)

반 분할의 마찰 손실 δ(q, ρ) [Pa]다 (`FluidsPipeIL` 설명의 식). 인수는 실수 또는 이중수다.
"""
@inline function fluids_pipe_half_loss(component::FluidsPipeIL, mass_flow, density)
    if component.friction === :nominal
        return component.half_nominal_coefficient * mass_flow *
            sqrt(mass_flow^2 + component.reversal_mass_flow_kg_s^2)
    end
    viscosity = component.fluid.kinematic_viscosity_m2_s
    diameter = component.hydraulic_diameter_m
    area = component.area_m2
    laminar = viscosity * component.shape_factor * component.half_length_m / (2 * diameter^2 * area) * mass_flow
    reynolds = abs(mass_flow) * diameter / (area * viscosity * density)
    if reynolds <= component.laminar_reynolds
        return laminar
    end
    if component.friction === :haaland
        friction_factor = 1 / (-1.8 * log(6.9 / reynolds + component.roughness_term) / log(10.0))^2
    else
        friction_factor = fluids_pipe_table_friction(component, reynolds)
    end
    turbulent = (friction_factor * component.half_length_m / (2 * diameter) + component.half_loss_coefficient) *
        mass_flow * abs(mass_flow) / (2 * density * area^2)
    if reynolds >= component.turbulent_reynolds
        return turbulent
    end
    u = (reynolds - component.laminar_reynolds) / (component.turbulent_reynolds - component.laminar_reynolds)
    weight = 3 * u^2 - 2 * u^3
    return (1 - weight) * laminar + weight * turbulent
end

# 경계 k (0~N)의 압력 차 잔차: 왼쪽 압력 − 오른쪽 압력 − 손실 − 높이 항. 왼쪽 (k = 0이면 p_A), 오른쪽 (k = N이면 p_B).
@inline function fluids_pipe_boundary_equation(component::FluidsPipeIL, k, left, right, flow)
    fluid = component.fluid
    N = component.segments
    height = component.gravity_m_s2 * component.elevation_gain_m / (2N)
    equation = left - right
    if k > 0
        # 왼쪽 분할 k의 오른쪽 반.
        density = liquid_density(fluid, left)
        equation -= fluids_pipe_half_loss(component, flow, density) + density * height
    end
    if k < N
        # 오른쪽 분할 k + 1의 왼쪽 반.
        density = liquid_density(fluid, right)
        equation -= fluids_pipe_half_loss(component, flow, density) + density * height
    end
    return equation
end

@inline function evaluate!(residual, jacobian, component::FluidsPipeIL, view, point, mode)
    N = component.segments
    if !component.dynamic_compressibility
        # 압축성 없음: p_A − p_B − 2N δ(q, ρ̄) − ρ̄ g Δz = 0.
        pressure_a, pressure_b, flow = seed_duals((across(point, view, 1), across(point, view, 2), internal(point, view, 1)))
        density = liquid_density(component.fluid, (pressure_a + pressure_b) / 2)
        equation = pressure_a - pressure_b - 2N * fluids_pipe_half_loss(component, flow, density) -
            density * component.gravity_m_s2 * component.elevation_gain_m
        return stamp_liquid_internal_flow!(residual, jacobian, view, flow.value, equation)
    end
    if component.fluid_inertia
        # 경계 유량이 상태다: ṁ_A = q_0, ṁ_B = −q_N.
        add_flow!(residual, view, 1, state(point, view, N + 1))
        add_flow!(residual, view, 2, -state(point, view, 2N + 1))
        return nothing
    end
    for k in 0:N
        column = view.internals[k + 1]
        flow_value = internal(point, view, k + 1)
        if k == 0
            add_flow!(residual, view, 1, flow_value)
            add_jacobian!(jacobian, port_node(view, 1), column, 1.0)
            node, value = port_node(view, 1), across(point, view, 1)
            left, flow = seed_duals((value, flow_value))
            equation = fluids_pipe_boundary_equation(component, k, left, state(point, view, 1), flow)
            stamp_dual_rows!(residual, jacobian, (column,), (node, column), (equation,))
        elseif k == N
            add_flow!(residual, view, 2, -flow_value)
            add_jacobian!(jacobian, port_node(view, 2), column, -1.0)
            node, value = port_node(view, 2), across(point, view, 2)
            right, flow = seed_duals((value, flow_value))
            equation = fluids_pipe_boundary_equation(component, k, state(point, view, N), right, flow)
            stamp_dual_rows!(residual, jacobian, (column,), (node, column), (equation,))
        else
            flow = seed_duals((flow_value,))[1]
            equation = fluids_pipe_boundary_equation(component, k, state(point, view, k), state(point, view, k + 1), flow)
            stamp_dual_rows!(residual, jacobian, (column,), (column,), (equation,))
        end
    end
    return nothing
end

@inline function state_derivatives!(dx, component::FluidsPipeIL, view, point, mode)
    if !component.dynamic_compressibility
        return nothing
    end
    N = component.segments
    fluid = component.fluid
    volume = component.area_m2 * component.length_m / N
    flow(k) = component.fluid_inertia ? state(point, view, N + 1 + k) : internal(point, view, k + 1)
    for i in 1:N
        capacity = volume * liquid_density_derivative(fluid, state(point, view, i))
        dx[view.states[i]] = (flow(i - 1) - flow(i)) / capacity
    end
    if component.fluid_inertia
        for k in 0:N
            left = k == 0 ? across(point, view, 1) : state(point, view, k)
            right = k == N ? across(point, view, 2) : state(point, view, k + 1)
            inertia_length = (k == 0 || k == N) ? component.length_m / (2N) : component.length_m / N
            equation = fluids_pipe_boundary_equation(component, k, left, right, flow(k))
            dx[view.states[N + 1 + k]] = equation * component.area_m2 / inertia_length
        end
    end
    return nothing
end
