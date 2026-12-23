# 작업 503e (lib_fluid_systems): Centrifugal Pump (IL)의 양정·제동 일률 식.
# 문서 식에 빠진 부분 (해석 효율 곡선, 최소 축 속도 문턱, 표 밖 외삽)은 PC가 Simscape 블록에 유량과 축 속도를 강제로 준
# 기록 19개로 맞췄다 (Δp, 토크 상대 차이 5e-14 이하, 2026-12-23).
#
# 공통 기호: q = ṁ/ρ_A [m³/s] (A→B가 양), ρ_A는 포트 A 밀도, g = 9.81 m/s², ω_r 기준 축 속도, f 문턱 비율, r 지름 비율.
# 매끈한 축 속도 ω_s = (ω + √(ω² + (f ω_r)²))/2.

const CENTRIFUGAL_PUMP_GRAVITY = 9.81
const LPM_TO_M3_S = 1e-3 / 60

"""
    CentrifugalPumpCurve

원심 펌프 곡선이다. `model`은 `:analytical`, `:table_1d`, `:table_2d`다.
- 해석: 정격 유량 q_n [m³/s], 양정 H_n [m], 제동 일률 P_n [W], 0 유량 양정 H_0 [m], 0 양정 유량 q_m [m³/s], 기준 속도 ω_r [rad/s].
- 1-D 표: 유량 [m³/s], 양정 [m], 일률 [W] 벡터, ω_r, 기준 밀도 ρ_ref [kg/m³].
- 2-D 표: 유량 벡터, 속도 벡터 [rad/s], 양정 표 H[i, j], 토크 표 T[i, j] = P[i, j]/ω_j [N·m] (행 = 유량), ρ_ref.
"""
struct CentrifugalPumpCurve
    model::Symbol
    nominal_flow_m3_s::Float64
    nominal_head_m::Float64
    nominal_power_W::Float64
    shutoff_head_m::Float64
    maximum_flow_m3_s::Float64
    reference_speed_rad_s::Float64
    threshold_fraction::Float64
    reference_density_kg_m3::Float64
    flows_m3_s::Vector{Float64}
    speeds_rad_s::Vector{Float64}
    heads_m::Matrix{Float64}
    powers_W::Matrix{Float64}
    torques_N_m::Matrix{Float64}
    low_flow_head_slope::Float64
    high_flow_head_slope::Float64
    diameter_ratio::Float64
    orientation_sign::Float64
end

function increasing_pump_vector(values, name)
    vector = Float64.(collect(values))
    if length(vector) < 2
        throw(ArgumentError("$name needs at least two values"))
    end
    for k in 2:length(vector)
        if vector[k] <= vector[k - 1]
            throw(ArgumentError("$name must be strictly increasing"))
        end
    end
    return vector
end

# 2-D 표 유량 밖 양정 외삽 기울기: 끝 기울기를 ω에 대해 사다리꼴 적분하고 ω 범위로 나눈 값 하나다 (PC 확인).
function averaged_end_slope(flows, speeds, heads, low_end)
    if low_end
        slopes = (heads[2, :] .- heads[1, :]) ./ (flows[2] - flows[1])
    else
        n = length(flows)
        slopes = (heads[n, :] .- heads[n - 1, :]) ./ (flows[n] - flows[n - 1])
    end
    integral = 0.0
    for j in 2:length(speeds)
        integral += (slopes[j] + slopes[j - 1]) / 2 * (speeds[j] - speeds[j - 1])
    end
    return integral / (speeds[end] - speeds[1])
end

"""
    centrifugal_pump_curve(; parameterization=:analytical, nominal_flow_m3_s=45 lpm, nominal_head_m=40,
        nominal_power_W=850, shutoff_head_m=60, maximum_flow_m3_s=80 lpm, reference_speed_rad_s=1770 rpm,
        threshold_fraction=0.01, reference_density_kg_m3=998.21, flows_m3_s, heads_m, powers_W, speeds_rad_s,
        diameter_ratio=1, orientation=:positive)

곡선 매개변수를 검사해 `CentrifugalPumpCurve`를 만든다. 1-D 표 기본값은 기준 속도 3500 rpm이다.
"""
function centrifugal_pump_curve(; parameterization=:analytical, nominal_flow_m3_s=45 * LPM_TO_M3_S, nominal_head_m=40,
        nominal_power_W=850, shutoff_head_m=60, maximum_flow_m3_s=80 * LPM_TO_M3_S, reference_speed_rad_s=nothing,
        threshold_fraction=0.01, reference_density_kg_m3=998.21, flows_m3_s=nothing, heads_m=nothing, powers_W=nothing,
        speeds_rad_s=nothing, diameter_ratio=1, orientation=:positive)
    model = liquid_choice(parameterization, :parameterization, (:analytical, :table_1d, :table_2d))
    orientation = liquid_choice(orientation, :orientation, (:positive, :negative))
    orientation_sign = orientation === :positive ? 1.0 : -1.0
    diameter_ratio = positive_liquid_parameter(diameter_ratio, :diameter_ratio)
    threshold_fraction = positive_liquid_parameter(threshold_fraction, :threshold_fraction)
    reference_density_kg_m3 = positive_liquid_parameter(reference_density_kg_m3, :reference_density_kg_m3)
    if isnothing(reference_speed_rad_s)
        reference_speed_rad_s = model === :analytical ? 1770 * RPM_TO_RAD_S : 3500 * RPM_TO_RAD_S
    end
    reference_speed_rad_s = positive_liquid_parameter(reference_speed_rad_s, :reference_speed_rad_s)
    nominal_flow_m3_s = positive_liquid_parameter(nominal_flow_m3_s, :nominal_flow_m3_s)
    nominal_head_m = positive_liquid_parameter(nominal_head_m, :nominal_head_m)
    nominal_power_W = positive_liquid_parameter(nominal_power_W, :nominal_power_W)
    shutoff_head_m = positive_liquid_parameter(shutoff_head_m, :shutoff_head_m)
    maximum_flow_m3_s = positive_liquid_parameter(maximum_flow_m3_s, :maximum_flow_m3_s)
    if model === :analytical
        if shutoff_head_m <= nominal_head_m
            throw(ArgumentError("shutoff_head_m must exceed nominal_head_m"))
        end
        if maximum_flow_m3_s <= nominal_flow_m3_s
            throw(ArgumentError("maximum_flow_m3_s must exceed nominal_flow_m3_s"))
        end
    end
    flows = Float64[]
    speeds = Float64[]
    heads = zeros(0, 0)
    powers = zeros(0, 0)
    torques = zeros(0, 0)
    low_slope = 0.0
    high_slope = 0.0
    if model === :table_1d
        flows = increasing_pump_vector(something(flows_m3_s, [16.67, 30, 40, 53.33, 66.67, 83.33] .* LPM_TO_M3_S),
            :flows_m3_s)
        heads = reshape(Float64.(collect(something(heads_m, [50, 47.5, 45, 40, 35, 25]))), :, 1)
        powers = reshape(Float64.(collect(something(powers_W, [600, 750, 850, 930, 980, 990]))), :, 1)
        if size(heads, 1) != length(flows) || size(powers, 1) != length(flows)
            throw(ArgumentError("heads_m and powers_W must match flows_m3_s"))
        end
    elseif model === :table_2d
        flows = increasing_pump_vector(something(flows_m3_s, [16.67, 23.33, 30, 40, 53.33, 60] .* LPM_TO_M3_S),
            :flows_m3_s)
        speeds = increasing_pump_vector(something(speeds_rad_s, [2450, 2800, 3150, 3500] .* RPM_TO_RAD_S),
            :speeds_rad_s)
        if speeds[1] <= 0
            throw(ArgumentError("speeds_rad_s must be positive"))
        end
        default_heads = [25 32.7 42.5 50; 24 31.7 41 49; 22.7 30.5 39 47.5; 20 28 36 45; 15.7 24 32 40;
            12.5 21 29.5 37.5]
        default_powers = 1e3 .* [0.28 0.38 0.5 0.6; 0.31 0.41 0.55 0.68; 0.33 0.44 0.6 0.75; 0.36 0.48 0.65 0.83;
            0.38 0.53 0.72 0.93; 0.39 0.55 0.75 0.97]
        heads = Float64.(something(heads_m, default_heads))
        powers = Float64.(something(powers_W, default_powers))
        if size(heads) != (length(flows), length(speeds)) || size(powers) != size(heads)
            throw(ArgumentError("heads_m and powers_W must be (flow count, speed count) tables"))
        end
        # 토크 표 T = P/ω를 먼저 만들고 보간한다 (PC 확인: ω = 0에서 나눗셈이 없다).
        torques = powers ./ reshape(speeds, 1, :)
        low_slope = averaged_end_slope(flows, speeds, heads, true)
        high_slope = averaged_end_slope(flows, speeds, heads, false)
    end
    return CentrifugalPumpCurve(model, nominal_flow_m3_s, nominal_head_m, nominal_power_W, shutoff_head_m,
        maximum_flow_m3_s, reference_speed_rad_s, threshold_fraction, reference_density_kg_m3, flows, speeds, heads,
        powers, torques, low_slope, high_slope, diameter_ratio, orientation_sign)
end

"""
    centrifugal_analytical_head_power(curve, Q)

해석 곡선의 양정 H(Q) [m]와 제동 일률 P(Q) [W]. q_n, H_n, P_n, H_0, q_m과
s = −2(H_0 − H_n)/q_n, b = (−H_n − s(q_m − q_n))/(q_m − q_n)², m = s + 2b(q_m − q_n)에서

    Q ≤ 0:        H = H_0,                                P = P_n H_0/(2 H_n)
    0 < Q ≤ q_n:  H = H_0 − (H_0 − H_n)(Q/q_n)²,          e = 1 − (1 − Q/q_n)²
    q_n < Q < q_m: H = H_n + s(Q − q_n) + b(Q − q_n)²,    e = 1 − ((Q − q_n)/(q_m − q_n))²
    Q ≥ q_m:      H = m (Q − q_m),                         P = P_n q_m |m| (q_m − q_n)/(2 q_n H_n)

이고 그 사이에서 P = P_n Q H/(q_n H_n e)다. 0/0을 피하려고 Q/e와 H/e를 약분한 꼴로 계산한다.
"""
function centrifugal_analytical_head_power(curve::CentrifugalPumpCurve, Q)
    q_n = curve.nominal_flow_m3_s
    H_n = curve.nominal_head_m
    P_n = curve.nominal_power_W
    H_0 = curve.shutoff_head_m
    q_m = curve.maximum_flow_m3_s
    s = -2 * (H_0 - H_n) / q_n
    b = (-H_n - s * (q_m - q_n)) / (q_m - q_n)^2
    m = s + 2 * b * (q_m - q_n)
    if Q <= 0
        return H_0, P_n * H_0 / (2 * H_n)
    end
    if Q <= q_n
        ratio = Q / q_n
        head = H_0 - (H_0 - H_n) * ratio^2
        # Q/e = q_n/(2 − Q/q_n).
        power = P_n * head / (H_n * (2 - ratio))
        return head, power
    end
    if Q < q_m
        distance = Q - q_n
        head = H_n + s * distance + b * distance^2
        # H = (Q − q_m)(b (Q − q_m) + m), 1 − u = (q_m − Q)/(q_m − q_n), u = (Q − q_n)/(q_m − q_n).
        u = distance / (q_m - q_n)
        head_over_efficiency = -(b * (Q - q_m) + m) * (q_m - q_n) / (1 + u)
        power = P_n * Q * head_over_efficiency / (q_n * H_n)
        return head, power
    end
    head = m * (Q - q_m)
    return head, P_n * q_m * abs(m) * (q_m - q_n) / (2 * q_n * H_n)
end

# 1-D 선형 보간. extrapolate이면 끝 구간 기울기로 직선 외삽, 아니면 끝 값을 유지한다.
function pump_interpolate(grid, values, x, extrapolate)
    n = length(grid)
    if x <= grid[1]
        if extrapolate
            return values[1] + (values[2] - values[1]) / (grid[2] - grid[1]) * (x - grid[1])
        end
        return values[1]
    end
    if x >= grid[n]
        if extrapolate
            return values[n] + (values[n] - values[n - 1]) / (grid[n] - grid[n - 1]) * (x - grid[n])
        end
        return values[n]
    end
    k = searchsortedlast(grid, dual_value(x))
    weight = (x - grid[k]) / (grid[k + 1] - grid[k])
    return values[k] + (values[k + 1] - values[k]) * weight
end


# 2-D 표의 속도 방향 값: 유량 행 i에서 ω로 선형 보간, ω 밖은 직선 외삽 (ω는 이미 ω_min 이상).
function pump_speed_row(speeds, table, i, speed)
    n = length(speeds)
    k = searchsortedlast(speeds, dual_value(speed))
    if k < 1
        k = 1
    end
    if k >= n
        k = n - 1
    end
    weight = (speed - speeds[k]) / (speeds[k + 1] - speeds[k])
    return table[i, k] + (table[i, k + 1] - table[i, k]) * weight
end

# 2-D 표 보간: 유량 안은 쌍선형, 유량 밖은 양정이면 평균 끝 기울기로 외삽, 토크이면 끝 값 유지.
function pump_table_2d(curve, table, Q, speed, is_head)
    flows = curve.flows_m3_s
    n = length(flows)
    if Q <= flows[1]
        edge = pump_speed_row(curve.speeds_rad_s, table, 1, speed)
        if is_head
            return edge + curve.low_flow_head_slope * (Q - flows[1])
        end
        return edge
    end
    if Q >= flows[n]
        edge = pump_speed_row(curve.speeds_rad_s, table, n, speed)
        if is_head
            return edge + curve.high_flow_head_slope * (Q - flows[n])
        end
        return edge
    end
    k = searchsortedlast(flows, dual_value(Q))
    lower = pump_speed_row(curve.speeds_rad_s, table, k, speed)
    upper = pump_speed_row(curve.speeds_rad_s, table, k + 1, speed)
    weight = (Q - flows[k]) / (flows[k + 1] - flows[k])
    return lower + (upper - lower) * weight
end

"""
    centrifugal_pump_pressure_torque(curve, volume_flow, speed, inlet_density)

양정 압력 Δp = p_B − p_A [Pa]와 축 토크 τ [N·m] (ω와 같은 부호)를 반환한다. q = ṁ/ρ_A, ω = 방향 부호 × (ω_R − ω_C).

해석, 1-D 표 (ω_s = (ω + √(ω² + (f ω_r)²))/2, Q = (q/r³) ω_r/ω_s):

    Δp = ρ_A g H(Q) r² (ω_s/ω_r)²
    τ = c P(Q)/ω_r · r⁵ · ω √(ω² + (0.1 f ω_r)²)/ω_r²,   c = 1 (해석), ρ_A/ρ_ref (1-D)

2-D 표 (Q = q/r³, ω_c = max(ω, ω_min), k = min(ω/ω_min, 1)):

    Δp = ρ_A g r² H(Q, ω_c) max(k, 0),   τ = (ρ_A/ρ_ref) r⁵ T(Q, ω_c) k,   T = P/ω 표
"""
function centrifugal_pump_pressure_torque(curve::CentrifugalPumpCurve, volume_flow, speed, inlet_density)
    ratio = curve.diameter_ratio
    g = CENTRIFUGAL_PUMP_GRAVITY
    if curve.model === :table_2d
        Q = volume_flow / ratio^3
        minimum_speed = curve.speeds_rad_s[1]
        clamped_speed = speed
        if speed < minimum_speed
            clamped_speed = minimum_speed
        end
        factor = speed / minimum_speed
        if speed > minimum_speed
            factor = 1.0
        end
        head = pump_table_2d(curve, curve.heads_m, Q, clamped_speed, true)
        torque_table = pump_table_2d(curve, curve.torques_N_m, Q, clamped_speed, false)
        pressure_factor = factor
        if factor < 0
            pressure_factor = 0.0
        end
        pressure = inlet_density * g * ratio^2 * head * pressure_factor
        torque = inlet_density / curve.reference_density_kg_m3 * ratio^5 * torque_table * factor
        return pressure, torque
    end
    reference_speed = curve.reference_speed_rad_s
    threshold = curve.threshold_fraction * reference_speed
    smooth_speed = (speed + sqrt(speed^2 + threshold^2)) / 2
    Q = volume_flow / ratio^3 * reference_speed / smooth_speed
    if curve.model === :analytical
        head, power = centrifugal_analytical_head_power(curve, Q)
        density_factor = 1.0
    else
        head = pump_interpolate(curve.flows_m3_s, view(curve.heads_m, :, 1), Q, true)
        power = pump_interpolate(curve.flows_m3_s, view(curve.powers_W, :, 1), Q, false)
        density_factor = inlet_density / curve.reference_density_kg_m3
    end
    pressure = inlet_density * g * head * ratio^2 * (smooth_speed / reference_speed)^2
    torque_threshold = 0.1 * threshold
    speed_term = speed * sqrt(speed^2 + torque_threshold^2) / reference_speed^2
    torque = density_factor * power / reference_speed * ratio^5 * speed_term
    return pressure, torque
end

"""
    CentrifugalPumpIL(; parameterization=:analytical, ...)

Simscape Centrifugal Pump (IL)이다. 매개변수는 `centrifugal_pump_curve`와 같다. 포트 순서 (A, B, R, C).
내부 미지수는 A에서 B로 흐르는 질량 유량 ṁ이고 식은 p_B − p_A = Δp(q, ω), q = ṁ/ρ(p_A)다.
축 토크 τ (`centrifugal_pump_pressure_torque`)는 R에서 C로 흐른다 (펌프가 축 일을 받는다). 방향이 음이면 ω와 τ의 부호를 함께 뒤집는다.
"""
struct CentrifugalPumpIL <: Component
    curve::CentrifugalPumpCurve
    fluid::IsothermalLiquidFluid
end

CentrifugalPumpIL(; keywords...) = CentrifugalPumpIL(centrifugal_pump_curve(; keywords...), DEFAULT_ISOTHERMAL_LIQUID)

function with_domain_parameters(component::CentrifugalPumpIL, port_parameters)
    return CentrifugalPumpIL(component.curve, port_parameters[1])
end

port_domains(::CentrifugalPumpIL) = (IsothermalLiquid, IsothermalLiquid, MechanicalRotational, MechanicalRotational)
component_internals(::CentrifugalPumpIL) = 1
is_linear(::CentrifugalPumpIL) = false

@inline function evaluate!(residual, jacobian, component::CentrifugalPumpIL, view, point, mode)
    curve = component.curve
    flow_column = view.internals[1]
    nodes = (port_node(view, 1), port_node(view, 2), port_node(view, 3), port_node(view, 4))
    columns = (nodes..., flow_column)
    pressure_a, pressure_b, speed_r, speed_c, mass_flow = seed_duals((across(point, view, 1), across(point, view, 2),
        across(point, view, 3), across(point, view, 4), point.z[flow_column]))
    inlet_density = liquid_density_dual(component.fluid, pressure_a)
    speed = curve.orientation_sign * (speed_r - speed_c)
    pressure_gain, torque = centrifugal_pump_pressure_torque(curve, mass_flow / inlet_density, speed, inlet_density)
    shaft_flow = curve.orientation_sign * torque
    # 포트 흐름: A에서 ṁ이 나가고 B로 들어간다. 축 토크는 R에서 C로 흐른다.
    flows = (mass_flow, -mass_flow, shaft_flow, -shaft_flow)
    for k in 1:4
        row = nodes[k]
        if row == 0
            continue
        end
        residual[row] += flows[k].value
        for n in 1:5
            add_jacobian!(jacobian, row, columns[n], flows[k].partials[n])
        end
    end
    equation = pressure_b - pressure_a - pressure_gain
    residual[flow_column] += equation.value
    for n in 1:5
        add_jacobian!(jacobian, flow_column, columns[n], equation.partials[n])
    end
    return nothing
end

"""
    CentrifugalPumpTL(; area_m2=0.01, keywords...)

Simscape Centrifugal Pump (TL)이다. 곡선 매개변수는 `centrifugal_pump_curve`와 같고, area_m2는 포트 A, B 면적 [m²]다.
포트 순서는 (A 질량, A 에너지, B 질량, B 에너지, R, C)다. 내부 미지수는 열액체 고정 용량 기계와 같다
(ṁ, Φ_A, Φ_B, u_I, T_cA, T_cB).
- 압력: p_B − p_A = Δp(q, ω, ρ_A), q = ṁ/ρ_A. ρ_A는 포트 A의 밀도다 (역류에서도, PC 확인).
- 에너지: Φ_A + Φ_B + (p_B − p_A) ṁ/ρ_A = 0 (축 일과 유체 일의 차이는 유체로 들어가지 않는다).
- 축 토크 τ는 R에서 C로 흐른다.
"""
struct CentrifugalPumpTL <: Component
    curve::CentrifugalPumpCurve
    area_m2::Float64
    fluid::ThermalLiquidFluid
end

function CentrifugalPumpTL(; area_m2=0.01, keywords...)
    area_m2 = positive_liquid_parameter(area_m2, :area_m2)
    return CentrifugalPumpTL(centrifugal_pump_curve(; keywords...), area_m2, DEFAULT_THERMAL_LIQUID)
end

function with_domain_parameters(component::CentrifugalPumpTL, port_parameters)
    return CentrifugalPumpTL(component.curve, component.area_m2, port_parameters[1])
end

port_domains(::CentrifugalPumpTL) = (TL_TWO_PORTS..., MechanicalRotational, MechanicalRotational)
port_node_suffixes(::CentrifugalPumpTL) = (TL_TWO_PORT_SUFFIXES..., "", "")
component_internals(::CentrifugalPumpTL) = 6
is_linear(::CentrifugalPumpTL) = false
initial_internals(component::CentrifugalPumpTL) = two_port_steady_start(component.fluid)

function limit_newton_step!(component::CentrifugalPumpTL, view, p, step)
    limit_two_port_steady_step!(step, component.fluid, view)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::CentrifugalPumpTL, view, point, mode)
    curve = component.curve
    fluid = component.fluid
    conductance = port_conductance(fluid, component.area_m2)
    evaluate_tl_fitting_ports!(residual, jacobian, fluid, conductance, conductance, view, point)

    pressure_a, pressure_b, mass_flow, temperature_a, speed_r, speed_c = seed_duals((across(point, view, 1),
        across(point, view, 3), internal(point, view, 1), internal(point, view, 5), across(point, view, 5),
        across(point, view, 6)))
    inlet_density = tl_valid_property_dual(tl_density, fluid, pressure_a, temperature_a)
    speed = curve.orientation_sign * (speed_r - speed_c)
    pressure_gain, torque = centrifugal_pump_pressure_torque(curve, mass_flow / inlet_density, speed, inlet_density)

    # 식 1: p_B − p_A − Δp = 0. 식 2: Φ_A + Φ_B + (p_B − p_A) ṁ/ρ_A = 0 (Φ 항은 `evaluate_tl_fitting_ports!`가 더했다).
    pressure_law = pressure_b - pressure_a - pressure_gain
    power = (pressure_b - pressure_a) * mass_flow / inlet_density
    columns = (port_node(view, 1), port_node(view, 3), view.internals[1], view.internals[5], port_node(view, 5),
        port_node(view, 6))
    stamp_dual_rows!(residual, jacobian, (view.internals[1], view.internals[2]), columns, (pressure_law, power))

    shaft_flow = curve.orientation_sign * torque
    for (port, flow) in ((5, shaft_flow), (6, -shaft_flow))
        row = port_node(view, port)
        if row == 0
            continue
        end
        stamp_dual_rows!(residual, jacobian, (row,), columns, (flow,))
    end
    return nothing
end
