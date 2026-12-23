# 작업 306a: Simscape Electrical 열 블록 (Thermal Resistor, Cauer Thermal Model, Foster Thermal Model, Heatsink).
# 식 출처: MathWorks 문서. 문서에 없는 부분의 가정은 docs/tasks/306a-coupled-inductors-thermal.md에 적었다.

"""
    EEThermalResistor(; resistance_K_W=1e-3)

Simscape Electrical Thermal Resistor다. 포트 (A, B), Q_AB = T_AB / R_th. Foundation `ThermalResistance`와 같은 식이라서
그 부품을 돌려준다.
"""
function EEThermalResistor(; resistance_K_W=1e-3)
    return ThermalResistance(; resistance_K_W=positive_electrical_parameter(resistance_K_W, :resistance_K_W))
end

# 열 모델 자료 (저항, 시간 상수)를 검사해 Float64 벡터로 돌려준다.
function ee_thermal_ladder_data(resistances_K_W, time_constants_s)
    if length(resistances_K_W) != length(time_constants_s) || isempty(resistances_K_W)
        throw(ArgumentError("resistances_K_W and time_constants_s need the same nonzero length"))
    end
    resistances = Float64[]
    capacities = Float64[]
    for k in eachindex(resistances_K_W)
        resistance = positive_electrical_parameter(resistances_K_W[k], :resistances_K_W)
        time_constant = positive_electrical_parameter(time_constants_s[k], :time_constants_s)
        push!(resistances, resistance)
        # 열용량 C = τ / R.
        push!(capacities, time_constant / resistance)
    end
    return resistances, capacities
end

"""
    CauerThermalModel

Simscape Cauer Thermal Model 합성 부품이다. 바깥 포트 (A, B). 원소 k (k = 1…n)는 마디 k의 열용량
C_k = τ_k/R_k (기준 0 K에 대한 열 질량)과 마디 k → k+1의 열저항 R_k다. 마디 1은 A, 마디 n+1은 B다:

    C_k dT_k/dt = Q_{k−1} − Q_k,   Q_k = (T_k − T_{k+1}) / R_k

하위 부품 이름은 "mass_k", "resistance_k", 안쪽 마디는 "node_k" (k = 2…n)다.
"""
struct CauerThermalModel <: CompositeComponent
    resistances_K_W::Vector{Float64}
    capacities_J_K::Vector{Float64}
    initial_temperatures_K::Vector{Float64}
end

"""
    CauerThermalModel(; resistances_K_W=1e-3 .* [2.6468, 3.8701, 1.2007, 0.8824],
                      time_constants_s=[0.0086, 0.054, 0.3624, 1.651], initial_temperatures_K=nothing)

열 질량 처음 온도의 기본값은 모두 298.15 K다 (가정). Foster 계수로 매개변수를 정하는 선택지는 없다.
"""
function CauerThermalModel(; resistances_K_W=1e-3 .* [2.6468, 3.8701, 1.2007, 0.8824],
                           time_constants_s=[0.0086, 0.054, 0.3624, 1.651], initial_temperatures_K=nothing)
    resistances, capacities = ee_thermal_ladder_data(resistances_K_W, time_constants_s)
    if initial_temperatures_K === nothing
        temperatures = fill(298.15, length(resistances))
    else
        if length(initial_temperatures_K) != length(resistances)
            throw(ArgumentError("initial_temperatures_K needs one value per element"))
        end
        temperatures = [positive_electrical_parameter(value, :initial_temperatures_K) for value in initial_temperatures_K]
    end
    return CauerThermalModel(resistances, capacities, temperatures)
end

composite_port_domains(::CauerThermalModel) = (Thermal, Thermal)

function composite_parts(composite::CauerThermalModel)
    parts = Tuple{String, Component, Tuple}[]
    element_count = length(composite.resistances_K_W)
    for k in 1:element_count
        # 원소 k의 왼쪽 마디 (1번은 포트 A)와 오른쪽 마디 (마지막은 포트 B).
        left_node = k == 1 ? 1 : "node_$k"
        right_node = k == element_count ? 2 : "node_$(k + 1)"
        mass = ThermalMass(; mass_kg=composite.capacities_J_K[k], specific_heat_J_kg_K=1,
            initial_temperature_K=composite.initial_temperatures_K[k])
        push!(parts, ("mass_$k", mass, (left_node,)))
        push!(parts, ("resistance_$k", ThermalResistance(; resistance_K_W=composite.resistances_K_W[k]),
            (left_node, right_node)))
    end
    return parts
end

"""
    FosterThermalModel(; resistances_K_W=[0.0016, 0.0043, 0.0013, 0.0014], time_constants_s=[0.0068, 0.064, 0.32, 2],
                       initial_temperature_differences_K=nothing, start_from_steady_state=false)

Simscape Foster Thermal Model이다. 포트 (A, B). 원소 k (R_k ∥ C_k, C_k = τ_k/R_k) n개를 직렬로 잇는다.
상태는 원소 온도차 ΔT_k, 내부 변수는 A에서 B로 흐르는 열유량 Q다:

    T_A − T_B = Σ ΔT_k,   C_k dΔT_k/dt = Q − ΔT_k / R_k

처음 온도차 기본값은 0이다. 정상 상태에서 시작 (Simscape 기본값 On)은 지원하지 않는다 (`true`면 오류).
"""
struct FosterThermalModel <: Component
    resistances_K_W::Vector{Float64}
    capacities_J_K::Vector{Float64}
    initial_differences_K::Vector{Float64}
end

function FosterThermalModel(; resistances_K_W=[0.0016, 0.0043, 0.0013, 0.0014],
                            time_constants_s=[0.0068, 0.064, 0.32, 2], initial_temperature_differences_K=nothing,
                            start_from_steady_state=false)
    if start_from_steady_state
        throw(ArgumentError("start_from_steady_state is not supported; give initial_temperature_differences_K"))
    end
    resistances, capacities = ee_thermal_ladder_data(resistances_K_W, time_constants_s)
    if initial_temperature_differences_K === nothing
        differences = zeros(length(resistances))
    else
        if length(initial_temperature_differences_K) != length(resistances)
            throw(ArgumentError("initial_temperature_differences_K needs one value per element"))
        end
        differences = [finite_electrical_parameter(value, :initial_temperature_differences_K)
            for value in initial_temperature_differences_K]
    end
    return FosterThermalModel(resistances, capacities, differences)
end

port_domains(::FosterThermalModel) = (Thermal, Thermal)
component_states(component::FosterThermalModel) = length(component.resistances_K_W)
component_internals(::FosterThermalModel) = 1
initial_states(component::FosterThermalModel) = copy(component.initial_differences_K)

@inline function evaluate!(residual, jacobian, component::FosterThermalModel, view, point, mode)
    heat_flow_W = internal(point, view, 1)
    add_flow!(residual, view, 1, heat_flow_W)
    add_flow!(residual, view, 2, -heat_flow_W)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, 1.0)
    # T_A − T_B − Σ ΔT_k = 0.
    total_difference_K = 0.0
    for k in eachindex(component.resistances_K_W)
        total_difference_K += state(point, view, k)
    end
    add_equation!(residual, view, 1, across_difference(point, view) - total_difference_K)
    stamp_across_difference!(jacobian, view, 1, 1, 2)
    return nothing
end

@inline function state_derivatives!(dx, component::FosterThermalModel, view, point, mode)
    heat_flow_W = internal(point, view, 1)
    for k in eachindex(component.resistances_K_W)
        difference_K = state(point, view, k)
        dx[view.states[k]] = (heat_flow_W - difference_K / component.resistances_K_W[k]) / component.capacities_J_K[k]
    end
    return nothing
end

# ---------------------------------------------------------------------------------------------------------------
# Heatsink

"""
    ee_table_value(points, values, x, extrapolation)

1차원 선형 보간 값과 기울기를 돌려준다. 점은 엄격히 증가해야 한다. 범위 밖은 `extrapolation`이 `:linear`이면
끝 구간 직선을 잇고, `:clamp`면 끝 값을 쓴다 (기울기 0).
"""
function ee_table_value(points, values, x, extrapolation)
    last_index = length(points)
    if x <= points[1] && extrapolation == :clamp
        return values[1], 0.0
    elseif x >= points[last_index] && extrapolation == :clamp
        return values[last_index], 0.0
    end
    # 구간 찾기: 범위 밖은 끝 구간을 쓴다.
    segment = 1
    while segment < last_index - 1 && x > points[segment + 1]
        segment += 1
    end
    slope = (values[segment + 1] - values[segment]) / (points[segment + 1] - points[segment])
    return values[segment] + slope * (x - points[segment]), slope
end

"""
    ee_table_value_2d(row_points, column_points, table, x, y)

2차원 표의 이중 선형 보간 값과 ∂/∂x를 돌려준다. x (행) 방향은 범위 밖을 끝 구간 직선으로 잇고,
y (열) 방향은 끝 값으로 자른다.
"""
function ee_table_value_2d(row_points, column_points, table, x, y)
    column_count = length(column_points)
    if y <= column_points[1]
        return ee_table_value(row_points, table[:, 1], x, :linear)
    elseif y >= column_points[column_count]
        return ee_table_value(row_points, table[:, column_count], x, :linear)
    end
    column = 1
    while column < column_count - 1 && y > column_points[column + 1]
        column += 1
    end
    weight = (y - column_points[column]) / (column_points[column + 1] - column_points[column])
    left_value, left_slope = ee_table_value(row_points, table[:, column], x, :linear)
    right_value, right_slope = ee_table_value(row_points, table[:, column + 1], x, :linear)
    return (1 - weight) * left_value + weight * right_value, (1 - weight) * left_slope + weight * right_slope
end

# 행렬 또는 행 벡터의 벡터 (케이스 파일 TOML 배열)를 Float64 행렬로 바꾼다.
function ee_table_matrix(table)
    if table isa AbstractMatrix
        return Float64.(table)
    end
    return permutedims(reduce(hcat, [Float64.(row) for row in table]))
end

function ee_increasing_points(points, name)
    values = [finite_electrical_parameter(point, name) for point in points]
    if length(values) < 2
        throw(ArgumentError("$name needs at least two points"))
    end
    for k in 2:length(values)
        if values[k] <= values[k - 1]
            throw(ArgumentError("$name must be strictly increasing"))
        end
    end
    return values
end

"""
    Heatsink(; parameterization=:rectangular_fins, convection=:natural, fin_height_m=38.1e-3,
             fin_thickness_m=6.5e-4, fin_depth_m=139.7e-3, fin_gap_m=9.4e-3, fin_count=11,
             fin_conductivity_W_m_K=237, temperature_rises_K=[10, 30, 50, 70, 90], flow_speeds_m_s=[0, 1, 2, 3],
             heat_dissipated_W=[6.1, 23.6, 44.5, 67.5, 92.3], heat_dissipated_forced_W=…,
             heat_transfer_coefficients_W_m2_K=[5.4, 7.02, 7.98, 8.68, 9.26], heat_transfer_coefficients_forced_W_m2_K=…,
             efficiency_coefficients_W_m2_K=[5, 10, 15, 20, 25, 30],
             fin_efficiencies_percent=[96.97, 94.16, 91.53, 89.08, 86.78, 84.62], total_area_m2=0.1171,
             kinematic_viscosity_m2_s=1.51e-5, thermal_diffusivity_m2_s=2.07e-5, fluid_conductivity_W_m_K=25e-3,
             expansion_coefficient_1_K=3.3e-3, mass_kg=0.35, specific_heat_J_kg_K=437, initial_temperature_K=298.15,
             split_resistance=true)

Simscape Heatsink다. 포트 (A 주변, C 케이스), `convection=:forced`면 입력 v [m/s]가 있다. 방열판 온도는 C 마디 온도이고
상태다: m c dT_C/dt = Q_C − Q_diss, Q_diss는 A로 나간다. ΔT = T_C − T_A일 때

    Q_diss = h(v, ΔT) A_total Eff(h)/100 ΔT                     (:rectangular_fins, :tabulated)
    Q_diss = sign(ΔT) Q_TLU(|ΔT|[, |v|])                          (:datasheet)

`:rectangular_fins`: h = h_natural(ΔT) (+ h_forced(v)),
h_natural = (k_f/H)(0.825 + 0.387 Ra^{1/6}/(1 + (0.492/Pr)^{9/16})^{8/27})², Ra = gβ/(να) H³ |ΔT|,
h_forced = (k_f/b)((Re Pr/2)^{−3} + (0.664 √Re Pr^{0.33} √(1 + 3.65/√Re))^{−3})^{−0.33}, Re = b²|v|/(ν d),
Pr = ν/α, A_total = (2H(d + t) + d t) N, Eff = 100 tanh(mH)/(mH), m = √(2h/(k t)).
`:tabulated`: h = h_TLU(|ΔT|[, |v|]), Eff = eff_TLU(h), A_total는 매개변수다.
표 보간 (가정): Q_TLU는 (0, 0) 점을 앞에 더하고 ΔT 방향 범위 밖은 직선 연장, h_TLU와 eff_TLU는 끝 값으로 자르고,
v 방향은 끝 값으로 자른다.

`split_resistance=true` (기본, Simscape, docs/problems/173 19번)면 열저항 1/G를 둘로 나눈다. 상태는 질량 온도 T_m이고
G = Q_diss(ΔT_m)/ΔT_m (ΔT_m = T_m − T_A, ΔT_m → 0이면 dQ_diss/dΔT)다. 0.1 %는 C와 질량 사이 (Q_C = G (T_C − T_m)/0.001),
99.9 %는 질량과 공기 사이 (A로 Q_diss/0.999)다: m c dT_m/dt = Q_C − Q_diss/0.999. C 마디 온도는 대수 미지수다.
`false`면 예전 식이다 (질량이 C에 바로 붙는다).
"""
struct Heatsink <: Component
    parameterization::Symbol
    forced::Bool
    natural_scale_W_m2_K::Float64
    natural_coefficient::Float64
    forced_scale_W_m2_K::Float64
    reynolds_scale_s_m::Float64
    prandtl::Float64
    fin_height_m::Float64
    fin_parameter_m_K_W::Float64
    total_area_m2::Float64
    temperature_rises_K::Vector{Float64}
    flow_speeds_m_s::Vector{Float64}
    heat_table_W::Matrix{Float64}
    coefficient_table_W_m2_K::Matrix{Float64}
    efficiency_coefficients_W_m2_K::Vector{Float64}
    fin_efficiencies_percent::Vector{Float64}
    heat_capacity_J_K::Float64
    initial_temperature_K::Float64
    split_resistance::Bool
end

const EE_HEATSINK_FORCED_HEAT_W = [6.1 18.8 22.8 25.7; 23.6 61.1 73 81.5; 44.5 106.4 125.9 140.1;
    67.5 153.5 180.7 200.3; 92.3 202.1 236.9 262]
const EE_HEATSINK_FORCED_COEFFICIENTS = [5.4 17.86 22.17 25.41; 7.02 19.49 23.8 27.03; 7.97 20.44 24.75 27.99;
    8.68 21.15 25.46 28.69; 9.26 21.73 26.04 29.27]
const EE_GRAVITY_M_S2 = 9.81

function Heatsink(; parameterization=:rectangular_fins, convection=:natural, fin_height_m=38.1e-3,
                  fin_thickness_m=6.5e-4, fin_depth_m=139.7e-3, fin_gap_m=9.4e-3, fin_count=11,
                  fin_conductivity_W_m_K=237, temperature_rises_K=[10, 30, 50, 70, 90], flow_speeds_m_s=[0, 1, 2, 3],
                  heat_dissipated_W=[6.1, 23.6, 44.5, 67.5, 92.3], heat_dissipated_forced_W=EE_HEATSINK_FORCED_HEAT_W,
                  heat_transfer_coefficients_W_m2_K=[5.4, 7.02, 7.98, 8.68, 9.26],
                  heat_transfer_coefficients_forced_W_m2_K=EE_HEATSINK_FORCED_COEFFICIENTS,
                  efficiency_coefficients_W_m2_K=[5, 10, 15, 20, 25, 30],
                  fin_efficiencies_percent=[96.97, 94.16, 91.53, 89.08, 86.78, 84.62], total_area_m2=0.1171,
                  kinematic_viscosity_m2_s=1.51e-5, thermal_diffusivity_m2_s=2.07e-5, fluid_conductivity_W_m_K=25e-3,
                  expansion_coefficient_1_K=3.3e-3, mass_kg=0.35, specific_heat_J_kg_K=437, initial_temperature_K=298.15,
                  split_resistance=true)
    if parameterization ∉ (:rectangular_fins, :datasheet, :tabulated)
        throw(ArgumentError("parameterization must be :rectangular_fins, :datasheet or :tabulated"))
    end
    if convection ∉ (:natural, :forced)
        throw(ArgumentError("convection must be :natural or :forced"))
    end
    forced = convection == :forced
    height_m = positive_electrical_parameter(fin_height_m, :fin_height_m)
    thickness_m = positive_electrical_parameter(fin_thickness_m, :fin_thickness_m)
    depth_m = positive_electrical_parameter(fin_depth_m, :fin_depth_m)
    gap_m = positive_electrical_parameter(fin_gap_m, :fin_gap_m)
    count = positive_electrical_parameter(fin_count, :fin_count)
    viscosity = positive_electrical_parameter(kinematic_viscosity_m2_s, :kinematic_viscosity_m2_s)
    diffusivity = positive_electrical_parameter(thermal_diffusivity_m2_s, :thermal_diffusivity_m2_s)
    fluid_conductivity = positive_electrical_parameter(fluid_conductivity_W_m_K, :fluid_conductivity_W_m_K)
    expansion = positive_electrical_parameter(expansion_coefficient_1_K, :expansion_coefficient_1_K)
    prandtl = viscosity / diffusivity
    # h_natural = (k_f/H)(0.825 + c Ra'^{1/6} |ΔT|^{1/6})², Ra' = gβH³/(να).
    rayleigh_scale = EE_GRAVITY_M_S2 * expansion / (viscosity * diffusivity) * height_m^3
    natural_coefficient = 0.387 * rayleigh_scale^(1 / 6) / (1 + (0.492 / prandtl)^(9 / 16))^(8 / 27)
    fin_area_m2 = (2 * height_m * (depth_m + thickness_m) + depth_m * thickness_m) * count
    # m² = 2h/(k t)이므로 fin_parameter = 2/(k t).
    fin_parameter = 2 / (positive_electrical_parameter(fin_conductivity_W_m_K, :fin_conductivity_W_m_K) * thickness_m)
    rises = ee_increasing_points(temperature_rises_K, :temperature_rises_K)
    speeds = ee_increasing_points(flow_speeds_m_s, :flow_speeds_m_s)
    if parameterization == :datasheet
        # (0, 0) 점을 앞에 더한다 (가정).
        rises = vcat(0.0, rises)
        if forced
            heat_table = vcat(zeros(1, length(speeds)), ee_table_matrix(heat_dissipated_forced_W))
        else
            heat_table = reshape(vcat(0.0, Float64.(heat_dissipated_W)), :, 1)
        end
        if size(heat_table, 1) != length(rises)
            throw(ArgumentError("heat dissipation table rows must match temperature_rises_K"))
        end
    else
        heat_table = zeros(0, 0)
    end
    if parameterization == :tabulated
        if forced
            coefficient_table = ee_table_matrix(heat_transfer_coefficients_forced_W_m2_K)
        else
            coefficient_table = reshape(Float64.(heat_transfer_coefficients_W_m2_K), :, 1)
        end
        if size(coefficient_table, 1) != length(rises)
            throw(ArgumentError("heat transfer coefficient table rows must match temperature_rises_K"))
        end
        area_m2 = positive_electrical_parameter(total_area_m2, :total_area_m2)
    else
        coefficient_table = zeros(0, 0)
        area_m2 = fin_area_m2
    end
    if forced && parameterization != :rectangular_fins
        table = parameterization == :datasheet ? heat_table : coefficient_table
        if size(table, 2) != length(speeds)
            throw(ArgumentError("forced convection table columns must match flow_speeds_m_s"))
        end
    end
    efficiency_points = ee_increasing_points(efficiency_coefficients_W_m2_K, :efficiency_coefficients_W_m2_K)
    efficiencies = [finite_electrical_parameter(value, :fin_efficiencies_percent) for value in fin_efficiencies_percent]
    if length(efficiencies) != length(efficiency_points)
        throw(ArgumentError("fin_efficiencies_percent must match efficiency_coefficients_W_m2_K"))
    end
    capacity = positive_electrical_parameter(mass_kg, :mass_kg) *
        positive_electrical_parameter(specific_heat_J_kg_K, :specific_heat_J_kg_K)
    return Heatsink(parameterization, forced, fluid_conductivity / height_m, natural_coefficient,
        fluid_conductivity / gap_m, gap_m^2 / (viscosity * depth_m), prandtl, height_m, fin_parameter, area_m2, rises,
        speeds, heat_table, coefficient_table, efficiency_points, efficiencies, capacity,
        positive_electrical_parameter(initial_temperature_K, :initial_temperature_K), Bool(split_resistance))
end

port_domains(::Heatsink) = (Thermal, Thermal)
component_inputs(component::Heatsink) = component.forced ? 1 : 0
component_states(::Heatsink) = 1
component_internals(component::Heatsink) = component.split_resistance ? 0 : 1
initial_states(component::Heatsink) = [component.initial_temperature_K]
is_linear(::Heatsink) = false

heatsink_speed_m_s(component::Heatsink, view, point) = component.forced ? abs(input(point, view, 1)) : 0.0

# 강제 대류 계수 h_forced(v) (v ≥ 0). v = 0이면 0이다.
function heatsink_forced_coefficient(component::Heatsink, speed_m_s)
    if speed_m_s == 0
        return 0.0
    end
    reynolds = component.reynolds_scale_s_m * speed_m_s
    prandtl = component.prandtl
    developing = (reynolds * prandtl / 2)^(-3)
    developed = (0.664 * sqrt(reynolds) * prandtl^0.33 * sqrt(1 + 3.65 / sqrt(reynolds)))^(-3)
    return component.forced_scale_W_m2_K * (developing + developed)^(-0.33)
end

# 핀 효율 E = tanh(x)/x (x = mH)와 E + h dE/dh = E + (x/2) dE/dx.
function heatsink_fin_efficiency(component::Heatsink, coefficient_W_m2_K)
    x = component.fin_height_m * sqrt(component.fin_parameter_m_K_W * coefficient_W_m2_K)
    efficiency = tanh(x) / x
    efficiency_slope = (x * sech(x)^2 - tanh(x)) / x^2
    return efficiency, efficiency + x / 2 * efficiency_slope
end

"""
    heatsink_heat_flow_W(component, rise_K, speed_m_s)

ΔT = T_C − T_A [K]와 유속 |v| [m/s]에서 방열 Q_diss [W]와 ∂Q_diss/∂ΔT를 돌려준다 (식은 `Heatsink` 설명).
"""
function heatsink_heat_flow_W(component::Heatsink, rise_K, speed_m_s)
    magnitude_K = abs(rise_K)
    direction = rise_K < 0 ? -1.0 : 1.0
    if component.parameterization == :datasheet
        if component.forced
            heat_W, slope = ee_table_value_2d(component.temperature_rises_K, component.flow_speeds_m_s,
                component.heat_table_W, magnitude_K, speed_m_s)
        else
            heat_W, slope = ee_table_value(component.temperature_rises_K, component.heat_table_W[:, 1], magnitude_K,
                :linear)
        end
        return direction * heat_W, slope
    end
    if component.parameterization == :tabulated
        # h_TLU(|ΔT|[, v])는 끝 값으로 자른다. 열 방향 (v)도 자른다.
        rises = component.temperature_rises_K
        if component.forced
            coefficient, coefficient_slope = ee_table_value_2d(rises, component.flow_speeds_m_s,
                component.coefficient_table_W_m2_K, clamp(magnitude_K, rises[1], rises[end]), speed_m_s)
            if magnitude_K <= rises[1] || magnitude_K >= rises[end]
                coefficient_slope = 0.0
            end
        else
            coefficient, coefficient_slope = ee_table_value(rises, component.coefficient_table_W_m2_K[:, 1],
                magnitude_K, :clamp)
        end
        efficiency_percent, efficiency_slope = ee_table_value(component.efficiency_coefficients_W_m2_K,
            component.fin_efficiencies_percent, coefficient, :clamp)
        area = component.total_area_m2
        heat_W = coefficient * area * efficiency_percent / 100 * rise_K
        # ∂Q/∂ΔT = A/100 [h Eff + ΔT (Eff + h dEff/dh) dh/dΔT], ΔT dh/dΔT = |ΔT| dh/d|ΔT|.
        slope = area / 100 * (coefficient * efficiency_percent +
            magnitude_K * (efficiency_percent + coefficient * efficiency_slope) * coefficient_slope)
        return heat_W, slope
    end
    # 사각 핀: h = (k_f/H)(0.825 + c s^{1/6})² (+ h_forced), s = |ΔT|.
    root = magnitude_K^(1 / 6)
    bracket = 0.825 + component.natural_coefficient * root
    coefficient = component.natural_scale_W_m2_K * bracket^2
    if component.forced
        coefficient += heatsink_forced_coefficient(component, speed_m_s)
    end
    # ΔT dh/dΔT = (k_f/H) 2 (0.825 + c s^{1/6}) c s^{1/6} / 6 (ΔT = 0에서도 유한하다).
    rise_times_slope = component.natural_scale_W_m2_K * 2 * bracket * component.natural_coefficient * root / 6
    efficiency, efficiency_factor = heatsink_fin_efficiency(component, coefficient)
    area = component.total_area_m2
    heat_W = coefficient * area * efficiency * rise_K
    slope = area * (coefficient * efficiency + efficiency_factor * rise_times_slope)
    return heat_W, slope
end

# 0.1 % 저항 쪽 컨덕턴스 G/0.001과 질량–공기 방열 Q_diss, ∂Q_diss/∂ΔT_m.
@inline function heatsink_split_flows(component::Heatsink, view, point)
    rise_K = state(point, view, 1) - across(point, view, 1)
    heat_W, slope = heatsink_heat_flow_W(component, rise_K, heatsink_speed_m_s(component, view, point))
    conductance_W_K = abs(rise_K) > 1e-12 ? heat_W / rise_K : slope
    return conductance_W_K / 0.001, heat_W, slope
end

@inline function evaluate!(residual, jacobian, component::Heatsink, view, point, mode)
    if component.split_resistance
        case_conductance, heat_W, slope = heatsink_split_flows(component, view, point)
        # C로 들어가는 흐름량 Q_C = G_C (T_C − T_m), A로 Q_diss/0.999가 나간다.
        add_flow!(residual, view, 2, case_conductance * (across(point, view, 2) - state(point, view, 1)))
        add_jacobian!(jacobian, port_node(view, 2), port_node(view, 2), case_conductance)
        add_flow!(residual, view, 1, -heat_W / 0.999)
        add_jacobian!(jacobian, port_node(view, 1), port_node(view, 1), slope / 0.999)
        return nothing
    end
    # C 마디 온도를 상태 T에 묶는다 (내부 1 = C로 들어가는 열유량).
    ee_stamp_thermal_body!(residual, jacobian, view, point, 2, 1)
    rise_K = state(point, view, 1) - across(point, view, 1)
    heat_W, slope = heatsink_heat_flow_W(component, rise_K, heatsink_speed_m_s(component, view, point))
    # A로 Q_diss가 나간다: A 포트로 들어가는 흐름량은 −Q_diss, ∂/∂T_A = +∂Q/∂ΔT.
    add_flow!(residual, view, 1, -heat_W)
    add_jacobian!(jacobian, port_node(view, 1), port_node(view, 1), slope)
    return nothing
end

@inline function state_derivatives!(dx, component::Heatsink, view, point, mode)
    if component.split_resistance
        case_conductance, heat_W, _ = heatsink_split_flows(component, view, point)
        case_W = case_conductance * (across(point, view, 2) - state(point, view, 1))
        dx[view.states[1]] = (case_W - heat_W / 0.999) / component.heat_capacity_J_K
        return nothing
    end
    rise_K = state(point, view, 1) - across(point, view, 1)
    heat_W, _ = heatsink_heat_flow_W(component, rise_K, heatsink_speed_m_s(component, view, point))
    dx[view.states[1]] = (internal(point, view, 1) - heat_W) / component.heat_capacity_J_K
    return nothing
end
