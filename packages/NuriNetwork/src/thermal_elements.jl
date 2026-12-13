# 열의 저장, 전달, 차단 방정식을 조립한다.

function finite_thermal_parameter(value, name)
    parameter = Float64(value)
    if !isfinite(parameter)
        throw(ArgumentError("$name must be finite"))
    end
    return parameter
end

function positive_thermal_parameter(value, name)
    parameter = finite_thermal_parameter(value, name)
    if parameter <= 0
        throw(ArgumentError("$name must be positive"))
    end
    return parameter
end

"""
    ThermalMass(; mass_kg=1, specific_heat_J_kg_K=447, initial_temperature_K=300)

포트 M의 온도 T [K]를 상태로 저장한다. 질량 m [kg], 비열 c [J/(kg·K)],
유입 열유량 q [W]에 대해 m c dT/dt = q다.
"""
struct ThermalMass <: Component
    capacity_J_K::Float64
    initial_temperature_K::Float64

    function ThermalMass(; mass_kg=1, specific_heat_J_kg_K=447, initial_temperature_K=300)
        mass_kg = positive_thermal_parameter(mass_kg, :mass_kg)
        specific_heat_J_kg_K = positive_thermal_parameter(specific_heat_J_kg_K, :specific_heat_J_kg_K)
        initial_temperature_K = positive_thermal_parameter(initial_temperature_K, :initial_temperature_K)
        return new(mass_kg * specific_heat_J_kg_K, initial_temperature_K)
    end
end

port_domains(::ThermalMass) = (Thermal,)
component_states(::ThermalMass) = 1
component_internals(::ThermalMass) = 1
momentum_states(::ThermalMass) = (1,)
initial_states(component::ThermalMass) = [component.initial_temperature_K]

@inline function evaluate!(residual, jacobian, ::ThermalMass, view, point, mode)
    return evaluate_across_store!(residual, jacobian, view, point, 0.0)
end

@inline function state_derivatives!(dx, component::ThermalMass, view, point, mode)
    heat_flow_W = internal(point, view, 1)
    dx[view.states[1]] = heat_flow_W / component.capacity_J_K
    return nothing
end

"""
    ThermalResistance(; resistance_K_W=1)

A에서 B로 흐르는 열유량 Q [W]에 대해 T_A − T_B = R Q다.
열저항 R [K/W]이 0이면 온도를 같게 두고 Q를 구한다. R이 Inf이면 Q = 0이다.
"""
struct ThermalResistance <: Component
    resistance_K_W::Float64

    function ThermalResistance(; resistance_K_W=1)
        resistance_K_W = Float64(resistance_K_W)
        if isnan(resistance_K_W) || resistance_K_W < 0
            throw(ArgumentError("resistance_K_W must be nonnegative"))
        end
        return new(resistance_K_W)
    end
end

port_domains(::ThermalResistance) = (Thermal, Thermal)
component_internals(component::ThermalResistance) = Int(iszero(component.resistance_K_W))

@inline function evaluate!(residual, jacobian, component::ThermalResistance, view, point, mode)
    resistance_K_W = component.resistance_K_W
    if iszero(resistance_K_W)
        return evaluate_across_source!(residual, jacobian, view, point, 0.0)
    elseif isinf(resistance_K_W)
        return nothing
    end
    return evaluate_dissipator!(residual, jacobian, view, point, inv(resistance_K_W))
end

function thermal_table_values(values, name)
    if !isa(values, AbstractVector) || !all(value -> value isa Real && !isa(value, Bool), values)
        throw(ArgumentError("$name must be a numeric vector"))
    end
    return Float64[positive_thermal_parameter(value, name) for value in values]
end

"""
    ConductiveHeatTransfer(; conductivity_type=:constant, geometry=:planar, area_m2=1e-4,
        thickness_m=0.1, inner_diameter_m=0.05, outer_diameter_m=0.1, length_m=1,
        conductivity_W_m_K=401, minimum_conductivity_W_m_K=10,
        table_temperatures_K=[200, 273, 400, 600, 800, 1000, 1200],
        table_conductivities_W_m_K=[413, 401, 392, 383, 371, 357, 342])

열유량 Q = L_c k_eff (T_A − T_B) [W]를 A에서 B로 전달한다. L_c [m]는 평판에서
면적 [m²] / 두께 [m], 원통에서 2π L / ln(d_out/d_in)이다. 길이와 지름은 [m]다.
열전도율 k_eff [W/(m·K)]는 `:constant`에서 k, `:variable`에서 max(u, k_min)이다.
`:tabulated`에서는 T_avg = f (T_A − T_B) + T_B [K]의 표를 선형 보간하고
표 밖에서는 가까운 끝값을 쓴다. f는 평판에서 0.5, 원통에서 d_out/(d_out − d_in) − 1/ln(d_out/d_in)이다.
"""
struct ConductiveHeatTransfer <: Component
    conductivity_type::Symbol
    geometry_factor_m::Float64
    average_factor::Float64
    conductivity_W_m_K::Float64
    minimum_conductivity_W_m_K::Float64
    table_temperatures_K::Vector{Float64}
    table_conductivities_W_m_K::Vector{Float64}

    function ConductiveHeatTransfer(; conductivity_type=:constant, geometry=:planar, area_m2=1e-4,
            thickness_m=0.1, inner_diameter_m=0.05, outer_diameter_m=0.1, length_m=1,
            conductivity_W_m_K=401, minimum_conductivity_W_m_K=10,
            table_temperatures_K=[200, 273, 400, 600, 800, 1000, 1200],
            table_conductivities_W_m_K=[413, 401, 392, 383, 371, 357, 342])
        if conductivity_type ∉ (:constant, :variable, :tabulated)
            throw(ArgumentError("conductivity_type must be constant, variable, or tabulated"))
        end
        if geometry ∉ (:planar, :cylindrical)
            throw(ArgumentError("geometry must be planar or cylindrical"))
        end
        area_m2 = positive_thermal_parameter(area_m2, :area_m2)
        thickness_m = positive_thermal_parameter(thickness_m, :thickness_m)
        inner_diameter_m = positive_thermal_parameter(inner_diameter_m, :inner_diameter_m)
        outer_diameter_m = positive_thermal_parameter(outer_diameter_m, :outer_diameter_m)
        if outer_diameter_m <= inner_diameter_m
            throw(ArgumentError("outer_diameter_m must be greater than inner_diameter_m"))
        end
        length_m = positive_thermal_parameter(length_m, :length_m)
        conductivity_W_m_K = positive_thermal_parameter(conductivity_W_m_K, :conductivity_W_m_K)
        minimum_conductivity_W_m_K = positive_thermal_parameter(minimum_conductivity_W_m_K,
            :minimum_conductivity_W_m_K)
        table_temperatures_K = thermal_table_values(table_temperatures_K, :table_temperatures_K)
        table_conductivities_W_m_K = thermal_table_values(table_conductivities_W_m_K, :table_conductivities_W_m_K)
        if length(table_temperatures_K) < 2 || length(table_temperatures_K) != length(table_conductivities_W_m_K)
            throw(ArgumentError("thermal conductivity tables must have the same length of at least two"))
        end
        for i in 2:length(table_temperatures_K)
            if table_temperatures_K[i] <= table_temperatures_K[i - 1]
                throw(ArgumentError("table_temperatures_K must be strictly increasing"))
            end
        end

        if geometry === :planar
            geometry_factor_m = area_m2 / thickness_m
            average_factor = 0.5
        else
            log_diameter_ratio = log(outer_diameter_m / inner_diameter_m)
            geometry_factor_m = 2π * length_m / log_diameter_ratio
            average_factor = outer_diameter_m / (outer_diameter_m - inner_diameter_m) - inv(log_diameter_ratio)
        end
        return new(conductivity_type, geometry_factor_m, average_factor, conductivity_W_m_K,
            minimum_conductivity_W_m_K, table_temperatures_K, table_conductivities_W_m_K)
    end
end

port_domains(::ConductiveHeatTransfer) = (Thermal, Thermal)
component_inputs(component::ConductiveHeatTransfer) = Int(component.conductivity_type === :variable)
is_linear(component::ConductiveHeatTransfer) = component.conductivity_type === :constant

@inline function tabulated_conductivity(component::ConductiveHeatTransfer, temperature_K)
    temperatures_K = component.table_temperatures_K
    conductivities_W_m_K = component.table_conductivities_W_m_K
    if temperature_K <= first(temperatures_K)
        return first(conductivities_W_m_K), 0.0
    elseif temperature_K >= last(temperatures_K)
        return last(conductivities_W_m_K), 0.0
    end
    i = searchsortedlast(temperatures_K, temperature_K)
    slope_W_m_K2 = (conductivities_W_m_K[i + 1] - conductivities_W_m_K[i]) /
        (temperatures_K[i + 1] - temperatures_K[i])
    conductivity_W_m_K = conductivities_W_m_K[i] + slope_W_m_K2 * (temperature_K - temperatures_K[i])
    return conductivity_W_m_K, slope_W_m_K2
end

# 두 절점의 열 보존식에 Q와 −Q의 온도 편미분을 더한다.
@inline function stamp_thermal_flow!(jacobian, view, derivative_a_W_K, derivative_b_W_K)
    node_a = port_node(view, 1)
    node_b = port_node(view, 2)
    add_jacobian!(jacobian, node_a, node_a, derivative_a_W_K)
    add_jacobian!(jacobian, node_a, node_b, derivative_b_W_K)
    add_jacobian!(jacobian, node_b, node_a, -derivative_a_W_K)
    add_jacobian!(jacobian, node_b, node_b, -derivative_b_W_K)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::ConductiveHeatTransfer, view, point, mode)
    if component.conductivity_type === :tabulated
        temperature_b_K = across(point, view, 2)
        difference_K = across(point, view, 1) - temperature_b_K
        average_K = component.average_factor * difference_K + temperature_b_K
        conductivity_W_m_K, slope_W_m_K2 = tabulated_conductivity(component, average_K)
        heat_flow_W = component.geometry_factor_m * conductivity_W_m_K * difference_K
        evaluate_through_source!(residual, view, heat_flow_W)

        # k의 평균 온도 의존성을 연쇄 법칙으로 반영한다.
        derivative_a_W_K = component.geometry_factor_m *
            (conductivity_W_m_K + difference_K * slope_W_m_K2 * component.average_factor)
        derivative_b_W_K = component.geometry_factor_m *
            (-conductivity_W_m_K + difference_K * slope_W_m_K2 * (1 - component.average_factor))
        return stamp_thermal_flow!(jacobian, view, derivative_a_W_K, derivative_b_W_K)
    end

    conductivity_W_m_K = component.conductivity_W_m_K
    if component.conductivity_type === :variable
        conductivity_W_m_K = max(input(point, view, 1), component.minimum_conductivity_W_m_K)
    end
    conductance_W_K = component.geometry_factor_m * conductivity_W_m_K
    return evaluate_dissipator!(residual, jacobian, view, point, conductance_W_K)
end

"""
    ConvectiveHeatTransfer(; coefficient_type=:constant, area_m2=1e-4,
        coefficient_W_m2_K=20, minimum_coefficient_W_m2_K=1e-3)

열유량 Q = A h_eff (T_A − T_B) [W]를 A에서 B로 전달한다. 면적 A의 단위는 [m²]다.
대류 계수 h_eff [W/(m²·K)]는 `:constant`에서 h, `:variable`에서 max(u, h_min)이다.
"""
struct ConvectiveHeatTransfer <: Component
    coefficient_type::Symbol
    area_m2::Float64
    coefficient_W_m2_K::Float64
    minimum_coefficient_W_m2_K::Float64

    function ConvectiveHeatTransfer(; coefficient_type=:constant, area_m2=1e-4,
            coefficient_W_m2_K=20, minimum_coefficient_W_m2_K=1e-3)
        if coefficient_type ∉ (:constant, :variable)
            throw(ArgumentError("coefficient_type must be constant or variable"))
        end
        area_m2 = positive_thermal_parameter(area_m2, :area_m2)
        coefficient_W_m2_K = positive_thermal_parameter(coefficient_W_m2_K, :coefficient_W_m2_K)
        minimum_coefficient_W_m2_K = positive_thermal_parameter(minimum_coefficient_W_m2_K,
            :minimum_coefficient_W_m2_K)
        return new(coefficient_type, area_m2, coefficient_W_m2_K, minimum_coefficient_W_m2_K)
    end
end

port_domains(::ConvectiveHeatTransfer) = (Thermal, Thermal)
component_inputs(component::ConvectiveHeatTransfer) = Int(component.coefficient_type === :variable)
is_linear(component::ConvectiveHeatTransfer) = component.coefficient_type === :constant

@inline function evaluate!(residual, jacobian, component::ConvectiveHeatTransfer, view, point, mode)
    coefficient_W_m2_K = component.coefficient_W_m2_K
    if component.coefficient_type === :variable
        coefficient_W_m2_K = max(input(point, view, 1), component.minimum_coefficient_W_m2_K)
    end
    conductance_W_K = component.area_m2 * coefficient_W_m2_K
    return evaluate_dissipator!(residual, jacobian, view, point, conductance_W_K)
end

"""
    RadiativeHeatTransfer(; area_m2=1e-4, coefficient_W_m2_K4=4e-8)

면적 A [m²], 복사 계수 c [W/(m²·K⁴)]로 A에서 B로 흐르는 열유량
Q = A c (T_A² + T_B²) |T_A + T_B| (T_A − T_B) [W]를 구한다.
"""
struct RadiativeHeatTransfer <: Component
    area_coefficient_W_K4::Float64

    function RadiativeHeatTransfer(; area_m2=1e-4, coefficient_W_m2_K4=4e-8)
        area_m2 = positive_thermal_parameter(area_m2, :area_m2)
        coefficient_W_m2_K4 = positive_thermal_parameter(coefficient_W_m2_K4, :coefficient_W_m2_K4)
        return new(area_m2 * coefficient_W_m2_K4)
    end
end

port_domains(::RadiativeHeatTransfer) = (Thermal, Thermal)
is_linear(::RadiativeHeatTransfer) = false

@inline function evaluate!(residual, jacobian, component::RadiativeHeatTransfer, view, point, mode)
    temperature_a_K = across(point, view, 1)
    temperature_b_K = across(point, view, 2)
    sum_K = temperature_a_K + temperature_b_K
    difference_K = temperature_a_K - temperature_b_K
    square_sum_K2 = temperature_a_K^2 + temperature_b_K^2
    heat_flow_W = component.area_coefficient_W_K4 * square_sum_K2 * abs(sum_K) * difference_K
    evaluate_through_source!(residual, view, heat_flow_W)

    # 제곱합, 절댓값, 온도차를 각각 미분한다.
    derivative_a_W_K = component.area_coefficient_W_K4 *
        (2 * temperature_a_K * abs(sum_K) * difference_K +
         square_sum_K2 * sign(sum_K) * difference_K + square_sum_K2 * abs(sum_K))
    derivative_b_W_K = component.area_coefficient_W_K4 *
        (2 * temperature_b_K * abs(sum_K) * difference_K +
         square_sum_K2 * sign(sum_K) * difference_K - square_sum_K2 * abs(sum_K))
    return stamp_thermal_flow!(jacobian, view, derivative_a_W_K, derivative_b_W_K)
end

"""
    VariableThermalResistance(; minimum_resistance_K_W=0)

입력 u와 최소 열저항 R_min [K/W]에 대해 T_A − T_B = max(u, R_min) Q다.
열저항이 0일 때도 A에서 B로 흐르는 열유량 Q [W]를 내부 미지수로 구한다.
"""
struct VariableThermalResistance <: Component
    minimum_resistance_K_W::Float64

    function VariableThermalResistance(; minimum_resistance_K_W=0)
        minimum_resistance_K_W = finite_thermal_parameter(minimum_resistance_K_W, :minimum_resistance_K_W)
        if minimum_resistance_K_W < 0
            throw(ArgumentError("minimum_resistance_K_W must be nonnegative"))
        end
        return new(minimum_resistance_K_W)
    end
end

port_domains(::VariableThermalResistance) = (Thermal, Thermal)
component_internals(::VariableThermalResistance) = 1
component_inputs(::VariableThermalResistance) = 1
is_linear(::VariableThermalResistance) = false

@inline function evaluate!(residual, jacobian, component::VariableThermalResistance, view, point, mode)
    resistance_K_W = max(input(point, view, 1), component.minimum_resistance_K_W)
    heat_flow_W = internal(point, view, 1)
    evaluate_through_source!(residual, view, heat_flow_W)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, 1.0)

    add_equation!(residual, view, 1, across_difference(point, view) - resistance_K_W * heat_flow_W)
    stamp_across_difference!(jacobian, view, 1, 1, 2)
    add_jacobian!(jacobian, view.internals[1], view.internals[1], -resistance_K_W)
    return nothing
end

"""
    PerfectInsulator()

포트 A의 열유량 q = 0 [W]인 완전 단열이다.
"""
struct PerfectInsulator <: Component end

port_domains(::PerfectInsulator) = (Thermal,)
evaluate!(residual, jacobian, ::PerfectInsulator, view, point, mode) = nothing

"""
    InfiniteThermalResistance()

A와 B 사이의 열유량 Q = 0 [W]인 무한 열저항이다.
"""
struct InfiniteThermalResistance <: Component end

port_domains(::InfiniteThermalResistance) = (Thermal, Thermal)
evaluate!(residual, jacobian, ::InfiniteThermalResistance, view, point, mode) = nothing
