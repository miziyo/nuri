# 작업 312q: DC-DC Converter (ee_lib/Semiconductors & Converters/Converters).
#
# 식 출처: MathWorks 문서 (dcdcconverter)와 PC Simscape 측정 (docs/problems/312q-pc-probe.md 1절, 블록 원본은 열지 않음).
# 이름의 `DCDCConverter`는 이미 변환기 묶음 (bidirectional_dc_dc.jl)이 쓰므로 `RegulatedDCDCConverter`로 둔다.

"""
    RegulatedDCDCConverter(; voltage_reference=:internal, output_voltage_V=10, rated_power_W=10, droop=true,
        droop_parameterization=:slope, droop_V_A=0.1, droop_percent=2, droop_reference_V=10, bidirectional=false,
        off_conductance_S=1e-8, zero_power_loss_W=1, losses=:quadratic, efficiency_percent=80,
        table_variables=:current, table_currents_A=[-2, -1, 1, 2], table_voltages_V=[15, 30, 45],
        table_temperatures_K=[280, 300, 320], efficiency_table_percent=nothing, dynamics=false, time_constant_s=0.02,
        initial_voltage_V=10, minimum_supply_V=1, input_off_resistance_Ohm=1000, output_off_resistance_Ohm=1000,
        supply_check=:voltage, thermal=false, thermal_mass_J_K=100, initial_temperature_K=298.15)

Simscape Electrical DC-DC Converter다. 포트 (1+, 1−, 2+, 2−), `thermal=true`면 열 포트 H를 더한다. 입력 신호는
`voltage_reference=:external`일 때 [v_ref]. 출력 [소산 전력 W]. i는 2+에서 나가는 부하 전류, v₁, v₂는 단자 전압이다.

    출력:  v₂ = B (v − D i) + (1 − B)(−R₂ i)   (− min(i, 0)/G_off, 단방향일 때 안쪽 이상 다이오드)
           v = v_ref (시정수 없음) 또는 상태 τ dv/dt = v_ref − D i − v (처음 값 initial_voltage_V)
    입력:  i₁ = B (v₂ i + loss)/max(v₁, 0.9 v₁,min) + (1 − B) v₁/R₁
    전환:  u = clamp((v₁ − 0.9 v₁,min)/(0.1 v₁,min), 0, 1),  B = u²(3 − 2u)
    손실:  `:quadratic` loss = P₀ + k i²,  k = (P_정격 (1/η − 1) − P₀)/i_정격²,  i_정격 (v_ref − D i_정격) = P_정격의 작은 근
           `:tabulated` η(i[, v₁][, T]) 직선 보간 (밖은 끝 값). 정방향 (i ≥ 0) loss = P₂/η − P₂, 역방향 |P₂|(1 − η).
           0과 첫 표 점 i_a 사이: s = x²(3 − 2x), x = |i|/|i_a|, η = 1 + (η(i_a) − 1) s, P₀ (1 − s)를 더한다.
    드룹:  `:slope` D = droop_V_A, `:percent` D = (p/100) V_d / i_d, i_d = P_정격/(V_d (1 − p/100)),
           V_d = v_ref (내부 기준) 또는 droop_reference_V (외부 기준).
    열:    C dT/dt = 소산 전력 + Q_H, T = H 포트 온도. 소산 전력 = B loss + (1 − B) v₁²/R₁.

Simscape는 입력 쪽 전환 B를 입력 전류 크기로 정해 해가 여럿이다 (0 V에서 올리면 0.9 V에서 멈추고, 양방향 전류가
천천히 0을 지나면 역전력이 입력에 나오지 않는다). Nuri는 입력도 전압으로 정한다 (`supply_check=:voltage`, 유일한 값).
v₁ ≥ v₁,min에서는 Simscape와 같다.
"""
struct RegulatedDCDCConverter <: Component
    external::Bool
    output_voltage_V::Float64
    rated_power_W::Float64
    droop_V_A::Float64
    droop_percent_based::Bool
    droop_percent::Float64
    droop_reference_V::Float64
    bidirectional::Bool
    off_conductance_S::Float64
    zero_power_loss_W::Float64
    tabulated::Bool
    efficiency::Float64
    table_variables::Symbol
    table_currents_A::Vector{Float64}
    table_voltages_V::Vector{Float64}
    table_temperatures_K::Vector{Float64}
    efficiency_table::Array{Float64, 3}
    dynamics::Bool
    time_constant_s::Float64
    initial_voltage_V::Float64
    minimum_supply_V::Float64
    input_off_resistance_Ohm::Float64
    output_off_resistance_Ohm::Float64
    thermal::Bool
    thermal_mass_J_K::Float64
    initial_temperature_K::Float64
end

function ee_dcdc_increasing(values, name)
    vector = Float64.(collect(values))
    if length(vector) < 2 || any(diff(vector) .<= 0)
        throw(ArgumentError("$name must be strictly increasing with at least 2 values"))
    end
    return vector
end

function RegulatedDCDCConverter(; voltage_reference=:internal, output_voltage_V=10, rated_power_W=10, droop=true,
        droop_parameterization=:slope, droop_V_A=0.1, droop_percent=2, droop_reference_V=10, bidirectional=false,
        off_conductance_S=1e-8, zero_power_loss_W=1, losses=:quadratic, efficiency_percent=80,
        table_variables=:current, table_currents_A=[-2, -1, 1, 2], table_voltages_V=[15, 30, 45],
        table_temperatures_K=[280, 300, 320], efficiency_table_percent=nothing, dynamics=false, time_constant_s=0.02,
        initial_voltage_V=10, minimum_supply_V=1, input_off_resistance_Ohm=1000, output_off_resistance_Ohm=1000,
        supply_check=:voltage, thermal=false, thermal_mass_J_K=100, initial_temperature_K=298.15)
    if voltage_reference ∉ (:internal, :external)
        throw(ArgumentError("voltage_reference must be :internal or :external"))
    end
    if droop_parameterization ∉ (:slope, :percent)
        throw(ArgumentError("droop_parameterization must be :slope or :percent"))
    end
    if losses ∉ (:quadratic, :tabulated)
        throw(ArgumentError("losses must be :quadratic or :tabulated"))
    end
    if supply_check != :voltage
        throw(ArgumentError("supply_check must be :voltage (the current-based Simscape check has several solutions)"))
    end
    variables = (:current, :current_voltage, :current_temperature, :current_voltage_temperature)
    if table_variables ∉ variables
        throw(ArgumentError("table_variables must be one of $(variables)"))
    end
    uses_temperature = table_variables in (:current_temperature, :current_voltage_temperature)
    if losses === :tabulated && uses_temperature && !Bool(thermal)
        throw(ArgumentError("temperature efficiency tables need thermal=true"))
    end
    currents = ee_dcdc_increasing(table_currents_A, :table_currents_A)
    if any(currents .== 0) || all(currents .> 0) || all(currents .< 0)
        throw(ArgumentError("table_currents_A must hold negative and positive currents and no zero"))
    end
    voltages = ee_dcdc_increasing(table_voltages_V, :table_voltages_V)
    temperatures = ee_dcdc_increasing(table_temperatures_K, :table_temperatures_K)
    sizes = (length(currents), table_variables in (:current_voltage, :current_voltage_temperature) ? length(voltages) : 1,
             uses_temperature ? length(temperatures) : 1)
    if efficiency_table_percent === nothing
        table = repeat(reshape([66.0, 76.0, 80.0, 74.0], 4, 1, 1), 1, sizes[2], sizes[3])
    else
        table = Float64.(collect(efficiency_table_percent))
    end
    if prod(size(table)) != prod(sizes)
        throw(ArgumentError("efficiency_table_percent must have size $(sizes)"))
    end
    table = reshape(table, sizes) ./ 100
    if any(table .<= 0) || any(table .> 1)
        throw(ArgumentError("efficiency_table_percent must lie in (0, 100]"))
    end
    efficiency = ee_positive_parameter(efficiency_percent, :efficiency_percent) / 100
    if efficiency > 1
        throw(ArgumentError("efficiency_percent must not exceed 100"))
    end
    percent = Float64(droop_percent)
    if droop && droop_parameterization === :percent && (percent < 0 || percent >= 100)
        throw(ArgumentError("droop_percent must be in [0, 100)"))
    end
    return RegulatedDCDCConverter(voltage_reference === :external, ee_positive_parameter(output_voltage_V, :output_voltage_V),
        ee_positive_parameter(rated_power_W, :rated_power_W),
        Bool(droop) ? ee_nonnegative_parameter(droop_V_A, :droop_V_A) : 0.0,
        Bool(droop) && droop_parameterization === :percent, percent,
        ee_positive_parameter(droop_reference_V, :droop_reference_V), Bool(bidirectional),
        ee_positive_parameter(off_conductance_S, :off_conductance_S),
        ee_nonnegative_parameter(zero_power_loss_W, :zero_power_loss_W), losses === :tabulated, efficiency,
        table_variables, currents, voltages, temperatures, table, Bool(dynamics),
        ee_positive_parameter(time_constant_s, :time_constant_s), finite_electrical_parameter(initial_voltage_V, :initial_voltage_V),
        ee_positive_parameter(minimum_supply_V, :minimum_supply_V),
        ee_positive_parameter(input_off_resistance_Ohm, :input_off_resistance_Ohm),
        ee_positive_parameter(output_off_resistance_Ohm, :output_off_resistance_Ohm), Bool(thermal),
        ee_positive_parameter(thermal_mass_J_K, :thermal_mass_J_K),
        ee_positive_parameter(initial_temperature_K, :initial_temperature_K))
end

port_domains(component::RegulatedDCDCConverter) =
    component.thermal ? (Electrical, Electrical, Electrical, Electrical, Thermal) : (Electrical, Electrical, Electrical, Electrical)
component_inputs(component::RegulatedDCDCConverter) = Int(component.external)
component_outputs(::RegulatedDCDCConverter) = 1
component_states(component::RegulatedDCDCConverter) = Int(component.dynamics) + Int(component.thermal)
component_internals(component::RegulatedDCDCConverter) = 1 + Int(component.thermal)
is_linear(::RegulatedDCDCConverter) = false
momentum_states(component::RegulatedDCDCConverter) = component.thermal ? (component_states(component),) : ()

function initial_states(component::RegulatedDCDCConverter)
    values = Float64[]
    if component.dynamics
        push!(values, component.initial_voltage_V)
    end
    if component.thermal
        push!(values, component.initial_temperature_K)
    end
    return values
end

ee_dcdc_reference_V(component::RegulatedDCDCConverter, view, point) =
    component.external ? input(point, view, 1) : component.output_voltage_V

function ee_dcdc_droop(component::RegulatedDCDCConverter, reference_V)
    if component.droop_percent_based
        base_V = component.external ? component.droop_reference_V : reference_V
        fraction = component.droop_percent / 100
        rated_A = component.rated_power_W / (base_V * (1 - fraction))
        return fraction * base_V / rated_A
    end
    return component.droop_V_A
end

# 직선 보간 자리 (k, w): 값 = (1 − w) t[k] + w t[k+1]. 밖은 끝 값 (w = 0 또는 1).
function ee_dcdc_bracket(axis, value)
    if length(axis) == 1 || value <= axis[1]
        return 1, 0.0 * value
    elseif value >= axis[end]
        return length(axis) - 1, 0.0 * value + 1.0
    end
    k = searchsortedlast(axis, dual_value(value))
    return k, (value - axis[k]) / (axis[k + 1] - axis[k])
end

function ee_dcdc_table_efficiency(component::RegulatedDCDCConverter, current_A, input_V, temperature_K)
    table = component.efficiency_table
    ki, wi = ee_dcdc_bracket(component.table_currents_A, current_A)
    kv, wv = size(table, 2) > 1 ? ee_dcdc_bracket(component.table_voltages_V, input_V) : (1, 0.0 * input_V)
    kt, wt = size(table, 3) > 1 ? ee_dcdc_bracket(component.table_temperatures_K, temperature_K) : (1, 0.0 * temperature_K)
    value = 0.0 * current_A * input_V
    for (di, fi) in ((0, 1 - wi), (1, wi)), (dv, fv) in ((0, 1 - wv), (1, wv)), (dt, ft) in ((0, 1 - wt), (1, wt))
        i = min(ki + di, size(table, 1))
        v = min(kv + dv, size(table, 2))
        t = min(kt + dt, size(table, 3))
        value += fi * fv * ft * table[i, v, t]
    end
    return value
end

# 변환기 손실 (전환 전) [W].
function ee_dcdc_loss(component::RegulatedDCDCConverter, current_A, output_V, input_V, temperature_K, reference_V, droop)
    if !component.tabulated
        rated_A = droop > 0 ? (reference_V - sqrt(reference_V^2 - 4 * droop * component.rated_power_W)) / (2 * droop) :
                  component.rated_power_W / reference_V
        coefficient = (component.rated_power_W * (1 / component.efficiency - 1) - component.zero_power_loss_W) / rated_A^2
        return component.zero_power_loss_W + coefficient * current_A^2
    end
    power = output_V * current_A
    currents = component.table_currents_A
    forward = current_A >= 0
    nearest = forward ? currents[findfirst(>(0), currents)] : currents[findlast(<(0), currents)]
    if abs(current_A) < abs(nearest)
        x = abs(current_A) / abs(nearest)
        s = x^2 * (3 - 2x)
        efficiency = 1 + (ee_dcdc_table_efficiency(component, nearest, input_V, temperature_K) - 1) * s
        idle = component.zero_power_loss_W * (1 - s)
        return forward ? (power + idle) / efficiency - power : abs(power) * (1 - efficiency) + idle
    end
    efficiency = ee_dcdc_table_efficiency(component, current_A, input_V, temperature_K)
    return forward ? power / efficiency - power : abs(power) * (1 - efficiency)
end

ee_dcdc_temperature_K(component::RegulatedDCDCConverter, view, point) =
    component.thermal ? state(point, view, component_states(component)) : 298.15

# 전환 B와 (입력 전류, 소산 전력). 실수와 LocalDual 모두 받는다.
function ee_dcdc_input(component::RegulatedDCDCConverter, current_A, output_V, input_V, temperature_K, reference_V, droop)
    minimum_V = component.minimum_supply_V
    u = clamp((input_V - 0.9 * minimum_V) / (0.1 * minimum_V), 0.0, 1.0)
    blend = u^2 * (3 - 2u)
    loss = ee_dcdc_loss(component, current_A, output_V, input_V, temperature_K, reference_V, droop)
    divisor = input_V >= 0.9 * minimum_V ? input_V : convert(typeof(input_V), 0.9 * minimum_V)
    off_A = input_V / component.input_off_resistance_Ohm
    current_in = blend * (output_V * current_A + loss) / divisor + (1 - blend) * off_A
    dissipated = blend * loss + (1 - blend) * off_A^2 * component.input_off_resistance_Ohm
    return blend, current_in, dissipated
end

@inline function evaluate!(residual, jacobian, component::RegulatedDCDCConverter, view, point, mode)
    reference_V = ee_dcdc_reference_V(component, view, point)
    droop = ee_dcdc_droop(component, reference_V)
    temperature_K = ee_dcdc_temperature_K(component, view, point)
    p1, n1, p2, n2, current_A = seed_duals((across(point, view, 1), across(point, view, 2), across(point, view, 3),
        across(point, view, 4), internal(point, view, 1)))
    input_V = p1 - n1
    output_V = p2 - n2
    blend, current_in, _ = ee_dcdc_input(component, current_A, output_V, input_V, temperature_K, reference_V, droop)
    if component.dynamics
        regulated = state(point, view, 1) + 0.0 * current_A
    else
        regulated = reference_V - droop * current_A
    end
    target = blend * regulated + (1 - blend) * (-component.output_off_resistance_Ohm * current_A)
    if !component.bidirectional && current_A < 0
        target -= current_A / component.off_conductance_S
    end
    columns = (port_node(view, 1), port_node(view, 2), port_node(view, 3), port_node(view, 4), view.internals[1])
    # 흐름: 1+로 i₁ 들어옴, 1−로 나감, 2+로 i 나감, 2−로 들어옴.
    flows = (current_in, -current_in, -current_A, current_A)
    for k in 1:4
        row = columns[k]
        add_flow!(residual, view, k, dual_value(flows[k]))
        if row != 0
            for j in 1:5
                add_jacobian!(jacobian, row, columns[j], flows[k].partials[j])
            end
        end
    end
    equation = output_V - target
    add_equation!(residual, view, 1, dual_value(equation))
    for j in 1:5
        add_jacobian!(jacobian, view.internals[1], columns[j], equation.partials[j])
    end
    if component.thermal
        heat_W = internal(point, view, 2)
        add_flow!(residual, view, 5, heat_W)
        add_jacobian!(jacobian, port_node(view, 5), view.internals[2], 1.0)
        add_equation!(residual, view, 2, across(point, view, 5) - temperature_K)
        add_jacobian!(jacobian, view.internals[2], port_node(view, 5), 1.0)
    end
    return nothing
end

function ee_dcdc_dissipated_W(component::RegulatedDCDCConverter, view, point)
    reference_V = ee_dcdc_reference_V(component, view, point)
    droop = ee_dcdc_droop(component, reference_V)
    input_V = across(point, view, 1) - across(point, view, 2)
    output_V = across(point, view, 3) - across(point, view, 4)
    _, _, dissipated = ee_dcdc_input(component, internal(point, view, 1), output_V, input_V,
        ee_dcdc_temperature_K(component, view, point), reference_V, droop)
    return dissipated
end

@inline function state_derivatives!(dx, component::RegulatedDCDCConverter, view, point, mode)
    if component.dynamics
        reference_V = ee_dcdc_reference_V(component, view, point)
        target = reference_V - ee_dcdc_droop(component, reference_V) * internal(point, view, 1)
        dx[view.states[1]] = (target - state(point, view, 1)) / component.time_constant_s
    end
    if component.thermal
        dx[view.states[component_states(component)]] =
            (ee_dcdc_dissipated_W(component, view, point) + internal(point, view, 2)) / component.thermal_mass_J_K
    end
    return nothing
end

@inline function component_outputs!(y, component::RegulatedDCDCConverter, view, point, mode)
    y[view.outputs[1]] = ee_dcdc_dissipated_W(component, view, point)
    return nothing
end
