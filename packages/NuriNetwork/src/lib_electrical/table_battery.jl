# 작업 310j: Simscape Electrical Battery (Table-Based) (Sources).
#
# 식 출처: MathWorks 문서 (www.mathworks.com/help/sps/ref/batterytablebased.html). 원본 .ssc는 암호화라 읽지 않았다.

"""
    TableBattery(; soc_points=[0, 0.1, 0.25, 0.5, 0.75, 0.9, 1],
                 open_circuit_voltages_V=[3.5057, 3.566, 3.6337, 3.7127, 3.9259, 4.0777, 4.1928],
                 series_resistances_Ohm=[0.0085, 0.0085, 0.0087, 0.0082, 0.0083, 0.0085, 0.0085],
                 capacity_Ah=27, directional=false, charge_resistances_Ohm=nothing,
                 discharge_resistances_Ohm=nothing, temperatures_K=nothing, temperature_K=298.15,
                 rc_resistances_Ohm=Vector{Float64}[], rc_time_constants_s=Vector{Float64}[],
                 self_discharge=false, self_discharge_resistance_Ohm=7e3, extrapolation=:nearest,
                 expose_soc=false, initial_soc=1, initial_rc_voltages_V=nothing)

Simscape Electrical Battery (Table-Based)다. 포트 (+, −). + 단자에서 나가는 방전 전류 i (내부 변수)로

    v₊ − v₋ = V₀(SOC) − R₀(SOC) i − Σ v_k,
    dv_k/dt = (R_k(SOC) i − v_k)/τ_k(SOC)        (C_k = τ_k/R_k, C_k dv_k/dt = i − v_k/R_k와 같다),
    dq/dt = −i − V₀(SOC)/R_SD,   SOC = q/(3600 AH)

이다. 표는 SOC 점에서 선형 보간하고, 범위 밖은 `extrapolation` (`:nearest` 끝 값, `:linear` 끝 구간 직선)을
쓴다. 자가 방전 저항 R_SD는 기본 전지 (V₀ 원천) 양끝에 있다고 본다 (문서의 SOC 식이 V/R_SD를 빼므로).
그래서 단자 전류에는 나타나지 않는다 (가정). `directional=true`면 R₀은 방전 (i > 0) 때 방전 표,
충전 때 충전 표다.

`temperatures_K`를 주면 V₀, R₀, R_k, τ_k 표는 (SOC 점 수) × (온도 점 수) 행렬이고, 고정 온도
`temperature_K` (문서의 Simulation temperature)에서 온도 방향으로 먼저 보간해 1차원 표로 바꾼다
(이중 선형 보간과 같다). 이때도 숫자 벡터로 준 표는 온도와 상관없는 SOC 표로 본다. 열 포트, 노화 (fade), 달력 노화, 단자 전압 범위 경고는 없다.
RC 구간은 `rc_resistances_Ohm`, `rc_time_constants_s` 표 목록 길이 (0–5)로 정한다.
"""
struct TableBattery <: Component
    soc_points::Vector{Float64}
    open_circuit_voltages_V::Vector{Float64}
    series_resistances_Ohm::Vector{Float64}
    directional::Bool
    charge_resistances_Ohm::Vector{Float64}
    discharge_resistances_Ohm::Vector{Float64}
    rc_resistances_Ohm::Vector{Vector{Float64}}
    rc_time_constants_s::Vector{Vector{Float64}}
    capacity_C::Float64
    self_discharge_conductance_S::Float64
    extrapolation::Symbol
    expose_soc::Bool
    initial_charge_C::Float64
    initial_rc_voltages_V::Vector{Float64}
end

# 표 하나를 1차원 SOC 표로 바꾼다. 온도 표면 고정 온도에서 온도 방향으로 보간한다.
function table_battery_soc_table(table, soc_count, temperatures, temperature_K, extrapolation, name)
    # 숫자 벡터는 온도와 상관없는 SOC 표다.
    is_vector_table = table isa AbstractVector && all(value -> value isa Real, table)
    if temperatures === nothing || is_vector_table
        values = [finite_electrical_parameter(value, name) for value in table]
        if length(values) != soc_count
            throw(ArgumentError("$name needs one value per SOC point"))
        end
        return values
    end
    matrix = ee_table_matrix(table)
    if size(matrix) != (soc_count, length(temperatures))
        throw(ArgumentError("$name must be (SOC points) x (temperature points)"))
    end
    values = Float64[]
    for row in 1:soc_count
        value, _ = ee_table_value(temperatures, matrix[row, :], temperature_K, extrapolation)
        push!(values, finite_electrical_parameter(value, name))
    end
    return values
end

function table_battery_positive_table(values, name)
    for value in values
        if value <= 0
            throw(ArgumentError("$name values must be positive"))
        end
    end
    return values
end

function TableBattery(; soc_points=[0, 0.1, 0.25, 0.5, 0.75, 0.9, 1],
                      open_circuit_voltages_V=[3.5057, 3.566, 3.6337, 3.7127, 3.9259, 4.0777, 4.1928],
                      series_resistances_Ohm=[0.0085, 0.0085, 0.0087, 0.0082, 0.0083, 0.0085, 0.0085],
                      capacity_Ah=27, directional=false, charge_resistances_Ohm=nothing,
                      discharge_resistances_Ohm=nothing, temperatures_K=nothing, temperature_K=298.15,
                      rc_resistances_Ohm=Vector{Float64}[], rc_time_constants_s=Vector{Float64}[],
                      self_discharge=false, self_discharge_resistance_Ohm=7e3, extrapolation=:nearest,
                      expose_soc=false, initial_soc=1, initial_rc_voltages_V=nothing)
    if extrapolation ∉ (:nearest, :linear)
        throw(ArgumentError("extrapolation must be :nearest or :linear"))
    end
    table_extrapolation = extrapolation == :nearest ? :clamp : :linear
    points = ee_increasing_points(soc_points, :soc_points)
    count = length(points)
    temperatures = temperatures_K === nothing ? nothing : ee_increasing_points(temperatures_K, :temperatures_K)
    temperature = finite_electrical_parameter(temperature_K, :temperature_K)
    soc_table(table, name) = table_battery_soc_table(table, count, temperatures, temperature, table_extrapolation, name)
    voltages = soc_table(open_circuit_voltages_V, :open_circuit_voltages_V)
    resistances = table_battery_positive_table(soc_table(series_resistances_Ohm, :series_resistances_Ohm),
        :series_resistances_Ohm)
    charge_resistances = resistances
    discharge_resistances = resistances
    if directional
        if charge_resistances_Ohm === nothing || discharge_resistances_Ohm === nothing
            throw(ArgumentError("directional = true needs charge_resistances_Ohm and discharge_resistances_Ohm"))
        end
        charge_resistances = table_battery_positive_table(
            soc_table(charge_resistances_Ohm, :charge_resistances_Ohm), :charge_resistances_Ohm)
        discharge_resistances = table_battery_positive_table(
            soc_table(discharge_resistances_Ohm, :discharge_resistances_Ohm), :discharge_resistances_Ohm)
    end
    if length(rc_resistances_Ohm) != length(rc_time_constants_s)
        throw(ArgumentError("rc_resistances_Ohm and rc_time_constants_s need the same number of tables"))
    end
    if length(rc_resistances_Ohm) > 5
        throw(ArgumentError("at most 5 RC sections"))
    end
    rc_resistances = Vector{Float64}[]
    rc_time_constants = Vector{Float64}[]
    for k in eachindex(rc_resistances_Ohm)
        push!(rc_resistances, table_battery_positive_table(soc_table(rc_resistances_Ohm[k], :rc_resistances_Ohm),
            :rc_resistances_Ohm))
        push!(rc_time_constants, table_battery_positive_table(
            soc_table(rc_time_constants_s[k], :rc_time_constants_s), :rc_time_constants_s))
    end
    if initial_rc_voltages_V === nothing
        rc_voltages = zeros(length(rc_resistances))
    else
        if length(initial_rc_voltages_V) != length(rc_resistances)
            throw(ArgumentError("initial_rc_voltages_V needs one value per RC section"))
        end
        rc_voltages = [finite_electrical_parameter(value, :initial_rc_voltages_V) for value in initial_rc_voltages_V]
    end
    capacity_C = 3600 * positive_electrical_parameter(capacity_Ah, :capacity_Ah)
    self_discharge_S = 0.0
    if self_discharge
        self_discharge_S = 1 / positive_electrical_parameter(self_discharge_resistance_Ohm,
            :self_discharge_resistance_Ohm)
    end
    initial_charge_C = capacity_C * finite_electrical_parameter(initial_soc, :initial_soc)
    return TableBattery(points, voltages, resistances, directional, charge_resistances, discharge_resistances,
        rc_resistances, rc_time_constants, capacity_C, self_discharge_S, table_extrapolation, expose_soc,
        initial_charge_C, rc_voltages)
end

port_domains(::TableBattery) = (Electrical, Electrical)
component_internals(::TableBattery) = 1
component_states(component::TableBattery) = 1 + length(component.rc_resistances_Ohm)
component_outputs(component::TableBattery) = Int(component.expose_soc)
is_linear(::TableBattery) = false
has_state_dependent_coefficients(component::TableBattery) = !isempty(component.rc_resistances_Ohm)
initial_states(component::TableBattery) = vcat(component.initial_charge_C, component.initial_rc_voltages_V)

"""
    table_battery_value(component, table, soc)

SOC 표 `table`의 값을 `component`의 보외 방식으로 돌려준다 (선형 보간).
"""
function table_battery_value(component::TableBattery, table, soc)
    value, _ = ee_table_value(component.soc_points, table, soc, component.extrapolation)
    return value
end

"""
    table_battery_series_resistance_Ohm(component, soc, current_A)

R₀(SOC)을 돌려준다. 방향 선택지면 방전 (i > 0)은 방전 표, 그 밖은 충전 표다.
"""
function table_battery_series_resistance_Ohm(component::TableBattery, soc, current_A)
    if !component.directional
        return table_battery_value(component, component.series_resistances_Ohm, soc)
    end
    if current_A > 0
        return table_battery_value(component, component.discharge_resistances_Ohm, soc)
    end
    return table_battery_value(component, component.charge_resistances_Ohm, soc)
end

@inline function evaluate!(residual, jacobian, component::TableBattery, view, point, mode)
    current_A = internal(point, view, 1)
    voltage_V = across_difference(point, view)
    # 방전 전류 i는 + 단자에서 나간다: + 로 들어가는 흐름량은 −i.
    add_flow!(residual, view, 1, -current_A)
    add_flow!(residual, view, 2, current_A)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, -1.0)
    # v − V₀(SOC) + R₀(SOC) i + Σ v_k = 0.
    soc = state(point, view, 1) / component.capacity_C
    polarization_V = 0.0
    for k in eachindex(component.rc_resistances_Ohm)
        polarization_V += state(point, view, 1 + k)
    end
    resistance_Ohm = table_battery_series_resistance_Ohm(component, soc, current_A)
    open_circuit_V = table_battery_value(component, component.open_circuit_voltages_V, soc)
    add_equation!(residual, view, 1, voltage_V - open_circuit_V + resistance_Ohm * current_A + polarization_V)
    stamp_across_difference!(jacobian, view, 1, 1, 2)
    add_jacobian!(jacobian, view.internals[1], view.internals[1], resistance_Ohm)
    return nothing
end

@inline function state_derivatives!(dx, component::TableBattery, view, point, mode)
    current_A = internal(point, view, 1)
    soc = state(point, view, 1) / component.capacity_C
    leak_A = 0.0
    if component.self_discharge_conductance_S > 0
        leak_A = component.self_discharge_conductance_S *
            table_battery_value(component, component.open_circuit_voltages_V, soc)
    end
    dx[view.states[1]] = -current_A - leak_A
    for k in eachindex(component.rc_resistances_Ohm)
        resistance_Ohm = table_battery_value(component, component.rc_resistances_Ohm[k], soc)
        time_constant_s = table_battery_value(component, component.rc_time_constants_s[k], soc)
        dx[view.states[1 + k]] = (resistance_Ohm * current_A - state(point, view, 1 + k)) / time_constant_s
    end
    return nothing
end

@inline function component_outputs!(y, component::TableBattery, view, point, mode)
    if component.expose_soc
        y[view.outputs[1]] = state(point, view, 1) / component.capacity_C
    end
    return nothing
end
