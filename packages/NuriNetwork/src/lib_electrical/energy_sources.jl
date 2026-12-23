# 작업 302b: Simscape Electrical Solar Cell과 Battery (Sources).
# 식 출처: MathWorks 문서. 열 포트, 배터리 온도·노화·달력 노화 선택지는 없다 (docs/tasks/302b-solar-cell-battery.md).

"""
    SolarCell(; parameterization=:short_circuit, short_circuit_current_A=7.34, open_circuit_voltage_V=0.6,
              saturation_current_A=1e-6, second_saturation_current_A=0, photo_current_A=7.34,
              reference_irradiance_W_m2=1000, emission_coefficient=1.5, second_emission_coefficient=2,
              series_resistance_Ohm=0, parallel_resistance_Ohm=Inf, series_cells=1, parallel_strings=1,
              TIPH1=0, EG=1.11, TXIS1=3, TXIS2=3, TRS1=0, TRP1=0, measurement_temperature_K=298.15,
              simulation_temperature_K=298.15)

Simscape Solar Cell이다. 포트 (+, −), 입력 Ir [W/m²]. 한 셀의 식 (V_c = V/N_s, 셀 출력 전류 I_c):

    I_c = I_ph − I_s (e^{v_d/(N U_T)} − 1) − I_s2 (e^{v_d/(N₂ U_T)} − 1) − v_d / R_p,   v_d = V_c + I_c R_s
    I_ph = I_ph0 Ir/Ir0 (1 + TIPH1 (T − T_meas)),   U_T = k T/q

+ 단자에서 나가는 전류는 N_p I_c다. 내부 변수는 v_d다. 온도 보정은
I_s(T) = I_s (T/T_meas)^{TXIS1/N} exp(EG (T/T_meas − 1)/(N U_T)), R_s (T/T_meas)^{TRS1}, R_p (T/T_meas)^{TRP1}다.
`:short_circuit`이면 I_ph0 = I_sc, I_s = I_sc / (e^{V_oc/(N U_T)} − 1) (I_s2 = 0, R_p = ∞, 가정)이고
`:five_parameter`는 I_s2 = 0, R_p = ∞, `:eight_parameter`는 모든 값을 쓴다.
"""
struct SolarCell <: Component
    photo_current_A::Float64
    reference_irradiance_W_m2::Float64
    saturation_current_A::Float64
    second_saturation_current_A::Float64
    emission_voltage_V::Float64
    second_emission_voltage_V::Float64
    series_resistance_Ohm::Float64
    parallel_conductance_S::Float64
    series_cells::Float64
    parallel_strings::Float64
end

function SolarCell(; parameterization=:short_circuit, short_circuit_current_A=7.34, open_circuit_voltage_V=0.6,
                   saturation_current_A=1e-6, second_saturation_current_A=0, photo_current_A=7.34,
                   reference_irradiance_W_m2=1000, emission_coefficient=1.5, second_emission_coefficient=2,
                   series_resistance_Ohm=0, parallel_resistance_Ohm=Inf, series_cells=1, parallel_strings=1,
                   TIPH1=0, EG=1.11, TXIS1=3, TXIS2=3, TRS1=0, TRP1=0, measurement_temperature_K=298.15,
                   simulation_temperature_K=298.15)
    measurement_K = positive_electrical_parameter(measurement_temperature_K, :measurement_temperature_K)
    temperature_K = positive_electrical_parameter(simulation_temperature_K, :simulation_temperature_K)
    Vt = ee_thermal_voltage_V(temperature_K)
    emission = positive_electrical_parameter(emission_coefficient, :emission_coefficient)
    second_emission = positive_electrical_parameter(second_emission_coefficient, :second_emission_coefficient)
    if parameterization == :short_circuit
        photo_A = positive_electrical_parameter(short_circuit_current_A, :short_circuit_current_A)
        open_V = positive_electrical_parameter(open_circuit_voltage_V, :open_circuit_voltage_V)
        saturation_A = photo_A / expm1(open_V / (emission * Vt))
        second_saturation_A = 0.0
        parallel_Ohm = Inf
    elseif parameterization == :five_parameter
        photo_A = ee_nonnegative_parameter(photo_current_A, :photo_current_A)
        saturation_A = positive_electrical_parameter(saturation_current_A, :saturation_current_A)
        second_saturation_A = 0.0
        parallel_Ohm = Inf
    elseif parameterization == :eight_parameter
        photo_A = ee_nonnegative_parameter(photo_current_A, :photo_current_A)
        saturation_A = positive_electrical_parameter(saturation_current_A, :saturation_current_A)
        second_saturation_A = ee_nonnegative_parameter(second_saturation_current_A, :second_saturation_current_A)
        parallel_Ohm = ee_positive_or_infinite_parameter(parallel_resistance_Ohm, :parallel_resistance_Ohm)
    else
        throw(ArgumentError("parameterization must be :short_circuit, :five_parameter or :eight_parameter"))
    end
    series_Ohm = ee_nonnegative_parameter(series_resistance_Ohm, :series_resistance_Ohm)
    # 온도 보정 (T = T_meas면 모두 1배).
    ratio = temperature_K / measurement_K
    gap_eV = positive_electrical_parameter(EG, :EG)
    photo_A *= 1 + finite_electrical_parameter(TIPH1, :TIPH1) * (temperature_K - measurement_K)
    saturation_A *= ratio^(finite_electrical_parameter(TXIS1, :TXIS1) / emission) *
        exp(gap_eV * (ratio - 1) / (emission * Vt))
    second_saturation_A *= ratio^(finite_electrical_parameter(TXIS2, :TXIS2) / second_emission) *
        exp(gap_eV * (ratio - 1) / (second_emission * Vt))
    series_Ohm *= ratio^finite_electrical_parameter(TRS1, :TRS1)
    parallel_Ohm *= ratio^finite_electrical_parameter(TRP1, :TRP1)
    return SolarCell(photo_A, positive_electrical_parameter(reference_irradiance_W_m2, :reference_irradiance_W_m2),
        saturation_A, second_saturation_A, emission * Vt, second_emission * Vt, series_Ohm, 1 / parallel_Ohm,
        positive_electrical_parameter(series_cells, :series_cells),
        positive_electrical_parameter(parallel_strings, :parallel_strings))
end

port_domains(::SolarCell) = (Electrical, Electrical)
component_inputs(::SolarCell) = 1
component_internals(::SolarCell) = 1
is_linear(::SolarCell) = false

"""
    solar_cell_current_A(component, diode_V, irradiance_W_m2)

접합 전압 v_d와 일사량에서 셀 출력 전류 I_c와 ∂I_c/∂v_d를 돌려준다 (식은 `SolarCell` 설명).
"""
@inline function solar_cell_current_A(component::SolarCell, diode_V, irradiance_W_m2)
    first, first_slope = ee_junction_exponential(diode_V / component.emission_voltage_V)
    second, second_slope = ee_junction_exponential(diode_V / component.second_emission_voltage_V)
    photo_A = component.photo_current_A * irradiance_W_m2 / component.reference_irradiance_W_m2
    current_A = photo_A - component.saturation_current_A * (first - 1) -
        component.second_saturation_current_A * (second - 1) - component.parallel_conductance_S * diode_V
    slope = -component.saturation_current_A * first_slope / component.emission_voltage_V -
        component.second_saturation_current_A * second_slope / component.second_emission_voltage_V -
        component.parallel_conductance_S
    return current_A, slope
end

@inline function evaluate!(residual, jacobian, component::SolarCell, view, point, mode)
    diode_V = internal(point, view, 1)
    cell_A, slope = solar_cell_current_A(component, diode_V, input(point, view, 1))
    strings = component.parallel_strings
    # + 단자로 들어가는 전류는 −N_p I_c다.
    add_flow!(residual, view, 1, -strings * cell_A)
    add_flow!(residual, view, 2, strings * cell_A)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, -strings * slope)
    # v_d − V/N_s − R_s I_c = 0.
    add_equation!(residual, view, 1,
        diode_V - across_difference(point, view) / component.series_cells - component.series_resistance_Ohm * cell_A)
    row = view.internals[1]
    add_jacobian!(jacobian, row, port_node(view, 1), -1 / component.series_cells)
    add_jacobian!(jacobian, row, port_node(view, 2), 1 / component.series_cells)
    add_jacobian!(jacobian, row, row, 1 - component.series_resistance_Ohm * slope)
    return nothing
end

@inline function newton_step_scale(component::SolarCell, view, point, step)
    emission_V = component.emission_voltage_V
    critical_V = emission_V * log(emission_V / (sqrt(2) * component.saturation_current_A))
    return ee_pnjlim_scale(internal(point, view, 1), -step[view.internals[1]], emission_V, critical_V)
end

"""
    EEBattery(; capacity=:infinite, nominal_voltage_V=12, internal_resistance_Ohm=2, directional=false,
              charge_resistance_Ohm=2, discharge_resistance_Ohm=2, capacity_Ah=50, voltage_V1=11.5, charge_AH1=25,
              self_discharge=false, self_discharge_resistance_Ohm=2000, rc_resistances_Ohm=Float64[],
              rc_time_constants_s=Float64[], expose_charge=false, initial_charge_Ah=nothing,
              initial_rc_voltages_V=nothing, self_discharge_location=:source)

Simscape Electrical Battery (Sources)다. 포트 (+, −). + 단자에서 나가는 방전 전류 i (내부 변수)로

    v₊ − v₋ = V_oc(q) − R₀ i − Σ v_k,   C_k dv_k/dt = i − v_k/R_k (C_k = τ_k/R_k),   dq/dt = −i

이다. `capacity=:infinite`면 V_oc = V₀이고 q가 없다. `:finite`면 SOC = q/(3600 AH), V_oc = V₀ SOC/(1 − β(1 − SOC)),
β = (1 − V₀ s₁/V₁)/(1 − s₁), s₁ = AH1/AH다 (V_oc(AH1) = V₁). `directional=true`면 R₀은 방전 (i > 0) 때 R_dis,
충전 때 R_ch다. 자가 방전 저항 R₂는 Simscape처럼 내부 전원 (V_oc) 양단에 있다 (`self_discharge_location=:source`,
PC 측정 docs/problems/172 1번): 단자 식에는 없고 유한 용량이면 dq/dt = −i − V_oc/R₂다.
`:terminals`면 예전 Nuri처럼 두 단자 사이에 둔다. `expose_charge`면 출력 q [C]가 있다.
처음 전하 기본값은 AH (완충, 가정)다. 온도, 노화, 달력 노화 선택지는 없다.
"""
struct EEBattery <: Component
    finite::Bool
    nominal_voltage_V::Float64
    beta::Float64
    capacity_C::Float64
    directional::Bool
    internal_resistance_Ohm::Float64
    charge_resistance_Ohm::Float64
    discharge_resistance_Ohm::Float64
    self_discharge_conductance_S::Float64
    rc_resistances_Ohm::Vector{Float64}
    rc_capacitances_F::Vector{Float64}
    expose_charge::Bool
    initial_charge_C::Float64
    initial_rc_voltages_V::Vector{Float64}
    self_discharge_at_terminals::Bool
end

function EEBattery(; capacity=:infinite, nominal_voltage_V=12, internal_resistance_Ohm=2, directional=false,
                   charge_resistance_Ohm=2, discharge_resistance_Ohm=2, capacity_Ah=50, voltage_V1=11.5, charge_AH1=25,
                   self_discharge=false, self_discharge_resistance_Ohm=2000, rc_resistances_Ohm=Float64[],
                   rc_time_constants_s=Float64[], expose_charge=false, initial_charge_Ah=nothing,
                   initial_rc_voltages_V=nothing, self_discharge_location=:source)
    if self_discharge_location ∉ (:source, :terminals)
        throw(ArgumentError("self_discharge_location must be :source or :terminals"))
    end
    if capacity ∉ (:infinite, :finite)
        throw(ArgumentError("capacity must be :infinite or :finite"))
    end
    finite = capacity == :finite
    nominal_V = positive_electrical_parameter(nominal_voltage_V, :nominal_voltage_V)
    capacity_C = 3600 * positive_electrical_parameter(capacity_Ah, :capacity_Ah)
    beta = 0.0
    if finite
        # V₁ = V₀ s₁ / (1 − β (1 − s₁))에서 β를 구한다.
        reference_SOC = positive_electrical_parameter(charge_AH1, :charge_AH1) / (capacity_C / 3600)
        if reference_SOC >= 1
            throw(ArgumentError("charge_AH1 must be less than capacity_Ah"))
        end
        beta = (1 - nominal_V * reference_SOC / positive_electrical_parameter(voltage_V1, :voltage_V1)) /
            (1 - reference_SOC)
        if beta >= 1
            throw(ArgumentError("voltage_V1 and charge_AH1 give beta >= 1 (open-circuit voltage pole inside 0 < SOC < 1)"))
        end
    end
    if length(rc_resistances_Ohm) != length(rc_time_constants_s) || length(rc_resistances_Ohm) > 5
        throw(ArgumentError("rc_resistances_Ohm and rc_time_constants_s need the same length (at most 5)"))
    end
    rc_resistances = Float64[]
    rc_capacitances = Float64[]
    for k in eachindex(rc_resistances_Ohm)
        resistance = positive_electrical_parameter(rc_resistances_Ohm[k], :rc_resistances_Ohm)
        push!(rc_resistances, resistance)
        push!(rc_capacitances, positive_electrical_parameter(rc_time_constants_s[k], :rc_time_constants_s) / resistance)
    end
    if initial_rc_voltages_V === nothing
        rc_voltages = zeros(length(rc_resistances))
    else
        if length(initial_rc_voltages_V) != length(rc_resistances)
            throw(ArgumentError("initial_rc_voltages_V needs one value per RC section"))
        end
        rc_voltages = [finite_electrical_parameter(value, :initial_rc_voltages_V) for value in initial_rc_voltages_V]
    end
    if initial_charge_Ah === nothing
        initial_charge_C = capacity_C
    else
        initial_charge_C = 3600 * finite_electrical_parameter(initial_charge_Ah, :initial_charge_Ah)
    end
    if expose_charge && !finite
        throw(ArgumentError("expose_charge needs capacity = :finite"))
    end
    self_discharge_S = self_discharge ?
        1 / positive_electrical_parameter(self_discharge_resistance_Ohm, :self_discharge_resistance_Ohm) : 0.0
    return EEBattery(finite, nominal_V, beta, capacity_C, directional,
        ee_nonnegative_parameter(internal_resistance_Ohm, :internal_resistance_Ohm),
        ee_nonnegative_parameter(charge_resistance_Ohm, :charge_resistance_Ohm),
        ee_nonnegative_parameter(discharge_resistance_Ohm, :discharge_resistance_Ohm), self_discharge_S,
        rc_resistances, rc_capacitances, expose_charge, initial_charge_C, rc_voltages,
        self_discharge_location === :terminals)
end

port_domains(::EEBattery) = (Electrical, Electrical)
component_internals(::EEBattery) = 1
component_states(component::EEBattery) = Int(component.finite) + length(component.rc_resistances_Ohm)
component_outputs(component::EEBattery) = Int(component.expose_charge)
is_linear(component::EEBattery) = !component.directional

function initial_states(component::EEBattery)
    if component.finite
        return vcat(component.initial_charge_C, component.initial_rc_voltages_V)
    end
    return copy(component.initial_rc_voltages_V)
end

# RC 구간 k의 상태 번호 (유한 용량이면 1번이 전하다).
battery_rc_state(component::EEBattery, k) = Int(component.finite) + k

"""
    battery_open_circuit_voltage_V(component, charge_C)

무부하 전압 V_oc = V₀ SOC / (1 − β (1 − SOC)) (무한 용량은 V₀)을 돌려준다.
"""
function battery_open_circuit_voltage_V(component::EEBattery, charge_C)
    if !component.finite
        return component.nominal_voltage_V
    end
    state_of_charge = charge_C / component.capacity_C
    return component.nominal_voltage_V * state_of_charge / (1 - component.beta * (1 - state_of_charge))
end

# 방전 전류 i의 방향에 따른 R₀.
function battery_series_resistance_Ohm(component::EEBattery, current_A)
    if !component.directional
        return component.internal_resistance_Ohm
    end
    return current_A > 0 ? component.discharge_resistance_Ohm : component.charge_resistance_Ohm
end

@inline function evaluate!(residual, jacobian, component::EEBattery, view, point, mode)
    current_A = internal(point, view, 1)
    voltage_V = across_difference(point, view)
    # 방전 전류 i는 + 단자에서 나간다: + 로 들어가는 흐름량은 −i. 예전 방식이면 자가 방전은 단자 사이 G v.
    add_flow!(residual, view, 1, -current_A)
    add_flow!(residual, view, 2, current_A)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, -1.0)
    if component.self_discharge_at_terminals && component.self_discharge_conductance_S > 0
        ee_stamp_branch!(residual, jacobian, view, point, 1, 2, component.self_discharge_conductance_S)
    end
    # v − V_oc(q) + R₀ i + Σ v_k = 0.
    charge_C = component.finite ? state(point, view, 1) : 0.0
    polarization_V = 0.0
    for k in eachindex(component.rc_resistances_Ohm)
        polarization_V += state(point, view, battery_rc_state(component, k))
    end
    resistance_Ohm = battery_series_resistance_Ohm(component, current_A)
    add_equation!(residual, view, 1, voltage_V - battery_open_circuit_voltage_V(component, charge_C) +
        resistance_Ohm * current_A + polarization_V)
    stamp_across_difference!(jacobian, view, 1, 1, 2)
    add_jacobian!(jacobian, view.internals[1], view.internals[1], resistance_Ohm)
    return nothing
end

@inline function state_derivatives!(dx, component::EEBattery, view, point, mode)
    current_A = internal(point, view, 1)
    if component.finite
        charge_C = state(point, view, 1)
        self_A = component.self_discharge_at_terminals ? 0.0 :
            component.self_discharge_conductance_S * battery_open_circuit_voltage_V(component, charge_C)
        dx[view.states[1]] = -current_A - self_A
    end
    for k in eachindex(component.rc_resistances_Ohm)
        index = battery_rc_state(component, k)
        section_V = state(point, view, index)
        dx[view.states[index]] = (current_A - section_V / component.rc_resistances_Ohm[k]) / component.rc_capacitances_F[k]
    end
    return nothing
end

@inline function component_outputs!(y, component::EEBattery, view, point, mode)
    if component.expose_charge
        y[view.outputs[1]] = state(point, view, 1)
    end
    return nothing
end
