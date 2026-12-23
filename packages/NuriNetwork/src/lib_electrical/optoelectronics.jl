# 광전 소자 (Light-Emitting Diode, Photodiode)와 Pressure Transducer를 조립한다.

# Simscape 다이오드 문서의 물리 상수 [C], [J/K]. 열전압 U_T = k T/q [V].
const EE_ELEMENTARY_CHARGE_C = 1.602176e-19
const EE_BOLTZMANN_J_K = 1.3806503e-23

ee_thermal_voltage_V(temperature_K) = EE_BOLTZMANN_J_K * temperature_K / EE_ELEMENTARY_CHARGE_C

# SPICE 소자 (SPICE Diode, BJT, JFET, MOS)는 옛 SPICE 상수를 쓴다 (Simscape, PC 측정 docs/problems/171 10번).
const EE_SPICE_CHARGE_C = 1.6021918e-19
const EE_SPICE_BOLTZMANN_J_K = 1.3806226e-23

ee_spice_thermal_voltage_V(temperature_K) = EE_SPICE_BOLTZMANN_J_K * temperature_K / EE_SPICE_CHARGE_C

"""
    ee_junction_exponential(x)

접합 지수 함수 exp(x)와 그 미분을 돌려준다. x > 80이면 (x − 79) e⁸⁰, x < −79이면 (x + 80) e⁻⁷⁹로 잇는다
(값과 미분이 이어지는 접선이다).
"""
@inline function ee_junction_exponential(x)
    if x > 80
        slope = exp(80.0)
        return (x - 79) * slope, slope
    elseif x < -79
        slope = exp(-79.0)
        return (x + 80) * slope, slope
    end
    value = exp(x)
    return value, value
end

"""
    JunctionDiode(; kind=:led, saturation_current_A=5e-5, emission_coefficient=10, series_resistance_Ohm=0.1,
                  measurement_temperature_K=298.15, optical_power_W_A=0.005, sensitivity_m2_A_W=5e-6)

포트 (+ 양극, − 음극)인 지수 다이오드다. 내부 미지수는 접합 전압 v_j [V]다.
i = I_S (exp(v_j/(N U_T)) − 1) − I_p,  e₊ − e₋ = v_j + R_S i,  U_T = k T_m/q.

- `:led` (Light-Emitting Diode): I_p = 0. 출력은 광 출력 W = k_W max(i, 0) [W]다 (Simscape처럼 음수가 되지 않는다).
- `:photodiode` (Photodiode): 입력은 입사 광속 밀도 Φ [W/m²]이고 광전류 I_p = S Φ [A]다.

접합 용량은 0으로 둔다 (Simscape 기본값은 고정 용량 20 pF·60 pF다). 온도 의존성은 "None"이다.
"""
struct JunctionDiode <: Component
    kind::Symbol
    saturation_current_A::Float64
    emission_voltage_V::Float64
    critical_voltage_V::Float64
    series_resistance_Ohm::Float64
    optical_power_W_A::Float64
    sensitivity_m2_A_W::Float64

    function JunctionDiode(; kind=:led, saturation_current_A=5e-5, emission_coefficient=10,
                           series_resistance_Ohm=0.1, measurement_temperature_K=298.15, optical_power_W_A=0.005,
                           sensitivity_m2_A_W=5e-6)
        if kind ∉ (:led, :photodiode)
            throw(ArgumentError("kind must be :led or :photodiode"))
        end
        saturation_current_A = positive_electrical_parameter(saturation_current_A, :saturation_current_A)
        emission_coefficient = positive_electrical_parameter(emission_coefficient, :emission_coefficient)
        series_resistance_Ohm = ee_nonnegative_parameter(series_resistance_Ohm, :series_resistance_Ohm)
        measurement_temperature_K = positive_electrical_parameter(measurement_temperature_K,
            :measurement_temperature_K)
        optical_power_W_A = ee_nonnegative_parameter(optical_power_W_A, :optical_power_W_A)
        sensitivity_m2_A_W = ee_nonnegative_parameter(sensitivity_m2_A_W, :sensitivity_m2_A_W)
        emission_voltage_V = emission_coefficient * ee_thermal_voltage_V(measurement_temperature_K)
        # SPICE pnjlim의 임계 전압: 이 값보다 큰 Newton 보정은 로그로 줄인다.
        critical_voltage_V = emission_voltage_V * log(emission_voltage_V / (sqrt(2) * saturation_current_A))
        return new(kind, saturation_current_A, emission_voltage_V, critical_voltage_V, series_resistance_Ohm,
            optical_power_W_A, sensitivity_m2_A_W)
    end
end

"""
    LightEmittingDiode(; parameterization=:iv_points, currents_A=(0.0017, 0.003), voltages_V=(0.9, 1.05),
                       saturation_current_A=5e-5, emission_coefficient=10, series_resistance_Ohm=0.1,
                       measurement_temperature_K=298.15, optical_power_W_A=0.005, iv_points_at_terminals=true)

Light-Emitting Diode다. `:iv_points`이면 두 점 (I₁, V₁), (I₂, V₂)에서
N = ((V₁ − V₂)/U_T)/(ln I₁ − ln I₂), I_S = (I₁/(exp(V₁/(N U_T)) − 1) + I₂/(exp(V₂/(N U_T)) − 1))/2다.
`iv_points_at_terminals = true` (기본, Simscape)이면 V는 단자 전압이라 먼저 직렬 저항의 강하를 뺀다 (V − I R_S).
`false`면 V를 접합 전압으로 본다 (예전 Nuri). 근거는 PC 측정 docs/problems/171 11번이다.
`:is_n`이면 I_S와 N을 그대로 쓴다.
"""
function LightEmittingDiode(; parameterization=:iv_points, currents_A=(0.0017, 0.003), voltages_V=(0.9, 1.05),
                            saturation_current_A=5e-5, emission_coefficient=10, series_resistance_Ohm=0.1,
                            measurement_temperature_K=298.15, optical_power_W_A=0.005, iv_points_at_terminals=true)
    if parameterization === :iv_points
        thermal_voltage_V = ee_thermal_voltage_V(measurement_temperature_K)
        first_current_A, second_current_A = currents_A
        first_voltage_V, second_voltage_V = voltages_V
        if first_current_A <= 0 || second_current_A <= first_current_A || second_voltage_V <= first_voltage_V
            throw(ArgumentError("currents_A and voltages_V must be positive and increasing"))
        end
        if iv_points_at_terminals
            first_voltage_V -= first_current_A * series_resistance_Ohm
            second_voltage_V -= second_current_A * series_resistance_Ohm
        end
        emission_coefficient = ((first_voltage_V - second_voltage_V) / thermal_voltage_V) /
            (log(first_current_A) - log(second_current_A))
        emission_voltage_V = emission_coefficient * thermal_voltage_V
        first_estimate_A = first_current_A / (exp(first_voltage_V / emission_voltage_V) - 1)
        second_estimate_A = second_current_A / (exp(second_voltage_V / emission_voltage_V) - 1)
        saturation_current_A = (first_estimate_A + second_estimate_A) / 2
    elseif parameterization !== :is_n
        throw(ArgumentError("parameterization must be :iv_points or :is_n"))
    end
    return JunctionDiode(; kind=:led, saturation_current_A, emission_coefficient, series_resistance_Ohm,
        measurement_temperature_K, optical_power_W_A)
end

"""
    Photodiode(; sensitivity_parameterization=:measured, measured_current_A=25e-6, flux_density_W_m2=5,
               sensitivity_m2_A_W=5e-6, diode_parameterization=:forward_point, forward_current_A=0.1,
               forward_voltage_V=1.3, dark_current_A=5e-9, emission_coefficient=3, series_resistance_Ohm=0.1,
               measurement_temperature_K=298.15, iv_points_at_terminals=true)

Photodiode다. `:measured`이면 S = I_m/Φ_m이다. `:forward_point`이면 N = V₁/(U_T ln(I₁/I_S + 1))이다
(I_S는 암전류). `iv_points_at_terminals = true` (기본, Simscape)이면 V₁은 단자 전압이라 V₁ − I₁ R_S를 쓴다
(docs/problems/171 12번). `:is_n`이면 N을 그대로 쓴다.
"""
function Photodiode(; sensitivity_parameterization=:measured, measured_current_A=25e-6, flux_density_W_m2=5,
                    sensitivity_m2_A_W=5e-6, diode_parameterization=:forward_point, forward_current_A=0.1,
                    forward_voltage_V=1.3, dark_current_A=5e-9, emission_coefficient=3, series_resistance_Ohm=0.1,
                    measurement_temperature_K=298.15, iv_points_at_terminals=true)
    if sensitivity_parameterization === :measured
        measured_current_A = ee_nonnegative_parameter(measured_current_A, :measured_current_A)
        flux_density_W_m2 = positive_electrical_parameter(flux_density_W_m2, :flux_density_W_m2)
        sensitivity_m2_A_W = measured_current_A / flux_density_W_m2
    elseif sensitivity_parameterization !== :per_unit_flux
        throw(ArgumentError("sensitivity_parameterization must be :measured or :per_unit_flux"))
    end
    if diode_parameterization === :forward_point
        dark_current_A = positive_electrical_parameter(dark_current_A, :dark_current_A)
        forward_current_A = positive_electrical_parameter(forward_current_A, :forward_current_A)
        forward_voltage_V = positive_electrical_parameter(forward_voltage_V, :forward_voltage_V)
        thermal_voltage_V = ee_thermal_voltage_V(measurement_temperature_K)
        if iv_points_at_terminals
            forward_voltage_V -= forward_current_A * series_resistance_Ohm
        end
        emission_coefficient = forward_voltage_V / (thermal_voltage_V * log(forward_current_A / dark_current_A + 1))
    elseif diode_parameterization !== :is_n
        throw(ArgumentError("diode_parameterization must be :forward_point or :is_n"))
    end
    return JunctionDiode(; kind=:photodiode, saturation_current_A=dark_current_A, emission_coefficient,
        series_resistance_Ohm, measurement_temperature_K, sensitivity_m2_A_W)
end

port_domains(::JunctionDiode) = (Electrical, Electrical)
component_internals(::JunctionDiode) = 1
component_inputs(component::JunctionDiode) = component.kind === :photodiode ? 1 : 0
component_outputs(component::JunctionDiode) = component.kind === :led ? 1 : 0
is_linear(::JunctionDiode) = false

"""
    junction_current_A(component::JunctionDiode, junction_voltage_V, photocurrent_A)

양극에서 음극으로 흐르는 전류 i = I_S (exp(v_j/(N U_T)) − 1) − I_p [A]와 ∂i/∂v_j [S]를 돌려준다.
"""
@inline function junction_current_A(component::JunctionDiode, junction_voltage_V, photocurrent_A)
    exponential, slope = ee_junction_exponential(junction_voltage_V / component.emission_voltage_V)
    current_A = component.saturation_current_A * (exponential - 1) - photocurrent_A
    conductance_S = component.saturation_current_A * slope / component.emission_voltage_V
    return current_A, conductance_S
end

@inline function junction_photocurrent_A(component::JunctionDiode, view, point)
    if component.kind === :photodiode
        return component.sensitivity_m2_A_W * input(point, view, 1)
    end
    return 0.0
end

@inline function evaluate!(residual, jacobian, component::JunctionDiode, view, point, mode)
    junction_voltage_V = internal(point, view, 1)
    photocurrent_A = junction_photocurrent_A(component, view, point)
    current_A, conductance_S = junction_current_A(component, junction_voltage_V, photocurrent_A)
    # 절점 보존식: + 포트로 i가 들어가 − 포트로 나온다.
    evaluate_through_source!(residual, view, current_A)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, conductance_S)
    # 접합 식: e₊ − e₋ − v_j − R_S i = 0.
    series_resistance_Ohm = component.series_resistance_Ohm
    add_equation!(residual, view, 1, across_difference(point, view) - junction_voltage_V - series_resistance_Ohm * current_A)
    stamp_across_difference!(jacobian, view, 1, 1, 2)
    junction_index = view.internals[1]
    add_jacobian!(jacobian, junction_index, junction_index, -1 - series_resistance_Ohm * conductance_S)
    return nothing
end

@inline function component_outputs!(y, component::JunctionDiode, view, point, mode)
    if component.kind === :led
        current_A, _ = junction_current_A(component, internal(point, view, 1), 0.0)
        y[view.outputs[1]] = component.optical_power_W_A * max(current_A, 0.0)
    end
    return nothing
end

# Newton 보정이 접합 전압을 임계 전압 위로 크게 올리면 로그로 줄인다 (SPICE pnjlim).
@inline function newton_step_scale(component::JunctionDiode, view, point, step)
    emission_voltage_V = component.emission_voltage_V
    old_voltage_V = internal(point, view, 1)
    # Newton은 보정량을 빼므로 음수를 붙인다.
    change_V = -step[view.internals[1]]
    new_voltage_V = old_voltage_V + change_V
    if new_voltage_V <= component.critical_voltage_V || abs(change_V) <= 2 * emission_voltage_V
        return 1.0
    end
    if old_voltage_V > 0
        argument = 1 + change_V / emission_voltage_V
        if argument > 0
            limited_voltage_V = old_voltage_V + emission_voltage_V * log(argument)
        else
            limited_voltage_V = component.critical_voltage_V
        end
    else
        limited_voltage_V = emission_voltage_V * log(new_voltage_V / emission_voltage_V)
    end
    scale = (limited_voltage_V - old_voltage_V) / change_V
    if isfinite(scale) && 0 < scale <= 1
        return scale
    end
    return 1.0
end

const EE_PRESSURE_PORT_DOMAINS = Dict(:gas => Gas, :thermal_liquid => ThermalLiquid, :moist_air => MoistAir,
    :two_phase => TwoPhase, :isothermal_liquid => IsothermalLiquid)

"""
    PressureTransducer(; fluid=:gas, pressure_range_Pa=1e6, operation_mode=:absolute, reference_pressure_Pa=101325,
                       atmospheric_pressure_Pa=101325, full_scale_V=5, output_resistance_Ohm=200, dynamics=false,
                       bandwidth_Hz=5000, initial_pressure_Pa=101325, clamp_before_filter=true)

포트 (A, +, −)이다. A는 `fluid` 분야의 압력 절점 p_A [Pa]다 (유량은 0이다).
측정 압력 p_m은 `:absolute`이면 p_A, `:gauge`이면 p_A − p_atm, `:sealed_gauge`이면 p_A − p_ref다.
`dynamics = true`이면 상태 p_f로 dp_f/dt = 2π f_b (max(p_m, 0) − p_f)를 두고 p_f를 쓴다 (시작값 initial_pressure_Pa).
Simscape처럼 음의 압력을 필터 앞에서 0으로 자른다 (PC 측정 docs/problems/171 13번).
`clamp_before_filter=false`면 예전 Nuri처럼 p_m을 그대로 필터에 넣고 뒤에서만 자른다.
출력 전압 V = V_fs clamp(p/p_range, 0, 1)이고 전기 식은 e₊ − e₋ = V + R_out i다 (i는 + 포트로 들어가는 전류).
"""
struct PressureTransducer <: Component
    fluid::Symbol
    pressure_range_Pa::Float64
    offset_Pa::Float64
    full_scale_V::Float64
    output_resistance_Ohm::Float64
    dynamics::Bool
    bandwidth_Hz::Float64
    initial_pressure_Pa::Float64
    clamp_before_filter::Bool

    function PressureTransducer(; fluid=:gas, pressure_range_Pa=1e6, operation_mode=:absolute,
                                reference_pressure_Pa=101325, atmospheric_pressure_Pa=101325, full_scale_V=5,
                                output_resistance_Ohm=200, dynamics=false, bandwidth_Hz=5000,
                                initial_pressure_Pa=101325, clamp_before_filter=true)
        if !haskey(EE_PRESSURE_PORT_DOMAINS, fluid)
            throw(ArgumentError("fluid must be :gas, :thermal_liquid, :moist_air, :two_phase or :isothermal_liquid"))
        end
        pressure_range_Pa = positive_electrical_parameter(pressure_range_Pa, :pressure_range_Pa)
        if operation_mode === :absolute
            offset_Pa = 0.0
        elseif operation_mode === :gauge
            offset_Pa = positive_electrical_parameter(atmospheric_pressure_Pa, :atmospheric_pressure_Pa)
        elseif operation_mode === :sealed_gauge
            offset_Pa = positive_electrical_parameter(reference_pressure_Pa, :reference_pressure_Pa)
        else
            throw(ArgumentError("operation_mode must be :absolute, :gauge or :sealed_gauge"))
        end
        full_scale_V = positive_electrical_parameter(full_scale_V, :full_scale_V)
        output_resistance_Ohm = ee_nonnegative_parameter(output_resistance_Ohm, :output_resistance_Ohm)
        bandwidth_Hz = positive_electrical_parameter(bandwidth_Hz, :bandwidth_Hz)
        initial_pressure_Pa = finite_electrical_parameter(initial_pressure_Pa, :initial_pressure_Pa)
        return new(fluid, pressure_range_Pa, offset_Pa, full_scale_V, output_resistance_Ohm, Bool(dynamics),
            bandwidth_Hz, initial_pressure_Pa, Bool(clamp_before_filter))
    end
end

port_domains(component::PressureTransducer) = (EE_PRESSURE_PORT_DOMAINS[component.fluid], Electrical, Electrical)
component_internals(::PressureTransducer) = 1
component_states(component::PressureTransducer) = component.dynamics ? 1 : 0
initial_states(component::PressureTransducer) = component.dynamics ? [component.initial_pressure_Pa] : Float64[]
is_linear(::PressureTransducer) = false

"""
    transducer_voltage_V(component::PressureTransducer, pressure_Pa)

측정 압력 p [Pa]에서의 출력 전압 V = V_fs clamp(p/p_range, 0, 1) [V]와 ∂V/∂p를 돌려준다.
"""
@inline function transducer_voltage_V(component::PressureTransducer, pressure_Pa)
    fraction = pressure_Pa / component.pressure_range_Pa
    if fraction <= 0
        return 0.0, 0.0
    elseif fraction >= 1
        return component.full_scale_V, 0.0
    end
    return component.full_scale_V * fraction, component.full_scale_V / component.pressure_range_Pa
end

@inline function evaluate!(residual, jacobian, component::PressureTransducer, view, point, mode)
    if component.dynamics
        measured_Pa = state(point, view, 1)
    else
        measured_Pa = across(point, view, 1) - component.offset_Pa
    end
    voltage_V, slope_V_Pa = transducer_voltage_V(component, measured_Pa)
    current_A = internal(point, view, 1)
    current_index = view.internals[1]
    # 전기 포트는 2, 3번이다. + 포트로 i가 들어가 − 포트로 나온다.
    add_flow!(residual, view, 2, current_A)
    add_flow!(residual, view, 3, -current_A)
    stamp_internal_flow!(jacobian, view, 2, 3, 1, 1.0)
    voltage_difference_V = across(point, view, 2) - across(point, view, 3)
    add_equation!(residual, view, 1, voltage_difference_V - voltage_V - component.output_resistance_Ohm * current_A)
    stamp_across_difference!(jacobian, view, 1, 2, 3)
    add_jacobian!(jacobian, current_index, current_index, -component.output_resistance_Ohm)
    if !component.dynamics
        add_jacobian!(jacobian, current_index, port_node(view, 1), -slope_V_Pa)
    end
    return nothing
end

@inline function state_derivatives!(dx, component::PressureTransducer, view, point, mode)
    if component.dynamics
        measured_Pa = across(point, view, 1) - component.offset_Pa
        if component.clamp_before_filter
            measured_Pa = max(measured_Pa, 0.0)
        end
        filtered_Pa = state(point, view, 1)
        dx[view.states[1]] = 2pi * component.bandwidth_Hz * (measured_Pa - filtered_Pa)
    end
    return nothing
end
