# 작업 308a: 직류 브러시 전동기 (DC Motor, Shunt Motor, Universal Motor, Compound Motor)와 Machine Inertia.
#
# 식 출처는 MathWorks 문서 (ee_lib 원본은 암호화 .sscp)다. 회전자 각속도 ω = ω_R − ω_C는 상태이고, 내부 미지수
# τ는 R 포트에서 부품으로 들어가는 토크다 (C 포트에는 −τ). 회전자 식은 J dω/dt = T_e − B ω + τ다.
# 권선 전류는 상태이며 L di/dt = (전압 식)으로 적분한다. 그래서 대수식은 선형이고, 비선형 항 (k_v i ω 등)은
# 상태 미분식에만 있다.

const EE_RPM_TO_RAD_S = pi / 30

# R 포트 각속도 − C 포트 각속도 = 상태 ω를 묶고, 내부 미지수 τ를 R로 들어가는 토크로 더한다.
@inline function ee_stamp_rotor!(residual, jacobian, view, point, port_C, port_R, k, speed_state)
    torque_N_m = internal(point, view, k)
    add_flow!(residual, view, port_R, torque_N_m)
    add_flow!(residual, view, port_C, -torque_N_m)
    stamp_internal_flow!(jacobian, view, port_R, port_C, k, 1.0)
    relative_speed = across(point, view, port_R) - across(point, view, port_C)
    add_equation!(residual, view, k, relative_speed - state(point, view, speed_state))
    stamp_across_difference!(jacobian, view, k, port_R, port_C)
    return nothing
end

# 회전자 가속도 dω/dt = (T_e − B ω + τ)/J.
@inline function ee_rotor_acceleration(electrical_torque_N_m, speed_rad_s, torque_N_m, inertia_kg_m2, damping)
    return (electrical_torque_N_m - damping * speed_rad_s + torque_N_m) / inertia_kg_m2
end

function ee_positive_parameter(value, name)
    parameter = finite_electrical_parameter(value, name)
    if parameter <= 0
        throw(ArgumentError("$name must be positive"))
    end
    return parameter
end

"""
    dc_motor_stall_parameters(stall_torque_N_m, no_load_speed_rad_s, voltage_V, damping)

Stall torque·no-load speed 매개변수화에서 (R, k)를 구한다. 정지 때 T_s = k V/R이고, 무부하 때
k (V − k ω₀)/R = B ω₀ (전기 토크가 감쇠와 같다)다. 두 식에서 k = V (T_s − B ω₀)/(T_s ω₀), R = k V/T_s.
"""
function dc_motor_stall_parameters(stall_torque_N_m, no_load_speed_rad_s, voltage_V, damping)
    constant = voltage_V * (stall_torque_N_m - damping * no_load_speed_rad_s) / (stall_torque_N_m * no_load_speed_rad_s)
    if constant <= 0
        throw(ArgumentError("stall torque must exceed damping times no-load speed"))
    end
    return constant * voltage_V / stall_torque_N_m, constant
end

"""
    dc_motor_rated_parameters(rated_power_W, rated_speed_rad_s, no_load_speed_rad_s, voltage_V, damping)

Rated load·speed 매개변수화에서 (R, k)를 구한다. 정격 토크 T_r = P_r/ω_r는 축 토크이므로
(k/R)(V − k ω_r) = T_r + B ω_r, 무부하에서 (k/R)(V − k ω₀) = B ω₀다. 두 식을 나누면
k = V (T_r + B ω_r − B ω₀)/(T_r ω₀), R = k (V − k ω_r)/(T_r + B ω_r).
"""
function dc_motor_rated_parameters(rated_power_W, rated_speed_rad_s, no_load_speed_rad_s, voltage_V, damping)
    if rated_speed_rad_s >= no_load_speed_rad_s
        throw(ArgumentError("rated speed must be less than no-load speed"))
    end
    rated_torque_N_m = rated_power_W / rated_speed_rad_s
    constant = voltage_V * (rated_torque_N_m + damping * (rated_speed_rad_s - no_load_speed_rad_s)) /
        (rated_torque_N_m * no_load_speed_rad_s)
    if constant <= 0
        throw(ArgumentError("rated values give a nonpositive back-emf constant"))
    end
    resistance_Ohm = constant * (voltage_V - constant * rated_speed_rad_s) / (rated_torque_N_m + damping * rated_speed_rad_s)
    return resistance_Ohm, constant
end

"""
    dc_motor_rated_current_parameters(rated_power_W, rated_speed_rad_s, no_load_speed_rad_s, voltage_V, no_load_current_A)

Rated load·speed 매개변수화에서 감쇠 대신 무부하 전류 i₀를 줄 때 (R, k, B)를 구한다. 무부하 때 V = R i₀ + k ω₀와
k i₀ = B ω₀, 정격 때 (k/R)(V − k ω_r) = T_r + B ω_r다. 세 식에서 k² 항이 지워져
k = T_r ω₀ V/(T_r ω₀² + i₀ V (ω₀ − ω_r))다.
"""
function dc_motor_rated_current_parameters(rated_power_W, rated_speed_rad_s, no_load_speed_rad_s, voltage_V, no_load_current_A)
    if rated_speed_rad_s >= no_load_speed_rad_s
        throw(ArgumentError("rated speed must be less than no-load speed"))
    elseif no_load_current_A <= 0
        throw(ArgumentError("no_load_current_A must be positive"))
    end
    rated_torque_N_m = rated_power_W / rated_speed_rad_s
    constant = rated_torque_N_m * no_load_speed_rad_s * voltage_V /
        (rated_torque_N_m * no_load_speed_rad_s^2 + no_load_current_A * voltage_V * (no_load_speed_rad_s - rated_speed_rad_s))
    resistance_Ohm = (voltage_V - constant * no_load_speed_rad_s) / no_load_current_A
    return resistance_Ohm, constant, constant * no_load_current_A / no_load_speed_rad_s
end

"""
    EEDCMotor(; field_type=:permanent_magnet, parameterization=:equivalent_circuit, armature_resistance_Ohm=3.9,
              armature_inductance_H=12e-6, constant_spec=:back_emf, back_emf_constant_V_s_rad=0.072e-3·30/π,
              torque_constant_N_m_A=6.876e-4, stall_torque_N_m=0.24e-3, no_load_speed_rad_s=19100·π/30,
              rated_speed_rad_s=15000·π/30, rated_power_W=0.08, rated_voltage_V=1.5, damping_spec=:damping,
              no_load_current_A=0, no_load_voltage_V=1.5, field_resistance_Ohm=100, field_inductance_H=1,
              mutual_inductance_H=0.15, initial_field_current_A=0, initial_armature_current_A=0,
              inertia_kg_m2=1e-9, damping_N_m_s_rad=0, initial_speed_rad_s=0)

Simscape Electrical DC Motor다. 포트는 (+, −, C, R)이고, 권선 계자 (`field_type=:wound`)는 (F+, F−)를 더한다.
상태는 전기자 전류 i_a, (권선 계자) 계자 전류 i_f, 회전자 각속도 ω = ω_R − ω_C다.

- 영구 자석: L_a di_a/dt = v − R_a i_a − k ω, T_e = k i_a (SI 단위에서 k_v = k_t = k).
- 권선 계자: L_f di_f/dt = v_f − R_f i_f, k = L_af i_f, L_a di_a/dt = v − R_a i_a − L_af i_f ω, T_e = L_af i_f i_a.
- 회전자: J dω/dt = T_e − B ω + τ (τ는 R 포트로 들어가는 토크).

매개변수화 (`:equivalent_circuit`, `:stall_torque`, `:rated_load`)는 영구 자석에만 쓴다.
`dc_motor_stall_parameters`, `dc_motor_rated_parameters`를 본다. `damping_spec=:no_load_current`는 등가 회로에서
무부하 전류 i₀ (전압 V_m)로 ω₀ = (V_m − R i₀)/k, B = k i₀/ω₀를 쓴다. `:rated_load`에서는 정격 전압의 무부하 전류를
써서 `dc_motor_rated_current_parameters`로 구한다. 열 포트와 고장은 없다.
"""
struct EEDCMotor <: Component
    wound::Bool
    armature_resistance_Ohm::Float64
    armature_inductance_H::Float64
    constant_V_s_rad::Float64
    field_resistance_Ohm::Float64
    field_inductance_H::Float64
    mutual_inductance_H::Float64
    inertia_kg_m2::Float64
    damping_N_m_s_rad::Float64
    initial_states::Vector{Float64}
end

function EEDCMotor(; field_type=:permanent_magnet, parameterization=:equivalent_circuit, armature_resistance_Ohm=3.9,
        armature_inductance_H=12e-6, constant_spec=:back_emf, back_emf_constant_V_s_rad=0.072e-3 * 30 / pi,
        torque_constant_N_m_A=6.876e-4, stall_torque_N_m=0.24e-3, no_load_speed_rad_s=19100 * EE_RPM_TO_RAD_S,
        rated_speed_rad_s=15000 * EE_RPM_TO_RAD_S, rated_power_W=0.08, rated_voltage_V=1.5, damping_spec=:damping,
        no_load_current_A=0, no_load_voltage_V=1.5, field_resistance_Ohm=100, field_inductance_H=1,
        mutual_inductance_H=0.15, initial_field_current_A=0, initial_armature_current_A=0, inertia_kg_m2=1e-9,
        damping_N_m_s_rad=0, initial_speed_rad_s=0)
    if field_type != :permanent_magnet && field_type != :wound
        throw(ArgumentError("field_type must be :permanent_magnet or :wound"))
    end
    wound = field_type == :wound
    inductance_H = ee_positive_parameter(armature_inductance_H, :armature_inductance_H)
    inertia_kg_m2 = ee_positive_parameter(inertia_kg_m2, :inertia_kg_m2)
    damping = ee_nonnegative_parameter(damping_N_m_s_rad, :damping_N_m_s_rad)
    if damping_spec != :damping && damping_spec != :no_load_current
        throw(ArgumentError("damping_spec must be :damping or :no_load_current"))
    end
    if wound && parameterization != :equivalent_circuit
        throw(ArgumentError("wound field supports only :equivalent_circuit"))
    end
    if damping_spec == :no_load_current && parameterization == :stall_torque
        throw(ArgumentError("damping_spec=:no_load_current needs parameterization=:equivalent_circuit or :rated_load"))
    end
    if parameterization == :equivalent_circuit
        resistance_Ohm = ee_positive_parameter(armature_resistance_Ohm, :armature_resistance_Ohm)
        if constant_spec == :back_emf
            constant = ee_positive_parameter(back_emf_constant_V_s_rad, :back_emf_constant_V_s_rad)
        elseif constant_spec == :torque
            constant = ee_positive_parameter(torque_constant_N_m_A, :torque_constant_N_m_A)
        else
            throw(ArgumentError("constant_spec must be :back_emf or :torque"))
        end
    elseif parameterization == :stall_torque
        resistance_Ohm, constant = dc_motor_stall_parameters(ee_positive_parameter(stall_torque_N_m, :stall_torque_N_m),
            ee_positive_parameter(no_load_speed_rad_s, :no_load_speed_rad_s),
            ee_positive_parameter(rated_voltage_V, :rated_voltage_V), damping)
    elseif parameterization == :rated_load && damping_spec == :no_load_current
        if no_load_voltage_V != rated_voltage_V
            throw(ArgumentError("no_load_voltage_V must equal rated_voltage_V for :rated_load"))
        end
        resistance_Ohm, constant, damping = dc_motor_rated_current_parameters(
            ee_positive_parameter(rated_power_W, :rated_power_W), ee_positive_parameter(rated_speed_rad_s, :rated_speed_rad_s),
            ee_positive_parameter(no_load_speed_rad_s, :no_load_speed_rad_s),
            ee_positive_parameter(rated_voltage_V, :rated_voltage_V), ee_positive_parameter(no_load_current_A, :no_load_current_A))
    elseif parameterization == :rated_load
        resistance_Ohm, constant = dc_motor_rated_parameters(ee_positive_parameter(rated_power_W, :rated_power_W),
            ee_positive_parameter(rated_speed_rad_s, :rated_speed_rad_s),
            ee_positive_parameter(no_load_speed_rad_s, :no_load_speed_rad_s),
            ee_positive_parameter(rated_voltage_V, :rated_voltage_V), damping)
    else
        throw(ArgumentError("parameterization must be :equivalent_circuit, :stall_torque or :rated_load"))
    end
    if damping_spec == :no_load_current && wound
        throw(ArgumentError("damping_spec=:no_load_current needs a permanent magnet field"))
    end
    if damping_spec == :no_load_current && parameterization == :equivalent_circuit
        current_A = ee_nonnegative_parameter(no_load_current_A, :no_load_current_A)
        voltage_V = ee_positive_parameter(no_load_voltage_V, :no_load_voltage_V)
        speed_rad_s = (voltage_V - resistance_Ohm * current_A) / constant
        if speed_rad_s <= 0
            throw(ArgumentError("no-load current is too large for the supply voltage"))
        end
        damping = constant * current_A / speed_rad_s
    end
    field_resistance_Ohm = ee_positive_parameter(field_resistance_Ohm, :field_resistance_Ohm)
    field_inductance_H = ee_positive_parameter(field_inductance_H, :field_inductance_H)
    mutual_inductance_H = ee_positive_parameter(mutual_inductance_H, :mutual_inductance_H)
    armature_A = finite_electrical_parameter(initial_armature_current_A, :initial_armature_current_A)
    speed = finite_electrical_parameter(initial_speed_rad_s, :initial_speed_rad_s)
    if wound
        field_A = finite_electrical_parameter(initial_field_current_A, :initial_field_current_A)
        states = [armature_A, field_A, speed]
    else
        states = [armature_A, speed]
    end
    return EEDCMotor(wound, resistance_Ohm, inductance_H, constant, field_resistance_Ohm, field_inductance_H,
        mutual_inductance_H, inertia_kg_m2, damping, states)
end

function port_domains(component::EEDCMotor)
    if component.wound
        return (Electrical, Electrical, MechanicalRotational, MechanicalRotational, Electrical, Electrical)
    end
    return (Electrical, Electrical, MechanicalRotational, MechanicalRotational)
end
component_states(component::EEDCMotor) = component.wound ? 3 : 2
component_internals(::EEDCMotor) = 1
momentum_states(component::EEDCMotor) = (component_states(component),)
initial_states(component::EEDCMotor) = copy(component.initial_states)

@inline function evaluate!(residual, jacobian, component::EEDCMotor, view, point, mode)
    armature_A = state(point, view, 1)
    add_flow!(residual, view, 1, armature_A)
    add_flow!(residual, view, 2, -armature_A)
    if component.wound
        field_A = state(point, view, 2)
        add_flow!(residual, view, 5, field_A)
        add_flow!(residual, view, 6, -field_A)
    end
    return ee_stamp_rotor!(residual, jacobian, view, point, 3, 4, 1, component_states(component))
end

@inline function state_derivatives!(dx, component::EEDCMotor, view, point, mode)
    armature_A = state(point, view, 1)
    speed_index = component_states(component)
    speed_rad_s = state(point, view, speed_index)
    if component.wound
        field_A = state(point, view, 2)
        constant = component.mutual_inductance_H * field_A
        field_V = across(point, view, 5) - across(point, view, 6)
        dx[view.states[2]] = (field_V - component.field_resistance_Ohm * field_A) / component.field_inductance_H
    else
        constant = component.constant_V_s_rad
    end
    voltage_V = across_difference(point, view)
    dx[view.states[1]] = (voltage_V - component.armature_resistance_Ohm * armature_A - constant * speed_rad_s) /
        component.armature_inductance_H
    dx[view.states[speed_index]] = ee_rotor_acceleration(constant * armature_A, speed_rad_s, internal(point, view, 1),
        component.inertia_kg_m2, component.damping_N_m_s_rad)
    return nothing
end

"""
    shunt_motor_rated_parameters(rated_power_W, rated_speed_rad_s, no_load_speed_rad_s, voltage_V, starting_current_A)

Shunt Motor 정격값 매개변수화에서 (R_a, R_f, L_af)를 구한다. 정상 상태 T = L_af/(R_a R_f) (1 − L_af ω/R_f) V²이고
무부하 속도에서 T = 0이므로 L_af/R_f = 1/ω₀다. 정격 토크 T_r = P_r/ω_r에서 R_a = V² (1 − ω_r/ω₀)/(ω₀ T_r)다.
시동 전류 I_s = V/R_a + V/R_f에서 R_f를 구한다.
"""
function shunt_motor_rated_parameters(rated_power_W, rated_speed_rad_s, no_load_speed_rad_s, voltage_V,
        starting_current_A)
    if rated_speed_rad_s >= no_load_speed_rad_s
        throw(ArgumentError("rated speed must be less than no-load speed"))
    end
    rated_torque_N_m = rated_power_W / rated_speed_rad_s
    armature_Ohm = voltage_V^2 * (1 - rated_speed_rad_s / no_load_speed_rad_s) / (no_load_speed_rad_s * rated_torque_N_m)
    field_conductance_S = starting_current_A / voltage_V - 1 / armature_Ohm
    if field_conductance_S <= 0
        throw(ArgumentError("starting current must exceed the armature current V/Ra"))
    end
    field_Ohm = 1 / field_conductance_S
    return armature_Ohm, field_Ohm, field_Ohm / no_load_speed_rad_s
end

"""
    ShuntMotor(; parameterization=:equivalent_circuit, armature_resistance_Ohm=110, field_resistance_Ohm=2500,
               back_emf_constant_H=5.11, armature_inductance_H=0.1, field_inductance_H=0.1,
               no_load_speed_rad_s=4600·π/30, rated_speed_rad_s=4000·π/30, rated_power_W=50, rated_voltage_V=220,
               starting_current_A=2.09, inertia_kg_m2=2e-4, damping_N_m_s_rad=1e-6, initial_speed_rad_s=0,
               initial_armature_current_A=0, initial_field_current_A=0)

Simscape Electrical Shunt Motor다. 포트 (+, −, C, R). 전기자와 계자가 단자 전압 v에 병렬이다.
상태는 i_a, i_f, ω이고 단자 전류는 i_a + i_f다.

- L_a di_a/dt = v − R_a i_a − L_af i_f ω, L_f di_f/dt = v − R_f i_f.
- T_e = L_af i_f i_a, J dω/dt = T_e − B ω + τ.

`parameterization=:rated`는 `shunt_motor_rated_parameters`로 R_a, R_f, L_af를 구한다. 문서는 L_a, L_f가 0이어도
된다고 하지만 이 블록은 양수만 받는다 (전류가 상태다). 열 포트는 없다.
"""
struct ShuntMotor <: Component
    armature_resistance_Ohm::Float64
    field_resistance_Ohm::Float64
    back_emf_constant_H::Float64
    armature_inductance_H::Float64
    field_inductance_H::Float64
    inertia_kg_m2::Float64
    damping_N_m_s_rad::Float64
    initial_states::Vector{Float64}
end

function ShuntMotor(; parameterization=:equivalent_circuit, armature_resistance_Ohm=110, field_resistance_Ohm=2500,
        back_emf_constant_H=5.11, armature_inductance_H=0.1, field_inductance_H=0.1,
        no_load_speed_rad_s=4600 * EE_RPM_TO_RAD_S, rated_speed_rad_s=4000 * EE_RPM_TO_RAD_S, rated_power_W=50,
        rated_voltage_V=220, starting_current_A=2.09, inertia_kg_m2=2e-4, damping_N_m_s_rad=1e-6,
        initial_speed_rad_s=0, initial_armature_current_A=0, initial_field_current_A=0)
    if parameterization == :equivalent_circuit
        armature_Ohm = ee_positive_parameter(armature_resistance_Ohm, :armature_resistance_Ohm)
        field_Ohm = ee_positive_parameter(field_resistance_Ohm, :field_resistance_Ohm)
        constant_H = ee_positive_parameter(back_emf_constant_H, :back_emf_constant_H)
    elseif parameterization == :rated
        armature_Ohm, field_Ohm, constant_H = shunt_motor_rated_parameters(
            ee_positive_parameter(rated_power_W, :rated_power_W),
            ee_positive_parameter(rated_speed_rad_s, :rated_speed_rad_s),
            ee_positive_parameter(no_load_speed_rad_s, :no_load_speed_rad_s),
            ee_positive_parameter(rated_voltage_V, :rated_voltage_V),
            ee_positive_parameter(starting_current_A, :starting_current_A))
    else
        throw(ArgumentError("parameterization must be :equivalent_circuit or :rated"))
    end
    states = [finite_electrical_parameter(initial_armature_current_A, :initial_armature_current_A),
        finite_electrical_parameter(initial_field_current_A, :initial_field_current_A),
        finite_electrical_parameter(initial_speed_rad_s, :initial_speed_rad_s)]
    return ShuntMotor(armature_Ohm, field_Ohm, constant_H,
        ee_positive_parameter(armature_inductance_H, :armature_inductance_H),
        ee_positive_parameter(field_inductance_H, :field_inductance_H),
        ee_positive_parameter(inertia_kg_m2, :inertia_kg_m2),
        ee_nonnegative_parameter(damping_N_m_s_rad, :damping_N_m_s_rad), states)
end

port_domains(::ShuntMotor) = (Electrical, Electrical, MechanicalRotational, MechanicalRotational)
component_states(::ShuntMotor) = 3
component_internals(::ShuntMotor) = 1
momentum_states(::ShuntMotor) = (3,)
initial_states(component::ShuntMotor) = copy(component.initial_states)

@inline function evaluate!(residual, jacobian, ::ShuntMotor, view, point, mode)
    current_A = state(point, view, 1) + state(point, view, 2)
    add_flow!(residual, view, 1, current_A)
    add_flow!(residual, view, 2, -current_A)
    return ee_stamp_rotor!(residual, jacobian, view, point, 3, 4, 1, 3)
end

@inline function state_derivatives!(dx, component::ShuntMotor, view, point, mode)
    armature_A = state(point, view, 1)
    field_A = state(point, view, 2)
    speed_rad_s = state(point, view, 3)
    voltage_V = across_difference(point, view)
    flux = component.back_emf_constant_H * field_A
    dx[view.states[1]] = (voltage_V - component.armature_resistance_Ohm * armature_A - flux * speed_rad_s) /
        component.armature_inductance_H
    dx[view.states[2]] = (voltage_V - component.field_resistance_Ohm * field_A) / component.field_inductance_H
    dx[view.states[3]] = ee_rotor_acceleration(flux * armature_A, speed_rad_s, internal(point, view, 1),
        component.inertia_kg_m2, component.damping_N_m_s_rad)
    return nothing
end

"""
    universal_motor_parameters(parameterization, rated_power_W, rated_speed_rad_s, voltage_V, maximum_torque_N_m,
                               electrical_power_W)

Universal Motor 직류 정격값에서 (R, L_af)를 구한다. 정상 상태 T = L_af (V/(R + L_af ω))²이다.

- `:maximum_torque`: 시동 토크 T_max = L_af V²/R², 정격 토크 T_r = P_r/ω_r에서
  √L_af = V (1 − √(T_r/T_max))/(ω_r √T_r), R = V √(L_af/T_max).
- `:electrical_power`: 정격 입력 전력 P_e = V i에서 i = P_e/V, L_af = T_r/i², R = V/i − L_af ω_r.
"""
function universal_motor_parameters(parameterization, rated_power_W, rated_speed_rad_s, voltage_V, maximum_torque_N_m,
        electrical_power_W)
    rated_torque_N_m = rated_power_W / rated_speed_rad_s
    if parameterization == :maximum_torque
        if rated_torque_N_m >= maximum_torque_N_m
            throw(ArgumentError("maximum torque must exceed rated torque"))
        end
        root = voltage_V * (1 - sqrt(rated_torque_N_m / maximum_torque_N_m)) / (rated_speed_rad_s * sqrt(rated_torque_N_m))
        constant_H = root^2
        return voltage_V * sqrt(constant_H / maximum_torque_N_m), constant_H
    end
    if electrical_power_W <= rated_power_W
        throw(ArgumentError("electrical power must exceed rated mechanical power"))
    end
    current_A = electrical_power_W / voltage_V
    constant_H = rated_torque_N_m / current_A^2
    return voltage_V / current_A - constant_H * rated_speed_rad_s, constant_H
end

"""
    UniversalMotor(; parameterization=:maximum_torque, resistance_Ohm=132.8, back_emf_constant_H=0.1722,
                   inductance_H=0.525, rated_speed_rad_s=6500·π/30, rated_power_W=75, rated_voltage_V=200,
                   maximum_torque_N_m=0.39, electrical_power_W=160, inertia_kg_m2=2e-4, damping_N_m_s_rad=1e-6,
                   initial_speed_rad_s=0, initial_current_A=0)

Simscape Electrical Universal Motor (직권 전동기)다. 포트 (+, −, C, R). 전기자와 계자가 직렬이며 R, L은 합이다.
상태는 i, ω다.

- L di/dt = v − R i − L_af i ω, T_e = L_af i², J dω/dt = T_e − B ω + τ.

`parameterization`은 `:equivalent_circuit`, `:maximum_torque` (기본), `:electrical_power`다
(`universal_motor_parameters`). 교류 정격값 매개변수화와 열 포트는 없다.
"""
struct UniversalMotor <: Component
    resistance_Ohm::Float64
    back_emf_constant_H::Float64
    inductance_H::Float64
    inertia_kg_m2::Float64
    damping_N_m_s_rad::Float64
    initial_states::Vector{Float64}
end

function UniversalMotor(; parameterization=:maximum_torque, resistance_Ohm=132.8, back_emf_constant_H=0.1722,
        inductance_H=0.525, rated_speed_rad_s=6500 * EE_RPM_TO_RAD_S, rated_power_W=75, rated_voltage_V=200,
        maximum_torque_N_m=0.39, electrical_power_W=160, inertia_kg_m2=2e-4, damping_N_m_s_rad=1e-6,
        initial_speed_rad_s=0, initial_current_A=0)
    if parameterization == :equivalent_circuit
        resistance = ee_positive_parameter(resistance_Ohm, :resistance_Ohm)
        constant_H = ee_positive_parameter(back_emf_constant_H, :back_emf_constant_H)
    elseif parameterization == :maximum_torque || parameterization == :electrical_power
        resistance, constant_H = universal_motor_parameters(parameterization,
            ee_positive_parameter(rated_power_W, :rated_power_W),
            ee_positive_parameter(rated_speed_rad_s, :rated_speed_rad_s),
            ee_positive_parameter(rated_voltage_V, :rated_voltage_V),
            ee_positive_parameter(maximum_torque_N_m, :maximum_torque_N_m),
            ee_positive_parameter(electrical_power_W, :electrical_power_W))
        if resistance <= 0
            throw(ArgumentError("rated values give a nonpositive resistance"))
        end
    else
        throw(ArgumentError("parameterization must be :equivalent_circuit, :maximum_torque or :electrical_power"))
    end
    states = [finite_electrical_parameter(initial_current_A, :initial_current_A),
        finite_electrical_parameter(initial_speed_rad_s, :initial_speed_rad_s)]
    return UniversalMotor(resistance, constant_H, ee_positive_parameter(inductance_H, :inductance_H),
        ee_positive_parameter(inertia_kg_m2, :inertia_kg_m2),
        ee_nonnegative_parameter(damping_N_m_s_rad, :damping_N_m_s_rad), states)
end

port_domains(::UniversalMotor) = (Electrical, Electrical, MechanicalRotational, MechanicalRotational)
component_states(::UniversalMotor) = 2
component_internals(::UniversalMotor) = 1
momentum_states(::UniversalMotor) = (2,)
initial_states(component::UniversalMotor) = copy(component.initial_states)

@inline function evaluate!(residual, jacobian, ::UniversalMotor, view, point, mode)
    current_A = state(point, view, 1)
    add_flow!(residual, view, 1, current_A)
    add_flow!(residual, view, 2, -current_A)
    return ee_stamp_rotor!(residual, jacobian, view, point, 3, 4, 1, 2)
end

@inline function state_derivatives!(dx, component::UniversalMotor, view, point, mode)
    current_A = state(point, view, 1)
    speed_rad_s = state(point, view, 2)
    flux = component.back_emf_constant_H * current_A
    dx[view.states[1]] = (across_difference(point, view) - component.resistance_Ohm * current_A - flux * speed_rad_s) /
        component.inductance_H
    dx[view.states[2]] = ee_rotor_acceleration(flux * current_A, speed_rad_s, internal(point, view, 1),
        component.inertia_kg_m2, component.damping_N_m_s_rad)
    return nothing
end

"""
    CompoundMotor(; topology=:long_shunt, polarity=:cumulative, armature_resistance_Ohm=1.68,
                  series_resistance_Ohm=1.68, shunt_resistance_Ohm=303, series_constant_H=0.69, shunt_constant_H=0.64,
                  series_inductance_H=0.9, shunt_inductance_H=0.85, coupling=0.8, inertia_kg_m2=1e-4,
                  damping_N_m_s_rad=1e-6, initial_speed_rad_s=0, initial_series_current_A=0, initial_shunt_current_A=0)

Simscape Electrical Compound Motor다. 포트 (+, −, C, R). 상태는 직권 계자 전류 i_s, 분권 계자 전류 i_p, ω다.
상호 인덕턴스 L_sp = σ k_sp √(L_s L_p), 역기전력 상수 k_v = L_sa i_s + σ L_pa i_p (σ = +1 cumulative, −1 differential).

- V_s = R_s i_s + L_s di_s/dt + L_sp di_p/dt, V_p = R_p i_p + L_p di_p/dt + L_sp di_s/dt.
- Long-shunt: V = V_p, V_p = k_v ω + R_a i_a + V_s, i = i_s + i_p, i_a = i_s.
- Short-shunt: V = V_s + V_p, V_p = k_v ω + R_a i_a, i = i_s, i_a = i_s − i_p.
- T_e = k_v i_a, J dω/dt = T_e − B ω + τ.

인덕턴스 행렬 [L_s L_sp; L_sp L_p]을 풀어 두 전류 미분을 얻는다. 전기자 인덕턴스는 문서 식에 없다.
데이터시트 매개변수화, 열 포트, 고장은 없다.
"""
struct CompoundMotor <: Component
    long_shunt::Bool
    armature_resistance_Ohm::Float64
    series_resistance_Ohm::Float64
    shunt_resistance_Ohm::Float64
    series_constant_H::Float64
    shunt_constant_H::Float64
    series_inductance_H::Float64
    shunt_inductance_H::Float64
    mutual_inductance_H::Float64
    inertia_kg_m2::Float64
    damping_N_m_s_rad::Float64
    initial_states::Vector{Float64}
end

function CompoundMotor(; topology=:long_shunt, polarity=:cumulative, armature_resistance_Ohm=1.68,
        series_resistance_Ohm=1.68, shunt_resistance_Ohm=303, series_constant_H=0.69, shunt_constant_H=0.64,
        series_inductance_H=0.9, shunt_inductance_H=0.85, coupling=0.8, inertia_kg_m2=1e-4, damping_N_m_s_rad=1e-6,
        initial_speed_rad_s=0, initial_series_current_A=0, initial_shunt_current_A=0)
    if topology != :long_shunt && topology != :short_shunt
        throw(ArgumentError("topology must be :long_shunt or :short_shunt"))
    end
    if polarity == :cumulative
        sign = 1.0
    elseif polarity == :differential
        sign = -1.0
    else
        throw(ArgumentError("polarity must be :cumulative or :differential"))
    end
    coupling = ee_nonnegative_parameter(coupling, :coupling)
    if coupling >= 1
        throw(ArgumentError("coupling must be less than 1"))
    end
    series_H = ee_positive_parameter(series_inductance_H, :series_inductance_H)
    shunt_H = ee_positive_parameter(shunt_inductance_H, :shunt_inductance_H)
    states = [finite_electrical_parameter(initial_series_current_A, :initial_series_current_A),
        finite_electrical_parameter(initial_shunt_current_A, :initial_shunt_current_A),
        finite_electrical_parameter(initial_speed_rad_s, :initial_speed_rad_s)]
    return CompoundMotor(topology == :long_shunt,
        ee_nonnegative_parameter(armature_resistance_Ohm, :armature_resistance_Ohm),
        ee_nonnegative_parameter(series_resistance_Ohm, :series_resistance_Ohm),
        ee_positive_parameter(shunt_resistance_Ohm, :shunt_resistance_Ohm),
        ee_nonnegative_parameter(series_constant_H, :series_constant_H),
        sign * ee_nonnegative_parameter(shunt_constant_H, :shunt_constant_H), series_H, shunt_H,
        sign * coupling * sqrt(series_H * shunt_H), ee_positive_parameter(inertia_kg_m2, :inertia_kg_m2),
        ee_nonnegative_parameter(damping_N_m_s_rad, :damping_N_m_s_rad), states)
end

port_domains(::CompoundMotor) = (Electrical, Electrical, MechanicalRotational, MechanicalRotational)
component_states(::CompoundMotor) = 3
component_internals(::CompoundMotor) = 1
momentum_states(::CompoundMotor) = (3,)
initial_states(component::CompoundMotor) = copy(component.initial_states)

@inline function evaluate!(residual, jacobian, component::CompoundMotor, view, point, mode)
    if component.long_shunt
        current_A = state(point, view, 1) + state(point, view, 2)
    else
        current_A = state(point, view, 1)
    end
    add_flow!(residual, view, 1, current_A)
    add_flow!(residual, view, 2, -current_A)
    return ee_stamp_rotor!(residual, jacobian, view, point, 3, 4, 1, 3)
end

@inline function state_derivatives!(dx, component::CompoundMotor, view, point, mode)
    series_A = state(point, view, 1)
    shunt_A = state(point, view, 2)
    speed_rad_s = state(point, view, 3)
    voltage_V = across_difference(point, view)
    constant = component.series_constant_H * series_A + component.shunt_constant_H * shunt_A
    emf_V = constant * speed_rad_s
    if component.long_shunt
        armature_A = series_A
        # L_s di_s + L_sp di_p = V − k_v ω − (R_a + R_s) i_s, L_p di_p + L_sp di_s = V − R_p i_p.
        series_drive_V = voltage_V - emf_V - (component.armature_resistance_Ohm + component.series_resistance_Ohm) * series_A
        shunt_drive_V = voltage_V - component.shunt_resistance_Ohm * shunt_A
    else
        armature_A = series_A - shunt_A
        shunt_V = emf_V + component.armature_resistance_Ohm * armature_A
        series_drive_V = voltage_V - shunt_V - component.series_resistance_Ohm * series_A
        shunt_drive_V = shunt_V - component.shunt_resistance_Ohm * shunt_A
    end
    series_H = component.series_inductance_H
    shunt_H = component.shunt_inductance_H
    mutual_H = component.mutual_inductance_H
    determinant_H2 = series_H * shunt_H - mutual_H^2
    dx[view.states[1]] = (shunt_H * series_drive_V - mutual_H * shunt_drive_V) / determinant_H2
    dx[view.states[2]] = (series_H * shunt_drive_V - mutual_H * series_drive_V) / determinant_H2
    dx[view.states[3]] = ee_rotor_acceleration(constant * armature_A, speed_rad_s, internal(point, view, 1),
        component.inertia_kg_m2, component.damping_N_m_s_rad)
    return nothing
end

"""
    MachineInertia(; inertia_spec=:inertia_constant, rated_apparent_power_VA=555e6, rated_frequency_Hz=60,
                   pole_pairs=1, inertia_constant_s=3.525, inertia_kg_m2=27548, damping_spec=:per_unit,
                   per_unit_damping=0.01, damping_N_m_s_rad=39.0509, initialization=:electrical,
                   initial_electrical_frequency_Hz=60, initial_mechanical_frequency_Hz=60)

Simscape Electrical Machine Inertia다. 포트는 R 하나이고 기준 (각속도 0)에 내부로 연결된다.
상태 ω = ω_R이고 J dω/dt = τ − D ω (τ는 R 포트로 들어가는 토크)다.

- ω_base = 2π F_rated/N, T_base = S_rated/ω_base, D_base = T_base/ω_base.
- `inertia_spec=:inertia_constant`: J = 2 H S_rated/ω_base². `:inertia`: J를 그대로 쓴다.
- `damping_spec=:per_unit`: D = D_pu D_base. `:si`: D를 그대로 쓴다.
- 처음 ω는 2π f_e/N (`initialization=:electrical`) 또는 2π f_m (`:mechanical`)이다.
"""
struct MachineInertia <: Component
    inertia_kg_m2::Float64
    damping_N_m_s_rad::Float64
    initial_speed_rad_s::Float64
end

function MachineInertia(; inertia_spec=:inertia_constant, rated_apparent_power_VA=555e6, rated_frequency_Hz=60,
        pole_pairs=1, inertia_constant_s=3.525, inertia_kg_m2=27548, damping_spec=:per_unit, per_unit_damping=0.01,
        damping_N_m_s_rad=39.0509, initialization=:electrical, initial_electrical_frequency_Hz=60,
        initial_mechanical_frequency_Hz=60)
    if pole_pairs < 1
        throw(ArgumentError("pole_pairs must be at least 1"))
    end
    base_speed_rad_s = 2pi * ee_positive_parameter(rated_frequency_Hz, :rated_frequency_Hz) / pole_pairs
    power_VA = ee_positive_parameter(rated_apparent_power_VA, :rated_apparent_power_VA)
    base_damping = power_VA / base_speed_rad_s^2
    if inertia_spec == :inertia_constant
        inertia = 2 * ee_positive_parameter(inertia_constant_s, :inertia_constant_s) * power_VA / base_speed_rad_s^2
    elseif inertia_spec == :inertia
        inertia = ee_positive_parameter(inertia_kg_m2, :inertia_kg_m2)
    else
        throw(ArgumentError("inertia_spec must be :inertia_constant or :inertia"))
    end
    if damping_spec == :per_unit
        damping = ee_nonnegative_parameter(per_unit_damping, :per_unit_damping) * base_damping
    elseif damping_spec == :si
        damping = ee_nonnegative_parameter(damping_N_m_s_rad, :damping_N_m_s_rad)
    else
        throw(ArgumentError("damping_spec must be :per_unit or :si"))
    end
    if initialization == :electrical
        speed = 2pi * finite_electrical_parameter(initial_electrical_frequency_Hz, :initial_electrical_frequency_Hz) /
            pole_pairs
    elseif initialization == :mechanical
        speed = 2pi * finite_electrical_parameter(initial_mechanical_frequency_Hz, :initial_mechanical_frequency_Hz)
    else
        throw(ArgumentError("initialization must be :electrical or :mechanical"))
    end
    return MachineInertia(inertia, damping, speed)
end

port_domains(::MachineInertia) = (MechanicalRotational,)
component_states(::MachineInertia) = 1
component_internals(::MachineInertia) = 1
momentum_states(::MachineInertia) = (1,)
initial_states(component::MachineInertia) = [component.initial_speed_rad_s]

@inline function evaluate!(residual, jacobian, ::MachineInertia, view, point, mode)
    torque_N_m = internal(point, view, 1)
    add_flow!(residual, view, 1, torque_N_m)
    add_jacobian!(jacobian, port_node(view, 1), view.internals[1], 1.0)
    add_equation!(residual, view, 1, across(point, view, 1) - state(point, view, 1))
    add_jacobian!(jacobian, view.internals[1], port_node(view, 1), 1.0)
    return nothing
end

@inline function state_derivatives!(dx, component::MachineInertia, view, point, mode)
    speed_rad_s = state(point, view, 1)
    dx[view.states[1]] = ee_rotor_acceleration(0.0, speed_rad_s, internal(point, view, 1), component.inertia_kg_m2,
        component.damping_N_m_s_rad)
    return nothing
end
