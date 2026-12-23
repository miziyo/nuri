# 작업 310s: Machine Mechanical Power.
#
# 식 출처는 MathWorks 문서 (machinemechanicalpower)다. 블록은 기계의 관성 J와 감쇠 D를 품고, 입력 전력 P를 현재 속도로
# 나눈 토크를 관성에 건다. 토크 크기는 최대 토크 (정격 토크 × 비)로 자른다.

"""
    MachineMechanicalPower(; convention=:generator, rated_power_VA=555e6, rated_frequency_Hz=60, pole_pairs=1,
                           input_unit=:si, peak_torque_ratio=2, inertia=:constant, inertia_constant_s=3.525,
                           inertia_kg_m2=27548, damping=:per_unit, damping_pu=0.01, damping_N_m_s_rad=39.0509,
                           initialization=:electrical, initial_electrical_frequency_Hz=60,
                           initial_mechanical_frequency_Hz=60, block_negative_power=true)

기계 축에 기계 전력을 넣거나 빼는 블록이다. 포트 (R, C)는 회전 기계 포트, 입력 1은 전력 P [W] (`input_unit=:si`) 또는
[pu] (`:per_unit`, P = pu S_rated)다. 상태는 상대 각속도 ω = ω_R − ω_C, 내부 미지수는 축 토크 τ (R → C)다.

    ω_base = 2π F_rated/N,   T_base = S_rated/ω_base,   D_base = T_base/ω_base,   T_pk = 비 × T_base
    J = 2 H S_rated/ω_base² (`inertia=:constant`) 또는 주어진 J,   D = D_pu D_base 또는 주어진 D
    T_m = s P/ω  (|P| < T_pk |ω|),  아니면 s T_pk sign(P) sign(ω)  (ω = 0이면 sign(ω) = 1)
    J dω/dt = T_m − D ω + τ

`block_negative_power=true` (기본, Simscape, docs/problems/173 22번)면 P < 0일 때 T_m = 0이다 (관례와 상관없다).
`false`면 예전처럼 음수 전력도 토크로 바꾼다.

s는 발전기 관례 (입력 = 기계로 들어가는 전력) +1, 전동기 관례 (입력 = 기계가 내는 전력) −1이다. 처음 속도는
2π f_e/N (`initialization=:electrical`) 또는 2π f_m (`:mechanical`)이다.
"""
struct MachineMechanicalPower <: Component
    convention_sign::Float64
    input_scale_W::Float64
    peak_torque_N_m::Float64
    inertia_kg_m2::Float64
    damping_N_m_s_rad::Float64
    initial_speed_rad_s::Float64
    block_negative_power::Bool
end

function MachineMechanicalPower(; convention=:generator, rated_power_VA=555e6, rated_frequency_Hz=60, pole_pairs=1,
                                input_unit=:si, peak_torque_ratio=2, inertia=:constant, inertia_constant_s=3.525,
                                inertia_kg_m2=27548, damping=:per_unit, damping_pu=0.01, damping_N_m_s_rad=39.0509,
                                initialization=:electrical, initial_electrical_frequency_Hz=60,
                                initial_mechanical_frequency_Hz=60, block_negative_power=true)
    if convention === :generator
        convention_sign = 1.0
    elseif convention === :motor
        convention_sign = -1.0
    else
        throw(ArgumentError("convention must be :generator or :motor"))
    end
    rated_VA = ee_positive_parameter(rated_power_VA, :rated_power_VA)
    pole_pairs = ee_positive_parameter(pole_pairs, :pole_pairs)
    base_speed_rad_s = 2 * pi * ee_positive_parameter(rated_frequency_Hz, :rated_frequency_Hz) / pole_pairs
    base_torque_N_m = rated_VA / base_speed_rad_s
    if input_unit === :si
        input_scale_W = 1.0
    elseif input_unit === :per_unit
        input_scale_W = rated_VA
    else
        throw(ArgumentError("input_unit must be :si or :per_unit"))
    end
    if inertia === :constant
        inertia_kg_m2 = 2 * ee_positive_parameter(inertia_constant_s, :inertia_constant_s) * rated_VA /
            base_speed_rad_s^2
    elseif inertia === :actual
        inertia_kg_m2 = ee_positive_parameter(inertia_kg_m2, :inertia_kg_m2)
    else
        throw(ArgumentError("inertia must be :constant or :actual"))
    end
    if damping === :per_unit
        damping_N_m_s_rad = ee_nonnegative_parameter(damping_pu, :damping_pu) * base_torque_N_m / base_speed_rad_s
    elseif damping === :si
        damping_N_m_s_rad = ee_nonnegative_parameter(damping_N_m_s_rad, :damping_N_m_s_rad)
    else
        throw(ArgumentError("damping must be :per_unit or :si"))
    end
    if initialization === :electrical
        initial_speed_rad_s = 2 * pi * finite_electrical_parameter(initial_electrical_frequency_Hz,
            :initial_electrical_frequency_Hz) / pole_pairs
    elseif initialization === :mechanical
        initial_speed_rad_s = 2 * pi * finite_electrical_parameter(initial_mechanical_frequency_Hz,
            :initial_mechanical_frequency_Hz)
    else
        throw(ArgumentError("initialization must be :electrical or :mechanical"))
    end
    peak_torque_N_m = ee_positive_parameter(peak_torque_ratio, :peak_torque_ratio) * base_torque_N_m
    return MachineMechanicalPower(convention_sign, input_scale_W, peak_torque_N_m, inertia_kg_m2, damping_N_m_s_rad,
        initial_speed_rad_s, Bool(block_negative_power))
end

port_domains(::MachineMechanicalPower) = (MechanicalRotational, MechanicalRotational)
component_inputs(::MachineMechanicalPower) = 1
component_states(::MachineMechanicalPower) = 1
component_internals(::MachineMechanicalPower) = 1
initial_states(component::MachineMechanicalPower) = [component.initial_speed_rad_s]

"""
    machine_mechanical_torque_N_m(component::MachineMechanicalPower, power_W, speed_rad_s)

전력 P [W]와 속도 ω [rad/s]에서 관성에 거는 토크 T_m = s P/ω [N·m]다. |P/ω| ≥ T_pk이면 s T_pk sign(P) sign(ω)다.
"""
function machine_mechanical_torque_N_m(component::MachineMechanicalPower, power_W, speed_rad_s)
    if component.block_negative_power && power_W < 0
        return 0.0
    end
    peak_N_m = component.peak_torque_N_m
    if abs(power_W) < peak_N_m * abs(speed_rad_s)
        return component.convention_sign * power_W / speed_rad_s
    end
    direction = speed_rad_s < 0 ? -1.0 : 1.0
    return component.convention_sign * peak_N_m * sign(power_W) * direction
end

@inline function evaluate!(residual, jacobian, component::MachineMechanicalPower, view, point, mode)
    ee_stamp_rotor!(residual, jacobian, view, point, 2, 1, 1, 1)
    return nothing
end

@inline function state_derivatives!(dx, component::MachineMechanicalPower, view, point, mode)
    speed_rad_s = state(point, view, 1)
    power_W = component.input_scale_W * input(point, view, 1)
    torque_N_m = machine_mechanical_torque_N_m(component, power_W, speed_rad_s)
    dx[view.states[1]] = ee_rotor_acceleration(torque_N_m, speed_rad_s, internal(point, view, 1),
        component.inertia_kg_m2, component.damping_N_m_s_rad)
    return nothing
end
