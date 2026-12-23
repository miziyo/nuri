# 작업 312k: Simplified Induction Motor.
#
# 식 출처: PC Simscape 측정 (docs/problems/312k-pc-probe.md 3절, 블록 원본은 열지 않음)과 MathWorks 문서의 기본값.
# 전기 단자가 없다. 전원은 매개변수 (선간 실효값 V, 주파수 w)다. 전기 쪽은 상마다 정상 상태 등가 회로이고
# 상태는 회전자 각속도 ω = ω_R − ω_C 하나다.

"""
    SimplifiedInductionMotor(; parameterization=:ratings, rated_power_W=825, rated_speed_rpm=3500,
        rated_voltage_V=200, rated_frequency_Hz=60, rated_current_A=2.7, resistance_source=:efficiency,
        efficiency_percent=95, power_factor=0.93, measured_stator_resistance_Ohm=1, pole_pairs=1, phases=3,
        connection=:delta, supply_voltage_V=200, supply_frequency_Hz=60, stator_resistance_Ohm=1,
        rotor_resistance_Ohm=1, stator_inductance_H=0.02, rotor_inductance_H=0.02, magnetizing_inductance_H=0.5,
        inertia_kg_m2=1e-3, damping_N_m_s_rad=1e-4, initial_speed_rpm=0)

Simplified Induction Motor다. 포트 (R, C), 출력 (ω [rad/s], 미끄럼 s, 유효 전력 W [W], 무효 전력 VAR [var]).

    ω_s = 2π w/p,   s = 1 − ω/ω_s,   X = 2π w L
    I₁ = V_ph / (R₁ + jX₁ + [jX_m ∥ (R₂/s + jX₂)]),   I₂ = I₁ jX_m / (R₂/s + j(X₂ + X_m))
    W + j VAR = n V_ph conj(I₁),   T = n |I₂|² (R₂/s)/ω_s,   J dω/dt = T − B ω + τ

`parameterization=:circuit`: 위 식 그대로, V_ph = V/√3 (`connection=:wye`) 또는 V (`:delta`).
`parameterization=:ratings` (기본): 자화 가지가 없고 (X_m = ∞) V_ph = V/√3이다. s_r = 1 − 정격 속도/동기 속도,
R₂ = P s_r/((1 − s_r) n I_r²), R₁은 효율 E (P (100/E − 1)/(n I_r²) − R₂), 역률 pf ((√3 V_r I_r pf − P)/(3 I_r²) − R₂)
또는 측정값, X₁ + X₂ = √((V_r/(√3 I_r))² − (R₁ + R₂/s_r)²) · w/w_r.
"""
struct SimplifiedInductionMotor <: Component
    phases::Int
    phase_voltage_V::Float64
    synchronous_speed_rad_s::Float64
    stator_resistance_Ohm::Float64
    rotor_resistance_Ohm::Float64
    stator_reactance_Ohm::Float64
    rotor_reactance_Ohm::Float64
    # Inf면 자화 가지가 없다.
    magnetizing_reactance_Ohm::Float64
    inertia_kg_m2::Float64
    damping_N_m_s_rad::Float64
    initial_speed_rad_s::Float64
end

function SimplifiedInductionMotor(; parameterization=:ratings, rated_power_W=825, rated_speed_rpm=3500,
        rated_voltage_V=200, rated_frequency_Hz=60, rated_current_A=2.7, resistance_source=:efficiency,
        efficiency_percent=95, power_factor=0.93, measured_stator_resistance_Ohm=1, pole_pairs=1, phases=3,
        connection=:delta, supply_voltage_V=200, supply_frequency_Hz=60, stator_resistance_Ohm=1,
        rotor_resistance_Ohm=1, stator_inductance_H=0.02, rotor_inductance_H=0.02, magnetizing_inductance_H=0.5,
        inertia_kg_m2=1e-3, damping_N_m_s_rad=1e-4, initial_speed_rpm=0)
    if parameterization != :ratings && parameterization != :circuit
        throw(ArgumentError("parameterization must be :ratings or :circuit"))
    end
    if connection != :wye && connection != :delta
        throw(ArgumentError("connection must be :wye or :delta"))
    end
    pairs = Int(pole_pairs)
    count = Int(phases)
    if pairs < 1 || count < 1
        throw(ArgumentError("pole_pairs and phases must be at least 1"))
    end
    supply_V = ee_positive_parameter(supply_voltage_V, :supply_voltage_V)
    frequency_Hz = ee_positive_parameter(supply_frequency_Hz, :supply_frequency_Hz)
    synchronous = 2pi * frequency_Hz / pairs
    if parameterization == :circuit
        omega = 2pi * frequency_Hz
        phase_V = connection == :wye ? supply_V / sqrt(3) : supply_V
        R1 = ee_nonnegative_parameter(stator_resistance_Ohm, :stator_resistance_Ohm)
        R2 = ee_positive_parameter(rotor_resistance_Ohm, :rotor_resistance_Ohm)
        X1 = omega * ee_nonnegative_parameter(stator_inductance_H, :stator_inductance_H)
        X2 = omega * ee_nonnegative_parameter(rotor_inductance_H, :rotor_inductance_H)
        Xm = omega * ee_positive_parameter(magnetizing_inductance_H, :magnetizing_inductance_H)
    else
        power = ee_positive_parameter(rated_power_W, :rated_power_W)
        current = ee_positive_parameter(rated_current_A, :rated_current_A)
        rated_V = ee_positive_parameter(rated_voltage_V, :rated_voltage_V)
        rated_Hz = ee_positive_parameter(rated_frequency_Hz, :rated_frequency_Hz)
        rated_slip = 1 - ee_positive_parameter(rated_speed_rpm, :rated_speed_rpm) / (60 * rated_Hz / pairs)
        if rated_slip <= 0 || rated_slip >= 1
            throw(ArgumentError("rated_speed_rpm must be below the synchronous speed"))
        end
        R2 = power * rated_slip / ((1 - rated_slip) * count * current^2)
        if resistance_source == :efficiency
            R1 = power * (100 / ee_positive_parameter(efficiency_percent, :efficiency_percent) - 1) /
                 (count * current^2) - R2
        elseif resistance_source == :power_factor
            R1 = (sqrt(3) * rated_V * current * ee_positive_parameter(power_factor, :power_factor) - power) /
                 (3 * current^2) - R2
        elseif resistance_source == :measured
            R1 = ee_nonnegative_parameter(measured_stator_resistance_Ohm, :measured_stator_resistance_Ohm)
        else
            throw(ArgumentError("resistance_source must be :efficiency, :power_factor or :measured"))
        end
        if R1 < 0
            throw(ArgumentError("motor ratings give a negative stator resistance"))
        end
        square = (rated_V / (sqrt(3) * current))^2 - (R1 + R2 / rated_slip)^2
        if square <= 0
            throw(ArgumentError("motor ratings give no leakage reactance"))
        end
        X1 = sqrt(square) * frequency_Hz / rated_Hz
        X2 = 0.0
        Xm = Inf
        phase_V = supply_V / sqrt(3)
    end
    return SimplifiedInductionMotor(count, phase_V, synchronous, R1, R2, X1, X2, Xm,
        ee_positive_parameter(inertia_kg_m2, :inertia_kg_m2), ee_nonnegative_parameter(damping_N_m_s_rad,
            :damping_N_m_s_rad), finite_electrical_parameter(initial_speed_rpm, :initial_speed_rpm) * EE_RPM_TO_RAD_S)
end

port_domains(::SimplifiedInductionMotor) = (MechanicalRotational, MechanicalRotational)
component_states(::SimplifiedInductionMotor) = 1
component_internals(::SimplifiedInductionMotor) = 1
component_outputs(::SimplifiedInductionMotor) = 4
momentum_states(::SimplifiedInductionMotor) = (1,)
initial_states(component::SimplifiedInductionMotor) = [component.initial_speed_rad_s]

"""
    ee_simplified_motor_point(component, speed_rad_s)

미끄럼 s, 고정자 전류 I₁ (복소수, 상 실효값 기준), 전자기 토크 T [N·m]를 돌려준다. s = 0에서도 나누지 않는 꼴이다.
"""
function ee_simplified_motor_point(component::SimplifiedInductionMotor, speed_rad_s)
    slip = 1 - speed_rad_s / component.synchronous_speed_rad_s
    R1 = component.stator_resistance_Ohm
    R2 = component.rotor_resistance_Ohm
    X1 = component.stator_reactance_Ohm
    X2 = component.rotor_reactance_Ohm
    Xm = component.magnetizing_reactance_Ohm
    V = component.phase_voltage_V
    if isinf(Xm)
        # I₁ = V s/(s R₁ + R₂ + j s (X₁ + X₂)), T = n |I₁|² R₂/(s ω_s).
        denominator = complex(slip * R1 + R2, slip * (X1 + X2))
        current = V * slip / denominator
        torque = component.phases * V^2 * slip * R2 / (abs2(denominator) * component.synchronous_speed_rad_s)
        return slip, current, torque
    end
    # 회전자 가지의 어드미턴스 s/(R₂ + j s X₂).
    rotor = complex(R2, slip * X2)
    branch = 1 / (1 / complex(0.0, Xm) + slip / rotor)
    current = V / (complex(R1, X1) + branch)
    # |I₂|² R₂/s = |I₁|² X_m² s R₂/|R₂ + j s (X₂ + X_m)|².
    torque = component.phases * abs2(current) * Xm^2 * slip * R2 /
             (abs2(complex(R2, slip * (X2 + Xm))) * component.synchronous_speed_rad_s)
    return slip, current, torque
end

@inline function evaluate!(residual, jacobian, component::SimplifiedInductionMotor, view, point, mode)
    return ee_stamp_rotor!(residual, jacobian, view, point, 2, 1, 1, 1)
end

@inline function state_derivatives!(dx, component::SimplifiedInductionMotor, view, point, mode)
    speed_rad_s = state(point, view, 1)
    _, _, torque = ee_simplified_motor_point(component, speed_rad_s)
    dx[view.states[1]] = ee_rotor_acceleration(torque, speed_rad_s, internal(point, view, 1),
        component.inertia_kg_m2, component.damping_N_m_s_rad)
    return nothing
end

@inline function component_outputs!(y, component::SimplifiedInductionMotor, view, point, mode)
    speed_rad_s = state(point, view, 1)
    slip, current, _ = ee_simplified_motor_point(component, speed_rad_s)
    power = component.phases * component.phase_voltage_V * conj(current)
    y[view.outputs[1]] = speed_rad_s
    y[view.outputs[2]] = slip
    y[view.outputs[3]] = real(power)
    y[view.outputs[4]] = imag(power)
    return nothing
end
