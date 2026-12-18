# 작업 308a: 직류 브러시 전동기와 Machine Inertia의 시험 모델 D1~D7과 기준해를 만든다.
#
# 기준해는 블록 코드와 따로 쓴 상태 방정식 (문서 식)을 NuriODE DOPRI5 (rtol 1e-12)로 푼 것이다.
# 출력은 단자 전류 [A]와 회전자 각속도 [rad/s] 순서다 (D7은 각속도만).
# - D1: DC Motor 영구 자석, R 2 Ω, L 1 mH, k 0.05, J 1e-5, B 1e-5, 부하 감쇠 1e-4, v = 6 − 6 cos(10π t). 0.5 s.
# - D2: DC Motor 권선 계자, R_f 100 Ω, L_f 1 H, L_af 0.15 H, 계자 100 V 직류, R_a 3.9 Ω, L_a 1 mH, J 1e-5,
#       부하 감쇠 1e-4, v = 6 − 6 cos(4π t). 출력은 전기자 전류. 1 s.
# - D3: Shunt Motor 기본값, 220 V 직류, 부하 관성 1e-3 (회전자와 같은 절점, 종속 상태)과 감쇠 1e-4. 2 s.
# - D4: Universal Motor 기본값 (최대 토크 매개변수화), v = 240√2 sin(100π t), 부하 감쇠 1e-5. 1 s.
# - D5: Compound Motor 기본값 (long-shunt, cumulative), 100 V 직류, 부하 감쇠 1e-3. 2 s.
# - D6: Compound Motor short-shunt, differential, L_pa 0.1 H, 100 V 직류, 부하 감쇠 1e-3. 2 s.
# - D7: Machine Inertia 기본값 (H 3.525 s, D_pu 0.01, 처음 60 Hz), 토크 1e6 sin(2π t) N·m. 5 s.
module ElectricalBrushedMotorsFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export MOTOR_CASE_NAMES, MOTOR_CASES, motor_case_system, motor_reference_outputs, motor_relative_error

const MOTOR_CASE_NAMES = ("D1", "D2", "D3", "D4", "D5", "D6", "D7")
const MOTOR_CASES = Dict("D1" => (stop_s=0.5, steps=500), "D2" => (stop_s=1.0, steps=500),
    "D3" => (stop_s=2.0, steps=400), "D4" => (stop_s=1.0, steps=1000), "D5" => (stop_s=2.0, steps=400),
    "D6" => (stop_s=2.0, steps=400), "D7" => (stop_s=5.0, steps=500))

const D1 = (R=2.0, L=1e-3, k=0.05, J=1e-5, B=1e-5, load=1e-4)
const D2 = (Rf=100.0, Lf=1.0, Laf=0.15, field_V=100.0, Ra=3.9, La=1e-3, J=1e-5, load=1e-4)
const UNIVERSAL_V = 240 * sqrt(2)

# 공급 전압 v(t) [V].
function supply_voltage(name, t)
    if name == "D1"
        return 6 - 6 * cos(10pi * t)
    elseif name == "D2"
        return 6 - 6 * cos(4pi * t)
    elseif name == "D3"
        return 220.0
    elseif name == "D4"
        return UNIVERSAL_V * sin(100pi * t)
    end
    return 100.0
end

function supply_block(name)
    if name == "D1"
        return SineWave(; amplitude=6, bias=6, frequency_Hz=5, phase_rad=-pi / 2)
    elseif name == "D2"
        return SineWave(; amplitude=6, bias=6, frequency_Hz=2, phase_rad=-pi / 2)
    elseif name == "D4"
        return SineWave(; amplitude=UNIVERSAL_V, frequency_Hz=50)
    end
    return SineWave(; amplitude=0, bias=supply_voltage(name, 0.0), frequency_Hz=1)
end

function motor_case_system(name)
    network = PhysicalNetwork()
    system = BlockSystem()
    if name == "D7"
        add_component!(network, "machine", MachineInertia(), "r")
        add_component!(network, "torque", ControlledTorqueSource(), "r", "ground")
        add_component!(network, "speed", RotationalMotionSensor(), "r", "ground")
        add_block!(system, "torque", SineWave(; amplitude=1e6, frequency_Hz=1))
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("torque", 1), ("net", 1))
        return system
    end
    if name == "D1"
        motor = EEDCMotor(; armature_resistance_Ohm=D1.R, armature_inductance_H=D1.L, back_emf_constant_V_s_rad=D1.k,
            inertia_kg_m2=D1.J, damping_N_m_s_rad=D1.B)
        load = D1.load
    elseif name == "D2"
        motor = EEDCMotor(; field_type=:wound, field_resistance_Ohm=D2.Rf, field_inductance_H=D2.Lf,
            mutual_inductance_H=D2.Laf, armature_resistance_Ohm=D2.Ra, armature_inductance_H=D2.La, inertia_kg_m2=D2.J,
            damping_N_m_s_rad=0)
        load = D2.load
    elseif name == "D3"
        motor = ShuntMotor()
        load = 1e-4
    elseif name == "D4"
        motor = UniversalMotor()
        load = 1e-5
    elseif name == "D5"
        motor = CompoundMotor()
        load = 1e-3
    else
        motor = CompoundMotor(; topology=:short_shunt, polarity=:differential, shunt_constant_H=0.1)
        load = 1e-3
    end
    add_component!(network, "supply", ControlledVoltageSource(), "p", "ground")
    add_component!(network, "current", CurrentSensor(), "p", "m")
    if name == "D2"
        add_component!(network, "motor", motor, "m", "ground", "ground", "r", "f", "ground")
        add_component!(network, "field", DCVoltageSource(; voltage_V=D2.field_V), "f", "ground")
    else
        add_component!(network, "motor", motor, "m", "ground", "ground", "r")
    end
    if name == "D3"
        add_component!(network, "load_inertia", Inertia(; inertia_kg_m2=1e-3), "r")
    end
    add_component!(network, "load", RotationalDamper(; damping_N_m_s_rad=load), "r", "ground")
    add_component!(network, "speed", RotationalMotionSensor(), "r", "ground")
    add_block!(system, "supply", supply_block(name))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("supply", 1), ("net", 1))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해: 상태 방정식 dx/dt = f(x, t)와 출력 [i, ω].

function universal_constants()
    # 최대 토크 매개변수화 (기본값): T_r = P_r/ω_r, √L_af = V (1 − √(T_r/T_max))/(ω_r √T_r), R = V √(L_af/T_max).
    rated_speed = 6500 * pi / 30
    rated_torque = 75 / rated_speed
    root = 200 * (1 - sqrt(rated_torque / 0.39)) / (rated_speed * sqrt(rated_torque))
    constant = root^2
    return 200 * sqrt(constant / 0.39), constant
end

function motor_model(name)
    if name == "D1"
        p = D1
        function d1!(dx, x, t)
            v = supply_voltage(name, t)
            dx[1] = (v - p.R * x[1] - p.k * x[2]) / p.L
            dx[2] = (p.k * x[1] - (p.B + p.load) * x[2]) / p.J
            return nothing
        end
        return d1!, zeros(2), x -> [x[1], x[2]]
    elseif name == "D2"
        p = D2
        function d2!(dx, x, t)
            v = supply_voltage(name, t)
            flux = p.Laf * x[3]
            dx[1] = (v - p.Ra * x[1] - flux * x[2]) / p.La
            dx[2] = (flux * x[1] - p.load * x[2]) / p.J
            dx[3] = (p.field_V - p.Rf * x[3]) / p.Lf
            return nothing
        end
        return d2!, zeros(3), x -> [x[1], x[2]]
    elseif name == "D3"
        # 회전자 관성 2e-4 + 부하 관성 1e-3, 감쇠 1e-6 + 1e-4.
        function d3!(dx, x, t)
            v = 220.0
            flux = 5.11 * x[2]
            dx[1] = (v - 110 * x[1] - flux * x[3]) / 0.1
            dx[2] = (v - 2500 * x[2]) / 0.1
            dx[3] = (flux * x[1] - (1e-6 + 1e-4) * x[3]) / (2e-4 + 1e-3)
            return nothing
        end
        return d3!, zeros(3), x -> [x[1] + x[2], x[3]]
    elseif name == "D4"
        resistance, constant = universal_constants()
        function d4!(dx, x, t)
            v = supply_voltage(name, t)
            dx[1] = (v - resistance * x[1] - constant * x[1] * x[2]) / 0.525
            dx[2] = (constant * x[1]^2 - (1e-6 + 1e-5) * x[2]) / 2e-4
            return nothing
        end
        return d4!, zeros(2), x -> [x[1], x[2]]
    end
    long_shunt = name == "D5"
    shunt_constant = long_shunt ? 0.64 : -0.1
    mutual = (long_shunt ? 0.8 : -0.8) * sqrt(0.9 * 0.85)
    function compound!(dx, x, t)
        v = 100.0
        series, shunt, speed = x
        constant = 0.69 * series + shunt_constant * shunt
        if long_shunt
            armature = series
            a = v - constant * speed - (1.68 + 1.68) * series
            b = v - 303 * shunt
        else
            armature = series - shunt
            shunt_V = constant * speed + 1.68 * armature
            a = v - shunt_V - 1.68 * series
            b = shunt_V - 303 * shunt
        end
        # [L_s L_sp; L_sp L_p] [di_s; di_p] = [a; b].
        determinant = 0.9 * 0.85 - mutual^2
        dx[1] = (0.85 * a - mutual * b) / determinant
        dx[2] = (0.9 * b - mutual * a) / determinant
        dx[3] = (constant * armature - (1e-6 + 1e-3) * speed) / 1e-4
        return nothing
    end
    output = long_shunt ? (x -> [x[1] + x[2], x[3]]) : (x -> [x[1], x[3]])
    return compound!, zeros(3), output
end

function machine_model()
    speed_base = 120pi
    inertia = 2 * 3.525 * 555e6 / speed_base^2
    damping = 0.01 * 555e6 / speed_base^2
    function d7!(dx, x, t)
        dx[1] = (1e6 * sin(2pi * t) - damping * x[1]) / inertia
        return nothing
    end
    return d7!, [speed_base], x -> [x[1]]
end

function motor_reference_outputs(name, times_s)
    rhs!, state, output = name == "D7" ? machine_model() : motor_model(name)
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-12)
    values = reduce(hcat, [output(state)])
    for k in 2:length(times_s)
        problem = ODEProblem(rhs!, state, (times_s[k - 1], times_s[k]))
        state = solve_ode(problem, method).x[:, end]
        values = hcat(values, output(state))
    end
    return values
end

# 출력마다 따로 최대 크기로 나눈 상대 오차의 최댓값.
function motor_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
