# 작업 312k: Synchronous Machine Measurement, Simplified Synchronous Machine Measurement, Induction Machine Measurement.
#
# 식 출처: PC Simscape 측정 (docs/problems/312k-pc-probe.md 2절, 블록 원본은 열지 않음).
# Simscape 측정 블록은 기계의 pu 벡터 포트에서 값 하나를 고른다. Nuri 기계에는 pu 벡터 포트가 없으므로 이 블록은
# 단자 값 (센서 출력)을 입력으로 받아 같은 pu 값을 계산하는 부품이다. 포트와 상태가 없다 (입력과 출력만 있음).
# 다른 NetworkBlock의 센서 출력을 이 부품을 담은 NetworkBlock의 입력으로 잇는다.

"""
    MachineMeasurement(; machine=:synchronous, output=1, rated_power_VA=555e6, rated_voltage_V=24e3,
        frequency_Hz=60, pole_pairs=1, field_voltage_base_V=92.95757..., field_current_base_A=1300)

기계 측정 블록이다. `machine`은 `:synchronous` (출력 19개), `:simplified_synchronous` (20개), `:induction` (16개)다.
`output`번 값 하나를 낸다 (번호 표는 docs/problems/312k-pc-probe.md 2절).

입력 (SI): 1~3 상 전압 v_a, v_b, v_c [V], 4 중성점 전압 v_n [V], 5~7 상 전류 [A], 8 축 각속도 ω [rad/s],
9 축 토크 [N·m], 그리고 기계마다
- `:synchronous`: 10 회전자 전기각 θ_out [rad], 11 계자 전압 [V], 12 계자 전류 [A] (계자 회로 기준으로 pu).
- `:simplified_synchronous`: 10 θ_out [rad], 11 내부 기전력 크기 E [V] (1 pu = v_base).
- `:induction`: 없음. 변환 각은 θ = 2π F t (정격 주파수로 도는 좌표계)다.
전류는 동기기에서 나가는 방향, 유도기로 들어가는 방향이다. 토크는 동기기면 축이 기계를 돌리는 방향 (R로 들어가는
토크), 유도기면 기계가 축을 돌리는 방향이다 (R로 들어가는 토크의 반대).

    v_base = V √(2/3),   i_base = 2S/(3 v_base),   ω_base = 2πF,   T_base = S p/ω_base
    x_d = (2/3) Σ x_k cos θ_k,   x_q = −(2/3) Σ x_k sin θ_k,   x_0 = (1/3) Σ x_k   (θ_k = θ, θ − 120°, θ + 120°)
    P = v_d i_d + v_q i_q + 2 v_0 i_0,   Q = v_q i_d − v_d i_q,   S = √(P² + Q²)
    V_t = √(v_d² + v_q²),   I_t = √(i_d² + i_q²),   φ = atan2(Q, P),   역률 = cos φ,   부하각 = atan2(v_d, v_q)

단순 동기기의 변환 각은 θ = θ_out + π이고 기전력은 e_a = (E/v_base) sin θ_out (b, c는 ∓120°)다.
"""
struct MachineMeasurement <: Component
    machine::Symbol
    output::Int
    voltage_base_V::Float64
    current_base_A::Float64
    speed_base_rad_s::Float64
    torque_base_N_m::Float64
    pole_pairs::Int
    field_voltage_base_V::Float64
    field_current_base_A::Float64
end

const EE_MEASUREMENT_OUTPUTS = Dict(:synchronous => 19, :simplified_synchronous => 20, :induction => 16)

function MachineMeasurement(; machine=:synchronous, output=1, rated_power_VA=555e6, rated_voltage_V=24e3,
        frequency_Hz=60, pole_pairs=1, field_voltage_base_V=0.0006 * 555e6 / (1.66^2 * 1300),
        field_current_base_A=1300)
    if !haskey(EE_MEASUREMENT_OUTPUTS, machine)
        throw(ArgumentError("machine must be :synchronous, :simplified_synchronous or :induction"))
    end
    index = Int(output)
    if index < 1 || index > EE_MEASUREMENT_OUTPUTS[machine]
        throw(ArgumentError("output must be between 1 and $(EE_MEASUREMENT_OUTPUTS[machine])"))
    end
    pairs = Int(pole_pairs)
    if pairs < 1
        throw(ArgumentError("pole_pairs must be at least 1"))
    end
    power = ee_positive_parameter(rated_power_VA, :rated_power_VA)
    voltage_base = ee_positive_parameter(rated_voltage_V, :rated_voltage_V) * sqrt(2 / 3)
    speed_base = 2pi * ee_positive_parameter(frequency_Hz, :frequency_Hz)
    return MachineMeasurement(machine, index, voltage_base, 2 * power / (3 * voltage_base), speed_base,
        power * pairs / speed_base, pairs, ee_positive_parameter(field_voltage_base_V, :field_voltage_base_V),
        ee_positive_parameter(field_current_base_A, :field_current_base_A))
end

port_domains(::MachineMeasurement) = ()
component_inputs(component::MachineMeasurement) = ee_measurement_input_count(component.machine)
component_outputs(::MachineMeasurement) = 1

function ee_measurement_input_count(machine)
    if machine == :induction
        return 9
    elseif machine == :synchronous
        return 12
    end
    return 11
end

@inline evaluate!(residual, jacobian, ::MachineMeasurement, view, point, mode) = nothing

# 3상 값의 d, q, 0 성분.
function ee_measurement_park(a, b, c, angle_rad)
    shift = 2pi / 3
    d = 2 / 3 * (a * cos(angle_rad) + b * cos(angle_rad - shift) + c * cos(angle_rad + shift))
    q = -2 / 3 * (a * sin(angle_rad) + b * sin(angle_rad - shift) + c * sin(angle_rad + shift))
    zero = (a + b + c) / 3
    return d, q, zero
end

"""
    ee_machine_measurements(block, u, t)

측정 블록의 출력 전부를 차례대로 돌려준다 (기계 종류마다 19, 20, 16개).
"""
function ee_machine_measurements(block::MachineMeasurement, u, t)
    neutral_V = u[4]
    if block.machine == :induction
        angle_rad = block.speed_base_rad_s * t
    elseif block.machine == :simplified_synchronous
        angle_rad = u[10] + pi
    else
        angle_rad = u[10]
    end
    vd, vq, v0 = ee_measurement_park(u[1] - neutral_V, u[2] - neutral_V, u[3] - neutral_V, angle_rad) ./
                 block.voltage_base_V
    id, iq, i0 = ee_measurement_park(u[5], u[6], u[7], angle_rad) ./ block.current_base_A
    speed_pu = u[8] * block.pole_pairs / block.speed_base_rad_s
    torque_pu = u[9] / block.torque_base_N_m
    active = vd * id + vq * iq + 2 * v0 * i0
    reactive = vq * id - vd * iq
    apparent = hypot(active, reactive)
    terminal_V = hypot(vd, vq)
    terminal_A = hypot(id, iq)
    angle = atan(reactive, active)
    dq = [vd, vq, v0, id, iq, i0]
    powers = [apparent, active, reactive, terminal_V, terminal_A, angle, cos(angle)]
    if block.machine == :induction
        return vcat(torque_pu, speed_pu, dq, 1 - speed_pu, powers)
    end
    load_angle = atan(vd, vq)
    if block.machine == :synchronous
        field = [u[11] / block.field_voltage_base_V, u[12] / block.field_current_base_A]
        return vcat(field, torque_pu, speed_pu, dq, powers, load_angle, u[10])
    end
    amplitude = u[11] / block.voltage_base_V
    shift = 2pi / 3
    emf = [amplitude * sin(u[10]), amplitude * sin(u[10] - shift), amplitude * sin(u[10] + shift)]
    return vcat(emf, torque_pu, speed_pu, dq, powers, load_angle, u[10])
end

@inline function component_outputs!(y, component::MachineMeasurement, view, point, mode)
    inputs = [input(point, view, k) for k in 1:component_inputs(component)]
    y[view.outputs[1]] = ee_machine_measurements(component, inputs, point.t)[component.output]
    return nothing
end
