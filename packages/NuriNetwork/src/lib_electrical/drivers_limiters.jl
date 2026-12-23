# 게이트 구동기 (Gate Driver, Half-Bridge Driver), Current Limiter, Optocoupler를 조립한다.

"""
    GateDriver(; input=:ps, logic1=0.7, logic0=0.3, logic1_V=2.0, logic0_V=0.8, on_voltage_V=15, off_voltage_V=0,
               turn_on_delay_s=50e-9, turn_off_delay_s=50e-9, parameterization=:impedance, on_resistance_Ohm=2,
               off_resistance_Ohm=2, rise_time_s=20e-9, fall_time_s=20e-9, load_capacitance_F=10e-9, inverted=false,
               start_active=true)

Gate Driver 출력 한 개다. 포트는 `:ps`이면 (G, S)와 입력 u, `:electrical`이면 (PWM, REF, G, S)이고
u = e_PWM − e_REF [V]다 (입력 포트는 전류를 받지 않는다).

논리: 출력이 낮을 때 u가 논리 1 값보다 커지면 (inverted이면 논리 0 값보다 작아지면) 켜짐 지연 뒤에 높아진다.
출력이 높을 때 u가 논리 0 값보다 작아지면 (inverted이면 논리 1 값보다 커지면) 꺼짐 지연 뒤에 낮아진다.
지연 중에 입력이 되돌아가도 지연은 끝까지 가고, 그 뒤 반대 방향 지연이 바로 시작된다.

출력: e_G − e_S = V + R q (q는 G 포트로 들어가는 전류). 높으면 (V_on, R_on), 낮으면 (V_off, R_off)다.
`:rise_fall`이면 R_on = t_r/(C_L ln 9), R_off = t_f/(C_L ln 9)다 (10~90 % 시간).

지연 시간은 상태 s (지연 중에만 ds/dt = 1)로 잰다. 지연은 늘 끝까지 가므로 k번째 지연이 끝날 때
s = (켜짐 지연 수) t_on + (꺼짐 지연 수) t_off다. 모드는 phase + 4k (phase 0 낮음, 1 켜짐 지연, 2 높음,
3 꺼짐 지연, k = 끝난 지연 수)다. 시작은 낮음이고 k = 0이면 켜짐 지연부터 번갈아 온다.

`start_active=true` (기본, Simscape, docs/problems/173 12번)면 시작 시각에 켜는 조건이 이미 참일 때 처음부터 높음이다
(지연 없음). 그때는 모드에 `EE_DRIVER_STARTED_HIGH` 비트를 더하고 꺼짐 지연부터 번갈아 온다. 시작 판정은 시작 전용
모드 `EE_DRIVER_START`에서 방향 없는 둘째 감시 함수로 한다 (시작 정리에서 `settled_mode`가 낮음 또는 높음으로 정함).
"""
struct GateDriver <: Component
    electrical_input::Bool
    logic1::Float64
    logic0::Float64
    on_voltage_V::Float64
    off_voltage_V::Float64
    turn_on_delay_s::Float64
    turn_off_delay_s::Float64
    on_resistance_Ohm::Float64
    off_resistance_Ohm::Float64
    inverted::Bool
    start_active::Bool

    function GateDriver(; input=:ps, logic1=0.7, logic0=0.3, logic1_V=2.0, logic0_V=0.8, on_voltage_V=15,
                        off_voltage_V=0, turn_on_delay_s=50e-9, turn_off_delay_s=50e-9, parameterization=:impedance,
                        on_resistance_Ohm=2, off_resistance_Ohm=2, rise_time_s=20e-9, fall_time_s=20e-9,
                        load_capacitance_F=10e-9, inverted=false, start_active=true)
        if input ∉ (:ps, :electrical)
            throw(ArgumentError("input must be :ps or :electrical"))
        end
        if input === :electrical
            logic1 = logic1_V
            logic0 = logic0_V
        end
        logic1 = finite_electrical_parameter(logic1, :logic1)
        logic0 = finite_electrical_parameter(logic0, :logic0)
        if logic0 >= logic1
            throw(ArgumentError("the logic 0 level must be below the logic 1 level"))
        end
        on_voltage_V = finite_electrical_parameter(on_voltage_V, :on_voltage_V)
        off_voltage_V = finite_electrical_parameter(off_voltage_V, :off_voltage_V)
        turn_on_delay_s = ee_nonnegative_parameter(turn_on_delay_s, :turn_on_delay_s)
        turn_off_delay_s = ee_nonnegative_parameter(turn_off_delay_s, :turn_off_delay_s)
        if parameterization === :rise_fall
            load_capacitance_F = positive_electrical_parameter(load_capacitance_F, :load_capacitance_F)
            on_resistance_Ohm = positive_electrical_parameter(rise_time_s, :rise_time_s) / (load_capacitance_F * log(9))
            off_resistance_Ohm = positive_electrical_parameter(fall_time_s, :fall_time_s) / (load_capacitance_F * log(9))
        elseif parameterization === :impedance
            on_resistance_Ohm = ee_nonnegative_parameter(on_resistance_Ohm, :on_resistance_Ohm)
            off_resistance_Ohm = ee_nonnegative_parameter(off_resistance_Ohm, :off_resistance_Ohm)
        else
            throw(ArgumentError("parameterization must be :impedance or :rise_fall"))
        end
        return new(input === :electrical, logic1, logic0, on_voltage_V, off_voltage_V, turn_on_delay_s,
            turn_off_delay_s, on_resistance_Ohm, off_resistance_Ohm, Bool(inverted), Bool(start_active))
    end
end

function port_domains(component::GateDriver)
    if component.electrical_input
        return (Electrical, Electrical, Electrical, Electrical)
    end
    return (Electrical, Electrical)
end

component_inputs(component::GateDriver) = component.electrical_input ? 0 : 1
component_internals(::GateDriver) = 1
component_states(::GateDriver) = 1
initial_states(::GateDriver) = [0.0]
component_guards(::GateDriver) = 2
guard_directions(::GateDriver) = (1, 0)

# 시작 전용 모드와 "처음부터 높음" 비트.
const EE_DRIVER_START = 1 << 20
const EE_DRIVER_STARTED_HIGH = 1 << 19

initial_mode(component::GateDriver) = component.start_active ? EE_DRIVER_START : 0

@inline driver_phase(mode) = mode == EE_DRIVER_START ? 0 : mode & 3
@inline driver_count(mode) = (mode & (EE_DRIVER_STARTED_HIGH - 1)) >> 2
@inline driver_started_high(mode) = mode != EE_DRIVER_START && (mode & EE_DRIVER_STARTED_HIGH) != 0
@inline driver_output_port(component::GateDriver) = component.electrical_input ? 3 : 1

@inline function driver_input(component::GateDriver, view, point)
    if component.electrical_input
        return across(point, view, 1) - across(point, view, 2)
    end
    return input(point, view, 1)
end

# 지연 k번째 (0부터)까지 끝났을 때의 s 목표값. 시작이 낮음이면 짝수 번째는 켜짐, 홀수 번째는 꺼짐 지연이고,
# 처음부터 높음이면 반대다.
@inline function driver_delay_target_s(component::GateDriver, finished_count, started_high=false)
    rise_count = started_high ? fld(finished_count + 1, 2) : cld(finished_count + 1, 2)
    fall_count = started_high ? cld(finished_count + 1, 2) : fld(finished_count + 1, 2)
    return rise_count * component.turn_on_delay_s + fall_count * component.turn_off_delay_s
end

# 켜는 쪽 입력 조건 (낮음에서 높음으로)과 끄는 쪽 입력 조건의 여유. 양수이면 조건이 참이다.
@inline function driver_turn_on_margin(component::GateDriver, u)
    return component.inverted ? component.logic0 - u : u - component.logic1
end

@inline function driver_turn_off_margin(component::GateDriver, u)
    return component.inverted ? u - component.logic1 : component.logic0 - u
end

"""
    driver_demand(component::GateDriver, u, timer_s, mode)

모드를 바꿔야 하면 양수가 되는 전환 요구 함수다. 낮음·높음에서는 입력 여유, 지연 중에는 s − 목표 s다.
"""
@inline function driver_demand(component::GateDriver, u, timer_s, mode)
    phase = driver_phase(mode)
    if phase == 0
        return driver_turn_on_margin(component, u)
    elseif phase == 2
        return driver_turn_off_margin(component, u)
    end
    return timer_s - driver_delay_target_s(component, driver_count(mode), driver_started_high(mode))
end

function settled_mode(component::GateDriver, view, point, mode)
    if mode != EE_DRIVER_START
        return mode
    end
    return driver_turn_on_margin(component, driver_input(component, view, point)) > 0 ? 2 + EE_DRIVER_STARTED_HIGH : 0
end

function next_mode(component::GateDriver, mode, guard)
    if guard == 2
        return mode
    end
    flag = driver_started_high(mode) ? EE_DRIVER_STARTED_HIGH : 0
    return flag + driver_next_phase_mode(component, mode)
end

function driver_next_phase_mode(component::GateDriver, mode)
    phase = driver_phase(mode)
    count = driver_count(mode)
    if phase == 0
        # 켜짐 지연이 0이면 지연 없이 높음으로 간다.
        if component.turn_on_delay_s == 0
            return 2 + 4 * (count + 1)
        end
        return 1 + 4 * count
    elseif phase == 1
        return 2 + 4 * (count + 1)
    elseif phase == 2
        if component.turn_off_delay_s == 0
            return 4 * (count + 1)
        end
        return 3 + 4 * count
    end
    return 4 * (count + 1)
end

@inline function guards!(values, component::GateDriver, view, point, mode)
    u = driver_input(component, view, point)
    if mode == EE_DRIVER_START
        values[view.guards[1]] = -1.0
        values[view.guards[2]] = driver_turn_on_margin(component, u)
        return nothing
    end
    values[view.guards[1]] = driver_demand(component, u, state(point, view, 1), mode)
    values[view.guards[2]] = 1.0
    return nothing
end

@inline function evaluate!(residual, jacobian, component::GateDriver, view, point, mode)
    phase = driver_phase(mode)
    if phase == 2 || phase == 3
        voltage_V = component.on_voltage_V
        resistance_Ohm = component.on_resistance_Ohm
    else
        voltage_V = component.off_voltage_V
        resistance_Ohm = component.off_resistance_Ohm
    end
    gate_port = driver_output_port(component)
    source_port = gate_port + 1
    current_A = internal(point, view, 1)
    current_index = view.internals[1]
    add_flow!(residual, view, gate_port, current_A)
    add_flow!(residual, view, source_port, -current_A)
    stamp_internal_flow!(jacobian, view, gate_port, source_port, 1, 1.0)
    add_equation!(residual, view, 1,
        across(point, view, gate_port) - across(point, view, source_port) - voltage_V - resistance_Ohm * current_A)
    stamp_across_difference!(jacobian, view, 1, gate_port, source_port)
    add_jacobian!(jacobian, current_index, current_index, -resistance_Ohm)
    return nothing
end

@inline function state_derivatives!(dx, ::GateDriver, view, point, mode)
    phase = driver_phase(mode)
    dx[view.states[1]] = phase == 1 || phase == 3 ? 1.0 : 0.0
    return nothing
end

"""
    HalfBridgeDriver(; input=:ps, logic1=0.7, logic0=0.3, logic1_V=2.0, logic0_V=0.8, on_voltage_V=15,
                     off_voltage_V=0, low_side_delay_s=50e-9, high_side_dead_time_s=100e-9,
                     high_side_delay_s=50e-9, low_side_dead_time_s=100e-9, parameterization=:impedance,
                     on_resistance_Ohm=2, off_resistance_Ohm=2, rise_time_s=20e-9, fall_time_s=20e-9,
                     load_capacitance_F=10e-9, dead_time_after_delay=true)

Half-Bridge Driver다. 바깥 포트는 `:ps`이면 (HO, HS, LO, LS), `:electrical`이면 (PWM, REF, HO, HS, LO, LS)다.
`:ps`이면 입력이 둘 (위 구동기, 아래 구동기)이고 같은 u를 둘 다에 잇는다.
입력이 0 → 1이면 아래가 t_pLH 뒤에 꺼지고 위가 t_pLH + t_dLH 뒤에 켜진다. 1 → 0이면 위가 t_pHL 뒤에 꺼지고
아래가 t_pHL + t_dHL 뒤에 켜진다 (Simscape: 켜짐 지연 = 전파 지연 + 불감 시간, docs/problems/173 12번).
`dead_time_after_delay=false`면 예전처럼 켜짐 지연이 불감 시간만이다. 시작 시각에 이미 켜는 조건이 참인 쪽은
처음부터 켜져 있다 (`GateDriver`의 `start_active`).
"""
struct HalfBridgeDriver <: CompositeComponent
    high::GateDriver
    low::GateDriver
end

function HalfBridgeDriver(; input=:ps, logic1=0.7, logic0=0.3, logic1_V=2.0, logic0_V=0.8, on_voltage_V=15,
                          off_voltage_V=0, low_side_delay_s=50e-9, high_side_dead_time_s=100e-9,
                          high_side_delay_s=50e-9, low_side_dead_time_s=100e-9, parameterization=:impedance,
                          on_resistance_Ohm=2, off_resistance_Ohm=2, rise_time_s=20e-9, fall_time_s=20e-9,
                          load_capacitance_F=10e-9, dead_time_after_delay=true)
    high_on_s = high_side_dead_time_s + (dead_time_after_delay ? low_side_delay_s : 0.0)
    low_on_s = low_side_dead_time_s + (dead_time_after_delay ? high_side_delay_s : 0.0)
    shared = (; input, logic1, logic0, logic1_V, logic0_V, on_voltage_V, off_voltage_V, parameterization,
        on_resistance_Ohm, off_resistance_Ohm, rise_time_s, fall_time_s, load_capacitance_F)
    high = GateDriver(; shared..., turn_on_delay_s=high_on_s, turn_off_delay_s=high_side_delay_s,
        start_active=dead_time_after_delay)
    low = GateDriver(; shared..., turn_on_delay_s=low_on_s, turn_off_delay_s=low_side_delay_s, inverted=true,
        start_active=dead_time_after_delay)
    return HalfBridgeDriver(high, low)
end

function composite_port_domains(composite::HalfBridgeDriver)
    if composite.high.electrical_input
        return (Electrical, Electrical, Electrical, Electrical, Electrical, Electrical)
    end
    return (Electrical, Electrical, Electrical, Electrical)
end

function composite_parts(composite::HalfBridgeDriver)
    if composite.high.electrical_input
        return [("high", composite.high, (1, 2, 3, 4)), ("low", composite.low, (1, 2, 5, 6))]
    end
    return [("high", composite.high, (1, 2)), ("low", composite.low, (3, 4))]
end

"""
    CurrentLimiter(; limiter=:symmetric, current_limit_A=1, reverse_current_limit_A=1, limit_voltage_V=0.1,
                   limit_conductance_S=1e-3, thermal_port=false, thermal_mass_J_K=100, initial_temperature_K=298.15)

포트 (+, −) (열 포트가 있으면 (+, −, H))이다. i = i_LIM tanh(4 v/v_LIM) + g_LIM v [A], v = e₊ − e₋.
`:asymmetric`이면 v < 0에서 역방향 한계를 쓴다. `:variable`이면 입력 Lim [A]이 i_LIM이다 (|Lim|을 쓴다).
열 포트가 있으면 m dT/dt = v i + Q_H이고 H 절점 온도를 상태 T에 묶는다.
"""
struct CurrentLimiter <: Component
    limiter::Symbol
    current_limit_A::Float64
    reverse_current_limit_A::Float64
    limit_voltage_V::Float64
    limit_conductance_S::Float64
    thermal_port::Bool
    thermal_mass_J_K::Float64
    initial_temperature_K::Float64

    function CurrentLimiter(; limiter=:symmetric, current_limit_A=1, reverse_current_limit_A=1, limit_voltage_V=0.1,
                            limit_conductance_S=1e-3, thermal_port=false, thermal_mass_J_K=100,
                            initial_temperature_K=298.15)
        if limiter ∉ (:symmetric, :asymmetric, :variable)
            throw(ArgumentError("limiter must be :symmetric, :asymmetric or :variable"))
        end
        current_limit_A = positive_electrical_parameter(current_limit_A, :current_limit_A)
        reverse_current_limit_A = positive_electrical_parameter(reverse_current_limit_A, :reverse_current_limit_A)
        if limiter === :symmetric
            reverse_current_limit_A = current_limit_A
        end
        return new(limiter, current_limit_A, reverse_current_limit_A,
            positive_electrical_parameter(limit_voltage_V, :limit_voltage_V),
            positive_electrical_parameter(limit_conductance_S, :limit_conductance_S), Bool(thermal_port),
            positive_electrical_parameter(thermal_mass_J_K, :thermal_mass_J_K),
            positive_electrical_parameter(initial_temperature_K, :initial_temperature_K))
    end
end

function port_domains(component::CurrentLimiter)
    if component.thermal_port
        return (Electrical, Electrical, Thermal)
    end
    return (Electrical, Electrical)
end

component_inputs(component::CurrentLimiter) = component.limiter === :variable ? 1 : 0
component_internals(component::CurrentLimiter) = component.thermal_port ? 1 : 0
component_states(component::CurrentLimiter) = component.thermal_port ? 1 : 0
initial_states(component::CurrentLimiter) = component.thermal_port ? [component.initial_temperature_K] : Float64[]
is_linear(::CurrentLimiter) = false

"""
    limiter_current_A(component::CurrentLimiter, voltage_V, variable_limit_A)

i = i_LIM tanh(4 v/v_LIM) + g_LIM v [A]와 ∂i/∂v [S]를 돌려준다.
"""
@inline function limiter_current_A(component::CurrentLimiter, voltage_V, variable_limit_A)
    if component.limiter === :variable
        limit_A = abs(variable_limit_A)
    elseif voltage_V < 0
        limit_A = component.reverse_current_limit_A
    else
        limit_A = component.current_limit_A
    end
    argument = 4 * voltage_V / component.limit_voltage_V
    shape = tanh(argument)
    current_A = limit_A * shape + component.limit_conductance_S * voltage_V
    conductance_S = limit_A * (1 - shape^2) * 4 / component.limit_voltage_V + component.limit_conductance_S
    return current_A, conductance_S
end

@inline function limiter_limit_input(component::CurrentLimiter, view, point)
    return component.limiter === :variable ? input(point, view, 1) : 0.0
end

@inline function evaluate!(residual, jacobian, component::CurrentLimiter, view, point, mode)
    voltage_V = across_difference(point, view)
    current_A, conductance_S = limiter_current_A(component, voltage_V, limiter_limit_input(component, view, point))
    evaluate_through_source!(residual, view, current_A)
    stamp_conductance!(jacobian, view, 1, 2, conductance_S)
    if component.thermal_port
        ee_stamp_thermal_body!(residual, jacobian, view, point, 3, 1)
    end
    return nothing
end

@inline function state_derivatives!(dx, component::CurrentLimiter, view, point, mode)
    if component.thermal_port
        voltage_V = across_difference(point, view)
        current_A, _ = limiter_current_A(component, voltage_V, limiter_limit_input(component, view, point))
        dx[view.states[1]] = (voltage_V * current_A + internal(point, view, 1)) / component.thermal_mass_J_K
    end
    return nothing
end

"""
    Optocoupler(; current_transfer_ratio=0.2, parameterization=:iv_points, currents_A=(0.001, 0.015),
                voltages_V=(0.9, 1.05), saturation_current_A=1e-10, emission_coefficient=2, series_resistance_Ohm=0.1,
                measurement_temperature_K=298.15)

포트 (+, −, C, E)이다. 입력 쪽은 지수 LED (`LightEmittingDiode`와 같은 식)이고 출력 쪽은 C에서 E로
I_out = CTR I_d를 흘리는 제어 전류원이다 (정상 능동 영역만). 접합 용량은 0이다.
"""
struct Optocoupler <: Component
    diode::JunctionDiode
    current_transfer_ratio::Float64
end

function Optocoupler(; current_transfer_ratio=0.2, parameterization=:iv_points, currents_A=(0.001, 0.015),
                     voltages_V=(0.9, 1.05), saturation_current_A=1e-10, emission_coefficient=2,
                     series_resistance_Ohm=0.1, measurement_temperature_K=298.15)
    diode = LightEmittingDiode(; parameterization, currents_A, voltages_V, saturation_current_A, emission_coefficient,
        series_resistance_Ohm, measurement_temperature_K, optical_power_W_A=0)
    return Optocoupler(diode, ee_nonnegative_parameter(current_transfer_ratio, :current_transfer_ratio))
end

port_domains(::Optocoupler) = (Electrical, Electrical, Electrical, Electrical)
component_internals(::Optocoupler) = 1
is_linear(::Optocoupler) = false

@inline function evaluate!(residual, jacobian, component::Optocoupler, view, point, mode)
    diode = component.diode
    junction_voltage_V = internal(point, view, 1)
    current_A, conductance_S = junction_current_A(diode, junction_voltage_V, 0.0)
    evaluate_through_source!(residual, view, current_A)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, conductance_S)
    add_equation!(residual, view, 1,
        across_difference(point, view) - junction_voltage_V - diode.series_resistance_Ohm * current_A)
    stamp_across_difference!(jacobian, view, 1, 1, 2)
    junction_index = view.internals[1]
    add_jacobian!(jacobian, junction_index, junction_index, -1 - diode.series_resistance_Ohm * conductance_S)
    # 출력: C로 들어가 E로 나오는 전류 CTR I_d.
    ratio = component.current_transfer_ratio
    add_flow!(residual, view, 3, ratio * current_A)
    add_flow!(residual, view, 4, -ratio * current_A)
    stamp_internal_flow!(jacobian, view, 3, 4, 1, ratio * conductance_S)
    return nothing
end

@inline newton_step_scale(component::Optocoupler, view, point, step) =
    newton_step_scale(component.diode, view, point, step)
