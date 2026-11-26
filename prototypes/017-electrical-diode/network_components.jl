# 시제품 017: 공통 회로망 핵심(network_core.jl) 위의 부품 정의.
# 부품 하나 = 구조체 + port_domains + evaluate! (+ 상태, 감시 함수가 있으면 그 함수들).
# 조립 코드는 고치지 않는다.
#
# 흐름량의 부호: 포트 a에서 부품 안으로 들어가 포트 b로 나오는 흐름량을 양으로 둔다.
# 즉 흐름량 q는 절점 a의 "나가는 흐름" 합에 +q, 절점 b에 −q로 들어간다.

# ============================================================ 분야 공통 모양
# (1) 소산형: q = G (e_a − e_b).  저항, 댐퍼, 열저항
function evaluate_dissipator!(F, J, view, z, conductance)
    difference = across(z, view, 1) - across(z, view, 2)
    flow = conductance * difference
    add_flow!(F, view, 1, flow)
    add_flow!(F, view, 2, -flow)
    stamp_conductance!(J, view, 1, 2, conductance)
    return nothing
end

# (2) 위치량 저장형: 상태 w = e_a − e_b, 내부 미지수 q (a→b 흐름량), C dw/dt = q.  커패시터, 질량, 열용량
#     부품 식: (e_a − e_b) − w = 0
function evaluate_across_store!(F, J, view, z, x)
    flow = internal(z, view, 1)
    add_flow!(F, view, 1, flow)
    add_flow!(F, view, 2, -flow)
    stamp_internal_flow!(J, view, 1, 2, 1, 1.0)
    add_equation!(F, view, 1, across(z, view, 1) - across(z, view, 2) - state(x, view, 1))
    stamp_across_difference!(J, view, 1, 1, 2)
    return nothing
end

function across_store_derivative!(dx, view, z, storage)
    dx[view.states[1]] = internal(z, view, 1) / storage
    return nothing
end

# (3) 흐름량 저장형: 상태 q (a→b 흐름량), M dq/dt = e_a − e_b.  인덕터, 스프링(M = 1/k)
function evaluate_through_store!(F, view, x)
    flow = state(x, view, 1)
    add_flow!(F, view, 1, flow)
    add_flow!(F, view, 2, -flow)
    return nothing
end

function through_store_derivative!(dx, view, z, inertance)
    dx[view.states[1]] = (across(z, view, 1) - across(z, view, 2)) / inertance
    return nothing
end

# (4) 위치량 원천: e_a − e_b = s(t), 내부 미지수 q.  전압원, 속도원, 온도원
function evaluate_across_source!(F, J, view, z, value)
    flow = internal(z, view, 1)
    add_flow!(F, view, 1, flow)
    add_flow!(F, view, 2, -flow)
    stamp_internal_flow!(J, view, 1, 2, 1, 1.0)
    add_equation!(F, view, 1, across(z, view, 1) - across(z, view, 2) - value)
    stamp_across_difference!(J, view, 1, 1, 2)
    return nothing
end

# (5) 흐름량 원천: a→b 흐름량 q = s(t).  전류원, 힘원, 열흐름원
function evaluate_through_source!(F, view, value)
    add_flow!(F, view, 1, value)
    add_flow!(F, view, 2, -value)
    return nothing
end

# ============================================================ 전기
"저항. i = (v_a − v_b) / R. R [Ω]"
struct Resistor <: Component
    resistance::Float64
end
port_domains(::Resistor) = (Electrical, Electrical)
evaluate!(F, J, c::Resistor, view, z, x, t, mode) = evaluate_dissipator!(F, J, view, z, 1 / c.resistance)

"커패시터. C dv/dt = i, v = v_a − v_b. C [F], 처음 전압 [V]"
struct Capacitor <: Component
    capacitance::Float64
    initial_voltage::Float64
end
Capacitor(capacitance) = Capacitor(capacitance, 0.0)
port_domains(::Capacitor) = (Electrical, Electrical)
n_states(::Capacitor) = 1
n_internals(::Capacitor) = 1
initial_states(c::Capacitor) = [c.initial_voltage]
evaluate!(F, J, c::Capacitor, view, z, x, t, mode) = evaluate_across_store!(F, J, view, z, x)
state_derivatives!(dx, c::Capacitor, view, z, x, t, mode) = across_store_derivative!(dx, view, z, c.capacitance)

"인덕터. L di/dt = v_a − v_b. L [H], 처음 전류 [A]"
struct Inductor <: Component
    inductance::Float64
    initial_current::Float64
end
Inductor(inductance) = Inductor(inductance, 0.0)
port_domains(::Inductor) = (Electrical, Electrical)
n_states(::Inductor) = 1
initial_states(c::Inductor) = [c.initial_current]
evaluate!(F, J, c::Inductor, view, z, x, t, mode) = evaluate_through_store!(F, view, x)
state_derivatives!(dx, c::Inductor, view, z, x, t, mode) = through_store_derivative!(dx, view, z, c.inductance)

"전압원. v_a − v_b = u(t). u(t) [V]"
struct VoltageSource{S} <: Component
    voltage::S
end
port_domains(::VoltageSource) = (Electrical, Electrical)
n_internals(::VoltageSource) = 1
evaluate!(F, J, c::VoltageSource, view, z, x, t, mode) = evaluate_across_source!(F, J, view, z, c.voltage(t))

"전류원. a에서 b로 i(t)가 부품을 지난다. i(t) [A]"
struct CurrentSource{S} <: Component
    current::S
end
port_domains(::CurrentSource) = (Electrical, Electrical)
evaluate!(F, J, c::CurrentSource, view, z, x, t, mode) = evaluate_through_source!(F, view, c.current(t))

"""
    PiecewiseLinearDiode(forward_voltage, on_resistance, off_conductance)

구간 선형 다이오드 (Simscape Diode의 piecewise linear 모델과 같은 식). 양극 a, 음극 b, v = v_a − v_b.
- 켜짐 (v > V_f): i = (v − V_f) / R_on + G_off V_f
- 꺼짐 (v ≤ V_f): i = G_off v

R_on = 0이나 G_off = 0도 다룰 수 있게 매개변수 s 하나로 쓴다 (Modelica DIsc1의 생각).
- 꺼짐: v = V_f + s,          i = G_off (V_f + s)
- 켜짐: v = V_f + R_on s,     i = s + G_off V_f
두 모드는 s = 0에서 v = V_f, i = G_off V_f로 이어진다. 이상 다이오드는 V_f = R_on = G_off = 0이다.
감시 함수: 꺼짐 g = s (v가 V_f를 위로 지남), 켜짐 g = −s (i가 G_off V_f를 아래로 지남). 둘 다 위로 지날 때만.
V_f [V], R_on [Ω], G_off [S]
"""
struct PiecewiseLinearDiode <: Component
    forward_voltage::Float64
    on_resistance::Float64
    off_conductance::Float64
end
IdealDiode() = PiecewiseLinearDiode(0.0, 0.0, 0.0)
port_domains(::PiecewiseLinearDiode) = (Electrical, Electrical)
n_internals(::PiecewiseLinearDiode) = 1
n_guards(::PiecewiseLinearDiode) = 1
guard_directions(::PiecewiseLinearDiode) = [1]
next_mode(::PiecewiseLinearDiode, mode, guard) = 1 - mode   # 0 꺼짐, 1 켜짐

function evaluate!(F, J, c::PiecewiseLinearDiode, view, z, x, t, mode)
    s = internal(z, view, 1)
    voltage = across(z, view, 1) - across(z, view, 2)
    if mode == 1
        current = s + c.off_conductance * c.forward_voltage
        current_slope = 1.0                      # ∂i/∂s
        voltage_slope = c.on_resistance          # ∂v/∂s
        voltage_from_s = c.forward_voltage + c.on_resistance * s
    else
        current = c.off_conductance * (c.forward_voltage + s)
        current_slope = c.off_conductance
        voltage_slope = 1.0
        voltage_from_s = c.forward_voltage + s
    end
    add_flow!(F, view, 1, current)
    add_flow!(F, view, 2, -current)
    stamp_internal_flow!(J, view, 1, 2, 1, current_slope)
    # 부품 식: (v_a − v_b) − v(s) = 0
    add_equation!(F, view, 1, voltage - voltage_from_s)
    stamp_across_difference!(J, view, 1, 1, 2)
    add_jacobian!(J, equation_row(view, 1), internal_column(view, 1), -voltage_slope)
    return nothing
end

function guards!(g, c::PiecewiseLinearDiode, view, z, x, t, mode)
    s = internal(z, view, 1)
    if mode == 1
        g[view.guards[1]] = -s
    else
        g[view.guards[1]] = s
    end
    return nothing
end

"""
    ExponentialDiode(saturation_current, thermal_voltage; emission_coefficient=1, reverse_cutoff=false)

Shockley 다이오드. i = I_S (exp(v / (N U_T)) − 1), v = v_a − v_b.
- 전체 곡선 (기본, Simscape 지수 모델과 같음): 모든 v에서 위 식.
- C21 차단형 (reverse_cutoff = true): v ≤ 0에서 i = 0. v = 0에서 기울기가 꺾이므로 감시 함수 g = v
  (양쪽 방향)로 그 점에서 적분을 나눈다. 모드 1은 v > 0 쪽 식을 쓴다 (꺾임을 지나도 걸음 안에서는 한 식).
I_S [A], U_T [V]
"""
struct ExponentialDiode <: Component
    saturation_current::Float64
    thermal_voltage::Float64
    emission_coefficient::Float64
    reverse_cutoff::Bool
end
ExponentialDiode(saturation_current, thermal_voltage; emission_coefficient=1.0, reverse_cutoff=false) =
    ExponentialDiode(saturation_current, thermal_voltage, emission_coefficient, reverse_cutoff)
port_domains(::ExponentialDiode) = (Electrical, Electrical)
is_linear(::ExponentialDiode) = false
n_guards(c::ExponentialDiode) = c.reverse_cutoff ? 1 : 0
guard_directions(c::ExponentialDiode) = c.reverse_cutoff ? [0] : Int[]
next_mode(::ExponentialDiode, mode, guard) = 1 - mode   # 차단형: 0은 v ≤ 0 쪽, 1은 v > 0 쪽

function evaluate!(F, J, c::ExponentialDiode, view, z, x, t, mode)
    voltage = across(z, view, 1) - across(z, view, 2)
    if c.reverse_cutoff && mode == 0
        return nothing
    end
    scale = c.emission_coefficient * c.thermal_voltage
    exponential = exp(voltage / scale)
    current = c.saturation_current * (exponential - 1)
    conductance = c.saturation_current * exponential / scale
    add_flow!(F, view, 1, current)
    add_flow!(F, view, 2, -current)
    stamp_conductance!(J, view, 1, 2, conductance)
    return nothing
end

function guards!(g, c::ExponentialDiode, view, z, x, t, mode)
    if c.reverse_cutoff
        g[view.guards[1]] = across(z, view, 1) - across(z, view, 2)
    end
    return nothing
end

# ============================================================ 기계 직선 (위치량 속도 [m/s], 흐름량 힘 [N])
"질량. m dv/dt = F. 포트 하나 (다른 쪽은 기준 좌표계). m [kg], 처음 속도 [m/s]"
struct Mass <: Component
    mass::Float64
    initial_velocity::Float64
end
port_domains(::Mass) = (Translational, Translational)   # 둘째 포트는 늘 기준 절점 0에 잇는다
n_states(::Mass) = 1
n_internals(::Mass) = 1
initial_states(c::Mass) = [c.initial_velocity]
evaluate!(F, J, c::Mass, view, z, x, t, mode) = evaluate_across_store!(F, J, view, z, x)
state_derivatives!(dx, c::Mass, view, z, x, t, mode) = across_store_derivative!(dx, view, z, c.mass)

"스프링. 상태는 힘 f [N] (a→b). df/dt = k (v_a − v_b). k [N/m], 처음 힘 [N]"
struct TranslationalSpring <: Component
    stiffness::Float64
    initial_force::Float64
end
port_domains(::TranslationalSpring) = (Translational, Translational)
n_states(::TranslationalSpring) = 1
initial_states(c::TranslationalSpring) = [c.initial_force]
evaluate!(F, J, c::TranslationalSpring, view, z, x, t, mode) = evaluate_through_store!(F, view, x)
state_derivatives!(dx, c::TranslationalSpring, view, z, x, t, mode) = through_store_derivative!(dx, view, z, 1 / c.stiffness)

"댐퍼. f = b (v_a − v_b). b [N·s/m]"
struct TranslationalDamper <: Component
    damping::Float64
end
port_domains(::TranslationalDamper) = (Translational, Translational)
evaluate!(F, J, c::TranslationalDamper, view, z, x, t, mode) = evaluate_dissipator!(F, J, view, z, c.damping)

"힘원. a에서 b로 f(t)가 지난다 (b 쪽 절점을 f(t)로 민다). f(t) [N]"
struct ForceSource{S} <: Component
    force::S
end
port_domains(::ForceSource) = (Translational, Translational)
evaluate!(F, J, c::ForceSource, view, z, x, t, mode) = evaluate_through_source!(F, view, c.force(t))

# ============================================================ 열 (위치량 온도 [K], 흐름량 열흐름 [W])
"열용량. C dT/dt = Q. C [J/K], 처음 온도 [K]. 둘째 포트는 기준 절점 0"
struct ThermalMass <: Component
    heat_capacity::Float64
    initial_temperature::Float64
end
port_domains(::ThermalMass) = (Thermal, Thermal)
n_states(::ThermalMass) = 1
n_internals(::ThermalMass) = 1
initial_states(c::ThermalMass) = [c.initial_temperature]
evaluate!(F, J, c::ThermalMass, view, z, x, t, mode) = evaluate_across_store!(F, J, view, z, x)
state_derivatives!(dx, c::ThermalMass, view, z, x, t, mode) = across_store_derivative!(dx, view, z, c.heat_capacity)

"열저항. Q = (T_a − T_b) / R. R [K/W]"
struct ThermalResistance <: Component
    resistance::Float64
end
port_domains(::ThermalResistance) = (Thermal, Thermal)
evaluate!(F, J, c::ThermalResistance, view, z, x, t, mode) = evaluate_dissipator!(F, J, view, z, 1 / c.resistance)

"온도원. T_a − T_b = T(t). T(t) [K]"
struct TemperatureSource{S} <: Component
    temperature::S
end
port_domains(::TemperatureSource) = (Thermal, Thermal)
n_internals(::TemperatureSource) = 1
evaluate!(F, J, c::TemperatureSource, view, z, x, t, mode) = evaluate_across_source!(F, J, view, z, c.temperature(t))
