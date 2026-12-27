# 작업 313d: Simscape Electrical Motor & Drive (System Level).
# 식은 PC 측정 docs/problems/313c-pc-probe.md 6, 8절과 기록 md_ 10사례에서 찾았다.

# 간헐 과토크 기록: 간헐 상태인지와 그 상태에 들어간 시각 [s].
struct EEMotorDriveRecord
    intermittent::Bool
    since_s::Float64
end

# 구동 전압이 이 값 [V]보다 작으면 전류 식의 분모를 이 값으로 둔다 (Simscape는 v ≤ 0에서 오류로 멈춘다).
const EE_MOTOR_DRIVE_MINIMUM_VOLTAGE_V = 1e-3

"""
    MotorDriveSystemLevel(; time_constant_s=0.02, limit_model=:table, limit_speeds_rad_s=[0, 200, 500, 800],
        limit_torques_N_m=[0.1, 0.08, 0.05, 0], max_torque_N_m=0.1, max_power_W=30, limit_voltages_V=[6, 20, 30],
        limit_torques_2d_N_m, loss_model=:efficiency, efficiency_percent=100, efficiency_speed_rad_s=3750·π/30,
        efficiency_torque_N_m=0.08, iron_loss_W=0, base_loss_W=0, loss_speeds_rad_s=[-400, -100, 0, 150, 400],
        loss_torques_N_m=[0, 0.03, 0.06, 0.09], losses_W, efficiencies_percent, series_resistance_Ohm=0,
        inertia_kg_m2=5e-6, damping_N_m_s_rad=1e-5, overtorque=false, intermittent_torques_N_m=[0.3, 0.24, 0.15, 0],
        overtorque_time_s=30, recovery_time_s=60, enable_switch=false, switch_threshold=0.5,
        initial_torque_N_m=0, initial_speed_rad_s=0, instrumented=false)

Simscape Electrical Motor & Drive (System Level)다. 포트 (+, −, R, C): 직류 +, 직류 −, 회전자, 케이스. 입력: 토크 지령
T_ref [N·m], (`enable_switch=true`이면) 공급 스위치 신호. 출력: 회전자 속도 ω = ω_R − ω_C [rad/s].
관성 J가 양수일 때 상태는 지연한 지령 T_f와 ω이고, 내부 미지수는 R 절점이 회전자에 주는 토크 τ와 + 단자로 들어가는 전류 i다.
J = 0이면 T_f만 상태로 두고 ω = ω_R − ω_C, τ + T − λω = 0으로 축과 연성한다. 이때 초기 속도는 외부 축에서 정한다.

    T_c dT_f/dt = T_ref − T_f,   T = clip(T_f, ±T_lim),   J dω/dt = T − λ ω + τ
    i = (T ω + P_loss)/v,   v = v₊ − v₋ − R_s i (직렬 저항 뒤의 전압)

- 한계 T_lim (`limit_model`): `:table`은 |ω|로 직선 보간 (범위 밖은 끝 값), `:torque_power`는 min(T_max, P_max/|ω|),
  `:table_2d`는 (|ω|, v)로 이중 선형 보간 (범위 밖은 끝 값, 표는 속도 × 전압)이다.
- 손실 P_loss (`loss_model`): `:efficiency`는 P_base + k T² + P_iron (ω/ω₁)², k = (T₁ω₁(1/η − 1) − P_base − P_iron)/T₁².
  `:loss_table`은 P(ω', |T|), ω' = sign(T) ω (이중 선형, 두 축 모두 범위 밖은 끝 값). `:efficiency_table`은 격자점에서
  손실로 바꾼 표 (ω ≥ 0: T ω (1/η − 1), ω < 0: |T ω| (1 − η))를 같은 방법으로 읽는다.
- **손실 표의 아래쪽 속도 끝은 끝 값으로 고정한다.** Simscape는 ω' < ω_min에서 2ω_min − ω'로 거울처럼 접어 읽는다
  (측정 문서 8절). 이 영역은 Simscape와 다르다.
- 간헐 과토크 (`overtorque=true`): '연속' 상태에서 시작한다 (시각 0). 연속 → 간헐: 연속 상태가 회복 시간 이상 지났고
  |T_ref| > T_lim,연속일 때. 간헐 → 연속: 과토크 시간이 지났거나 |T_ref| < T_lim,연속일 때. 간헐 상태에서는
  `intermittent_torques_N_m` (같은 속도 축)으로 자른다. 비교에는 지연하지 않은 T_ref를 쓴다.
- **공급 스위치 신호는 Simscape와 같이 1 (문턱 위)이 꺼짐, 0이 켜짐이다.** 꺼지면 T = 0, i = 0, P_loss = 0이다.
  지연 상태 T_f는 계속 움직인다.
- 소산 전력 (계측 출력) = P_loss + λ ω² (꺼지면 λ ω²).
- v < 1e-3 V이면 전류 식의 분모를 1e-3 V로 둔다 (Simscape는 v ≤ 0에서 오류로 멈춘다).

`instrumented=true`이면 출력에 (T_f, T_lim, T, 소산 전력 [W])을 더한다. 열 포트와 온도별 표, 손실의 전압 축은 없다.
"""
struct MotorDriveSystemLevel <: Component
    time_constant_s::Float64
    limit_model::Symbol
    limit_speeds_rad_s::Vector{Float64}
    limit_torques_N_m::Vector{Float64}
    max_torque_N_m::Float64
    max_power_W::Float64
    limit_voltages_V::Vector{Float64}
    limit_torques_2d_N_m::Matrix{Float64}
    loss_model::Symbol
    loss_coefficient::Float64
    base_loss_W::Float64
    iron_loss_W::Float64
    efficiency_speed_rad_s::Float64
    loss_speeds_rad_s::Vector{Float64}
    loss_torques_N_m::Vector{Float64}
    losses_W::Matrix{Float64}
    series_resistance_Ohm::Float64
    inertia_kg_m2::Float64
    damping_N_m_s_rad::Float64
    overtorque::Bool
    intermittent_torques_N_m::Vector{Float64}
    overtorque_time_s::Float64
    recovery_time_s::Float64
    enable_switch::Bool
    switch_threshold::Float64
    initial_torque_N_m::Float64
    initial_speed_rad_s::Float64
    instrumented::Bool
    memory::Vector{EEMotorDriveRecord}
end

function ee_motor_drive_vector(values, name, count, active)
    vector = [finite_electrical_parameter(value, name) for value in values]
    if active && length(vector) != count
        throw(ArgumentError("$name must have $count values"))
    end
    return vector
end

"""
    motor_drive_efficiency_losses(speeds_rad_s, torques_N_m, efficiencies_percent)

효율 표 η(ω, T) [%]를 격자점의 손실 표 [W]로 바꾼다. ω ≥ 0이면 T ω (1/η − 1), ω < 0이면 |T ω| (1 − η)다.
"""
function motor_drive_efficiency_losses(speeds_rad_s, torques_N_m, efficiencies_percent)
    losses = zeros(length(speeds_rad_s), length(torques_N_m))
    for row in eachindex(speeds_rad_s)
        for column in eachindex(torques_N_m)
            efficiency = efficiencies_percent[row, column] / 100
            if efficiency <= 0 || efficiency > 1
                throw(ArgumentError("efficiencies_percent must be in (0, 100]"))
            end
            power_W = torques_N_m[column] * speeds_rad_s[row]
            if speeds_rad_s[row] >= 0
                losses[row, column] = power_W * (1 / efficiency - 1)
            else
                losses[row, column] = abs(power_W) * (1 - efficiency)
            end
        end
    end
    return losses
end

function MotorDriveSystemLevel(; time_constant_s=0.02, limit_model=:table, limit_speeds_rad_s=[0, 200, 500, 800],
        limit_torques_N_m=[0.1, 0.08, 0.05, 0], max_torque_N_m=0.1, max_power_W=30, limit_voltages_V=[6, 20, 30],
        limit_torques_2d_N_m=[0.05 0.1 0.12; 0.04 0.09 0.11; 0.02 0.06 0.08; 0 0 0.03], loss_model=:efficiency,
        efficiency_percent=100, efficiency_speed_rad_s=3750 * pi / 30, efficiency_torque_N_m=0.08, iron_loss_W=0,
        base_loss_W=0, loss_speeds_rad_s=[-400, -100, 0, 150, 400], loss_torques_N_m=[0, 0.03, 0.06, 0.09],
        losses_W=[2 2.5 3 4; 1 1.2 1.5 2; 0.5 0.6 0.8 1.2; 1.1 1.4 1.7 2.3; 2.2 2.6 3.3 4.5],
        efficiencies_percent=[80 82 85 83; 75 78 80 81; 50 55 60 65; 76 79 82 81; 81 84 86 85],
        series_resistance_Ohm=0, inertia_kg_m2=5e-6, damping_N_m_s_rad=1e-5, overtorque=false,
        intermittent_torques_N_m=[0.3, 0.24, 0.15, 0], overtorque_time_s=30, recovery_time_s=60, enable_switch=false,
        switch_threshold=0.5, initial_torque_N_m=0, initial_speed_rad_s=0, instrumented=false)
    if limit_model ∉ (:table, :torque_power, :table_2d)
        throw(ArgumentError("limit_model must be :table, :torque_power or :table_2d"))
    end
    if loss_model ∉ (:efficiency, :loss_table, :efficiency_table)
        throw(ArgumentError("loss_model must be :efficiency, :loss_table or :efficiency_table"))
    end
    speeds = ee_increasing_points(limit_speeds_rad_s, :limit_speeds_rad_s)
    if speeds[1] < 0
        throw(ArgumentError("limit_speeds_rad_s must be nonnegative"))
    end
    # 속도 축의 길이는 선택한 표에만 적용한다. 다른 방식의 기본 표는 4점일 수 있다.
    torques = ee_motor_drive_vector(limit_torques_N_m, :limit_torques_N_m, length(speeds), limit_model === :table)
    intermittent = ee_motor_drive_vector(intermittent_torques_N_m, :intermittent_torques_N_m,
        length(speeds), Bool(overtorque))
    voltages = ee_increasing_points(limit_voltages_V, :limit_voltages_V)
    table_2d = ee_table_matrix(limit_torques_2d_N_m)
    if limit_model === :table_2d && size(table_2d) != (length(speeds), length(voltages))
        throw(ArgumentError("limit_torques_2d_N_m must have size (length(limit_speeds_rad_s), length(limit_voltages_V))"))
    end
    # 효율 한 점의 손실 계수 k.
    efficiency = ee_positive_parameter(efficiency_percent, :efficiency_percent) / 100
    if efficiency > 1
        throw(ArgumentError("efficiency_percent must not exceed 100"))
    end
    rated_speed = ee_positive_parameter(efficiency_speed_rad_s, :efficiency_speed_rad_s)
    rated_torque = ee_positive_parameter(efficiency_torque_N_m, :efficiency_torque_N_m)
    base_W = ee_nonnegative_parameter(base_loss_W, :base_loss_W)
    iron_W = ee_nonnegative_parameter(iron_loss_W, :iron_loss_W)
    coefficient = (rated_torque * rated_speed * (1 / efficiency - 1) - base_W - iron_W) / rated_torque^2
    if coefficient < 0
        throw(ArgumentError("base_loss_W + iron_loss_W must not exceed the loss at the efficiency point"))
    end
    loss_speeds = ee_increasing_points(loss_speeds_rad_s, :loss_speeds_rad_s)
    loss_torques = ee_increasing_points(loss_torques_N_m, :loss_torques_N_m)
    if loss_torques[1] < 0
        throw(ArgumentError("loss_torques_N_m must be nonnegative"))
    end
    if loss_model === :efficiency_table
        losses = motor_drive_efficiency_losses(loss_speeds, loss_torques, ee_table_matrix(efficiencies_percent))
    else
        losses = ee_table_matrix(losses_W)
    end
    if size(losses) != (length(loss_speeds), length(loss_torques))
        throw(ArgumentError("loss table must have size (length(loss_speeds_rad_s), length(loss_torques_N_m))"))
    end
    return MotorDriveSystemLevel(ee_positive_parameter(time_constant_s, :time_constant_s), limit_model, speeds,
        torques, ee_nonnegative_parameter(max_torque_N_m, :max_torque_N_m),
        ee_nonnegative_parameter(max_power_W, :max_power_W), voltages, table_2d, loss_model, coefficient, base_W,
        iron_W, rated_speed, loss_speeds, loss_torques, losses,
        ee_nonnegative_parameter(series_resistance_Ohm, :series_resistance_Ohm),
        ee_nonnegative_parameter(inertia_kg_m2, :inertia_kg_m2), ee_nonnegative_parameter(damping_N_m_s_rad, :damping_N_m_s_rad),
        Bool(overtorque), intermittent, ee_positive_parameter(overtorque_time_s, :overtorque_time_s),
        ee_positive_parameter(recovery_time_s, :recovery_time_s), Bool(enable_switch),
        finite_electrical_parameter(switch_threshold, :switch_threshold),
        finite_electrical_parameter(initial_torque_N_m, :initial_torque_N_m),
        finite_electrical_parameter(initial_speed_rad_s, :initial_speed_rad_s), Bool(instrumented),
        [EEMotorDriveRecord(false, 0.0)])
end

port_domains(::MotorDriveSystemLevel) = (Electrical, Electrical, MechanicalRotational, MechanicalRotational)
component_states(component::MotorDriveSystemLevel) = component.inertia_kg_m2 == 0 ? 1 : 2
component_internals(::MotorDriveSystemLevel) = 2
component_inputs(component::MotorDriveSystemLevel) = component.enable_switch ? 2 : 1
component_outputs(component::MotorDriveSystemLevel) = component.instrumented ? 5 : 1
momentum_states(component::MotorDriveSystemLevel) = component.inertia_kg_m2 == 0 ? () : (2,)
function initial_states(component::MotorDriveSystemLevel)
    if component.inertia_kg_m2 == 0
        return [component.initial_torque_N_m]
    end
    return [component.initial_torque_N_m, component.initial_speed_rad_s]
end
is_linear(::MotorDriveSystemLevel) = false
initial_mode(::MotorDriveSystemLevel) = 1
settled_mode(::MotorDriveSystemLevel, view, point, mode) = mode
component_guards(component::MotorDriveSystemLevel) = component.overtorque ? 1 : 0
guard_directions(component::MotorDriveSystemLevel) = component.overtorque ? (1,) : ()

# 표를 [low, high]로 자른 1차원 선형 보간 (값만).
function ee_motor_drive_clamped(points, values, x)
    return ee_table_value(points, values, x, :clamp)[1]
end

# 두 축 모두 범위 밖을 끝 값으로 자르는 이중 선형 보간. x, y는 실수 또는 이중수다.
function ee_motor_drive_bilinear(row_points, column_points, table, x, y)
    x = clamp_dual(x, row_points[1], row_points[end])
    y = clamp_dual(y, column_points[1], column_points[end])
    row = clamp(searchsortedlast(row_points, dual_value(x)), 1, length(row_points) - 1)
    column = clamp(searchsortedlast(column_points, dual_value(y)), 1, length(column_points) - 1)
    ratio_row = (x - row_points[row]) / (row_points[row + 1] - row_points[row])
    ratio_column = (y - column_points[column]) / (column_points[column + 1] - column_points[column])
    lower = table[row, column] + (table[row + 1, column] - table[row, column]) * ratio_row
    upper = table[row, column + 1] + (table[row + 1, column + 1] - table[row, column + 1]) * ratio_row
    return lower + (upper - lower) * ratio_column
end

@inline function clamp_dual(value, low, high)
    if value < low
        return zero(value) + low
    elseif value > high
        return zero(value) + high
    end
    return value
end

"""
    motor_drive_torque_limit(component, speed_rad_s, voltage_V, intermittent)

토크 한계 T_lim [N·m]다 (식은 `MotorDriveSystemLevel`). `intermittent`가 참이면 간헐 과토크 표를 쓴다.
"""
function motor_drive_torque_limit(component::MotorDriveSystemLevel, speed_rad_s, voltage_V, intermittent)
    speed = abs(speed_rad_s)
    if intermittent
        # 과토크를 끈 부품에서도 사용자가 표를 직접 조회할 수 있다.
        if length(component.intermittent_torques_N_m) != length(component.limit_speeds_rad_s)
            throw(ArgumentError("intermittent_torques_N_m must match limit_speeds_rad_s for intermittent operation"))
        end
        return ee_motor_drive_clamped(component.limit_speeds_rad_s, component.intermittent_torques_N_m, speed)
    elseif component.limit_model === :torque_power
        if speed * component.max_torque_N_m > component.max_power_W
            return component.max_power_W / speed
        end
        return component.max_torque_N_m
    elseif component.limit_model === :table_2d
        return ee_motor_drive_bilinear(component.limit_speeds_rad_s, component.limit_voltages_V,
            component.limit_torques_2d_N_m, speed, voltage_V)
    end
    return ee_motor_drive_clamped(component.limit_speeds_rad_s, component.limit_torques_N_m, speed)
end

"""
    motor_drive_loss(component, torque_N_m, speed_rad_s)

전력 손실 P_loss [W]다 (식은 `MotorDriveSystemLevel`). 손실 표의 범위 밖은 끝 값이다.
"""
function motor_drive_loss(component::MotorDriveSystemLevel, torque_N_m, speed_rad_s)
    if component.loss_model === :efficiency
        return component.base_loss_W + component.loss_coefficient * torque_N_m^2 +
            component.iron_loss_W * (speed_rad_s / component.efficiency_speed_rad_s)^2
    end
    # ω' = sign(T) ω (T = 0이면 0).
    folded_speed = sign(dual_value(torque_N_m)) * speed_rad_s
    return ee_motor_drive_bilinear(component.loss_speeds_rad_s, component.loss_torques_N_m, component.losses_W,
        folded_speed, abs(torque_N_m))
end

ee_motor_drive_switch_off(component::MotorDriveSystemLevel, point, view) =
    component.enable_switch && input(point, view, 2) > component.switch_threshold

"""
    motor_drive_torque(component, lagged_N_m, speed_rad_s, voltage_V, mode)

(T_lim, T)를 돌려준다. T = clip(T_f, ±T_lim)이다.
"""
function motor_drive_torque(component::MotorDriveSystemLevel, lagged_N_m, speed_rad_s, voltage_V, mode)
    intermittent = component.memory[mode].intermittent
    limit = motor_drive_torque_limit(component, speed_rad_s, voltage_V, intermittent)
    torque = lagged_N_m
    if lagged_N_m > limit
        torque = limit
    elseif lagged_N_m < -limit
        torque = -limit
    end
    return limit, torque
end

# 전류 식의 잔차 i − (T ω + P_loss)/max(v, v_min) (꺼지면 i).
function ee_motor_drive_current_residual(component::MotorDriveSystemLevel, terminal_V, current_A, lagged_N_m,
        speed_rad_s, off, mode)
    if off
        return current_A
    end
    drive_V = terminal_V - component.series_resistance_Ohm * current_A
    torque = motor_drive_torque(component, lagged_N_m, speed_rad_s, drive_V, mode)[2]
    power_W = torque * speed_rad_s + motor_drive_loss(component, torque, speed_rad_s)
    denominator = drive_V < EE_MOTOR_DRIVE_MINIMUM_VOLTAGE_V ? zero(drive_V) + EE_MOTOR_DRIVE_MINIMUM_VOLTAGE_V :
        drive_V
    return current_A - power_W / denominator
end

ee_motor_drive_voltage(component::MotorDriveSystemLevel, point, view) =
    across(point, view, 1) - across(point, view, 2) - component.series_resistance_Ohm * internal(point, view, 2)

@inline function ee_motor_drive_speed(component, view, point)
    if component.inertia_kg_m2 == 0
        return across(point, view, 3) - across(point, view, 4)
    end
    return state(point, view, 2)
end

# 관성이 없을 때는 회전 속도도 대수 미지수다. 두 식 모두 전압·전류·속도에 대한 미분을 넣는다.
@inline function ee_stamp_drive_equation!(residual, jacobian, view, index, equation)
    add_equation!(residual, view, index, equation.value)
    row = view.internals[index]
    add_jacobian!(jacobian, row, port_node(view, 1), equation.partials[1])
    add_jacobian!(jacobian, row, port_node(view, 2), -equation.partials[1])
    add_jacobian!(jacobian, row, view.internals[2], equation.partials[2])
    add_jacobian!(jacobian, row, port_node(view, 3), equation.partials[3])
    add_jacobian!(jacobian, row, port_node(view, 4), -equation.partials[3])
    return nothing
end

@inline function ee_massless_drive!(residual, jacobian, component, view, point, mode, off, lagged_N_m)
    terminal_V, current_A, speed_rad_s = seed_duals((across(point, view, 1) - across(point, view, 2),
        internal(point, view, 2), ee_motor_drive_speed(component, view, point)))
    equation = ee_motor_drive_current_residual(component, terminal_V, current_A, lagged_N_m, speed_rad_s, off, mode)
    ee_stamp_drive_equation!(residual, jacobian, view, 2, equation)

    # 축 반력 τ는 회전자에 들어오는 쪽을 양으로 둔다.
    drive_V = terminal_V - component.series_resistance_Ohm * current_A
    torque = off ? 0.0 : motor_drive_torque(component, lagged_N_m, speed_rad_s, drive_V, mode)[2]
    reaction_N_m = internal(point, view, 1)
    balance = reaction_N_m + torque - component.damping_N_m_s_rad * speed_rad_s
    ee_stamp_drive_equation!(residual, jacobian, view, 1, balance)
    add_jacobian!(jacobian, view.internals[1], view.internals[1], 1.0)
    add_flow!(residual, view, 3, reaction_N_m)
    add_flow!(residual, view, 4, -reaction_N_m)
    stamp_internal_flow!(jacobian, view, 3, 4, 1, 1.0)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::MotorDriveSystemLevel, view, point, mode)
    off = ee_motor_drive_switch_off(component, point, view)
    lagged_N_m = state(point, view, 1)
    # 전류 i는 + 단자로 들어가 − 단자로 나온다.
    current_A = internal(point, view, 2)
    add_flow!(residual, view, 1, current_A)
    add_flow!(residual, view, 2, -current_A)
    stamp_internal_flow!(jacobian, view, 1, 2, 2, 1.0)
    if component.inertia_kg_m2 == 0
        return ee_massless_drive!(residual, jacobian, component, view, point, mode, off, lagged_N_m)
    end
    speed_rad_s = state(point, view, 2)
    plus_V, minus_V, current = seed_duals((across(point, view, 1), across(point, view, 2), current_A))
    equation = ee_motor_drive_current_residual(component, plus_V - minus_V, current, lagged_N_m, speed_rad_s, off, mode)
    add_equation!(residual, view, 2, equation.value)
    row = view.internals[2]
    add_jacobian!(jacobian, row, port_node(view, 1), equation.partials[1])
    add_jacobian!(jacobian, row, port_node(view, 2), equation.partials[2])
    add_jacobian!(jacobian, row, view.internals[2], equation.partials[3])
    return ee_stamp_rotor!(residual, jacobian, view, point, 4, 3, 1, 2)
end

# 전기 토크 T와 한계 (꺼지면 T = 0).
function ee_motor_drive_operating_point(component::MotorDriveSystemLevel, view, point, mode)
    limit, torque = motor_drive_torque(component, state(point, view, 1), ee_motor_drive_speed(component, view, point),
        ee_motor_drive_voltage(component, point, view), mode)
    if ee_motor_drive_switch_off(component, point, view)
        return limit, 0.0
    end
    return limit, torque
end

@inline function state_derivatives!(dx, component::MotorDriveSystemLevel, view, point, mode)
    lagged_N_m = state(point, view, 1)
    dx[view.states[1]] = (input(point, view, 1) - lagged_N_m) / component.time_constant_s
    if component.inertia_kg_m2 == 0
        return nothing
    end
    speed_rad_s = ee_motor_drive_speed(component, view, point)
    torque = ee_motor_drive_operating_point(component, view, point, mode)[2]
    dx[view.states[2]] = (torque - component.damping_N_m_s_rad * speed_rad_s + internal(point, view, 1)) /
        component.inertia_kg_m2
    return nothing
end

@inline function guards!(values, component::MotorDriveSystemLevel, view, point, mode)
    if component.overtorque
        record = component.memory[mode]
        elapsed_s = point.t - record.since_s
        continuous = motor_drive_torque_limit(component, ee_motor_drive_speed(component, view, point),
            ee_motor_drive_voltage(component, point, view), false)
        demand = abs(input(point, view, 1))
        if record.intermittent
            values[view.guards[1]] = max(elapsed_s - component.overtorque_time_s, continuous - demand)
        else
            values[view.guards[1]] = min(elapsed_s - component.recovery_time_s, demand - continuous)
        end
    end
    return nothing
end

function next_mode(component::MotorDriveSystemLevel, mode, guard, view, point)
    record = component.memory[mode]
    push!(component.memory, EEMotorDriveRecord(!record.intermittent, point.t))
    return length(component.memory)
end

next_mode(component::MotorDriveSystemLevel, mode, guard) =
    throw(ArgumentError("MotorDriveSystemLevel needs the network point for its records"))

@inline function component_outputs!(y, component::MotorDriveSystemLevel, view, point, mode)
    speed_rad_s = ee_motor_drive_speed(component, view, point)
    y[view.outputs[1]] = speed_rad_s
    if component.instrumented
        limit, torque = ee_motor_drive_operating_point(component, view, point, mode)
        dissipated_W = component.damping_N_m_s_rad * speed_rad_s^2
        if !ee_motor_drive_switch_off(component, point, view)
            dissipated_W += motor_drive_loss(component, torque, speed_rad_s)
        end
        y[view.outputs[2]] = state(point, view, 1)
        y[view.outputs[3]] = limit
        y[view.outputs[4]] = torque
        y[view.outputs[5]] = dissipated_W
    end
    return nothing
end
