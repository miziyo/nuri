# 고정 접합 용량과 Lauritzen–Ma 저장 전하를 가진 지수 다이오드다.
# 공개 식은 MathWorks Diode의 Charge Dynamics와 Reverse Recovery 절을 참고했다.

# 선형으로 전류를 내린 시험에서 수명 τ와 통과 시간 T_M을 구한다.
# i_F에서 i_RM까지 걸린 시간을 t_s라 하면, (τ − τ_rr)(1 − exp(−t_s/τ)) = |i_RM| / |di/dt|다.
# 좌변은 τ > τ_rr에서 0부터 t_s까지 증가하므로 양의 뿌리는 하나다.
function recovery_times_s(forward_A, peak_A, slope_A_s, recovery_s)
    positive_electrical_parameter(forward_A, :forward_A)
    positive_electrical_parameter(-peak_A, :peak_A_magnitude)
    positive_electrical_parameter(-slope_A_s, :falling_slope_A_s)
    positive_electrical_parameter(recovery_s, :recovery_s)
    peak_time_s = peak_A / slope_A_s
    sweep_s = (peak_A - forward_A) / slope_A_s
    if !isfinite(sweep_s) || peak_time_s <= 0 || sweep_s <= peak_time_s || recovery_s <= peak_time_s
        throw(ArgumentError("역회복 시간은 역전류가 최댓값에 이르는 시간보다 길어야 합니다."))
    end
    # 역전류가 최댓값의 10%로 작아질 때까지 걸리는 시간을 쓴다.
    decay_s = (recovery_s - peak_time_s) / log(10.0)
    positive_electrical_parameter(decay_s, :decay_s)
    residual_s(lifetime_s) = (lifetime_s - decay_s) * (-expm1(-sweep_s / lifetime_s)) - peak_time_s
    low_s = decay_s
    high_s = decay_s + sweep_s
    positive_electrical_parameter(high_s, :initial_bound_s)
    while residual_s(high_s) < 0
        high_s *= 2
        if !isfinite(high_s)
            throw(ArgumentError("역회복 특성에서 유한한 수명을 구할 수 없습니다."))
        end
    end
    for i in 1:64
        middle_s = low_s + (high_s - low_s) / 2
        if residual_s(middle_s) < 0
            low_s = middle_s
        else
            high_s = middle_s
        end
    end
    lifetime_s = high_s
    transit_s = decay_s * (lifetime_s / (lifetime_s - decay_s))
    positive_electrical_parameter(transit_s, :transit_s)
    return (; lifetime_s, transit_s, decay_s)
end

"""
    RecoveryDiode(; currents_A, voltages_V, series_resistance_Ohm, junction_capacitance_F,
        forward_A, peak_A, slope_A_s, recovery_s, initial_voltage_V=0, initial_storage_A=0)

지수 다이오드의 역회복을 풀며 포트 (+, −)의 전압은 v = v_j + R_s i다.
두 순방향 측정점에서 직렬 저항의 전압 강하를 뺀 뒤 i₀(v_j) = I_s (exp(v_j / V_n) − 1)을 맞춘다.
저장 전하 q_M을 수명 τ로 나눈 상태를 s라 하면 dq_M/dt = i_d − s이고,
i_d = i₀ + (τ/T_M) (i₀ − s), C_j dv_j/dt = i − i_d이다.

역회복 시험의 순방향 전류, 음의 역전류 최솟값, 음의 전류 기울기와 10% 회복 시간을 입력한다.
온도가 일정하고 접합 용량은 고정된 단일 소자다. 역방향 항복이나 열 단자는 지원하지 않는다.
"""
struct RecoveryDiode <: Component
    junction::EEDiode
    series_resistance_Ohm::Float64
    junction_capacitance_F::Float64
    lifetime_s::Float64
    transit_s::Float64
    decay_s::Float64
    initial_voltage_V::Float64
    initial_storage_A::Float64

    function RecoveryDiode(; currents_A, voltages_V, series_resistance_Ohm, junction_capacitance_F,
            forward_A, peak_A, slope_A_s, recovery_s, initial_voltage_V=0, initial_storage_A=0)
        resistance_Ohm = positive_electrical_parameter(series_resistance_Ohm, :series_resistance_Ohm)
        capacitance_F = positive_electrical_parameter(junction_capacitance_F, :junction_capacitance_F)
        if length(currents_A) != 2 || length(voltages_V) != 2
            throw(ArgumentError("순방향 측정점 두 곳의 전류와 전압이 필요합니다."))
        end
        currents = ee_increasing_points(currents_A, :currents_A)
        voltages = ee_increasing_points(voltages_V, :voltages_V)
        junction_V = voltages .- resistance_Ohm .* currents
        if currents[1] <= 0 || junction_V[1] <= 0 || junction_V[2] <= junction_V[1]
            throw(ArgumentError("저항의 전압 강하를 뺀 접합 전압과 전류는 양수이고 증가해야 합니다."))
        end
        junction = EEDiode(; model=:exponential, currents_A=currents, voltages_V=junction_V)
        positive_electrical_parameter(junction.saturation_current_A, :saturation_current_A)
        times = recovery_times_s(forward_A, peak_A, slope_A_s, recovery_s)
        return new(junction, resistance_Ohm, capacitance_F, times.lifetime_s, times.transit_s, times.decay_s,
            finite_electrical_parameter(initial_voltage_V, :initial_voltage_V),
            finite_electrical_parameter(initial_storage_A, :initial_storage_A))
    end
end

port_domains(::RecoveryDiode) = (Electrical, Electrical)
component_internals(::RecoveryDiode) = 1
component_states(::RecoveryDiode) = 2
initial_states(component::RecoveryDiode) = [component.initial_voltage_V, component.initial_storage_A]

@inline function evaluate!(residual, jacobian, component::RecoveryDiode, view, point, mode)
    # 대수 미지수는 단자 전류다. 직렬 저항에는 도통 전류와 충전 전류가 함께 흐른다.
    ee_stamp_voltage_branch!(residual, jacobian, view, point, 1, 2, 1, state(point, view, 1),
        component.series_resistance_Ohm)
    return nothing
end

@inline function state_derivatives!(dx, component::RecoveryDiode, view, point, mode)
    junction_V = state(point, view, 1)
    stored_A = state(point, view, 2)
    static_A, _ = ee_diode_current_A(component.junction, junction_V, 0)
    difference_A = static_A - stored_A
    diode_A = static_A + component.lifetime_s / component.transit_s * difference_A
    dx[view.states[1]] = (internal(point, view, 1) - diode_A) / component.junction_capacitance_F
    dx[view.states[2]] = difference_A / component.decay_s
    return nothing
end
