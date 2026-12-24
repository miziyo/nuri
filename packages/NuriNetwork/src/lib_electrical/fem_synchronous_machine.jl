# 작업 313c: FEM-Parameterized Synchronous Machine (ee_lib/Electromechanical/Synchronous/FEM-Parameterized Synchronous
# Machine).
#
# 식 출처: PC Simscape (R2026a) 측정 docs/problems/313c-pc-probe.md 1절, 3절, 4절, 8절 (블록 원본은 열지 않음). 고정자는
# FEM-Parameterized PMSM의 A상 자속 표 방식 (극좌표, fem_pmsm.jl)과 같고 계자 권선이 더해진다.

"""
    FEMParameterizedSynchronousMachine(; winding=:wye, pole_pairs=4, park_rule=:q_lead_a_q, interpolation=:linear,
        resistance_Ohm=0.013, field_resistance_Ohm=0.1, zero_inductance_H=1.6e-4, current_magnitudes_A,
        current_advances_deg, field_currents_A, angles_deg, a_flux_table_Wb, torque_table_N_m, iron_loss=:none,
        loss_coefficient_tables=Dict(), inertia_kg_m2=0.01, damping_N_m_s_rad=0, initial_currents_A=[0, 0, 0],
        initial_field_current_A=0, initial_speed_rad_s=0, initial_angle_rad=0, instrumented=false)

Simscape FEM-Parameterized Synchronous Machine (펼친 포트)다. 포트는 Y 결선 (a, b, c, n, f+, f−, R, C), 델타 결선
(a, b, c, f+, f−, R, C)다. 상 전류와 계자 전류 I_f (f+로 들어감)는 기계로 들어가는 쪽이 양수, θ는 R − C 기계각이다.
표는 A상 자속 λ_A와 토크 T이고 축은 (I, β, I_f, θ)다 (I = √(i_d² + i_q²), β = atan2(−i_d, i_q), θ는 기계각 [deg]).

고정자 (측정 문서 4절): FEM-Parameterized PMSM의 `:flux_a_polar`와 같다. 격자점에서 A상 표를 1/3 주기 (격자 번호)씩 옮긴
세 표로 λ_d, λ_q를 만들고, 회전 전압 e_k = ω ∂λ_A/∂θ(I, β, I_f, θ_k)를 상마다 읽는다.

    v_dq = R i_dq + [L_dd L_dq; L_qd L_qq] di_dq/dt + [∂λ_d/∂I_f; ∂λ_q/∂I_f] dI_f/dt   (+ e_k를 상에),
    v_0 = R i_0 + L_0 di_0/dt

계자: 계자 자속 λ_f = λ_d(I, β, I_f, θ) − λ_d(I, β, 0, θ) (권선비 1, 3/2 없음)이고

    v_f = R_f I_f + (∂λ_f/∂I_f) dI_f/dt + (∂λ_f/∂i_d) di_d/dt + (∂λ_f/∂i_q) di_q/dt + (∂λ_f/∂θ) ω

미분은 모두 격자점에서 만든 미분 표 (`fem_grid_derivative`)이고 1/3 주기로 접어 읽으며 표 밖은 끝 값으로 고정한다.
Simscape는 마지막 항 (∂λ_f/∂θ)만 한 주기로 접어 (1/3 주기 + 격자 두 칸) 뒤를 끝 값으로 고정한다. 측정 문서 8절 권장안대로
여기서는 다른 항처럼 1/3 주기로 접는다. 토크 표는 직선으로 늘린다. A상 자속 표의 각은 등간격이고 구간 수가 3의 배수여야
한다 (아니면 `ArgumentError`).

철손 (`iron_loss=:coefficients`): 계수 표 (축 (I, β, I_f))로 회전자·고정자마다 P = k_h f + k_J f² + k_e f^1.5,
f = N|ω|/(2π). 토크는 T_e = T − P/(ω + sgn ω · 1 rad/s)이고 회로 전류는 그대로다. 표 키는 FEM-Parameterized PMSM과 같다.

기본 표: 표·축 키워드를 하나도 주지 않으면 (`nothing`) 기본 표를 쓴다. 기본 표는 상수 인덕턴스 예시다 (돌극 선형
동기기 L_d = 3e-4 H, L_q = 2e-4 H, 계자 상호 인덕턴스 0.01 H, `fem_synchronous_example_tables`). 표를 일부만 주면 빠진
표를 `ArgumentError`로 알린다.

Park 규칙은 `fem_park_rule`이다 (기본 q 앞섬, A상이 q축). 열 포트, 펼치지 않은 포트, 표 밖 오류 선택지는 없다.
`instrumented=true`이면 출력 (i_a, i_b, i_c, I_f [A], T_e [N·m], 회전자 철손, 고정자 철손 [W], θ [rad], ω [rad/s])을 낸다.
"""
struct FEMParameterizedSynchronousMachine <: Component
    winding::Symbol
    pole_pairs::Int
    resistance_Ohm::Float64
    field_resistance_Ohm::Float64
    zero_inductance_H::Float64
    park_offset_rad::Float64
    q_sign::Float64
    tables::Dict{Symbol, FEMTable}
    iron_loss::Symbol
    inertia_kg_m2::Float64
    damping_N_m_s_rad::Float64
    initial_states::Vector{Float64}
    instrumented::Bool
end

# 계자 전류 축에서 I_f = 0의 조각 (격자에 없으면 직선 보간·연장).
function fem_zero_field_slice(values, field_currents_A, field_dim)
    count = length(field_currents_A)
    cell = clamp(searchsortedlast(field_currents_A, 0.0), 1, count - 1)
    weight = (0.0 - field_currents_A[cell]) / (field_currents_A[cell + 1] - field_currents_A[cell])
    low = selectdim(values, field_dim, cell:cell)
    high = selectdim(values, field_dim, (cell + 1):(cell + 1))
    return low .+ weight .* (high .- low)
end

# 기본 예시 표의 기계 (돌극 선형 동기기): 상수 인덕턴스 L_d, L_q, 계자 상호 인덕턴스 M_f, 전류 범위.
const FEM_SYNCHRONOUS_EXAMPLE_D_INDUCTANCE_H = 3e-4
const FEM_SYNCHRONOUS_EXAMPLE_Q_INDUCTANCE_H = 2e-4
const FEM_SYNCHRONOUS_EXAMPLE_FIELD_MUTUAL_H = 0.01
const FEM_SYNCHRONOUS_EXAMPLE_CURRENT_A = 100.0
const FEM_SYNCHRONOUS_EXAMPLE_FIELD_CURRENT_A = 10.0

"""
    fem_synchronous_example_tables(pole_pairs) -> Dict{Symbol, Any}

`FEMParameterizedSynchronousMachine`의 기본 표 (키워드 이름 => 값)다. 기본 표는 상수 인덕턴스 예시다: 돌극 선형 동기기

    λ_d = L_d i_d + M_f I_f,   λ_q = L_q i_q,   λ_A = λ_d cos(N θ) − λ_q sin(N θ),
    T = 1.5 N (λ_d i_q − λ_q i_d)

(L_d = 3e-4 H, L_q = 2e-4 H, M_f = 0.01 H, 표의 (I, β, I_f, θ) 좌표, i_d = −I sin β, i_q = I cos β). 축은 I = 0 … 100 A
(3점), β는 `fem_example_advances_deg`, I_f = 0 … 10 A (3점), θ는 `fem_example_angles_deg`다.
"""
function fem_synchronous_example_tables(pole_pairs)
    d_inductance_H = FEM_SYNCHRONOUS_EXAMPLE_D_INDUCTANCE_H
    q_inductance_H = FEM_SYNCHRONOUS_EXAMPLE_Q_INDUCTANCE_H
    field_mutual_H = FEM_SYNCHRONOUS_EXAMPLE_FIELD_MUTUAL_H
    peak_A = FEM_SYNCHRONOUS_EXAMPLE_CURRENT_A
    field_peak_A = FEM_SYNCHRONOUS_EXAMPLE_FIELD_CURRENT_A
    magnitudes = [0.0, peak_A / 2, peak_A]
    advances_deg = fem_example_advances_deg()
    fields = [0.0, field_peak_A / 2, field_peak_A]
    angles_deg = fem_example_angles_deg(pole_pairs)
    angles_rad = deg2rad.(angles_deg)
    flux_a = zeros(length(magnitudes), length(advances_deg), length(fields), length(angles_rad))
    torque = zeros(size(flux_a))
    for index in CartesianIndices(flux_a)
        magnitude = magnitudes[index[1]]
        advance_deg = advances_deg[index[2]]
        field_A = fields[index[3]]
        angle_rad = angles_rad[index[4]]
        # 극좌표 (I, β)에서 i_d = −I sin β, i_q = I cos β.
        d_A = -magnitude * sind(advance_deg)
        q_A = magnitude * cosd(advance_deg)
        d_flux_Wb = d_inductance_H * d_A + field_mutual_H * field_A
        q_flux_Wb = q_inductance_H * q_A
        flux_a[index] = fem_example_phase_a_flux_Wb(d_flux_Wb, q_flux_Wb, pole_pairs * angle_rad)
        torque[index] = 1.5 * pole_pairs * (d_flux_Wb * q_A - q_flux_Wb * d_A)
    end
    example = Dict{Symbol, Any}()
    example[:current_magnitudes_A] = magnitudes
    example[:current_advances_deg] = advances_deg
    example[:field_currents_A] = fields
    example[:angles_deg] = angles_deg
    example[:a_flux_table_Wb] = flux_a
    example[:torque_table_N_m] = torque
    return example
end

function FEMParameterizedSynchronousMachine(; winding=:wye, pole_pairs=4, park_rule=:q_lead_a_q, interpolation=:linear,
        resistance_Ohm=0.013, field_resistance_Ohm=0.1, zero_inductance_H=1.6e-4, current_magnitudes_A=nothing,
        current_advances_deg=nothing, field_currents_A=nothing, angles_deg=nothing, a_flux_table_Wb=nothing,
        torque_table_N_m=nothing, iron_loss=:none, loss_coefficient_tables=Dict(), inertia_kg_m2=0.01,
        damping_N_m_s_rad=0, initial_currents_A=[0, 0, 0], initial_field_current_A=0, initial_speed_rad_s=0,
        initial_angle_rad=0, instrumented=false)
    if winding ∉ (:wye, :delta)
        throw(ArgumentError("winding must be :wye or :delta"))
    end
    if pole_pairs < 1
        throw(ArgumentError("pole_pairs must be at least 1"))
    end
    if interpolation ∉ (:linear, :smooth)
        throw(ArgumentError("interpolation must be :linear or :smooth"))
    end
    pole_count = Int(pole_pairs)
    offset_rad, q_sign = fem_park_rule(park_rule, pole_count)
    # 표 키워드를 하나도 주지 않았으면 예시 표 (상수 인덕턴스)를 쓴다.
    given = (; current_magnitudes_A, current_advances_deg, field_currents_A, angles_deg, a_flux_table_Wb,
        torque_table_N_m)
    example = fem_example_when_missing(given, fem_synchronous_example_tables(pole_count))
    magnitudes = fem_required_axis(current_magnitudes_A, :current_magnitudes_A, example)
    advances = deg2rad.(fem_required_axis(current_advances_deg, :current_advances_deg, example))
    fields = fem_required_axis(field_currents_A, :field_currents_A, example)
    angles = fem_angle_axis_rad(fem_required_axis(angles_deg, :angles_deg, example), pole_count)
    if magnitudes[1] < 0
        throw(ArgumentError("current_magnitudes_A must not be negative"))
    end
    if abs(advances[1] + pi) > 1e-9 || abs(advances[end] - pi) > 1e-9
        throw(ArgumentError("current_advances_deg must run from -180 to 180"))
    end
    grid = [magnitudes, advances, fields, angles]
    wraps = (false, true, false, true)
    tables = Dict{Symbol, FEMTable}()
    flux_a = fem_required_table(a_flux_table_Wb, :a_flux_table_Wb, example)
    tables[:torque] = FEMTable(grid, fem_required_table(torque_table_N_m, :torque_table_N_m, example); periodic=wraps,
        method=interpolation)
    tables[:a_angle] = FEMTable(grid, fem_grid_derivative(flux_a, angles, 4; periodic=true); periodic=wraps,
        extrapolation=:clamp, method=interpolation)
    d_full, q_full, shift = fem_phase_a_to_dq(flux_a, angles, 4, pole_count)
    third_grid = [magnitudes, advances, fields, angles[1:(shift + 1)]]
    d_flux = fem_first_third(d_full, 4, shift)
    q_flux = fem_first_third(q_full, 4, shift)
    field_flux = d_flux .- fem_zero_field_slice(d_flux, fields, 3)
    # 격자점 미분 표: (I, β) 미분을 (i_d, i_q) 미분으로 바꾸고, 계자 전류와 각으로도 미분한다. 표 밖은 끝 값으로 고정한다.
    for (key, flux) in ((:d, d_flux), (:q, q_flux), (:f, field_flux))
        by_magnitude = fem_grid_derivative(flux, magnitudes, 1)
        by_advance = fem_grid_derivative(flux, advances, 2; periodic=true)
        by_d, by_q = fem_polar_to_dq_derivatives(by_magnitude, by_advance, magnitudes, advances, 1, 2)
        tables[Symbol(key, :_by_d)] = FEMTable(third_grid, by_d; periodic=wraps, extrapolation=:clamp,
            method=interpolation)
        tables[Symbol(key, :_by_q)] = FEMTable(third_grid, by_q; periodic=wraps, extrapolation=:clamp,
            method=interpolation)
        tables[Symbol(key, :_by_f)] = FEMTable(third_grid, fem_grid_derivative(flux, fields, 3); periodic=wraps,
            extrapolation=:clamp, method=interpolation)
    end
    # 계자 자속의 각 미분: 측정 문서 8절 권장안대로 다른 미분 표처럼 1/3 주기로 접는다.
    tables[:f_by_angle] = FEMTable(third_grid, fem_grid_derivative(field_flux, angles[1:(shift + 1)], 4;
        periodic=true); periodic=wraps, extrapolation=:clamp, method=interpolation)
    loss = Symbol(iron_loss)
    if loss ∉ (:none, :coefficients)
        throw(ArgumentError("iron_loss must be :none or :coefficients"))
    end
    if loss == :coefficients
        given = Dict(Symbol(key) => value for (key, value) in pairs(loss_coefficient_tables))
        for name in (:rotor_hysteresis, :rotor_eddy, :rotor_excess, :stator_hysteresis, :stator_eddy, :stator_excess)
            if !haskey(given, name)
                throw(ArgumentError("loss_coefficient_tables needs $name"))
            end
            tables[Symbol(:loss_, name)] = FEMTable(grid[1:3], fem_nested_array(given[name]);
                extrapolation=:clamp, method=interpolation)
        end
    end
    start_currents = Float64.(collect(initial_currents_A))
    if length(start_currents) != 3
        throw(ArgumentError("initial_currents_A needs three values"))
    end
    states = vcat(start_currents, finite_electrical_parameter(initial_field_current_A, :initial_field_current_A),
        finite_electrical_parameter(initial_speed_rad_s, :initial_speed_rad_s),
        finite_electrical_parameter(initial_angle_rad, :initial_angle_rad))
    return FEMParameterizedSynchronousMachine(winding, pole_count, ee_positive_parameter(resistance_Ohm,
            :resistance_Ohm), ee_positive_parameter(field_resistance_Ohm, :field_resistance_Ohm),
        ee_positive_parameter(zero_inductance_H, :zero_inductance_H), offset_rad, q_sign, tables, loss,
        ee_positive_parameter(inertia_kg_m2, :inertia_kg_m2), ee_nonnegative_parameter(damping_N_m_s_rad,
            :damping_N_m_s_rad), states, Bool(instrumented))
end

function port_domains(component::FEMParameterizedSynchronousMachine)
    if component.winding == :wye
        return (Electrical, Electrical, Electrical, Electrical, Electrical, Electrical, MechanicalRotational,
            MechanicalRotational)
    end
    return (Electrical, Electrical, Electrical, Electrical, Electrical, MechanicalRotational, MechanicalRotational)
end
component_states(::FEMParameterizedSynchronousMachine) = 6
component_internals(::FEMParameterizedSynchronousMachine) = 1
momentum_states(::FEMParameterizedSynchronousMachine) = (5,)
initial_states(component::FEMParameterizedSynchronousMachine) = copy(component.initial_states)
component_outputs(component::FEMParameterizedSynchronousMachine) = component.instrumented ? 9 : 0
has_state_dependent_coefficients(::FEMParameterizedSynchronousMachine) = true

# 포트 번호 (f+, f−, R, C).
fem_field_ports(component::FEMParameterizedSynchronousMachine) = component.winding == :wye ? (5, 6, 7, 8) : (4, 5, 6, 7)

"""
    fem_synchronous_electrics(component, currents_A, field_A, angle_rad, speed_rad_s)

(i_d, i_q, i_0, I_f) 좌표의 전압 식 계수다. 반환 (L [H] 4×4, e_abc [V] 3, e_f [V], P, Q, N ω, i_dq0, 철손 전 토크 T [N·m])이고

    v_abc = R i_abc + e_abc + Q (L[1:3, :] y),   v_f = R_f I_f + e_f + L[4, :] y,   y = (di_d, di_q, di_0, dI_f)/dt

다 (P는 Park 행렬, Q = P⁻¹). 식은 `FEMParameterizedSynchronousMachine`을 본다.
"""
function fem_synchronous_electrics(component::FEMParameterizedSynchronousMachine, currents_A, field_A, angle_rad,
        speed_rad_s)
    tables = component.tables
    pole_count = component.pole_pairs
    period_rad = 2pi / pole_count
    electrical_rad = pole_count * angle_rad
    d_A, q_A, zero_A = fem_park(electrical_rad, currents_A[1], currents_A[2], currents_A[3])
    sign_q = component.q_sign
    table_q = sign_q * q_A
    magnitude = sqrt(d_A^2 + table_q^2)
    advance = atan(-d_A, table_q)
    table_angle = angle_rad + component.park_offset_rad
    point = (magnitude, advance, field_A, table_angle)
    inductance = zeros(4, 4)
    # 표 좌표 (i_d, s i_q)의 미분을 실제 좌표로: ∂/∂i_q = s ∂/∂(s i_q), q축 자속은 s를 곱한다.
    inductance[1, 1] = fem_interpolate(tables[:d_by_d], point)
    inductance[1, 2] = sign_q * fem_interpolate(tables[:d_by_q], point)
    inductance[1, 4] = fem_interpolate(tables[:d_by_f], point)
    inductance[2, 1] = sign_q * fem_interpolate(tables[:q_by_d], point)
    inductance[2, 2] = fem_interpolate(tables[:q_by_q], point)
    inductance[2, 4] = sign_q * fem_interpolate(tables[:q_by_f], point)
    inductance[3, 3] = component.zero_inductance_H
    inductance[4, 1] = fem_interpolate(tables[:f_by_d], point)
    inductance[4, 2] = sign_q * fem_interpolate(tables[:f_by_q], point)
    inductance[4, 4] = fem_interpolate(tables[:f_by_f], point)
    phase_emf = zeros(3)
    for k in 1:3
        phase_point = (magnitude, advance, field_A, table_angle - (k - 1) * period_rad / 3)
        phase_emf[k] = fem_interpolate(tables[:a_angle], phase_point) * speed_rad_s
    end
    field_emf = fem_interpolate(tables[:f_by_angle], point) * speed_rad_s
    park, inverse = fem_park_matrices(electrical_rad)
    torque = fem_interpolate(tables[:torque], point)
    return inductance, phase_emf, field_emf, park, inverse, pole_count * speed_rad_s, (d_A, q_A, zero_A), torque
end

"""
    fem_synchronous_iron_losses(component, currents_A, field_A, angle_rad, speed_rad_s)

계수 표 철손 (회전자, 고정자) [W]이다: P = k_h f + k_J f² + k_e f^1.5, f = N|ω|/(2π), 계수는 (I, β, I_f) 표다.
"""
function fem_synchronous_iron_losses(component::FEMParameterizedSynchronousMachine, currents_A, field_A, angle_rad,
        speed_rad_s)
    if component.iron_loss == :none
        return 0.0, 0.0
    end
    d_A, q_A, _ = fem_park(component.pole_pairs * angle_rad, currents_A[1], currents_A[2], currents_A[3])
    table_q = component.q_sign * q_A
    point = (sqrt(d_A^2 + table_q^2), atan(-d_A, table_q), field_A)
    frequency_Hz = component.pole_pairs * abs(speed_rad_s) / (2pi)
    tables = component.tables
    rotor_W = fem_interpolate(tables[:loss_rotor_hysteresis], point) * frequency_Hz +
        fem_interpolate(tables[:loss_rotor_eddy], point) * frequency_Hz^2 +
        fem_interpolate(tables[:loss_rotor_excess], point) * frequency_Hz^1.5
    stator_W = fem_interpolate(tables[:loss_stator_hysteresis], point) * frequency_Hz +
        fem_interpolate(tables[:loss_stator_eddy], point) * frequency_Hz^2 +
        fem_interpolate(tables[:loss_stator_excess], point) * frequency_Hz^1.5
    return rotor_W, stator_W
end

"""
    fem_synchronous_torque_N_m(component, currents_A, field_A, angle_rad, speed_rad_s)

철손을 뺀 전기 토크 T_e = T − (P_r + P_s)/(ω + sgn ω · 1 rad/s) [N·m]와 철손 (P_r, P_s) [W]이다.
"""
function fem_synchronous_torque_N_m(component::FEMParameterizedSynchronousMachine, currents_A, field_A, angle_rad,
        speed_rad_s)
    torque = fem_synchronous_electrics(component, currents_A, field_A, angle_rad, speed_rad_s)[8]
    rotor_W, stator_W = fem_synchronous_iron_losses(component, currents_A, field_A, angle_rad, speed_rad_s)
    return torque - fem_loss_torque_N_m(rotor_W + stator_W, speed_rad_s), rotor_W, stator_W
end

"""
    fem_synchronous_voltages(component, currents_A, field_A, current_rates_A_s, field_rate_A_s, angle_rad, speed_rad_s)

상 권선 전압 (v_a, v_b, v_c)와 계자 전압 v_f [V]다 (`fem_synchronous_electrics`). 전류원 기록과 식을 맞춰 볼 때 쓴다.
"""
function fem_synchronous_voltages(component::FEMParameterizedSynchronousMachine, currents_A, field_A, current_rates_A_s,
        field_rate_A_s, angle_rad, speed_rad_s)
    inductance, phase_emf, field_emf, park, inverse, electrical_speed, dq0, _ =
        fem_synchronous_electrics(component, currents_A, field_A, angle_rad, speed_rad_s)
    d_A, q_A, _ = dq0
    rates_dq0 = park * collect(current_rates_A_s) .+ electrical_speed .* [q_A, -d_A, 0.0]
    rates = vcat(rates_dq0, field_rate_A_s)
    phase_V = component.resistance_Ohm .* collect(currents_A) .+ phase_emf .+ inverse * (inductance[1:3, :] * rates)
    field_V = component.field_resistance_Ohm * field_A + field_emf + sum(inductance[4, :] .* rates)
    return phase_V, field_V
end

@inline function evaluate!(residual, jacobian, component::FEMParameterizedSynchronousMachine, view, point, mode)
    current_a = state(point, view, 1)
    current_b = state(point, view, 2)
    current_c = state(point, view, 3)
    if component.winding == :delta
        add_flow!(residual, view, 1, current_a - current_c)
        add_flow!(residual, view, 2, current_b - current_a)
        add_flow!(residual, view, 3, current_c - current_b)
    else
        add_flow!(residual, view, 1, current_a)
        add_flow!(residual, view, 2, current_b)
        add_flow!(residual, view, 3, current_c)
        add_flow!(residual, view, 4, -(current_a + current_b + current_c))
    end
    port_plus, port_minus, port_R, port_C = fem_field_ports(component)
    add_flow!(residual, view, port_plus, state(point, view, 4))
    add_flow!(residual, view, port_minus, -state(point, view, 4))
    return ee_stamp_rotor!(residual, jacobian, view, point, port_C, port_R, 1, 5)
end

@inline function state_derivatives!(dx, component::FEMParameterizedSynchronousMachine, view, point, mode)
    currents = (state(point, view, 1), state(point, view, 2), state(point, view, 3))
    field_A = state(point, view, 4)
    speed_rad_s = state(point, view, 5)
    angle_rad = state(point, view, 6)
    inductance, phase_emf, field_emf, park, inverse, electrical_speed, dq0, torque =
        fem_synchronous_electrics(component, currents, field_A, angle_rad, speed_rad_s)
    port_a = across(point, view, 1)
    port_b = across(point, view, 2)
    port_c = across(point, view, 3)
    if component.winding == :delta
        voltages = [port_a - port_b, port_b - port_c, port_c - port_a]
    else
        neutral_V = across(point, view, 4)
        voltages = [port_a - neutral_V, port_b - neutral_V, port_c - neutral_V]
    end
    port_plus, port_minus, _, _ = fem_field_ports(component)
    field_V = across(point, view, port_plus) - across(point, view, port_minus)
    # (d, q, 0)행: P (v − R i − e_abc) = L[1:3, :] y, 계자행: v_f − R_f I_f − e_f = L[4, :] y.
    stator_drive = park * (voltages .- component.resistance_Ohm .* collect(currents) .- phase_emf)
    drive = vcat(stator_drive, field_V - component.field_resistance_Ohm * field_A - field_emf)
    rates = fem_solve(inductance, drive)
    d_A, q_A, _ = dq0
    phase_rates = inverse * (rates[1:3] .- electrical_speed .* [q_A, -d_A, 0.0])
    for k in 1:3
        dx[view.states[k]] = phase_rates[k]
    end
    dx[view.states[4]] = rates[4]
    rotor_W, stator_W = fem_synchronous_iron_losses(component, currents, field_A, angle_rad, speed_rad_s)
    torque_N_m = torque - fem_loss_torque_N_m(rotor_W + stator_W, speed_rad_s)
    dx[view.states[5]] = ee_rotor_acceleration(torque_N_m, speed_rad_s, internal(point, view, 1),
        component.inertia_kg_m2, component.damping_N_m_s_rad)
    dx[view.states[6]] = speed_rad_s
    return nothing
end

@inline function component_outputs!(y, component::FEMParameterizedSynchronousMachine, view, point, mode)
    if component.instrumented
        currents = (state(point, view, 1), state(point, view, 2), state(point, view, 3))
        field_A = state(point, view, 4)
        speed_rad_s = state(point, view, 5)
        angle_rad = state(point, view, 6)
        torque_N_m, rotor_W, stator_W = fem_synchronous_torque_N_m(component, currents, field_A, angle_rad, speed_rad_s)
        for k in 1:4
            y[view.outputs[k]] = state(point, view, k)
        end
        y[view.outputs[5]] = torque_N_m
        y[view.outputs[6]] = rotor_W
        y[view.outputs[7]] = stator_W
        y[view.outputs[8]] = angle_rad
        y[view.outputs[9]] = speed_rad_s
    end
    return nothing
end
