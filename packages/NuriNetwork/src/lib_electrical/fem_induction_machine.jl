# 작업 313c: FEM-Parameterized Induction Machine (Squirrel Cage), (Wound Rotor)
# (ee_lib/Electromechanical/Asynchronous/FEM-Parameterized Induction Machine …).
#
# 식 출처: PC Simscape (R2026a) 측정 docs/problems/313c-pc-probe.md 1절, 5절 (블록 원본은 열지 않음). 회전자 자속 기준
# 좌표 (λ_qr = 0)의 dq 식이고, 표 도구는 fem_tables.jl, 회전자 포트 처리는 synchronous_machines_pm.jl의 PMSM과 같다.

"""
    FEMParameterizedInductionMachine(; rotor=:squirrel_cage, pole_pairs=1, interpolation=:linear,
        stator_resistance_Ohm=0.25, rotor_resistance_Ohm=0.14, d_currents_A, q_currents_A, d_flux_table_Wb,
        q_flux_table_Wb, rotor_resistance_frequencies_Hz=Float64[], rotor_resistance_table_Ohm=Float64[],
        inertia_kg_m2=1e-3, damping_N_m_s_rad=0, initial_currents_A=[0, 0, 0], initial_flux_angle_rad=0,
        initial_speed_rad_s=0, initial_angle_rad=0, instrumented=false)

Simscape FEM-Parameterized Induction Machine이다. `rotor=:squirrel_cage`의 포트는 (a1, b1, c1, a2, b2, c2, R, C):
고정자 상 k의 권선은 앞쪽 k1과 뒤쪽 k2 사이에 있다. `rotor=:wound`는 (…, R, C, ra1, rb1, rc1, ra2, rb2, rc2)로 회전자
권선 포트가 더해진다 (회전자 값은 고정자 쪽으로 환산한 값, 권선비 1). 전류는 앞쪽 단자로 들어가는 쪽이 양수다.
θ는 R − C 기계각, ω = dθ/dt, τ는 R 포트로 들어가는 토크다.

회전자 자속 기준 좌표 (λ_qr = 0, 측정 문서 5절). 고정자 (i_ds, i_qs)는 각 θ_e의 Park 변환 (`fem_park`), 회전자 (i_dr, i_qr)는
θ_e − N θ의 Park 변환이고 i_qr = −i_qs다. 상태는 (i_ds, i_qs, i_dr, θ_e, ω, θ)다.

    i_d = i_ds + i_dr,   λ_ds = Λ_d(i_d, i_qs),   λ_qs = Λ_q(i_d, i_qs),   λ_dr = λ_ds − L_σ i_ds,   L_σ = D_qq(i_d, i_qs)
    v_ds = R_s i_ds + D_dd di_d/dt + D_dq di_qs/dt − ω_e λ_qs
    v_qs = R_s i_qs + D_qd di_d/dt + D_qq di_qs/dt + ω_e λ_ds
    v_dr = R_r i_dr + dλ_dr/dt
    ω_s = (v_qr − R_r i_qr) λ_dr/(λ_dr² + 1e-8 Wb²),   dθ_e/dt = ω_e = ω_s + N ω
    T = 1.5 N (λ_ds i_qs − λ_qs i_ds)

Λ_d, Λ_q는 (i_d, i_qs) 자속 표다. 전류 축이 0에서 시작하면 음의 전류로 대칭으로 늘린다 (Λ_d는 i_d의 홀함수·i_qs의 짝함수,
Λ_q는 그 반대). 자속 표는 직선 (smooth는 수정 Akima)으로 보간하고 표 밖은 직선으로 늘린다. 미분 표 D_xy = ∂Λ_x/∂i_y는
늘린 표의 격자점에서 원래 Akima 기울기 (`fem_akima_grid_derivative`)로 만들고, 보간 방식과 관계없이 직선으로 보간하며
표 밖은 끝 값으로 고정한다 (smooth에서 미분 표의 보간은 측정하지 않았다). dλ_dr/dt는 λ_dr 식의 시간 미분이다 (Λ_d와 L_σ의
보간 기울기를 쓴다). 다람쥐장 회전자는 v_dr = v_qr = 0이다.

회전자 저항 표 (`rotor_resistance_frequencies_Hz`, `rotor_resistance_table_Ohm`, 비어 있지 않을 때): R_r(f_r),
f_r = ω_s/(2π) (부호 그대로)를 직선 보간하고 표 밖은 끝 값으로 고정한다. ω_s가 R_r에 달려 있으므로 두 식을 함께 푼다.

기본 표: 표·축 키워드를 하나도 주지 않으면 (`nothing`) 기본 표를 쓴다. 기본 표는 상수 인덕턴스 예시다 (선형 유도기
L_m = 0.03 H, L_σ = 2e-3 H, `fem_induction_example_tables`). 표를 일부만 주면 빠진 표를 `ArgumentError`로 알린다.

영상 전류는 없다 (뒤쪽 단자를 회로에 이어야 공통 전압이 정해진다). 열 포트, 철손, 표 밖 오류 선택지는 없다.
`instrumented=true`이면 출력 (i_ds, i_qs, i_dr [A], λ_ds, λ_qs, λ_dr [Wb], ω_s [rad/s], T [N·m], 동손 [W], θ_e [rad],
ω [rad/s], θ [rad])을 낸다. 동손은 R_s Σ i_k² + 1.5 R_r (i_dr² + i_qr²)다.
"""
struct FEMParameterizedInductionMachine <: Component
    wound::Bool
    pole_pairs::Int
    stator_resistance_Ohm::Float64
    rotor_resistance_Ohm::Float64
    tables::Dict{Symbol, FEMTable}
    resistance_frequencies_Hz::Vector{Float64}
    resistance_table_Ohm::Vector{Float64}
    inertia_kg_m2::Float64
    damping_N_m_s_rad::Float64
    initial_states::Vector{Float64}
    instrumented::Bool
end

# 0에서 시작하는 축을 음의 전류로 대칭으로 늘린다. parity_d, parity_q는 각 축의 부호 (홀함수 −1, 짝함수 +1)다.
function fem_symmetric_induction_table(d_axis, q_axis, values, parity_d, parity_q)
    axis_d = d_axis
    axis_q = q_axis
    table = values
    if axis_d[1] == 0
        mirrored = parity_d .* table[end:-1:2, :]
        table = vcat(mirrored, table)
        axis_d = vcat(-reverse(axis_d[2:end]), axis_d)
    end
    if axis_q[1] == 0
        mirrored = parity_q .* table[:, end:-1:2]
        table = hcat(mirrored, table)
        axis_q = vcat(-reverse(axis_q[2:end]), axis_q)
    end
    return axis_d, axis_q, table
end

# 기본 예시 표의 기계 (선형 유도기): 자화 인덕턴스 L_m, 누설 인덕턴스 L_σ, 전류 축의 끝 값.
const FEM_INDUCTION_EXAMPLE_MAGNETIZING_H = 0.03
const FEM_INDUCTION_EXAMPLE_LEAKAGE_H = 2e-3
const FEM_INDUCTION_EXAMPLE_CURRENT_A = 20.0

"""
    fem_induction_example_tables() -> Dict{Symbol, Any}

`FEMParameterizedInductionMachine`의 기본 표 (키워드 이름 => 값)다. 기본 표는 상수 인덕턴스 예시다: 선형 유도기

    Λ_d(i_d, i_qs) = L_m i_d,   Λ_q(i_d, i_qs) = L_σ i_qs

(L_m = 0.03 H, L_σ = 2e-3 H). 전류 축은 0, 10, 20 A (3점)이고 생성자가 음의 전류로 대칭으로 늘린다.
"""
function fem_induction_example_tables()
    magnetizing_H = FEM_INDUCTION_EXAMPLE_MAGNETIZING_H
    leakage_H = FEM_INDUCTION_EXAMPLE_LEAKAGE_H
    peak_A = FEM_INDUCTION_EXAMPLE_CURRENT_A
    currents = [0.0, peak_A / 2, peak_A]
    example = Dict{Symbol, Any}()
    example[:d_currents_A] = currents
    example[:q_currents_A] = currents
    example[:d_flux_table_Wb] = [magnetizing_H * d_A for d_A in currents, q_A in currents]
    example[:q_flux_table_Wb] = [leakage_H * q_A for d_A in currents, q_A in currents]
    return example
end

function FEMParameterizedInductionMachine(; rotor=:squirrel_cage, pole_pairs=1, interpolation=:linear,
        stator_resistance_Ohm=0.25, rotor_resistance_Ohm=0.14, d_currents_A=nothing, q_currents_A=nothing,
        d_flux_table_Wb=nothing, q_flux_table_Wb=nothing, rotor_resistance_frequencies_Hz=Float64[],
        rotor_resistance_table_Ohm=Float64[], inertia_kg_m2=1e-3, damping_N_m_s_rad=0, initial_currents_A=[0, 0, 0],
        initial_flux_angle_rad=0, initial_speed_rad_s=0, initial_angle_rad=0, instrumented=false)
    if rotor ∉ (:squirrel_cage, :wound)
        throw(ArgumentError("rotor must be :squirrel_cage or :wound"))
    end
    if pole_pairs < 1
        throw(ArgumentError("pole_pairs must be at least 1"))
    end
    if interpolation ∉ (:linear, :smooth)
        throw(ArgumentError("interpolation must be :linear or :smooth"))
    end
    # 표 키워드를 하나도 주지 않았으면 예시 표 (상수 인덕턴스)를 쓴다.
    given = (; d_currents_A, q_currents_A, d_flux_table_Wb, q_flux_table_Wb)
    example = fem_example_when_missing(given, fem_induction_example_tables())
    d_axis = fem_required_axis(d_currents_A, :d_currents_A, example)
    q_axis = fem_required_axis(q_currents_A, :q_currents_A, example)
    d_flux = fem_required_table(d_flux_table_Wb, :d_flux_table_Wb, example)
    q_flux = fem_required_table(q_flux_table_Wb, :q_flux_table_Wb, example)
    if size(d_flux) != (length(d_axis), length(q_axis)) || size(q_flux) != size(d_flux)
        throw(ArgumentError("flux tables must be length(d_currents_A) × length(q_currents_A)"))
    end
    # Λ_d는 i_d의 홀함수·i_qs의 짝함수, Λ_q는 i_d의 짝함수·i_qs의 홀함수다.
    axis_d, axis_q, d_table = fem_symmetric_induction_table(d_axis, q_axis, d_flux, -1.0, 1.0)
    _, _, q_table = fem_symmetric_induction_table(d_axis, q_axis, q_flux, 1.0, -1.0)
    grid = [axis_d, axis_q]
    tables = Dict{Symbol, FEMTable}()
    tables[:d_flux] = FEMTable(grid, d_table; method=interpolation)
    tables[:q_flux] = FEMTable(grid, q_table; method=interpolation)
    tables[:d_by_d] = FEMTable(grid, fem_akima_grid_derivative(d_table, axis_d, 1); extrapolation=:clamp)
    tables[:d_by_q] = FEMTable(grid, fem_akima_grid_derivative(d_table, axis_q, 2); extrapolation=:clamp)
    tables[:q_by_d] = FEMTable(grid, fem_akima_grid_derivative(q_table, axis_d, 1); extrapolation=:clamp)
    tables[:q_by_q] = FEMTable(grid, fem_akima_grid_derivative(q_table, axis_q, 2); extrapolation=:clamp)
    frequencies = Float64.(collect(rotor_resistance_frequencies_Hz))
    resistances = Float64.(collect(rotor_resistance_table_Ohm))
    if length(frequencies) != length(resistances)
        throw(ArgumentError("rotor resistance table needs one value per frequency"))
    end
    if length(frequencies) == 1 || any(diff(frequencies) .<= 0)
        throw(ArgumentError("rotor_resistance_frequencies_Hz must have at least two increasing values"))
    end
    if any(resistances .<= 0)
        throw(ArgumentError("rotor_resistance_table_Ohm must be positive"))
    end
    start_currents = Float64.(collect(initial_currents_A))
    if length(start_currents) != 3
        throw(ArgumentError("initial_currents_A needs (i_ds, i_qs, i_dr)"))
    end
    states = vcat(start_currents, finite_electrical_parameter(initial_flux_angle_rad, :initial_flux_angle_rad),
        finite_electrical_parameter(initial_speed_rad_s, :initial_speed_rad_s),
        finite_electrical_parameter(initial_angle_rad, :initial_angle_rad))
    return FEMParameterizedInductionMachine(rotor == :wound, Int(pole_pairs),
        ee_positive_parameter(stator_resistance_Ohm, :stator_resistance_Ohm),
        ee_positive_parameter(rotor_resistance_Ohm, :rotor_resistance_Ohm), tables, frequencies, resistances,
        ee_positive_parameter(inertia_kg_m2, :inertia_kg_m2), ee_nonnegative_parameter(damping_N_m_s_rad,
            :damping_N_m_s_rad), states, Bool(instrumented))
end

"""
    FEMParameterizedInductionMachineSquirrelCage(; keywords...)

`FEMParameterizedInductionMachine(; rotor=:squirrel_cage, keywords...)`다.
"""
FEMParameterizedInductionMachineSquirrelCage(; keywords...) =
    FEMParameterizedInductionMachine(; rotor=:squirrel_cage, keywords...)

"""
    FEMParameterizedInductionMachineWoundRotor(; keywords...)

`FEMParameterizedInductionMachine(; rotor=:wound, keywords...)`다.
"""
FEMParameterizedInductionMachineWoundRotor(; keywords...) = FEMParameterizedInductionMachine(; rotor=:wound, keywords...)

function port_domains(component::FEMParameterizedInductionMachine)
    stator = ntuple(_ -> Electrical, 6)
    shaft = (MechanicalRotational, MechanicalRotational)
    if component.wound
        return (stator..., shaft..., ntuple(_ -> Electrical, 6)...)
    end
    return (stator..., shaft...)
end
component_states(::FEMParameterizedInductionMachine) = 6
component_internals(::FEMParameterizedInductionMachine) = 1
momentum_states(::FEMParameterizedInductionMachine) = (5,)
initial_states(component::FEMParameterizedInductionMachine) = copy(component.initial_states)
component_outputs(component::FEMParameterizedInductionMachine) = component.instrumented ? 12 : 0
has_state_dependent_coefficients(::FEMParameterizedInductionMachine) = true

"""
    fem_induction_slip(component, rotor_q_voltage_V, q_current_A, rotor_flux_Wb)

미끄럼 각속도 ω_s [rad/s]와 회전자 저항 R_r [Ohm]를 함께 푼다:

    ω_s = (v_qr + R_r(ω_s/2π) i_qs) λ_dr/(λ_dr² + 1e-8)      (i_qr = −i_qs)

R_r 표는 구간마다 1차식이므로 구간마다 1차 방정식을 풀어 그 구간에 드는 근을 고른다 (끝 바깥은 상수). 근이 여럿이면
가장 낮은 미끄럼의 근을 쓴다.
"""
function fem_induction_slip(component::FEMParameterizedInductionMachine, rotor_q_voltage_V, q_current_A, rotor_flux_Wb)
    gain = rotor_flux_Wb / (rotor_flux_Wb^2 + 1e-8)
    frequencies = component.resistance_frequencies_Hz
    if isempty(frequencies)
        resistance = component.rotor_resistance_Ohm
        return (rotor_q_voltage_V + resistance * q_current_A) * gain, resistance
    end
    values = component.resistance_table_Ohm
    breaks = 2pi .* frequencies
    # 아래 끝 바깥 (R_r = 첫 값).
    slip = (rotor_q_voltage_V + values[1] * q_current_A) * gain
    if slip <= breaks[1]
        return slip, values[1]
    end
    for cell in 1:(length(breaks) - 1)
        slope = (values[cell + 1] - values[cell]) / (breaks[cell + 1] - breaks[cell])
        # R_r = values[cell] + slope (ω_s − breaks[cell])에서 ω_s (1 − slope i_qs g) = (v_qr + (R_c − slope b_c) i_qs) g.
        denominator = 1 - slope * q_current_A * gain
        if denominator != 0
            slip = (rotor_q_voltage_V + (values[cell] - slope * breaks[cell]) * q_current_A) * gain / denominator
            if breaks[cell] <= slip <= breaks[cell + 1]
                return slip, values[cell] + slope * (slip - breaks[cell])
            end
        end
    end
    slip = (rotor_q_voltage_V + values[end] * q_current_A) * gain
    if slip >= breaks[end]
        return slip, values[end]
    end
    throw(ArgumentError("rotor slip equation has no solution with the rotor resistance table"))
end

"""
    fem_induction_fluxes(component, d_stator_A, q_stator_A, d_rotor_A)

(λ_ds, λ_qs, λ_dr [Wb], L_σ [H])다: i_d = i_ds + i_dr, λ_ds = Λ_d(i_d, i_qs), λ_qs = Λ_q(i_d, i_qs), L_σ = D_qq(i_d, i_qs),
λ_dr = λ_ds − L_σ i_ds.
"""
function fem_induction_fluxes(component::FEMParameterizedInductionMachine, d_stator_A, q_stator_A, d_rotor_A)
    tables = component.tables
    point = (d_stator_A + d_rotor_A, q_stator_A)
    d_flux = fem_interpolate(tables[:d_flux], point)
    q_flux = fem_interpolate(tables[:q_flux], point)
    leakage_H = fem_interpolate(tables[:q_by_q], point)
    return d_flux, q_flux, d_flux - leakage_H * d_stator_A, leakage_H
end

# 고정자 권선 전압 (앞쪽 − 뒤쪽)과 회전자 권선 전압 (권선형).
function fem_induction_winding_voltages(component::FEMParameterizedInductionMachine, view, point)
    stator = [across(point, view, k) - across(point, view, k + 3) for k in 1:3]
    if component.wound
        rotor = [across(point, view, k + 8) - across(point, view, k + 11) for k in 1:3]
        return stator, rotor
    end
    return stator, zeros(3)
end

"""
    fem_induction_rates(component, currents_A, stator_voltages_V, rotor_voltages_V, flux_angle_rad, angle_rad, speed_rad_s)

상태 미분 (di_ds/dt, di_qs/dt, di_dr/dt [A/s], ω_e [rad/s])과 (ω_s, R_r)다. `currents_A` = (i_ds, i_qs, i_dr), 전압은 상
권선 전압 (a, b, c)이다. 식은 `FEMParameterizedInductionMachine`을 본다.
"""
function fem_induction_rates(component::FEMParameterizedInductionMachine, currents_A, stator_voltages_V,
        rotor_voltages_V, flux_angle_rad, angle_rad, speed_rad_s)
    d_stator_A, q_stator_A, d_rotor_A = currents_A
    tables = component.tables
    stator_d_V, stator_q_V, _ = fem_park(flux_angle_rad, stator_voltages_V...)
    rotor_d_V, rotor_q_V, _ = fem_park(flux_angle_rad - component.pole_pairs * angle_rad, rotor_voltages_V...)
    d_flux, q_flux, rotor_flux, leakage_H = fem_induction_fluxes(component, d_stator_A, q_stator_A, d_rotor_A)
    slip_rad_s, rotor_Ohm = fem_induction_slip(component, rotor_q_V, q_stator_A, rotor_flux)
    electrical_speed = slip_rad_s + component.pole_pairs * speed_rad_s
    point = (d_stator_A + d_rotor_A, q_stator_A)
    d_by_d = fem_interpolate(tables[:d_by_d], point)
    d_by_q = fem_interpolate(tables[:d_by_q], point)
    q_by_d = fem_interpolate(tables[:q_by_d], point)
    # λ_dr = Λ_d(i_d, i_qs) − L_σ(i_d, i_qs) i_ds의 기울기 (보간식 자체의 기울기).
    flux_by_d = fem_gradient(tables[:d_flux], point, 1)
    flux_by_q = fem_gradient(tables[:d_flux], point, 2)
    leakage_by_d = fem_gradient(tables[:q_by_q], point, 1)
    leakage_by_q = fem_gradient(tables[:q_by_q], point, 2)
    rotor_by_d = flux_by_d - d_stator_A * leakage_by_d
    matrix = [d_by_d d_by_q d_by_d;
              q_by_d leakage_H q_by_d;
              (rotor_by_d - leakage_H) (flux_by_q - d_stator_A * leakage_by_q) rotor_by_d]
    drive = [stator_d_V - component.stator_resistance_Ohm * d_stator_A + electrical_speed * q_flux,
        stator_q_V - component.stator_resistance_Ohm * q_stator_A - electrical_speed * d_flux,
        rotor_d_V - rotor_Ohm * d_rotor_A]
    rates = fem_solve(matrix, drive)
    return rates, electrical_speed, slip_rad_s, rotor_Ohm
end

@inline function evaluate!(residual, jacobian, component::FEMParameterizedInductionMachine, view, point, mode)
    flux_angle_rad = state(point, view, 4)
    stator = fem_inverse_park(flux_angle_rad, state(point, view, 1), state(point, view, 2), 0.0)
    for k in 1:3
        add_flow!(residual, view, k, stator[k])
        add_flow!(residual, view, k + 3, -stator[k])
    end
    if component.wound
        rotor_rad = flux_angle_rad - component.pole_pairs * state(point, view, 6)
        rotor = fem_inverse_park(rotor_rad, state(point, view, 3), -state(point, view, 2), 0.0)
        for k in 1:3
            add_flow!(residual, view, k + 8, rotor[k])
            add_flow!(residual, view, k + 11, -rotor[k])
        end
    end
    return ee_stamp_rotor!(residual, jacobian, view, point, 8, 7, 1, 5)
end

"""
    fem_induction_torque_N_m(component, d_stator_A, q_stator_A, d_rotor_A)

전기 토크 T = 1.5 N (λ_ds i_qs − λ_qs i_ds) [N·m]다.
"""
function fem_induction_torque_N_m(component::FEMParameterizedInductionMachine, d_stator_A, q_stator_A, d_rotor_A)
    d_flux, q_flux, _, _ = fem_induction_fluxes(component, d_stator_A, q_stator_A, d_rotor_A)
    return 1.5 * component.pole_pairs * (d_flux * q_stator_A - q_flux * d_stator_A)
end

@inline function state_derivatives!(dx, component::FEMParameterizedInductionMachine, view, point, mode)
    currents = (state(point, view, 1), state(point, view, 2), state(point, view, 3))
    flux_angle_rad = state(point, view, 4)
    speed_rad_s = state(point, view, 5)
    angle_rad = state(point, view, 6)
    stator_V, rotor_V = fem_induction_winding_voltages(component, view, point)
    rates, electrical_speed, _, _ = fem_induction_rates(component, currents, stator_V, rotor_V, flux_angle_rad,
        angle_rad, speed_rad_s)
    for k in 1:3
        dx[view.states[k]] = rates[k]
    end
    dx[view.states[4]] = electrical_speed
    torque_N_m = fem_induction_torque_N_m(component, currents...)
    dx[view.states[5]] = ee_rotor_acceleration(torque_N_m, speed_rad_s, internal(point, view, 1),
        component.inertia_kg_m2, component.damping_N_m_s_rad)
    dx[view.states[6]] = speed_rad_s
    return nothing
end

@inline function component_outputs!(y, component::FEMParameterizedInductionMachine, view, point, mode)
    if component.instrumented
        d_stator_A = state(point, view, 1)
        q_stator_A = state(point, view, 2)
        d_rotor_A = state(point, view, 3)
        flux_angle_rad = state(point, view, 4)
        d_flux, q_flux, rotor_flux, _ = fem_induction_fluxes(component, d_stator_A, q_stator_A, d_rotor_A)
        stator_V, rotor_V = fem_induction_winding_voltages(component, view, point)
        rotor_q_V = fem_park(flux_angle_rad - component.pole_pairs * state(point, view, 6), rotor_V...)[2]
        slip_rad_s, rotor_Ohm = fem_induction_slip(component, rotor_q_V, q_stator_A, rotor_flux)
        stator = fem_inverse_park(flux_angle_rad, d_stator_A, q_stator_A, 0.0)
        copper_W = component.stator_resistance_Ohm * sum(abs2, stator) + 1.5 * rotor_Ohm * (d_rotor_A^2 + q_stator_A^2)
        y[view.outputs[1]] = d_stator_A
        y[view.outputs[2]] = q_stator_A
        y[view.outputs[3]] = d_rotor_A
        y[view.outputs[4]] = d_flux
        y[view.outputs[5]] = q_flux
        y[view.outputs[6]] = rotor_flux
        y[view.outputs[7]] = slip_rad_s
        y[view.outputs[8]] = fem_induction_torque_N_m(component, d_stator_A, q_stator_A, d_rotor_A)
        y[view.outputs[9]] = copper_W
        y[view.outputs[10]] = flux_angle_rad
        y[view.outputs[11]] = state(point, view, 5)
        y[view.outputs[12]] = state(point, view, 6)
    end
    return nothing
end
