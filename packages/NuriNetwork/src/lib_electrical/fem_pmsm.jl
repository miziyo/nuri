# 작업 313c: FEM-Parameterized PMSM (ee_lib/Electromechanical/Permanent Magnet/FEM-Parameterized PMSM).
#
# 식 출처: PC Simscape (R2026a) 측정 docs/problems/313c-pc-probe.md 1절, 3절 (블록 원본은 열지 않음). 표 도구는
# fem_tables.jl, 회전자 포트 처리는 synchronous_machines_pm.jl의 PMSM과 같다 (R 포트 토크 τ를 내부 미지수로 둔다).
#
# 상태는 상 권선 전류 (i_a, i_b, i_c)와 회전자 ω, θ다 (관성이 0이면 θ만). 모든 표 방식은 상 전압을 v = R i + M(x) di/dt + e(x) 꼴로 내고,
# 상태 미분은 3×3 연립식 M di/dt = v − R i − e를 풀어 구한다.

const FEM_PMSM_PARAMETERIZATIONS = (:mutual_2d, :sine_2d, :derivative_3d, :derivative_4d, :flux_dq, :flux_dq_polar,
    :flux_a, :flux_a_polar)

"""
    FEMParameterizedPMSM(; parameterization=:mutual_2d, winding=:wye, pole_pairs=6, park_rule=:q_lead_a_d,
        interpolation=:linear, resistance_Ohm=0.013, mutual_inductance_H=2e-5, zero_inductance_H=1.6e-4,
        currents_A, angles_deg, flux_current_slope_table_H, flux_angle_slope_table_Wb_rad, calculate_torque=true,
        torque_table_N_m, d_currents_A, q_currents_A, d_inductance_table_H, q_inductance_table_H, pm_flux_table_Wb,
        a_currents_A, b_currents_A, c_currents_A, a_slope_table_H, b_slope_table_H, c_slope_table_H,
        angle_slope_table_Wb_rad, current_magnitudes_A, current_advances_deg, d_flux_table_Wb, q_flux_table_Wb,
        a_flux_table_Wb, iron_loss=:none, reference_frequency_Hz=60, short_circuit_current_A=95,
        open_circuit_losses_W=[0, 0, 0], short_circuit_losses_W=[0, 0, 0], loss_coefficient_tables=Dict(),
        loss_speeds_rad_s, rotor_loss_table_W, stator_loss_table_W, inertia_kg_m2=0.01, damping_N_m_s_rad=0,
        initial_currents_A=[0, 0, 0], initial_speed_rad_s=0, initial_angle_rad=0, instrumented=false)

Simscape FEM-Parameterized PMSM이다. 포트는 Y 결선 (a, b, c, n, R, C), 델타 결선 (a, b, c, R, C)다. 델타에서 권선 a는
a−b, b는 b−c, c는 c−a 사이에 있다. 상 전류는 기계로 들어가는 쪽이 양수, θ는 R − C 기계각, ω = dθ/dt, τ는 R 포트로
들어가는 토크다. θ_k = θ − k P/3 (k = 0, 1, 2, P = 2π/N), θ_e = N θ, (i_d, i_q, i_0)는 θ_e의 Park 변환 (`fem_park`)이다.

표 방식 (`parameterization`, 측정 문서 3절):
- `:mutual_2d` (기본): 표 (전류, 각) Φ_i, Φ_θ.
  v_k = R i_k + Φ_i(i_k, θ_k) di_k/dt + Φ_θ(i_k, θ_k) ω − M_s Σ_{j≠k} di_j/dt, T = Σ_k T(i_k, θ_k).
  `calculate_torque=true`이면 T 표는 격자점에서 Φ_θ를 전류로 사다리꼴 적분하고 i = 0에서 0이 되게 맞춘 표다.
- `:sine_2d`: 표 (i_d, i_q)의 L_d, L_q, ψ. v_d = R i_d + L_d di_d/dt − N ω L_q i_q,
  v_q = R i_q + L_q di_q/dt + N ω (L_d i_d + ψ), v_0 = R i_0 + L_0 di_0/dt, T = 1.5 N (ψ i_q + (L_d − L_q) i_d i_q).
- `:derivative_3d`, `:derivative_4d`: A상 자속 미분 표 D_a, D_b, D_c, D_θ와 토크 표. 축 (i_d, i_q, θ) / (i_a, i_b, i_c, θ).
  v_k = R i_k + D_a di_k/dt + D_b di_{k+1}/dt + D_c di_{k+2}/dt + D_θ ω (표는 θ_k로, 4차원은 전류도 돌려 읽는다).
- `:flux_dq`, `:flux_dq_polar`: 자속 표 λ_d, λ_q와 토크 표. 축 (i_d, i_q, θ) / (I, β, θ), I = √(i_d² + i_q²),
  β = atan2(−i_d, i_q). L_xy = ∂λ_x/∂i_y와 ∂λ/∂θ는 격자점에서 만든 미분 표 (`fem_grid_derivative`)를 보간한다.
  v_d = R i_d + L_dd di_d/dt + L_dq di_q/dt + (∂λ_d/∂θ) ω − N ω λ_q,
  v_q = R i_q + L_qd di_d/dt + L_qq di_q/dt + (∂λ_q/∂θ) ω + N ω λ_d, v_0 = R i_0 + L_0 di_0/dt.
- `:flux_a`, `:flux_a_polar`: A상 자속 표 λ_A와 토크 표. 회전 전압 e_k = ω ∂λ_A/∂θ(전류, θ_k)를 상마다 읽는다.
  인덕턴스는 격자점에서 A상 표를 1/3 주기 (격자 번호)씩 옮긴 세 표로 λ_d, λ_q를 만들고 전류로 미분한 표를 1/3 주기로
  접어 읽는다: v_dq = L di_dq/dt, v_0 = L_0 di_0/dt를 역 Park로 상에 더한다. 각 격자는 등간격이고 구간 수가 3의 배수여야
  한다 (아니면 `ArgumentError`; Simscape는 받지만 틀린 인덕턴스를 낸다, 측정 문서 8절).

표 밖 (측정 문서 1절): 미분 표 방식 (`:mutual_2d`, `:sine_2d`, 3·4차원)은 모두 직선으로 늘린다. 자속 표 방식에서 만든
미분 표는 끝 값으로 고정하고, 자속·토크 표는 직선으로 늘린다. 각 축은 한 주기 (360/N 도)를 덮어야 하고 첫 값과 마지막
값이 같아야 한다. `interpolation=:smooth`는 수정 Akima다.

Park 규칙 (`park_rule`, 자속 표 방식만): 표를 (i_d, s i_q, θ + Δθ)로 읽고 q축 자속에 s를 곱한다 (`fem_park_rule`).
A상 표에서 인덕턴스를 만들 때에는 θ = θ표 − Δθ에서 상 자속을 d축과 q축에 투영하고 표의 q축 부호 s를 적용한다.

철손 (`iron_loss`, f = N|ω|/(2π)): 토크가 T_e = T − P/(ω + sgn ω · 1 rad/s)로 줄고 회로 전류는 그대로다.
- `:empirical`: I_p = √2 I_sc, r = min(|i_d|/I_p, 0.999). 주 자속 u = (f/f₀) √((1 − r)² + (i_q/I_p)²), P₁ = a₁u + a₂u² + a₃u^1.5.
  치 사이 u = (f/f₀)r, P₂ = b₁u + b₂u² + b₃u^1.5 (a: 개방, b: 단락 손실 [히스테리시스, 와전류, 과잉]).
- `:coefficients` (자속 표 방식): 회전자·고정자마다 P = k_h f + k_J f² + k_e f^1.5. 계수 표는 자속 표의 전류 축
  ((i_d, i_q) 또는 (I, β))이고 `loss_coefficient_tables`의 키 `:rotor_hysteresis`, `:rotor_eddy`, `:rotor_excess`,
  `:stator_hysteresis`, `:stator_eddy`, `:stator_excess`다.
- `:speed_table` (자속 표 방식): P(전류 축, |ω|) 표 `rotor_loss_table_W`, `stator_loss_table_W`.
철손 표는 끝 값으로 고정한다 (β 축도 주기로 접지 않는다).

회전자 식은 J dω/dt = T_e − Bω + τ_R, dθ/dt = ω다. J = 0이면 τ_R = Bω − T_e로 두고 ω는 R과 C의
속도 차로 구한다. 이때 초기 각속도는 외부 회로가 정하므로 `initial_speed_rad_s`는 기본값으로 둔다. 속력별 철손
표의 경우에는 정지점의 손실이 0이어야 양방향의 손실 토크가 같은 값으로 이어진다.

기본 표: 표 방식의 표·축 키워드를 하나도 주지 않으면 (`nothing`) 기본 표를 쓴다. 기본 표는 상수 인덕턴스 예시다
(비돌극 선형 기계 L = 2e-4 H, ψ = 0.02 Wb, `fem_pmsm_example_tables`). 표를 일부만 주면 빠진 표를 `ArgumentError`로
알린다.

L_0은 `:mutual_2d`, 3·4차원에서 쓰지 않는다 (Simscape와 같다). 열 포트, 개방 권선, 표 밖 오류 선택지는 없다. 중성점이
떠 있으면 (n 포트를 아무 데도 잇지 않으면) 영상 전류가 정해지지 않으므로 n 포트를 회로에 이어야 한다.
`instrumented=true`이면 출력 (i_a, i_b, i_c [A], T_e [N·m], P₁, P₂ [W], θ [rad], ω [rad/s])을 낸다. P₁, P₂는 경험식에서
(주 자속, 치 사이), 표 방식에서 (회전자, 고정자) 손실이다.
"""
struct FEMParameterizedPMSM <: Component
    parameterization::Symbol
    winding::Symbol
    pole_pairs::Int
    resistance_Ohm::Float64
    mutual_inductance_H::Float64
    zero_inductance_H::Float64
    park_offset_rad::Float64
    q_sign::Float64
    tables::Dict{Symbol, FEMTable}
    iron_loss::Symbol
    reference_frequency_Hz::Float64
    peak_current_A::Float64
    open_circuit_losses_W::Vector{Float64}
    short_circuit_losses_W::Vector{Float64}
    inertia_kg_m2::Float64
    damping_N_m_s_rad::Float64
    initial_states::Vector{Float64}
    instrumented::Bool
end

# 각 축 [deg]를 기계각 [rad]로 바꾸고 한 주기 (360/N 도)를 덮는지 본다.
function fem_angle_axis_rad(angles_deg, pole_pairs)
    angles = Float64.(collect(angles_deg))
    if length(angles) < 2 || any(diff(angles) .<= 0)
        throw(ArgumentError("angles_deg must increase"))
    end
    if abs(angles[end] - angles[1] - 360 / pole_pairs) > 1e-9 * 360
        throw(ArgumentError("angles_deg must cover one electrical period, 360/N degrees"))
    end
    return deg2rad.(angles)
end

# 1/3 주기를 격자 번호로 옮기는 표 (A상 자속 표, 동기기)는 등간격이고 구간 수가 3의 배수인 각만 받는다 (측정 문서 8절).
function fem_third_shift(angles_rad)
    intervals = length(angles_rad) - 1
    if intervals % 3 != 0 || intervals < 6
        throw(ArgumentError("A-phase flux tables need an angle vector with a multiple of 3 intervals (at least 7 points)"))
    end
    spacing = diff(angles_rad)
    if maximum(abs.(spacing .- spacing[1])) > 1e-9 * abs(spacing[1])
        throw(ArgumentError("A-phase flux tables need equally spaced angles"))
    end
    return intervals ÷ 3
end

# 표 키워드 값. 주지 않았으면 (`nothing`) 예시 표 사전 `example`의 값을 쓰고, 거기에도 없으면 오류다.
function fem_required_table(value, name, example=Dict{Symbol, Any}())
    if value === nothing
        value = get(example, name, nothing)
    end
    if value === nothing
        throw(ArgumentError("$name is required for this parameterization"))
    end
    return fem_nested_array(value)
end

function fem_required_axis(value, name, example=Dict{Symbol, Any}())
    if value === nothing
        value = get(example, name, nothing)
    end
    if value === nothing
        throw(ArgumentError("$name is required for this parameterization"))
    end
    return Float64.(collect(value))
end

"""
    fem_example_when_missing(given, example)

예시 표 사전 `example` (키워드 이름 => 값)의 키를 `given` (표 키워드의 NamedTuple)이 하나도 주지 않았으면 (모두
`nothing`) `example`을, 하나라도 주었으면 빈 사전을 낸다. 표를 일부만 주면 예시 표와 섞지 않고 빠진 표를 오류로 알린다.
"""
function fem_example_when_missing(given::NamedTuple, example::Dict{Symbol, Any})
    for name in keys(example)
        if getfield(given, name) !== nothing
            return Dict{Symbol, Any}()
        end
    end
    return example
end

# 기본 예시 표의 기계 (비돌극 선형 PMSM): 상수 인덕턴스 L, 상호 인덕턴스 M_s, 자석 자속 ψ, 전류 범위 ±I_max.
const FEM_PMSM_EXAMPLE_INDUCTANCE_H = 2e-4
const FEM_PMSM_EXAMPLE_MUTUAL_H = 2e-5
const FEM_PMSM_EXAMPLE_PM_FLUX_Wb = 0.02
const FEM_PMSM_EXAMPLE_CURRENT_A = 100.0

"""
    fem_example_angles_deg(pole_pairs)

예시 표의 기계각 축 [deg]: 한 전기 주기 0 … 360/N 도를 24 구간 (25점, 구간 수가 3의 배수)으로 나눈다.
"""
fem_example_angles_deg(pole_pairs) = collect(range(0.0, 360.0 / pole_pairs; length=25))

"""
    fem_example_advances_deg()

예시 표의 전류 앞섬각 축 β [deg]: −180 … 180 도를 15도 간격 (25점)으로 나눈다.
"""
fem_example_advances_deg() = collect(range(-180.0, 180.0; length=25))

"""
    fem_example_phase_a_flux_Wb(d_flux_Wb, q_flux_Wb, electrical_rad)

dq 자속에서 A상 자속 λ_A = λ_d cos θ_e − λ_q sin θ_e를 낸다 (영상 성분 없음, `fem_inverse_park`의 A상).
"""
fem_example_phase_a_flux_Wb(d_flux_Wb, q_flux_Wb, electrical_rad) =
    d_flux_Wb * cos(electrical_rad) - q_flux_Wb * sin(electrical_rad)

"""
    fem_pmsm_example_tables(form, pole_pairs) -> Dict{Symbol, Any}

표 방식 `form`의 기본 표 (키워드 이름 => 값)다. 기본 표는 상수 인덕턴스 예시다: 비돌극 선형 기계

    λ_d = L i_d + ψ,   λ_q = L i_q,   λ_A = λ_d cos(N θ) − λ_q sin(N θ),   T = 1.5 N ψ i_q

(L = 2e-4 H, ψ = 0.02 Wb, 표의 (i_d, i_q, θ) 좌표). 상 표 (`:mutual_2d`, 4차원)는 자기 인덕턴스 L − M_s, 상호 인덕턴스
−M_s (M_s = 2e-5 H)와 ∂λ_A/∂θ = −N ψ sin(N θ)이다. 전류 축은 ±100 A의 3점 (dq 자속 표는 5점, 크기 I는 0 … 100 A 3점),
각 축은 `fem_example_angles_deg`, 앞섬각 축은 `fem_example_advances_deg`다.
"""
function fem_pmsm_example_tables(form, pole_pairs)
    inductance_H = FEM_PMSM_EXAMPLE_INDUCTANCE_H
    mutual_H = FEM_PMSM_EXAMPLE_MUTUAL_H
    pm_flux_Wb = FEM_PMSM_EXAMPLE_PM_FLUX_Wb
    peak_A = FEM_PMSM_EXAMPLE_CURRENT_A
    phase_currents = [-peak_A, 0.0, peak_A]
    dq_currents = [-peak_A, -peak_A / 2, 0.0, peak_A / 2, peak_A]
    magnitudes = [0.0, peak_A / 2, peak_A]
    advances_deg = fem_example_advances_deg()
    angles_deg = fem_example_angles_deg(pole_pairs)
    angles_rad = deg2rad.(angles_deg)
    # 자석 자속의 각 미분 ∂(ψ cos Nθ)/∂θ [Wb/rad].
    angle_slope(angle_rad) = -pole_pairs * pm_flux_Wb * sin(pole_pairs * angle_rad)
    # 토크 T = 1.5 N ψ i_q [N·m] (비돌극).
    torque_of_q(q_A) = 1.5 * pole_pairs * pm_flux_Wb * q_A
    example = Dict{Symbol, Any}()
    if form == :mutual_2d
        example[:currents_A] = phase_currents
        example[:angles_deg] = angles_deg
        example[:flux_current_slope_table_H] = [inductance_H - mutual_H for current_A in phase_currents,
            angle in angles_rad]
        example[:flux_angle_slope_table_Wb_rad] = [angle_slope(angle) for current_A in phase_currents,
            angle in angles_rad]
        # 상 토크의 합이 1.5 N ψ i_q가 되는 상 토크 −N ψ i sin(N θ) (calculate_torque=false일 때 쓴다).
        example[:torque_table_N_m] = [current_A * angle_slope(angle) for current_A in phase_currents,
            angle in angles_rad]
    elseif form == :sine_2d
        example[:d_currents_A] = phase_currents
        example[:q_currents_A] = phase_currents
        example[:d_inductance_table_H] = fill(inductance_H, 3, 3)
        example[:q_inductance_table_H] = fill(inductance_H, 3, 3)
        example[:pm_flux_table_Wb] = fill(pm_flux_Wb, 3, 3)
    elseif form == :derivative_3d
        example[:d_currents_A] = phase_currents
        example[:q_currents_A] = phase_currents
        example[:angles_deg] = angles_deg
        example[:a_slope_table_H] = [inductance_H - mutual_H for d_A in phase_currents, q_A in phase_currents,
            angle in angles_rad]
        example[:b_slope_table_H] = [-mutual_H for d_A in phase_currents, q_A in phase_currents, angle in angles_rad]
        example[:c_slope_table_H] = [-mutual_H for d_A in phase_currents, q_A in phase_currents, angle in angles_rad]
        example[:angle_slope_table_Wb_rad] = [angle_slope(angle) for d_A in phase_currents, q_A in phase_currents,
            angle in angles_rad]
        example[:torque_table_N_m] = [torque_of_q(q_A) for d_A in phase_currents, q_A in phase_currents, angle in angles_rad]
    elseif form == :derivative_4d
        example[:a_currents_A] = phase_currents
        example[:b_currents_A] = phase_currents
        example[:c_currents_A] = phase_currents
        example[:angles_deg] = angles_deg
        shape = (3, 3, 3, length(angles_rad))
        example[:a_slope_table_H] = fill(inductance_H - mutual_H, shape)
        example[:b_slope_table_H] = fill(-mutual_H, shape)
        example[:c_slope_table_H] = fill(-mutual_H, shape)
        example[:angle_slope_table_Wb_rad] = [angle_slope(angle) for a_A in phase_currents, b_A in phase_currents,
            c_A in phase_currents, angle in angles_rad]
        # i_q는 상 전류의 Park 변환이다.
        example[:torque_table_N_m] = [torque_of_q(fem_park(pole_pairs * angle, a_A, b_A, c_A)[2])
            for a_A in phase_currents, b_A in phase_currents, c_A in phase_currents, angle in angles_rad]
    else
        polar = form in (:flux_dq_polar, :flux_a_polar)
        if polar
            example[:current_magnitudes_A] = magnitudes
            example[:current_advances_deg] = advances_deg
            # 극좌표 (I, β)에서 i_d = −I sin β, i_q = I cos β.
            currents = [(-magnitude * sind(advance), magnitude * cosd(advance)) for magnitude in magnitudes,
                advance in advances_deg]
        else
            example[:d_currents_A] = dq_currents
            example[:q_currents_A] = dq_currents
            currents = [(d_A, q_A) for d_A in dq_currents, q_A in dq_currents]
        end
        example[:angles_deg] = angles_deg
        example[:torque_table_N_m] = [torque_of_q(current[2]) for current in currents, angle in angles_rad]
        d_flux = [inductance_H * current[1] + pm_flux_Wb for current in currents, angle in angles_rad]
        q_flux = [inductance_H * current[2] for current in currents, angle in angles_rad]
        if form in (:flux_dq, :flux_dq_polar)
            example[:d_flux_table_Wb] = d_flux
            example[:q_flux_table_Wb] = q_flux
        else
            electrical = [pole_pairs * angle for current in currents, angle in angles_rad]
            example[:a_flux_table_Wb] = fem_example_phase_a_flux_Wb.(d_flux, q_flux, electrical)
        end
    end
    return example
end

# 격자점에서 Φ_θ를 전류로 사다리꼴 적분하고 i = 0에서 0이 되게 맞춘 토크 표 (측정 문서 3절).
function fem_coenergy_torque_table(currents_A, angle_slope)
    integral = zeros(size(angle_slope))
    for k in 2:length(currents_A)
        width = currents_A[k] - currents_A[k - 1]
        integral[k, :] = integral[k - 1, :] .+ width .* (angle_slope[k - 1, :] .+ angle_slope[k, :]) ./ 2
    end
    # i = 0의 값을 직선 보간 (표 밖은 끝 구간으로 늘림)으로 구해 뺀다.
    zero_cell = clamp(searchsortedlast(currents_A, 0.0), 1, length(currents_A) - 1)
    weight = (0.0 - currents_A[zero_cell]) / (currents_A[zero_cell + 1] - currents_A[zero_cell])
    offset = integral[zero_cell, :] .+ weight .* (integral[zero_cell + 1, :] .- integral[zero_cell, :])
    return integral .- reshape(offset, 1, :)
end

# A상 자속 표를 격자 번호로 1/3 주기씩 옮겨 (d, q) 자속 표를 만든다. angle_dim은 각 축 번호, 각은 기계각 [rad].
function fem_phase_a_to_dq(flux_a, angles_rad, angle_dim, pole_pairs; offset_rad=0.0, q_sign=1.0)
    shift = fem_third_shift(angles_rad)
    span = length(angles_rad) - 1
    d_flux = zeros(size(flux_a))
    q_flux = zeros(size(flux_a))
    for j in eachindex(angles_rad)
        # 격자각 θ표 = θ + Δθ에서 물리각 θ를 되찾고 q축 자속은 표 좌표의 부호로 저장한다.
        electrical_rad = pole_pairs * (angles_rad[j] - offset_rad)
        for k in 0:2
            # k상 자속 = A상 표를 θ − k P/3에서 읽은 값 (격자 번호 j − k·shift, 주기로 접음).
            source = mod(j - 1 - k * shift, span) + 1
            phase_flux = selectdim(flux_a, angle_dim, source)
            selectdim(d_flux, angle_dim, j) .+= (2 / 3) * cos(electrical_rad - 2pi * k / 3) .* phase_flux
            selectdim(q_flux, angle_dim, j) .-= (2 / 3) * q_sign * sin(electrical_rad - 2pi * k / 3) .* phase_flux
        end
    end
    return d_flux, q_flux, shift
end

# 1/3 주기 (격자 1 … shift + 1)만 남긴다.
fem_first_third(values, angle_dim, shift) = Array(selectdim(values, angle_dim, 1:(shift + 1)))

function FEMParameterizedPMSM(; parameterization=:mutual_2d, winding=:wye, pole_pairs=6, park_rule=:q_lead_a_d,
        interpolation=:linear, resistance_Ohm=0.013, mutual_inductance_H=2e-5, zero_inductance_H=1.6e-4,
        currents_A=nothing, angles_deg=nothing, flux_current_slope_table_H=nothing,
        flux_angle_slope_table_Wb_rad=nothing, calculate_torque=true, torque_table_N_m=nothing, d_currents_A=nothing,
        q_currents_A=nothing, d_inductance_table_H=nothing, q_inductance_table_H=nothing, pm_flux_table_Wb=nothing,
        a_currents_A=nothing, b_currents_A=nothing, c_currents_A=nothing, a_slope_table_H=nothing,
        b_slope_table_H=nothing, c_slope_table_H=nothing, angle_slope_table_Wb_rad=nothing,
        current_magnitudes_A=nothing, current_advances_deg=nothing, d_flux_table_Wb=nothing, q_flux_table_Wb=nothing,
        a_flux_table_Wb=nothing, iron_loss=:none, reference_frequency_Hz=60, short_circuit_current_A=95,
        open_circuit_losses_W=[0, 0, 0], short_circuit_losses_W=[0, 0, 0], loss_coefficient_tables=Dict(),
        loss_speeds_rad_s=nothing, rotor_loss_table_W=nothing, stator_loss_table_W=nothing, inertia_kg_m2=0.01,
        damping_N_m_s_rad=0, initial_currents_A=[0, 0, 0], initial_speed_rad_s=0, initial_angle_rad=0,
        instrumented=false)
    form = Symbol(parameterization)
    if form ∉ FEM_PMSM_PARAMETERIZATIONS
        throw(ArgumentError("parameterization must be one of $(FEM_PMSM_PARAMETERIZATIONS)"))
    end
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
    tables = Dict{Symbol, FEMTable}()
    flux_axes = Vector{Float64}[]
    polar = form in (:flux_dq_polar, :flux_a_polar)
    # 표 키워드를 하나도 주지 않았으면 표 방식에 맞는 예시 표 (상수 인덕턴스)를 쓴다.
    given = (; currents_A, angles_deg, flux_current_slope_table_H, flux_angle_slope_table_Wb_rad, torque_table_N_m,
        d_currents_A, q_currents_A, d_inductance_table_H, q_inductance_table_H, pm_flux_table_Wb, a_currents_A,
        b_currents_A, c_currents_A, a_slope_table_H, b_slope_table_H, c_slope_table_H, angle_slope_table_Wb_rad,
        current_magnitudes_A, current_advances_deg, d_flux_table_Wb, q_flux_table_Wb, a_flux_table_Wb)
    example = fem_example_when_missing(given, fem_pmsm_example_tables(form, pole_count))
    if form == :mutual_2d
        currents = fem_required_axis(currents_A, :currents_A, example)
        angles = fem_angle_axis_rad(fem_required_axis(angles_deg, :angles_deg, example), pole_count)
        axes2 = [currents, angles]
        current_slope = fem_required_table(flux_current_slope_table_H, :flux_current_slope_table_H, example)
        angle_slope = fem_required_table(flux_angle_slope_table_Wb_rad, :flux_angle_slope_table_Wb_rad, example)
        tables[:current_slope] = FEMTable(axes2, current_slope; periodic=(false, true), method=interpolation)
        tables[:angle_slope] = FEMTable(axes2, angle_slope; periodic=(false, true), method=interpolation)
        torque = calculate_torque ? fem_coenergy_torque_table(currents, angle_slope) :
                 fem_required_table(torque_table_N_m, :torque_table_N_m, example)
        tables[:torque] = FEMTable(axes2, torque; periodic=(false, true), method=interpolation)
    elseif form == :sine_2d
        axes2 = [fem_required_axis(d_currents_A, :d_currents_A, example),
            fem_required_axis(q_currents_A, :q_currents_A, example)]
        d_inductance = fem_required_table(d_inductance_table_H, :d_inductance_table_H, example)
        q_inductance = fem_required_table(q_inductance_table_H, :q_inductance_table_H, example)
        pm_flux = fem_required_table(pm_flux_table_Wb, :pm_flux_table_Wb, example)
        tables[:d_inductance] = FEMTable(axes2, d_inductance; method=interpolation)
        tables[:q_inductance] = FEMTable(axes2, q_inductance; method=interpolation)
        tables[:pm_flux] = FEMTable(axes2, pm_flux; method=interpolation)
        flux_axes = axes2
    elseif form in (:derivative_3d, :derivative_4d)
        angles = fem_angle_axis_rad(fem_required_axis(angles_deg, :angles_deg, example), pole_count)
        if form == :derivative_3d
            grid = [fem_required_axis(d_currents_A, :d_currents_A, example),
                fem_required_axis(q_currents_A, :q_currents_A, example), angles]
        else
            grid = [fem_required_axis(a_currents_A, :a_currents_A, example),
                fem_required_axis(b_currents_A, :b_currents_A, example),
                fem_required_axis(c_currents_A, :c_currents_A, example), angles]
        end
        wraps = vcat(fill(false, length(grid) - 1), true)
        for (key, value, name) in ((:a_slope, a_slope_table_H, :a_slope_table_H),
                (:b_slope, b_slope_table_H, :b_slope_table_H), (:c_slope, c_slope_table_H, :c_slope_table_H),
                (:angle_slope, angle_slope_table_Wb_rad, :angle_slope_table_Wb_rad),
                (:torque, torque_table_N_m, :torque_table_N_m))
            tables[key] = FEMTable(grid, fem_required_table(value, name, example); periodic=wraps, method=interpolation)
        end
        flux_axes = grid[1:2]
    else
        angles = fem_angle_axis_rad(fem_required_axis(angles_deg, :angles_deg, example), pole_count)
        if polar
            magnitudes = fem_required_axis(current_magnitudes_A, :current_magnitudes_A, example)
            advances = deg2rad.(fem_required_axis(current_advances_deg, :current_advances_deg, example))
            if magnitudes[1] < 0
                throw(ArgumentError("current_magnitudes_A must not be negative"))
            end
            if abs(advances[1] + pi) > 1e-9 || abs(advances[end] - pi) > 1e-9
                throw(ArgumentError("current_advances_deg must run from -180 to 180"))
            end
            flux_axes = [magnitudes, advances]
        else
            flux_axes = [fem_required_axis(d_currents_A, :d_currents_A, example),
                fem_required_axis(q_currents_A, :q_currents_A, example)]
            for axis in flux_axes
                if minimum(abs, axis) != 0 || abs(axis[1] + axis[end]) > 1e-12 * max(1.0, abs(axis[end]))
                    throw(ArgumentError("flux table current vectors must contain 0 and be symmetric"))
                end
            end
        end
        grid = [flux_axes[1], flux_axes[2], angles]
        wraps = (false, polar, true)
        torque = fem_required_table(torque_table_N_m, :torque_table_N_m, example)
        tables[:torque] = FEMTable(grid, torque; periodic=wraps, method=interpolation)
        if form in (:flux_dq, :flux_dq_polar)
            d_flux = fem_required_table(d_flux_table_Wb, :d_flux_table_Wb, example)
            q_flux = fem_required_table(q_flux_table_Wb, :q_flux_table_Wb, example)
            tables[:d_flux] = FEMTable(grid, d_flux; periodic=wraps, method=interpolation)
            tables[:q_flux] = FEMTable(grid, q_flux; periodic=wraps, method=interpolation)
            tables[:d_angle] = FEMTable(grid, fem_grid_derivative(d_flux, angles, 3; periodic=true); periodic=wraps,
                extrapolation=:clamp, method=interpolation)
            tables[:q_angle] = FEMTable(grid, fem_grid_derivative(q_flux, angles, 3; periodic=true); periodic=wraps,
                extrapolation=:clamp, method=interpolation)
            inductance_grid = grid
            inductance_wraps = wraps
        else
            flux_a = fem_required_table(a_flux_table_Wb, :a_flux_table_Wb, example)
            tables[:a_angle] = FEMTable(grid, fem_grid_derivative(flux_a, angles, 3; periodic=true); periodic=wraps,
                extrapolation=:clamp, method=interpolation)
            d_full, q_full, shift = fem_phase_a_to_dq(flux_a, angles, 3, pole_count; offset_rad, q_sign)
            d_flux = fem_first_third(d_full, 3, shift)
            q_flux = fem_first_third(q_full, 3, shift)
            inductance_grid = [flux_axes[1], flux_axes[2], angles[1:(shift + 1)]]
            inductance_wraps = wraps
        end
        # 격자점 미분 표 L_xy = ∂λ_x/∂i_y (극좌표는 (I, β) 미분을 바꾼다). 표 밖은 끝 값으로 고정한다.
        for (key, flux) in ((:d, d_flux), (:q, q_flux))
            first_slope = fem_grid_derivative(flux, flux_axes[1], 1)
            second_slope = fem_grid_derivative(flux, flux_axes[2], 2; periodic=polar)
            if polar
                first_slope, second_slope = fem_polar_to_dq_derivatives(first_slope, second_slope, flux_axes[1],
                    flux_axes[2], 1, 2)
            end
            tables[Symbol(key, :_by_d)] = FEMTable(inductance_grid, first_slope; periodic=inductance_wraps,
                extrapolation=:clamp, method=interpolation)
            tables[Symbol(key, :_by_q)] = FEMTable(inductance_grid, second_slope; periodic=inductance_wraps,
                extrapolation=:clamp, method=interpolation)
        end
    end
    loss = Symbol(iron_loss)
    if loss ∉ (:none, :empirical, :coefficients, :speed_table)
        throw(ArgumentError("iron_loss must be :none, :empirical, :coefficients or :speed_table"))
    end
    flux_form = form in (:flux_dq, :flux_dq_polar, :flux_a, :flux_a_polar)
    if loss in (:coefficients, :speed_table) && !flux_form
        throw(ArgumentError("tabulated iron losses need a flux-table parameterization"))
    end
    if loss == :coefficients
        names = (:rotor_hysteresis, :rotor_eddy, :rotor_excess, :stator_hysteresis, :stator_eddy, :stator_excess)
        # 케이스 파일은 문자열 키를 준다.
        given = Dict(Symbol(key) => value for (key, value) in pairs(loss_coefficient_tables))
        for name in names
            if !haskey(given, name)
                throw(ArgumentError("loss_coefficient_tables needs $name"))
            end
            tables[Symbol(:loss_, name)] = FEMTable(flux_axes, fem_nested_array(given[name]);
                extrapolation=:clamp, method=interpolation)
        end
    elseif loss == :speed_table
        speeds = fem_required_axis(loss_speeds_rad_s, :loss_speeds_rad_s)
        loss_grid = [flux_axes[1], flux_axes[2], speeds]
        tables[:loss_rotor] = FEMTable(loss_grid, fem_required_table(rotor_loss_table_W, :rotor_loss_table_W);
            extrapolation=:clamp, method=interpolation)
        tables[:loss_stator] = FEMTable(loss_grid, fem_required_table(stator_loss_table_W, :stator_loss_table_W);
            extrapolation=:clamp, method=interpolation)
    end
    open_losses = Float64.(collect(open_circuit_losses_W))
    short_losses = Float64.(collect(short_circuit_losses_W))
    if length(open_losses) != 3 || length(short_losses) != 3
        throw(ArgumentError("open_circuit_losses_W and short_circuit_losses_W need three values"))
    end
    start_currents = Float64.(collect(initial_currents_A))
    if length(start_currents) != 3
        throw(ArgumentError("initial_currents_A needs three values"))
    end
    inertia = ee_nonnegative_parameter(inertia_kg_m2, :inertia_kg_m2)
    start_speed = finite_electrical_parameter(initial_speed_rad_s, :initial_speed_rad_s)
    start_angle = finite_electrical_parameter(initial_angle_rad, :initial_angle_rad)
    if inertia == 0
        if start_speed != 0
            throw(ArgumentError("관성이 0일 때 초기 각속도는 축에 연결된 외부 회로가 정합니다"))
        end
        if loss == :speed_table
            for key in (:loss_rotor, :loss_stator)
                table = tables[key]
                if table.axes[3][1] < 0 || any(!iszero, selectdim(table.values, 3, 1))
                    throw(ArgumentError("관성이 0일 때 속력 축은 음수가 아니고 정지 철손은 0이어야 합니다"))
                end
            end
        end
        states = vcat(start_currents, start_angle)
    else
        states = vcat(start_currents, start_speed, start_angle)
    end
    return FEMParameterizedPMSM(form, winding, pole_count, ee_positive_parameter(resistance_Ohm, :resistance_Ohm),
        ee_nonnegative_parameter(mutual_inductance_H, :mutual_inductance_H),
        ee_positive_parameter(zero_inductance_H, :zero_inductance_H), offset_rad, q_sign, tables, loss,
        ee_positive_parameter(reference_frequency_Hz, :reference_frequency_Hz),
        sqrt(2) * ee_positive_parameter(short_circuit_current_A, :short_circuit_current_A), open_losses, short_losses,
        inertia, ee_nonnegative_parameter(damping_N_m_s_rad, :damping_N_m_s_rad), states, Bool(instrumented))
end

function port_domains(component::FEMParameterizedPMSM)
    if component.winding == :wye
        return (Electrical, Electrical, Electrical, Electrical, MechanicalRotational, MechanicalRotational)
    end
    return (Electrical, Electrical, Electrical, MechanicalRotational, MechanicalRotational)
end
component_states(component::FEMParameterizedPMSM) = length(component.initial_states)
component_internals(component::FEMParameterizedPMSM) = component.inertia_kg_m2 == 0 ? 0 : 1
momentum_states(component::FEMParameterizedPMSM) = component.inertia_kg_m2 == 0 ? () : (4,)
is_linear(component::FEMParameterizedPMSM) = component.inertia_kg_m2 > 0 || component.iron_loss == :none
initial_states(component::FEMParameterizedPMSM) = copy(component.initial_states)
component_outputs(component::FEMParameterizedPMSM) = component.instrumented ? 8 : 0
has_state_dependent_coefficients(::FEMParameterizedPMSM) = true

# 회전자 포트 번호 (R, C).
fem_rotor_ports(component::FEMParameterizedPMSM) = component.winding == :wye ? (5, 6) : (4, 5)

# Park 행렬 P (dq0 = P abc)와 역행렬 Q (abc = Q dq0).
function fem_park_matrices(electrical_rad)
    park = zeros(3, 3)
    inverse = zeros(3, 3)
    for k in 0:2
        shifted = electrical_rad - 2pi * k / 3
        park[1, k + 1] = (2 / 3) * cos(shifted)
        park[2, k + 1] = -(2 / 3) * sin(shifted)
        park[3, k + 1] = 1 / 3
        inverse[k + 1, 1] = cos(shifted)
        inverse[k + 1, 2] = -sin(shifted)
        inverse[k + 1, 3] = 1.0
    end
    return park, inverse
end

# 자속 표 방식에서 표를 읽는 전류 좌표 (i_d, s i_q) 또는 (I, β).
function fem_flux_coordinates(component::FEMParameterizedPMSM, d_A, q_A)
    table_q = component.q_sign * q_A
    if component.parameterization in (:flux_dq_polar, :flux_a_polar)
        return sqrt(d_A^2 + table_q^2), atan(-d_A, table_q)
    end
    return d_A, table_q
end

# 주 자속과 치 사이 철손에 공통인 무차원 전류항. d축에만 상한이 있다.
# 합성 삼상 전류로 상한을 양방향에서 확인했다 (benchmarks/matlab/fem_iron_limits.m).
function fem_iron_current_factors(component, d_A, q_A)
    peak_A = component.peak_current_A
    reduction = min(abs(d_A) / peak_A, 0.999)
    main = sqrt((1 - reduction)^2 + (q_A / peak_A)^2)
    return main, reduction
end

"""
    fem_pmsm_iron_losses(component, d_A, q_A, speed_rad_s)

철손 (P₁, P₂) [W]이다. 경험식은 (주 자속, 치 사이), 표 방식은 (회전자, 고정자)다. 식은 `FEMParameterizedPMSM`을 본다.
"""
function fem_pmsm_iron_losses(component::FEMParameterizedPMSM, d_A, q_A, speed_rad_s)
    frequency_Hz = component.pole_pairs * abs(speed_rad_s) / (2pi)
    if component.iron_loss == :none
        return 0.0, 0.0
    elseif component.iron_loss == :empirical
        ratio = frequency_Hz / component.reference_frequency_Hz
        main_factor, cross_factor = fem_iron_current_factors(component, d_A, q_A)
        main = ratio * main_factor
        cross = ratio * cross_factor
        open_W = component.open_circuit_losses_W
        short_W = component.short_circuit_losses_W
        main_W = open_W[1] * main + open_W[2] * main^2 + open_W[3] * main^1.5
        cross_W = short_W[1] * cross + short_W[2] * cross^2 + short_W[3] * cross^1.5
        return main_W, cross_W
    end
    first, second = fem_flux_coordinates(component, d_A, q_A)
    if component.iron_loss == :coefficients
        tables = component.tables
        rotor_W = fem_interpolate(tables[:loss_rotor_hysteresis], (first, second)) * frequency_Hz +
            fem_interpolate(tables[:loss_rotor_eddy], (first, second)) * frequency_Hz^2 +
            fem_interpolate(tables[:loss_rotor_excess], (first, second)) * frequency_Hz^1.5
        stator_W = fem_interpolate(tables[:loss_stator_hysteresis], (first, second)) * frequency_Hz +
            fem_interpolate(tables[:loss_stator_eddy], (first, second)) * frequency_Hz^2 +
            fem_interpolate(tables[:loss_stator_excess], (first, second)) * frequency_Hz^1.5
        return rotor_W, stator_W
    end
    point = (first, second, abs(speed_rad_s))
    return fem_interpolate(component.tables[:loss_rotor], point), fem_interpolate(component.tables[:loss_stator], point)
end

# 철손을 뺀 토크 T − P/(ω + sgn ω · 1 rad/s).
fem_loss_torque_N_m(loss_W, speed_rad_s) = loss_W / (speed_rad_s + (speed_rad_s >= 0 ? 1.0 : -1.0))

"""
    fem_pmsm_electrics(component, currents_A, angle_rad, speed_rad_s)

상 전압 식 v = R i + M di/dt + e의 (M [H] 3×3, e [V] 3, 철손 전 토크 T [N·m])다. `currents_A`는 상 권선 전류
(i_a, i_b, i_c), `angle_rad`는 기계각 θ, `speed_rad_s`는 ω다. 표 방식별 식은 `FEMParameterizedPMSM`을 본다.
"""
function fem_pmsm_electrics(component::FEMParameterizedPMSM, currents_A, angle_rad, speed_rad_s)
    pole_count = component.pole_pairs
    period_rad = 2pi / pole_count
    tables = component.tables
    form = component.parameterization
    phase_angles = (angle_rad, angle_rad - period_rad / 3, angle_rad - 2period_rad / 3)
    electrical_rad = pole_count * angle_rad
    d_A, q_A, zero_A = fem_park(electrical_rad, currents_A[1], currents_A[2], currents_A[3])
    matrix = zeros(3, 3)
    emf = zeros(3)
    if form == :mutual_2d
        torque = 0.0
        for k in 1:3
            point = (currents_A[k], phase_angles[k])
            for j in 1:3
                matrix[k, j] = j == k ? fem_interpolate(tables[:current_slope], point) : -component.mutual_inductance_H
            end
            emf[k] = fem_interpolate(tables[:angle_slope], point) * speed_rad_s
            torque += fem_interpolate(tables[:torque], point)
        end
        return matrix, emf, torque
    elseif form in (:derivative_3d, :derivative_4d)
        torque_point = form == :derivative_3d ? (d_A, q_A, angle_rad) :
                       (currents_A[1], currents_A[2], currents_A[3], angle_rad)
        for k in 1:3
            next_phase = mod(k, 3) + 1
            last_phase = mod(k + 1, 3) + 1
            if form == :derivative_3d
                point = (d_A, q_A, phase_angles[k])
            else
                point = (currents_A[k], currents_A[next_phase], currents_A[last_phase], phase_angles[k])
            end
            matrix[k, k] += fem_interpolate(tables[:a_slope], point)
            matrix[k, next_phase] += fem_interpolate(tables[:b_slope], point)
            matrix[k, last_phase] += fem_interpolate(tables[:c_slope], point)
            emf[k] = fem_interpolate(tables[:angle_slope], point) * speed_rad_s
        end
        return matrix, emf, fem_interpolate(tables[:torque], torque_point)
    end
    # dq 식: v_dq0 = L di_dq0/dt + e_dq0이고 di_dq0/dt = P di/dt + N ω (i_q, −i_d, 0)이다.
    electrical_speed = pole_count * speed_rad_s
    inductance = zeros(3, 3)
    emf_dq0 = zeros(3)
    inductance[3, 3] = component.zero_inductance_H
    if form == :sine_2d
        point = (d_A, q_A)
        d_H = fem_interpolate(tables[:d_inductance], point)
        q_H = fem_interpolate(tables[:q_inductance], point)
        pm_Wb = fem_interpolate(tables[:pm_flux], point)
        inductance[1, 1] = d_H
        inductance[2, 2] = q_H
        emf_dq0[1] = -electrical_speed * q_H * q_A
        emf_dq0[2] = electrical_speed * (d_H * d_A + pm_Wb)
        torque = 1.5 * pole_count * (pm_Wb * q_A + (d_H - q_H) * d_A * q_A)
    else
        sign_q = component.q_sign
        first, second = fem_flux_coordinates(component, d_A, q_A)
        table_angle = angle_rad + component.park_offset_rad
        point = (first, second, table_angle)
        # A상 자속 표 방식의 인덕턴스 표는 1/3 주기 표이고, 표의 주기 처리로 각을 1/3 주기로 접는다.
        inductance_point = point
        # 표 좌표 (i_d, s i_q)의 미분을 실제 좌표로: ∂/∂i_q = s ∂/∂(s i_q), q축 자속은 s를 곱한다.
        inductance[1, 1] = fem_interpolate(tables[:d_by_d], inductance_point)
        inductance[1, 2] = sign_q * fem_interpolate(tables[:d_by_q], inductance_point)
        inductance[2, 1] = sign_q * fem_interpolate(tables[:q_by_d], inductance_point)
        inductance[2, 2] = fem_interpolate(tables[:q_by_q], inductance_point)
        if form in (:flux_dq, :flux_dq_polar)
            d_flux = fem_interpolate(tables[:d_flux], point)
            q_flux = sign_q * fem_interpolate(tables[:q_flux], point)
            emf_dq0[1] = fem_interpolate(tables[:d_angle], point) * speed_rad_s - electrical_speed * q_flux
            emf_dq0[2] = sign_q * fem_interpolate(tables[:q_angle], point) * speed_rad_s + electrical_speed * d_flux
        else
            for k in 1:3
                emf[k] = fem_interpolate(tables[:a_angle], (first, second, phase_angles[k] + component.park_offset_rad)) *
                    speed_rad_s
            end
        end
        torque = fem_interpolate(tables[:torque], point)
    end
    park, inverse = fem_park_matrices(electrical_rad)
    rotation = [q_A, -d_A, 0.0] .* electrical_speed
    matrix .= inverse * inductance * park
    emf .+= inverse * (inductance * rotation .+ emf_dq0)
    return matrix, emf, torque
end

"""
    fem_pmsm_torque_N_m(component, currents_A, angle_rad, speed_rad_s)

철손을 뺀 전기 토크 T_e = T − (P₁ + P₂)/(ω + sgn ω · 1 rad/s) [N·m]와 철손 (P₁, P₂) [W]이다.
"""
function fem_pmsm_torque_N_m(component::FEMParameterizedPMSM, currents_A, angle_rad, speed_rad_s)
    _, _, torque = fem_pmsm_electrics(component, currents_A, angle_rad, speed_rad_s)
    d_A, q_A, _ = fem_park(component.pole_pairs * angle_rad, currents_A[1], currents_A[2], currents_A[3])
    first_W, second_W = fem_pmsm_iron_losses(component, d_A, q_A, speed_rad_s)
    return torque - fem_loss_torque_N_m(first_W + second_W, speed_rad_s), first_W, second_W
end

"""
    fem_pmsm_phase_voltages(component, currents_A, current_rates_A_s, angle_rad, speed_rad_s)

상 권선 전압 v = R i + M di/dt + e [V]다 (`fem_pmsm_electrics`). 전류원으로 구동한 기록과 식을 맞춰 볼 때 쓴다.
"""
function fem_pmsm_phase_voltages(component::FEMParameterizedPMSM, currents_A, current_rates_A_s, angle_rad, speed_rad_s)
    matrix, emf, _ = fem_pmsm_electrics(component, currents_A, angle_rad, speed_rad_s)
    return component.resistance_Ohm .* collect(currents_A) .+ matrix * collect(current_rates_A_s) .+ emf
end

# 권선 전압 (v_a, v_b, v_c).
function fem_winding_voltages(component::FEMParameterizedPMSM, view, point)
    port_a = across(point, view, 1)
    port_b = across(point, view, 2)
    port_c = across(point, view, 3)
    if component.winding == :delta
        return port_a - port_b, port_b - port_c, port_c - port_a
    end
    neutral_V = across(point, view, 4)
    return port_a - neutral_V, port_b - neutral_V, port_c - neutral_V
end

# J = 0이면 ω를 회전자 포트에서 읽는다. 그때 상태 4는 θ이고 별도 속도 상태는 없다.
@inline function fem_rotor_motion(component, view, point)
    if component.inertia_kg_m2 == 0
        port_R, port_C = fem_rotor_ports(component)
        speed_rad_s = across(point, view, port_R) - across(point, view, port_C)
        return speed_rad_s, state(point, view, 4)
    end
    return state(point, view, 4), state(point, view, 5)
end

# 속력 s = |ω|에서의 dP/ds [W/(rad/s)]. 전류와 회전각은 고정한다.
function fem_loss_speed_slope(component, d_A, q_A, speed_abs)
    rate = component.pole_pairs / (2pi)
    if component.iron_loss == :none
        return 0.0
    elseif component.iron_loss == :empirical
        scale = rate / component.reference_frequency_Hz
        main_factor, cross_factor = fem_iron_current_factors(component, d_A, q_A)
        main_rate = scale * main_factor
        cross_rate = scale * cross_factor
        main = main_rate * speed_abs
        cross = cross_rate * speed_abs
        open_W = component.open_circuit_losses_W
        short_W = component.short_circuit_losses_W
        main_slope = main_rate * (open_W[1] + 2 * open_W[2] * main + 1.5 * open_W[3] * sqrt(main))
        cross_slope = cross_rate * (short_W[1] + 2 * short_W[2] * cross + 1.5 * short_W[3] * sqrt(cross))
        return main_slope + cross_slope
    end
    first_axis, second_axis = fem_flux_coordinates(component, d_A, q_A)
    tables = component.tables
    if component.iron_loss == :coefficients
        coordinates = (first_axis, second_axis)
        frequency_Hz = rate * speed_abs
        hysteresis = fem_interpolate(tables[:loss_rotor_hysteresis], coordinates) +
            fem_interpolate(tables[:loss_stator_hysteresis], coordinates)
        eddy = fem_interpolate(tables[:loss_rotor_eddy], coordinates) +
            fem_interpolate(tables[:loss_stator_eddy], coordinates)
        excess = fem_interpolate(tables[:loss_rotor_excess], coordinates) +
            fem_interpolate(tables[:loss_stator_excess], coordinates)
        return rate * (hysteresis + 2 * eddy * frequency_Hz + 1.5 * excess * sqrt(frequency_Hz))
    end
    coordinates = (first_axis, second_axis, speed_abs)
    return fem_gradient(tables[:loss_rotor], coordinates, 3) + fem_gradient(tables[:loss_stator], coordinates, 3)
end

# J = 0의 토크 평형은 τ_R = Bω − T + sign(ω) P(s)/(s + 1)이다. R과 C에 반대 방향으로 더한다.
function fem_massless_rotor!(residual, jacobian, component, view, point, currents)
    speed_rad_s, angle_rad = fem_rotor_motion(component, view, point)
    torque_N_m, first_W, second_W = fem_pmsm_torque_N_m(component, currents, angle_rad, speed_rad_s)
    port_R, port_C = fem_rotor_ports(component)
    input_torque_N_m = component.damping_N_m_s_rad * speed_rad_s - torque_N_m
    add_flow!(residual, view, port_R, input_torque_N_m)
    add_flow!(residual, view, port_C, -input_torque_N_m)
    # P(0) = 0이므로 정지점에서 왼쪽·오른쪽 기울기도 같다.
    d_A, q_A, _ = fem_park(component.pole_pairs * angle_rad, currents...)
    speed_abs = abs(speed_rad_s)
    loss_slope = fem_loss_speed_slope(component, d_A, q_A, speed_abs)
    denominator = speed_abs + 1.0
    torque_slope = loss_slope / denominator - (first_W + second_W) / denominator^2
    stamp_conductance!(jacobian, view, port_R, port_C, component.damping_N_m_s_rad + torque_slope)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::FEMParameterizedPMSM, view, point, mode)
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
    if component.inertia_kg_m2 == 0
        return fem_massless_rotor!(residual, jacobian, component, view, point, (current_a, current_b, current_c))
    end
    port_R, port_C = fem_rotor_ports(component)
    return ee_stamp_rotor!(residual, jacobian, view, point, port_C, port_R, 1, 4)
end

@inline function state_derivatives!(dx, component::FEMParameterizedPMSM, view, point, mode)
    currents = (state(point, view, 1), state(point, view, 2), state(point, view, 3))
    speed_rad_s, angle_rad = fem_rotor_motion(component, view, point)
    matrix, emf, torque = fem_pmsm_electrics(component, currents, angle_rad, speed_rad_s)
    voltages = fem_winding_voltages(component, view, point)
    drive = [voltages[k] - component.resistance_Ohm * currents[k] - emf[k] for k in 1:3]
    rates = fem_solve(matrix, drive)
    for k in 1:3
        dx[view.states[k]] = rates[k]
    end
    if component.inertia_kg_m2 == 0
        dx[view.states[4]] = speed_rad_s
        return nothing
    end
    d_A, q_A, _ = fem_park(component.pole_pairs * angle_rad, currents...)
    first_W, second_W = fem_pmsm_iron_losses(component, d_A, q_A, speed_rad_s)
    torque_N_m = torque - fem_loss_torque_N_m(first_W + second_W, speed_rad_s)
    dx[view.states[4]] = ee_rotor_acceleration(torque_N_m, speed_rad_s, internal(point, view, 1),
        component.inertia_kg_m2, component.damping_N_m_s_rad)
    dx[view.states[5]] = speed_rad_s
    return nothing
end

@inline function component_outputs!(y, component::FEMParameterizedPMSM, view, point, mode)
    if component.instrumented
        currents = (state(point, view, 1), state(point, view, 2), state(point, view, 3))
        speed_rad_s, angle_rad = fem_rotor_motion(component, view, point)
        torque_N_m, first_W, second_W = fem_pmsm_torque_N_m(component, currents, angle_rad, speed_rad_s)
        for k in 1:3
            y[view.outputs[k]] = currents[k]
        end
        y[view.outputs[4]] = torque_N_m
        y[view.outputs[5]] = first_W
        y[view.outputs[6]] = second_W
        y[view.outputs[7]] = angle_rad
        y[view.outputs[8]] = speed_rad_s
    end
    return nothing
end
