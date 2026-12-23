# 작업 310o: 다상·선형·dq0·단상 영구 자석 동기 기계 (PMSM Four-Phase, PMSM Five-Phase, PMSM Six-Phase, PMLSM,
# PMSM (DQ0), PMSM (Single-Phase)).
#
# 식 출처는 MathWorks 문서 (ee_lib 원본은 암호화 .sscp)다. 다상 기계는 공통 부품 `EEMultiphasePMSM` 하나로 쓴다.
# 상 k의 자축은 전기각 α_k에 있고 영구 자석 자속은 ψ_k = ψm cos(θ_e − α_k)다. θ_e = N θ_r + 오프셋이고
# 오프셋은 d축 정의에서 0, q축 정의에서 −π/2다 (3상 PMSM과 같은 정의, θ_r = 0에서 a상 자속이 최대).
#
# 변환 P(θ_e)는 행마다 "전압 행" p_r와 "전류 열" q_r를 가진다: v_r = Σ_k p_rk v_k, i_k = Σ_r q_kr j_r.
# - 회전 짝 (조화 차수 h): p = (2/M) [cos(θ_e − h α_k); −sin(θ_e − h α_k)], q = [cos; −sin]. h = 1이 dq다.
#   5상의 xy 짝은 h = 3이다 (문서 3, 4행의 각 순서).
# - 고정 행: 각과 무관한 벡터 (4상 x 행, 6상 z1·z2 행, 영상 행).
# 회전 짝의 첫 짝 (dq)만 속도 항을 가진다 (문서 식). 다른 짝과 고정 행은 L dj/dt = v − R_s j다.

"""
    EEMultiphasePMSM

다상·선형 영구 자석 동기 기계의 공통 부품. 생성자는 `PMSMFourPhase`, `PMSMFivePhase`, `PMSMSixPhase`, `PMLSM`이다.
M은 상 수, N은 극쌍 수 (PMLSM은 N_p = π/τ, τ = 극 간격), ω는 회전자 속도 (PMLSM은 이동자 선속도 v)다.

    L_d dj_d/dt = v_d − R_s j_d + N ω L_q j_q
    L_q dj_q/dt = v_q − R_s j_q − N ω (L_d j_d + ψm)
    L_r dj_r/dt = v_r − R_s j_r            (xy 짝, 고정 행)
    T_e = (M/2) N [j_q (L_d j_d + ψm) − j_d j_q L_q]
    J dω/dt = T_e − B ω + τ,   dθ_r/dt = ω

권선 방식 (`winding`):
- `:star`: 상 k는 포트 k와 그 묶음의 중성점 사이에 있다. `zero_sequence=:include`면 중성점 포트 (n 또는 n1, n2)가
  생기고 영상 행이 상태다. `:exclude`면 영상 전류는 0이고 중성점은 떠 있다.
- `:polygon`: 상 k는 포트 k와 포트 partner(k) 사이에 있다 (5상 오각형·별, 4상 사각형, 3상 델타). 영상 전류는 권선
  고리를 도는 상태다.
- `:open_end`: 상 k는 포트 k1과 포트 k2 사이에 있다. 포트는 (k1 …, k2 …) 순서다.
포트는 (전기 포트 …, R, C, 중성점 …) 순서다. τ는 R 포트에서 부품으로 들어가는 토크 (힘)다.
"""
struct EEMultiphasePMSM <: Component
    phases::Int
    phase_angles_rad::Vector{Float64}
    pair_harmonics::Vector{Int}
    pair_inductances_H::Vector{NTuple{2, Float64}}
    static_rows::Matrix{Float64}
    static_columns::Matrix{Float64}
    static_inductances_H::Vector{Float64}
    winding::Symbol
    partners::Vector{Int}
    groups::Vector{Int}
    neutral_ports::Int
    translational::Bool
    pole_pairs::Float64
    flux_linkage_Wb::Float64
    resistance_Ohm::Float64
    angle_offset_rad::Float64
    inertia_kg_m2::Float64
    damping_N_m_s_rad::Float64
    initial_states::Vector{Float64}
end

# 자속 매개변수화: ψm 그대로, 토크 (힘) 상수 k_t = N ψm, 역기전력 상수 k_e = N ψm.
function ee_pm_flux_linkage(flux_spec, flux_linkage_Wb, torque_constant, back_emf_constant, pole_pairs)
    if flux_spec == :flux_linkage
        return ee_positive_parameter(flux_linkage_Wb, :flux_linkage_Wb)
    elseif flux_spec == :torque_constant
        return ee_positive_parameter(torque_constant, :torque_constant) / pole_pairs
    elseif flux_spec == :back_emf
        return ee_positive_parameter(back_emf_constant, :back_emf_constant) / pole_pairs
    end
    throw(ArgumentError("flux_spec must be :flux_linkage, :torque_constant or :back_emf"))
end

"""
    multiphase_dq_inductances(phases, stator_spec, Ld, Lq, L0, Ls, Lm, Ms)

Stator parameterization을 (L_d, L_q, L_0)로 바꾼다. `:dq0`은 값을 그대로 쓴다. `:self_mutual`은 문서 식이다:

    3상 (PMLSM): L_d,q = L_s + M_s ± (3/2) L_m,   L_0 = L_s − 2 M_s
    4상:         L_d,q = L_s + M_s ± 2 L_m,       L_0 = L_s − 3 M_s
    5상:         L_d,q = L_s + M_s ± (5/2) L_m,   L_0 = L_s − 4 M_s
    6상:         L_d,q = L_s + 4 M_s ± 3 L_m,     L_0 = L_s − 2 M_s
"""
function multiphase_dq_inductances(phases, stator_spec, Ld, Lq, L0, Ls, Lm, Ms)
    if stator_spec == :dq0
        d_H = Ld
        q_H = Lq
        zero_H = L0
    elseif stator_spec == :self_mutual
        self_H = finite_electrical_parameter(Ls, :self_inductance_H)
        swing_H = finite_electrical_parameter(Lm, :inductance_fluctuation_H)
        mutual_H = finite_electrical_parameter(Ms, :mutual_inductance_H)
        if phases == 6
            mean_H = self_H + 4 * mutual_H
            zero_H = self_H - 2 * mutual_H
        else
            mean_H = self_H + mutual_H
            zero_H = self_H - (phases - 1) * mutual_H
        end
        d_H = mean_H + phases / 2 * swing_H
        q_H = mean_H - phases / 2 * swing_H
    else
        throw(ArgumentError("stator_spec must be :dq0 or :self_mutual"))
    end
    return ee_positive_parameter(d_H, :d_inductance_H), ee_positive_parameter(q_H, :q_inductance_H),
        ee_positive_parameter(zero_H, :zero_inductance_H)
end

function ee_multiphase_offset(rotor_angle)
    if rotor_angle == :d_axis
        return 0.0
    elseif rotor_angle == :q_axis
        return -pi / 2
    end
    throw(ArgumentError("rotor_angle must be :d_axis or :q_axis"))
end

# 고정 행 목록 (p 행, q 열, L, 영상 묶음 번호 또는 0)에서 영상 제외 행을 빼고 부품을 만든다.
function ee_multiphase_machine(; phases, angles, pair_harmonics, pair_inductances, static_list, winding, partners,
        groups, zero_sequence, translational, pole_pairs, flux_Wb, resistance_Ohm, offset_rad, inertia, damping,
        initial_pair_currents, initial_static_currents, initial_speed, initial_angle)
    if zero_sequence ∉ (:include, :exclude)
        throw(ArgumentError("zero_sequence must be :include or :exclude"))
    end
    drop_zero = winding == :star && zero_sequence == :exclude
    kept = [row for row in static_list if row[4] == 0 || !drop_zero]
    rows = zeros(length(kept), phases)
    columns = zeros(phases, length(kept))
    inductances = zeros(length(kept))
    for (row_index, row) in enumerate(kept)
        rows[row_index, :] .= row[1]
        columns[:, row_index] .= row[2]
        inductances[row_index] = row[3]
    end
    neutral_ports = winding == :star && !drop_zero ? maximum(groups) : 0
    states = Float64[]
    for value in initial_pair_currents
        push!(states, finite_electrical_parameter(value, :initial_current_A))
    end
    for row in kept
        push!(states, finite_electrical_parameter(initial_static_currents[row[5]], :initial_current_A))
    end
    push!(states, finite_electrical_parameter(initial_speed, :initial_speed))
    push!(states, finite_electrical_parameter(initial_angle, :initial_angle))
    return EEMultiphasePMSM(phases, Float64.(angles), collect(Int, pair_harmonics), pair_inductances, rows, columns,
        inductances, winding, collect(Int, partners), collect(Int, groups), neutral_ports, translational,
        Float64(pole_pairs), flux_Wb, ee_positive_parameter(resistance_Ohm, :resistance_Ohm), offset_rad,
        ee_positive_parameter(inertia, :inertia), ee_nonnegative_parameter(damping, :damping), states)
end

"""
    PMSMFivePhase(; winding=:star, zero_sequence=:include, pole_pairs=6, flux_spec=:flux_linkage,
         flux_linkage_Wb=0.03, torque_constant_N_m_A=0.18, back_emf_constant_V_s_rad=0.18, stator_spec=:dq0,
         d_inductance_H=1.9e-4, q_inductance_H=2.5e-4, zero_inductance_H=1.6e-4, self_inductance_H=2e-4,
         inductance_fluctuation_H=-2e-5, mutual_inductance_H=2e-5, resistance_Ohm=0.013, rotor_angle=:d_axis,
         inertia_kg_m2=0.01, damping_N_m_s_rad=0, initial_currents_A=zeros(5), initial_speed_rad_s=0,
         initial_angle_rad=0)

Simscape Electrical PMSM (Five-Phase)다. 상 a~e의 자축은 α_k = 2π k/5 (k = 0~4)다. 식은 `EEMultiphasePMSM`이고
xy 짝은 조화 차수 3의 회전 짝이다 (L_x = L_d, L_y = L_q, 속도 항 없음, 문서 식). 영상 행은 p = (2/5)(1/√2)(1, …),
q = (1/√2)(1, …)다. T_e = (5/2) N [j_q (L_d j_d + ψm) − j_d j_q L_q].

권선: `:star` (n 포트는 영상 포함일 때), `:pentagon` (a: a–b, b: b–c, …, e: e–a), `:pentacle` (a: a–d, b: b–e,
c: c–a, d: d–b, e: e–c), `:open_end`. `initial_currents_A`는 (j_d, j_q, j_x, j_y, j_0)다. 열 포트는 없다.
"""
function PMSMFivePhase(; winding=:star, zero_sequence=:include, pole_pairs=6, flux_spec=:flux_linkage,
        flux_linkage_Wb=0.03, torque_constant_N_m_A=0.18, back_emf_constant_V_s_rad=0.18, stator_spec=:dq0,
        d_inductance_H=1.9e-4, q_inductance_H=2.5e-4, zero_inductance_H=1.6e-4, self_inductance_H=2e-4,
        inductance_fluctuation_H=-2e-5, mutual_inductance_H=2e-5, resistance_Ohm=0.013, rotor_angle=:d_axis,
        inertia_kg_m2=0.01, damping_N_m_s_rad=0, initial_currents_A=zeros(5), initial_speed_rad_s=0,
        initial_angle_rad=0)
    if pole_pairs < 1
        throw(ArgumentError("pole_pairs must be at least 1"))
    end
    if length(initial_currents_A) != 5
        throw(ArgumentError("initial_currents_A needs 5 values (d, q, x, y, 0)"))
    end
    if winding == :star
        kind = :star
        partners = collect(1:5)
    elseif winding == :pentagon
        kind = :polygon
        partners = [2, 3, 4, 5, 1]
    elseif winding == :pentacle
        kind = :polygon
        partners = [4, 5, 1, 2, 3]
    elseif winding == :open_end
        kind = :open_end
        partners = collect(1:5)
    else
        throw(ArgumentError("winding must be :star, :pentagon, :pentacle or :open_end"))
    end
    d_H, q_H, zero_H = multiphase_dq_inductances(5, stator_spec, d_inductance_H, q_inductance_H, zero_inductance_H,
        self_inductance_H, inductance_fluctuation_H, mutual_inductance_H)
    zero = fill(1 / sqrt(2), 5)
    static_list = [(0.4 .* zero, zero, zero_H, 1, 5)]
    return ee_multiphase_machine(; phases=5, angles=[2pi * k / 5 for k in 0:4], pair_harmonics=[1, 3],
        pair_inductances=[(d_H, q_H), (d_H, q_H)], static_list, winding=kind, partners, groups=ones(Int, 5),
        zero_sequence, translational=false, pole_pairs, flux_Wb=ee_pm_flux_linkage(flux_spec, flux_linkage_Wb,
            torque_constant_N_m_A, back_emf_constant_V_s_rad, pole_pairs), resistance_Ohm,
        offset_rad=ee_multiphase_offset(rotor_angle), inertia=inertia_kg_m2, damping=damping_N_m_s_rad,
        initial_pair_currents=initial_currents_A[1:4], initial_static_currents=initial_currents_A,
        initial_speed=initial_speed_rad_s, initial_angle=initial_angle_rad)
end

"""
    PMSMFourPhase(; winding=:cross, zero_sequence=:include, pole_pairs=6, flux_spec=:flux_linkage,
         flux_linkage_Wb=0.03, torque_constant_N_m_A=0.18, back_emf_constant_V_s_rad=0.18, stator_spec=:dq0,
         d_inductance_H=1.9e-4, q_inductance_H=2.5e-4, zero_inductance_H=1.6e-4, self_inductance_H=2e-4,
         inductance_fluctuation_H=-2e-5, mutual_inductance_H=2e-5, resistance_Ohm=0.013, rotor_angle=:d_axis,
         inertia_kg_m2=0.01, damping_N_m_s_rad=0, initial_currents_A=zeros(4), initial_speed_rad_s=0,
         initial_angle_rad=0)

Simscape Electrical PMSM (Four-Phase)다. 상 a~d의 자축은 α = (0, π/2, π, −π/2)다 (ψ_b = ψm cos(θ_e − π/2)). 고정 행
x는 p = (1/2)(1/√2)(1, −1, 1, −1), q = (1/√2)(1, −1, 1, −1), L_x = (L_d + L_q)/2이고, 영상 행은 같은 꼴의
(1, 1, 1, 1)과 L_0다. T_e = 2 N [j_q (L_d j_d + ψm) − j_d j_q L_q].

권선: `:cross` (별 결선, n 포트는 영상 포함일 때), `:square` (a: a–b, b: b–c, c: c–d, d: d–a, 가정), `:open_end`.
`initial_currents_A`는 (j_d, j_q, j_x, j_0)다. 열 포트는 없다.
"""
function PMSMFourPhase(; winding=:cross, zero_sequence=:include, pole_pairs=6, flux_spec=:flux_linkage,
        flux_linkage_Wb=0.03, torque_constant_N_m_A=0.18, back_emf_constant_V_s_rad=0.18, stator_spec=:dq0,
        d_inductance_H=1.9e-4, q_inductance_H=2.5e-4, zero_inductance_H=1.6e-4, self_inductance_H=2e-4,
        inductance_fluctuation_H=-2e-5, mutual_inductance_H=2e-5, resistance_Ohm=0.013, rotor_angle=:d_axis,
        inertia_kg_m2=0.01, damping_N_m_s_rad=0, initial_currents_A=zeros(4), initial_speed_rad_s=0,
        initial_angle_rad=0)
    if pole_pairs < 1
        throw(ArgumentError("pole_pairs must be at least 1"))
    end
    if length(initial_currents_A) != 4
        throw(ArgumentError("initial_currents_A needs 4 values (d, q, x, 0)"))
    end
    if winding == :cross
        kind = :star
        partners = collect(1:4)
    elseif winding == :square
        kind = :polygon
        partners = [2, 3, 4, 1]
    elseif winding == :open_end
        kind = :open_end
        partners = collect(1:4)
    else
        throw(ArgumentError("winding must be :cross, :square or :open_end"))
    end
    d_H, q_H, zero_H = multiphase_dq_inductances(4, stator_spec, d_inductance_H, q_inductance_H, zero_inductance_H,
        self_inductance_H, inductance_fluctuation_H, mutual_inductance_H)
    x_vector = [1, -1, 1, -1] ./ sqrt(2)
    zero = fill(1 / sqrt(2), 4)
    static_list = [(0.5 .* x_vector, x_vector, (d_H + q_H) / 2, 0, 3), (0.5 .* zero, zero, zero_H, 1, 4)]
    return ee_multiphase_machine(; phases=4, angles=[0, pi / 2, pi, -pi / 2], pair_harmonics=[1],
        pair_inductances=[(d_H, q_H)], static_list, winding=kind, partners, groups=ones(Int, 4), zero_sequence,
        translational=false, pole_pairs, flux_Wb=ee_pm_flux_linkage(flux_spec, flux_linkage_Wb,
            torque_constant_N_m_A, back_emf_constant_V_s_rad, pole_pairs), resistance_Ohm,
        offset_rad=ee_multiphase_offset(rotor_angle), inertia=inertia_kg_m2, damping=damping_N_m_s_rad,
        initial_pair_currents=initial_currents_A[1:2], initial_static_currents=initial_currents_A,
        initial_speed=initial_speed_rad_s, initial_angle=initial_angle_rad)
end

"""
    PMSMSixPhase(; zero_sequence=:include, pole_pairs=6, flux_spec=:flux_linkage, flux_linkage_Wb=0.03,
         torque_constant_N_m_A=0.18, back_emf_constant_V_s_rad=0.18, stator_spec=:dq0, d_inductance_H=1.9e-4,
         q_inductance_H=2.5e-4, zero_inductance_H=1.6e-4, self_inductance_H=2e-4, inductance_fluctuation_H=-2e-5,
         mutual_inductance_H=2e-5, resistance_Ohm=0.013, rotor_angle=:d_axis, inertia_kg_m2=0.01,
         damping_N_m_s_rad=0, initial_currents_A=zeros(6), initial_speed_rad_s=0, initial_angle_rad=0)

Simscape Electrical PMSM (Six-Phase)다. 두 3상 별 결선 ABC, XYZ가 30° 어긋난다: α = (0, 2π/3, −2π/3, π/6, 5π/6,
−π/2) (ψ_x = ψm cos(θ_e − π/6), ψ_z = ψm cos(θ_e + π/2)). dq 행은 (1/3)[cos; −sin]이다. z1, z2 고정 행은
q = (cos 5α_k), (−sin 5α_k), p = q/3이고 (dq와 두 영상 행에 직교, 가정), 영상 행 0_1, 0_2는 q = (1,1,1,0,0,0),
(0,0,0,1,1,1), p = q/3이다. z·영상 행의 인덕턴스는 L_0다. T_e = 3 N [j_q (L_d j_d + ψm) − j_d j_q L_q].

포트는 (a, b, c, x, y, z, R, C, [n1, n2])다. 영상 포함이면 n1 (ABC)과 n2 (XYZ) 중성점 포트가 생긴다.
`initial_currents_A`는 (j_d, j_q, j_z1, j_z2, j_01, j_02)다. 열 포트는 없다.
"""
function PMSMSixPhase(; zero_sequence=:include, pole_pairs=6, flux_spec=:flux_linkage, flux_linkage_Wb=0.03,
        torque_constant_N_m_A=0.18, back_emf_constant_V_s_rad=0.18, stator_spec=:dq0, d_inductance_H=1.9e-4,
        q_inductance_H=2.5e-4, zero_inductance_H=1.6e-4, self_inductance_H=2e-4, inductance_fluctuation_H=-2e-5,
        mutual_inductance_H=2e-5, resistance_Ohm=0.013, rotor_angle=:d_axis, inertia_kg_m2=0.01,
        damping_N_m_s_rad=0, initial_currents_A=zeros(6), initial_speed_rad_s=0, initial_angle_rad=0)
    if pole_pairs < 1
        throw(ArgumentError("pole_pairs must be at least 1"))
    end
    if length(initial_currents_A) != 6
        throw(ArgumentError("initial_currents_A needs 6 values (d, q, z1, z2, 01, 02)"))
    end
    d_H, q_H, zero_H = multiphase_dq_inductances(6, stator_spec, d_inductance_H, q_inductance_H, zero_inductance_H,
        self_inductance_H, inductance_fluctuation_H, mutual_inductance_H)
    angles = [0, 2pi / 3, -2pi / 3, pi / 6, 5pi / 6, -pi / 2]
    z1 = cos.(5 .* angles)
    z2 = -sin.(5 .* angles)
    zero1 = [1.0, 1, 1, 0, 0, 0]
    zero2 = [0.0, 0, 0, 1, 1, 1]
    static_list = [(z1 ./ 3, z1, zero_H, 0, 3), (z2 ./ 3, z2, zero_H, 0, 4), (zero1 ./ 3, zero1, zero_H, 1, 5),
        (zero2 ./ 3, zero2, zero_H, 2, 6)]
    return ee_multiphase_machine(; phases=6, angles, pair_harmonics=[1], pair_inductances=[(d_H, q_H)],
        static_list, winding=:star, partners=collect(1:6), groups=[1, 1, 1, 2, 2, 2], zero_sequence,
        translational=false, pole_pairs, flux_Wb=ee_pm_flux_linkage(flux_spec, flux_linkage_Wb,
            torque_constant_N_m_A, back_emf_constant_V_s_rad, pole_pairs), resistance_Ohm,
        offset_rad=ee_multiphase_offset(rotor_angle), inertia=inertia_kg_m2, damping=damping_N_m_s_rad,
        initial_pair_currents=initial_currents_A[1:2], initial_static_currents=initial_currents_A,
        initial_speed=initial_speed_rad_s, initial_angle=initial_angle_rad)
end

"""
    PMLSM(; winding=:wye, zero_sequence=:include, pole_pitch_m=0.03, flux_spec=:flux_linkage, flux_linkage_Wb=0.03,
         force_constant_N_A=3.1416, back_emf_constant_V_s_m=3.1416, stator_spec=:dq0, d_inductance_H=1.9e-4,
         q_inductance_H=2.5e-4, zero_inductance_H=1.6e-4, self_inductance_H=2e-4, inductance_fluctuation_H=-2e-5,
         mutual_inductance_H=2e-5, resistance_Ohm=0.013, rotor_angle=:d_axis, mass_kg=0.01, damping_N_s_m=0,
         initial_d_current_A=0, initial_q_current_A=0, initial_zero_current_A=0, initial_velocity_m_s=0,
         initial_position_m=0)

Simscape Electrical PMLSM (Constant Ld, Lq and PM)다. 3상 PMSM 식에서 극쌍 수 대신 N_p = π/τ (τ: 극 간격),
회전 대신 이동자 위치 x와 선속도 v를 쓴다: θ_e = N_p x + 오프셋, F = (3/2) N_p [i_q (L_d i_d + ψm) − i_d i_q L_q],
M dv/dt = F − B v + f. Park 변환은 원래의 비직교 형태다 (영상 p = (1/3)(1,1,1), q = (1,1,1)).
힘 상수와 역기전력 상수는 k_f = k_e = N_p ψm다.

포트는 (a, b, c, R, C, [n])이고 R, C는 병진 포트 (이동자, 고정자 몸체)다. 권선: `:wye`, `:delta` (a: a–b, b: b–c,
c: c–a), `:open_end` (포트 a1, b1, c1, a2, b2, c2, R, C). 표 (Tabulated) 선택지와 열 포트는 없다.
"""
function PMLSM(; winding=:wye, zero_sequence=:include, pole_pitch_m=0.03, flux_spec=:flux_linkage,
        flux_linkage_Wb=0.03, force_constant_N_A=3.1416, back_emf_constant_V_s_m=3.1416, stator_spec=:dq0,
        d_inductance_H=1.9e-4, q_inductance_H=2.5e-4, zero_inductance_H=1.6e-4, self_inductance_H=2e-4,
        inductance_fluctuation_H=-2e-5, mutual_inductance_H=2e-5, resistance_Ohm=0.013, rotor_angle=:d_axis,
        mass_kg=0.01, damping_N_s_m=0, initial_d_current_A=0, initial_q_current_A=0, initial_zero_current_A=0,
        initial_velocity_m_s=0, initial_position_m=0)
    gain = pi / ee_positive_parameter(pole_pitch_m, :pole_pitch_m)
    if winding == :wye
        kind = :star
        partners = [1, 2, 3]
    elseif winding == :delta
        kind = :polygon
        partners = [2, 3, 1]
    elseif winding == :open_end
        kind = :open_end
        partners = [1, 2, 3]
    else
        throw(ArgumentError("winding must be :wye, :delta or :open_end"))
    end
    d_H, q_H, zero_H = multiphase_dq_inductances(3, stator_spec, d_inductance_H, q_inductance_H, zero_inductance_H,
        self_inductance_H, inductance_fluctuation_H, mutual_inductance_H)
    unit_vector = [1.0, 1.0, 1.0]
    static_list = [(unit_vector ./ 3, unit_vector, zero_H, 1, 3)]
    return ee_multiphase_machine(; phases=3, angles=[0, 2pi / 3, -2pi / 3], pair_harmonics=[1],
        pair_inductances=[(d_H, q_H)], static_list, winding=kind, partners, groups=[1, 1, 1], zero_sequence,
        translational=true, pole_pairs=gain, flux_Wb=ee_pm_flux_linkage(flux_spec, flux_linkage_Wb,
            force_constant_N_A, back_emf_constant_V_s_m, gain), resistance_Ohm,
        offset_rad=ee_multiphase_offset(rotor_angle), inertia=mass_kg, damping=damping_N_s_m,
        initial_pair_currents=[initial_d_current_A, initial_q_current_A],
        initial_static_currents=[0, 0, initial_zero_current_A], initial_speed=initial_velocity_m_s,
        initial_angle=initial_position_m)
end

ee_multiphase_electrical_ports(component::EEMultiphasePMSM) =
    component.winding == :open_end ? 2 * component.phases : component.phases

function port_domains(component::EEMultiphasePMSM)
    mechanical = component.translational ? MechanicalTranslational : MechanicalRotational
    return (ntuple(_ -> Electrical, ee_multiphase_electrical_ports(component))..., mechanical, mechanical,
        ntuple(_ -> Electrical, component.neutral_ports)...)
end
ee_multiphase_pair_states(component::EEMultiphasePMSM) = 2 * length(component.pair_harmonics)
component_states(component::EEMultiphasePMSM) =
    ee_multiphase_pair_states(component) + size(component.static_rows, 1) + 2
component_internals(::EEMultiphasePMSM) = 1
ee_machine_speed_state(component::EEMultiphasePMSM) = component_states(component) - 1
momentum_states(component::EEMultiphasePMSM) = (ee_machine_speed_state(component),)
initial_states(component::EEMultiphasePMSM) = copy(component.initial_states)
# 상태 미분식의 포트 전압 계수가 회전자각 (상태)에 따라 바뀐다.
has_state_dependent_coefficients(::EEMultiphasePMSM) = true

"""
    multiphase_phase_currents(component, states, electrical_rad)

상태 (회전 짝 전류, 고정 행 전류, …)와 전기각 θ_e에서 상 전류 i_k = Σ q_kr j_r를 구한다.
"""
function multiphase_phase_currents(component::EEMultiphasePMSM, states, electrical_rad)
    currents = zeros(eltype(states), component.phases)
    for k in 1:component.phases
        currents[k] = ee_multiphase_phase_current(component, k, index -> states[index], electrical_rad)
    end
    return currents
end

@inline function ee_multiphase_phase_current(component::EEMultiphasePMSM, k, value, electrical_rad)
    current = 0.0
    for (pair, harmonic) in enumerate(component.pair_harmonics)
        angle = electrical_rad - harmonic * component.phase_angles_rad[k]
        current += cos(angle) * value(2pair - 1) - sin(angle) * value(2pair)
    end
    offset = ee_multiphase_pair_states(component)
    for row_index in axes(component.static_rows, 1)
        current += component.static_columns[k, row_index] * value(offset + row_index)
    end
    return current
end

@inline function ee_multiphase_electrical_angle(component::EEMultiphasePMSM, view, point)
    return component.pole_pairs * state(point, view, component_states(component)) + component.angle_offset_rad
end

@inline function evaluate!(residual, jacobian, component::EEMultiphasePMSM, view, point, mode)
    electrical_rad = ee_multiphase_electrical_angle(component, view, point)
    phases = component.phases
    mechanical_R = ee_multiphase_electrical_ports(component) + 1
    for k in 1:phases
        current = ee_multiphase_phase_current(component, k, index -> state(point, view, index), electrical_rad)
        if component.winding == :open_end
            add_flow!(residual, view, k, current)
            add_flow!(residual, view, phases + k, -current)
        elseif component.winding == :polygon
            add_flow!(residual, view, k, current)
            add_flow!(residual, view, component.partners[k], -current)
        else
            add_flow!(residual, view, k, current)
            if component.neutral_ports > 0
                add_flow!(residual, view, mechanical_R + 1 + component.groups[k], -current)
            end
        end
    end
    return ee_stamp_rotor!(residual, jacobian, view, point, mechanical_R + 1, mechanical_R, 1,
        ee_machine_speed_state(component))
end

# 상 k의 권선 전압.
@inline function ee_multiphase_winding_voltage(component::EEMultiphasePMSM, view, point, k)
    if component.winding == :open_end
        return across(point, view, k) - across(point, view, component.phases + k)
    elseif component.winding == :polygon
        return across(point, view, k) - across(point, view, component.partners[k])
    elseif component.neutral_ports > 0
        neutral = ee_multiphase_electrical_ports(component) + 2 + component.groups[k]
        return across(point, view, k) - across(point, view, neutral)
    end
    return across(point, view, k)
end

@inline function state_derivatives!(dx, component::EEMultiphasePMSM, view, point, mode)
    electrical_rad = ee_multiphase_electrical_angle(component, view, point)
    phases = component.phases
    resistance = component.resistance_Ohm
    scale = 2 / phases
    for (pair, harmonic) in enumerate(component.pair_harmonics)
        cos_V = 0.0
        sin_V = 0.0
        for k in 1:phases
            voltage = ee_multiphase_winding_voltage(component, view, point, k)
            angle = electrical_rad - harmonic * component.phase_angles_rad[k]
            cos_V += scale * cos(angle) * voltage
            sin_V -= scale * sin(angle) * voltage
        end
        first_A = state(point, view, 2pair - 1)
        second_A = state(point, view, 2pair)
        first_H, second_H = component.pair_inductances_H[pair]
        if pair == 1
            speed_rad_s = state(point, view, ee_machine_speed_state(component))
            electrical_speed = component.pole_pairs * speed_rad_s
            d_flux_Wb = first_H * first_A + component.flux_linkage_Wb
            dx[view.states[1]] = (cos_V - resistance * first_A + electrical_speed * second_H * second_A) / first_H
            dx[view.states[2]] = (sin_V - resistance * second_A - electrical_speed * d_flux_Wb) / second_H
        else
            dx[view.states[2pair - 1]] = (cos_V - resistance * first_A) / first_H
            dx[view.states[2pair]] = (sin_V - resistance * second_A) / second_H
        end
    end
    offset = ee_multiphase_pair_states(component)
    for row_index in axes(component.static_rows, 1)
        row_V = 0.0
        for k in 1:phases
            row_V += component.static_rows[row_index, k] * ee_multiphase_winding_voltage(component, view, point, k)
        end
        current = state(point, view, offset + row_index)
        dx[view.states[offset + row_index]] = (row_V - resistance * current) / component.static_inductances_H[row_index]
    end
    d_A = state(point, view, 1)
    q_A = state(point, view, 2)
    d_H, q_H = component.pair_inductances_H[1]
    speed_index = ee_machine_speed_state(component)
    speed = state(point, view, speed_index)
    torque = phases / 2 * component.pole_pairs * (q_A * (d_H * d_A + component.flux_linkage_Wb) - d_A * q_A * q_H)
    dx[view.states[speed_index]] = ee_rotor_acceleration(torque, speed, internal(point, view, 1),
        component.inertia_kg_m2, component.damping_N_m_s_rad)
    dx[view.states[speed_index + 1]] = speed
    return nothing
end

"""
    PMSMDQ0(; zero_sequence=:include, pole_pairs=6, flux_spec=:flux_linkage, flux_linkage_Wb=0.03,
         torque_constant_N_m_A=0.18, back_emf_constant_V_s_rad=0.18, stator_spec=:dq0, d_inductance_H=1.9e-4,
         q_inductance_H=2.5e-4, zero_inductance_H=1.6e-4, self_inductance_H=2e-4, inductance_fluctuation_H=-2e-5,
         mutual_inductance_H=2e-5, resistance_Ohm=0.013, inertia_kg_m2=0.01, damping_N_m_s_rad=0,
         initial_d_current_A=0, initial_q_current_A=0, initial_zero_current_A=0, initial_speed_rad_s=0)

Simscape Electrical PMSM (DQ0)다. 전기 포트 d, q, [0]은 dq0 좌표의 한 마디 포트다: 포트 전압 (기준 0 V)이 v_d, v_q,
v_0이고 포트로 들어가는 전류가 i_d, i_q, i_0다 (가정, 문서에 없음). 식은 3상 PMSM의 dq0 식과 같다:

    L_d di_d/dt = v_d − R_s i_d + N ω L_q i_q
    L_q di_q/dt = v_q − R_s i_q − N ω (L_d i_d + ψm)
    L_0 di_0/dt = v_0 − R_s i_0
    T_e = (3/2) N [i_q (L_d i_d + ψm) − i_d i_q L_q],   J dω/dt = T_e − B ω + τ

포트는 (d, q, [0], R, C)다. 비직교 Park 변환이라 포트 전력 Σ v i는 기계 전력의 2/3이다 (영상 1/3). 철손, 표 선택지,
열 포트는 없다.
"""
struct PMSMDQ0 <: Component
    zero_sequence::Bool
    pole_pairs::Int
    flux_linkage_Wb::Float64
    d_inductance_H::Float64
    q_inductance_H::Float64
    zero_inductance_H::Float64
    resistance_Ohm::Float64
    inertia_kg_m2::Float64
    damping_N_m_s_rad::Float64
    initial_states::Vector{Float64}
end

function PMSMDQ0(; zero_sequence=:include, pole_pairs=6, flux_spec=:flux_linkage, flux_linkage_Wb=0.03,
        torque_constant_N_m_A=0.18, back_emf_constant_V_s_rad=0.18, stator_spec=:dq0, d_inductance_H=1.9e-4,
        q_inductance_H=2.5e-4, zero_inductance_H=1.6e-4, self_inductance_H=2e-4, inductance_fluctuation_H=-2e-5,
        mutual_inductance_H=2e-5, resistance_Ohm=0.013, inertia_kg_m2=0.01, damping_N_m_s_rad=0,
        initial_d_current_A=0, initial_q_current_A=0, initial_zero_current_A=0, initial_speed_rad_s=0)
    if pole_pairs < 1
        throw(ArgumentError("pole_pairs must be at least 1"))
    end
    if zero_sequence ∉ (:include, :exclude)
        throw(ArgumentError("zero_sequence must be :include or :exclude"))
    end
    has_zero = zero_sequence == :include
    d_H, q_H, zero_H = multiphase_dq_inductances(3, stator_spec, d_inductance_H, q_inductance_H, zero_inductance_H,
        self_inductance_H, inductance_fluctuation_H, mutual_inductance_H)
    states = [finite_electrical_parameter(initial_d_current_A, :initial_d_current_A),
        finite_electrical_parameter(initial_q_current_A, :initial_q_current_A)]
    if has_zero
        push!(states, finite_electrical_parameter(initial_zero_current_A, :initial_zero_current_A))
    end
    push!(states, finite_electrical_parameter(initial_speed_rad_s, :initial_speed_rad_s))
    return PMSMDQ0(has_zero, Int(pole_pairs), ee_pm_flux_linkage(flux_spec, flux_linkage_Wb, torque_constant_N_m_A,
            back_emf_constant_V_s_rad, pole_pairs), d_H, q_H, zero_H, ee_positive_parameter(resistance_Ohm,
            :resistance_Ohm), ee_positive_parameter(inertia_kg_m2, :inertia_kg_m2),
        ee_nonnegative_parameter(damping_N_m_s_rad, :damping_N_m_s_rad), states)
end

function port_domains(component::PMSMDQ0)
    if component.zero_sequence
        return (Electrical, Electrical, Electrical, MechanicalRotational, MechanicalRotational)
    end
    return (Electrical, Electrical, MechanicalRotational, MechanicalRotational)
end
component_states(component::PMSMDQ0) = component.zero_sequence ? 4 : 3
component_internals(::PMSMDQ0) = 1
momentum_states(component::PMSMDQ0) = (component_states(component),)
initial_states(component::PMSMDQ0) = copy(component.initial_states)

@inline function evaluate!(residual, jacobian, component::PMSMDQ0, view, point, mode)
    add_flow!(residual, view, 1, state(point, view, 1))
    add_flow!(residual, view, 2, state(point, view, 2))
    mechanical_R = 3
    if component.zero_sequence
        add_flow!(residual, view, 3, state(point, view, 3))
        mechanical_R = 4
    end
    return ee_stamp_rotor!(residual, jacobian, view, point, mechanical_R + 1, mechanical_R, 1,
        component_states(component))
end

@inline function state_derivatives!(dx, component::PMSMDQ0, view, point, mode)
    d_A = state(point, view, 1)
    q_A = state(point, view, 2)
    speed_index = component_states(component)
    speed = state(point, view, speed_index)
    electrical_speed = component.pole_pairs * speed
    d_flux_Wb = component.d_inductance_H * d_A + component.flux_linkage_Wb
    dx[view.states[1]] = (across(point, view, 1) - component.resistance_Ohm * d_A +
        electrical_speed * component.q_inductance_H * q_A) / component.d_inductance_H
    dx[view.states[2]] = (across(point, view, 2) - component.resistance_Ohm * q_A - electrical_speed * d_flux_Wb) /
        component.q_inductance_H
    if component.zero_sequence
        zero_A = state(point, view, 3)
        dx[view.states[3]] = (across(point, view, 3) - component.resistance_Ohm * zero_A) /
            component.zero_inductance_H
    end
    torque = 1.5 * component.pole_pairs * (q_A * d_flux_Wb - d_A * q_A * component.q_inductance_H)
    dx[view.states[speed_index]] = ee_rotor_acceleration(torque, speed, internal(point, view, 1),
        component.inertia_kg_m2, component.damping_N_m_s_rad)
    return nothing
end

"""
    PMSMSinglePhase(; pole_pairs=2, flux_spec=:flux_linkage, flux_linkage_Wb=0.2, back_emf_constant_V_s_rad=0.4,
         inductance_H=1.15, resistance_Ohm=150, standstill_angle_deg=45, inertia_kg_m2=1e-6, damping_N_m_s_rad=0,
         initial_current_A=0, initial_speed_rad_s=0, initial_angle_rad=0, mechanical_standstill_angle=true)

Simscape Electrical PMSM (Single-Phase)다. 포트는 (+, −, R, C)다.

    L di/dt = v_+ − v_− − R i − e,   e = k_e ω sin θ_e,   k_e = p ψm
    T_e = p ψm i sin θ_e,   J dω/dt = T_e − B ω + τ,   dθ_r/dt = ω
    θ_e = p (θ_r + θ_s)

θ_s는 "비대칭 공극으로 정해지는 정지 회전자 위치"이고 기계 각이다 (Simscape 기록, docs/problems/173 27번).
`mechanical_standstill_angle=false`면 예전 가정 θ_e = p θ_r + θ_s (전기각 오프셋)다.
`flux_spec=:back_emf`이면 ψm = k_e/p다. 열 포트는 없다.
"""
struct PMSMSinglePhase <: Component
    pole_pairs::Int
    flux_linkage_Wb::Float64
    inductance_H::Float64
    resistance_Ohm::Float64
    standstill_angle_rad::Float64    # 전기각 오프셋 (기본은 p θ_s)
    inertia_kg_m2::Float64
    damping_N_m_s_rad::Float64
    initial_states::Vector{Float64}
end

function PMSMSinglePhase(; pole_pairs=2, flux_spec=:flux_linkage, flux_linkage_Wb=0.2, back_emf_constant_V_s_rad=0.4,
        inductance_H=1.15, resistance_Ohm=150, standstill_angle_deg=45, inertia_kg_m2=1e-6, damping_N_m_s_rad=0,
        initial_current_A=0, initial_speed_rad_s=0, initial_angle_rad=0, mechanical_standstill_angle=true)
    if pole_pairs < 1
        throw(ArgumentError("pole_pairs must be at least 1"))
    end
    if flux_spec == :flux_linkage
        flux_Wb = ee_positive_parameter(flux_linkage_Wb, :flux_linkage_Wb)
    elseif flux_spec == :back_emf
        flux_Wb = ee_positive_parameter(back_emf_constant_V_s_rad, :back_emf_constant_V_s_rad) / pole_pairs
    else
        throw(ArgumentError("flux_spec must be :flux_linkage or :back_emf"))
    end
    standstill = finite_electrical_parameter(standstill_angle_deg, :standstill_angle_deg)
    if standstill < 0 || standstill > 360
        throw(ArgumentError("standstill_angle_deg must be in [0, 360]"))
    end
    states = [finite_electrical_parameter(initial_current_A, :initial_current_A),
        finite_electrical_parameter(initial_speed_rad_s, :initial_speed_rad_s),
        finite_electrical_parameter(initial_angle_rad, :initial_angle_rad)]
    return PMSMSinglePhase(Int(pole_pairs), flux_Wb, ee_positive_parameter(inductance_H, :inductance_H),
        ee_positive_parameter(resistance_Ohm, :resistance_Ohm),
        deg2rad(standstill) * (Bool(mechanical_standstill_angle) ? pole_pairs : 1),
        ee_positive_parameter(inertia_kg_m2, :inertia_kg_m2), ee_nonnegative_parameter(damping_N_m_s_rad,
            :damping_N_m_s_rad), states)
end

port_domains(::PMSMSinglePhase) = (Electrical, Electrical, MechanicalRotational, MechanicalRotational)
component_states(::PMSMSinglePhase) = 3
component_internals(::PMSMSinglePhase) = 1
momentum_states(::PMSMSinglePhase) = (2,)
initial_states(component::PMSMSinglePhase) = copy(component.initial_states)

@inline function evaluate!(residual, jacobian, component::PMSMSinglePhase, view, point, mode)
    current = state(point, view, 1)
    add_flow!(residual, view, 1, current)
    add_flow!(residual, view, 2, -current)
    return ee_stamp_rotor!(residual, jacobian, view, point, 4, 3, 1, 2)
end

@inline function state_derivatives!(dx, component::PMSMSinglePhase, view, point, mode)
    current = state(point, view, 1)
    speed = state(point, view, 2)
    electrical_rad = component.pole_pairs * state(point, view, 3) + component.standstill_angle_rad
    constant = component.pole_pairs * component.flux_linkage_Wb
    emf = constant * speed * sin(electrical_rad)
    voltage = across(point, view, 1) - across(point, view, 2)
    dx[view.states[1]] = (voltage - component.resistance_Ohm * current - emf) / component.inductance_H
    torque = constant * current * sin(electrical_rad)
    dx[view.states[2]] = ee_rotor_acceleration(torque, speed, internal(point, view, 1), component.inertia_kg_m2,
        component.damping_N_m_s_rad)
    dx[view.states[3]] = speed
    return nothing
end
