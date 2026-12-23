# 작업 310b: 3상 동기 기계 (PMSM, Synchronous Reluctance Machine). 작업 310e: BLDC (사다리꼴 자속).
#
# 식 출처는 MathWorks 문서 (ee_lib 원본은 암호화 .sscp)다. 두 블록은 같은 dq0 식을 쓰고, Synchronous Reluctance
# Machine은 영구 자석 자속 ψm이 0인 경우다. 상태는 dq0 전류 (i_d, i_q, [i_0]), 회전자 각속도 ω = ω_R − ω_C,
# 회전자 기계각 θ_r다. 내부 미지수 τ는 R 포트에서 부품으로 들어가는 토크다 (C 포트에는 −τ).
#
# Park 변환 (원래의 비직교 형태)은 θ_e = N θ_r + 오프셋에서
#
#     v_d = (2/3) Σ_k cos(θ_e + θ_k) v_k,   v_q = −(2/3) Σ_k sin(θ_e + θ_k) v_k,   v_0 = (1/3) Σ_k v_k
#
# 이고 θ_a = 0, θ_b = −2π/3, θ_c = +2π/3다. 역변환은 i_k = cos(θ_e + θ_k) i_d − sin(θ_e + θ_k) i_q + i_0다.

"""
    EESynchronousMachine

3상 동기 기계 (PMSM, Synchronous Reluctance Machine)의 공통 부품. 생성자는 `PMSM`, `SynchronousReluctanceMachine`다.

dq0 식 (N: 극쌍 수, ω: 회전자 기계 각속도):

    L_d di_d/dt = v_d − R_s i_d + N ω L_q i_q
    L_q di_q/dt = v_q − R_s i_q − N ω (L_d i_d + ψm)
    L_0 di_0/dt = v_0 − R_s i_0
    T_e = (3/2) N [i_q (L_d i_d + ψm) − i_d i_q L_q]
    J dω/dt = T_e − B ω + τ,   dθ_r/dt = ω

권선 방식:
- `:wye` + `zero_sequence=:include`: 포트 (a, b, c, R, C, n). 상 전압 v_k = v_port − v_n이고 n으로 −3 i_0가 들어간다.
- `:wye` + `zero_sequence=:exclude`: 포트 (a, b, c, R, C). i_0 = 0이고 중성점은 떠 있다 (d, q 행은 공통 전압을
  보지 않는다).
- `:delta`: 포트 (a, b, c, R, C). 권선 a는 a→b, b는 b→c, c는 c→a 사이에 있다 (가정). 포트 a로 들어가는 전류는
  i_wa − i_wc다. i_0는 권선 고리를 도는 전류이고 v_0 = 0이다 (BLDC는 영상 역기전력이 i_0를 몬다).
"""
struct EESynchronousMachine <: Component
    winding::Symbol
    zero_sequence::Bool
    pole_pairs::Int
    flux_linkage_Wb::Float64
    d_inductance_H::Float64
    q_inductance_H::Float64
    zero_inductance_H::Float64
    resistance_Ohm::Float64
    angle_offset_rad::Float64
    inertia_kg_m2::Float64
    damping_N_m_s_rad::Float64
    initial_states::Vector{Float64}
    # BLDC 사다리꼴 자속: 한 전기 주기 (기계각 0 ~ 2π/N)의 ∂ψ_a/∂θ_r 표. 비어 있으면 사인 자속 (ψm)이다.
    pm_angles_rad::Vector{Float64}
    pm_slopes_Wb_rad::Vector{Float64}
end

"""
    synchronous_machine_dq_inductances(stator_spec, Ld, Lq, L0, Ls, Lm, Ms; phases=3)

Stator parameterization을 (L_d, L_q, L_0)로 바꾼다. `:dq0`은 값을 그대로 쓰고, `:self_mutual`은
L_d = L_s + M_s + (3/2) L_m, L_q = L_s + M_s − (3/2) L_m, L_0 = L_s − 2 M_s를 쓴다. 셋 다 양수여야 한다.
"""
function synchronous_machine_dq_inductances(stator_spec, Ld, Lq, L0, Ls, Lm, Ms)
    if stator_spec == :dq0
        d_H = Ld
        q_H = Lq
        zero_H = L0
    elseif stator_spec == :self_mutual
        self_H = finite_electrical_parameter(Ls, :self_inductance_H)
        swing_H = finite_electrical_parameter(Lm, :inductance_fluctuation_H)
        mutual_H = finite_electrical_parameter(Ms, :mutual_inductance_H)
        d_H = self_H + mutual_H + 1.5 * swing_H
        q_H = self_H + mutual_H - 1.5 * swing_H
        zero_H = self_H - 2 * mutual_H
    else
        throw(ArgumentError("stator_spec must be :dq0 or :self_mutual"))
    end
    return ee_positive_parameter(d_H, :d_inductance_H), ee_positive_parameter(q_H, :q_inductance_H),
        ee_positive_parameter(zero_H, :zero_inductance_H)
end

function EESynchronousMachine(flux_linkage_Wb, winding, zero_sequence, pole_pairs, stator_spec, d_inductance_H,
        q_inductance_H, zero_inductance_H, self_inductance_H, inductance_fluctuation_H, mutual_inductance_H,
        resistance_Ohm, rotor_angle, inertia_kg_m2, damping_N_m_s_rad, initial_d_current_A, initial_q_current_A,
        initial_zero_current_A, initial_speed_rad_s, initial_angle_rad, pm_angles_rad=Float64[],
        pm_slopes_Wb_rad=Float64[])
    if winding ∉ (:wye, :delta)
        throw(ArgumentError("winding must be :wye or :delta"))
    end
    if zero_sequence ∉ (:include, :exclude)
        throw(ArgumentError("zero_sequence must be :include or :exclude"))
    end
    if pole_pairs < 1
        throw(ArgumentError("pole_pairs must be at least 1"))
    end
    if rotor_angle == :d_axis
        offset_rad = 0.0
    elseif rotor_angle == :q_axis
        offset_rad = -pi / 2
    else
        throw(ArgumentError("rotor_angle must be :d_axis or :q_axis"))
    end
    # 델타 권선은 영상 전류가 고리를 돌므로 i_0 상태를 늘 둔다. Y 권선은 Include일 때만 둔다.
    has_zero = winding == :delta || zero_sequence == :include
    d_H, q_H, zero_H = synchronous_machine_dq_inductances(stator_spec, d_inductance_H, q_inductance_H,
        zero_inductance_H, self_inductance_H, inductance_fluctuation_H, mutual_inductance_H)
    states = [finite_electrical_parameter(initial_d_current_A, :initial_d_current_A),
        finite_electrical_parameter(initial_q_current_A, :initial_q_current_A)]
    if has_zero
        push!(states, finite_electrical_parameter(initial_zero_current_A, :initial_zero_current_A))
    end
    push!(states, finite_electrical_parameter(initial_speed_rad_s, :initial_speed_rad_s))
    push!(states, finite_electrical_parameter(initial_angle_rad, :initial_angle_rad))
    return EESynchronousMachine(winding, has_zero, Int(pole_pairs), ee_nonnegative_parameter(flux_linkage_Wb,
            :flux_linkage_Wb), d_H, q_H, zero_H, ee_positive_parameter(resistance_Ohm, :resistance_Ohm), offset_rad,
        ee_positive_parameter(inertia_kg_m2, :inertia_kg_m2), ee_nonnegative_parameter(damping_N_m_s_rad,
            :damping_N_m_s_rad), states, Float64.(pm_angles_rad), Float64.(pm_slopes_Wb_rad))
end

"""
    PMSM(; winding=:wye, zero_sequence=:include, pole_pairs=6, flux_spec=:flux_linkage, flux_linkage_Wb=0.03,
         torque_constant_N_m_A=0.18, back_emf_constant_V_s_rad=0.18, stator_spec=:dq0, d_inductance_H=1.9e-4,
         q_inductance_H=2.5e-4, zero_inductance_H=1.6e-4, self_inductance_H=2e-4, inductance_fluctuation_H=-2e-5,
         mutual_inductance_H=2e-5, resistance_Ohm=0.013, rotor_angle=:d_axis, inertia_kg_m2=0.01,
         damping_N_m_s_rad=0, initial_d_current_A=0, initial_q_current_A=0, initial_zero_current_A=0,
         initial_speed_rad_s=0, initial_angle_rad=0)

Simscape Electrical PMSM (Constant Ld, Lq and PM)다. 식은 `EESynchronousMachine`을 본다.
자속은 `flux_spec`으로 고른다: `:flux_linkage`는 ψm, `:torque_constant`는 ψm = k_t/N, `:back_emf`는 ψm = k_e/N.
회전자 각 정의 `rotor_angle=:d_axis`는 오프셋 0, `:q_axis`는 −π/2다.
표 (Tabulated) 선택지, 철손, 열 포트, 개방 끝 권선은 없다.
"""
function PMSM(; winding=:wye, zero_sequence=:include, pole_pairs=6, flux_spec=:flux_linkage, flux_linkage_Wb=0.03,
        torque_constant_N_m_A=0.18, back_emf_constant_V_s_rad=0.18, stator_spec=:dq0, d_inductance_H=1.9e-4,
        q_inductance_H=2.5e-4, zero_inductance_H=1.6e-4, self_inductance_H=2e-4, inductance_fluctuation_H=-2e-5,
        mutual_inductance_H=2e-5, resistance_Ohm=0.013, rotor_angle=:d_axis, inertia_kg_m2=0.01,
        damping_N_m_s_rad=0, initial_d_current_A=0, initial_q_current_A=0, initial_zero_current_A=0,
        initial_speed_rad_s=0, initial_angle_rad=0)
    if pole_pairs < 1
        throw(ArgumentError("pole_pairs must be at least 1"))
    end
    if flux_spec == :flux_linkage
        flux_Wb = ee_positive_parameter(flux_linkage_Wb, :flux_linkage_Wb)
    elseif flux_spec == :torque_constant
        flux_Wb = ee_positive_parameter(torque_constant_N_m_A, :torque_constant_N_m_A) / pole_pairs
    elseif flux_spec == :back_emf
        flux_Wb = ee_positive_parameter(back_emf_constant_V_s_rad, :back_emf_constant_V_s_rad) / pole_pairs
    else
        throw(ArgumentError("flux_spec must be :flux_linkage, :torque_constant or :back_emf"))
    end
    return EESynchronousMachine(flux_Wb, winding, zero_sequence, pole_pairs, stator_spec, d_inductance_H,
        q_inductance_H, zero_inductance_H, self_inductance_H, inductance_fluctuation_H, mutual_inductance_H,
        resistance_Ohm, rotor_angle, inertia_kg_m2, damping_N_m_s_rad, initial_d_current_A, initial_q_current_A,
        initial_zero_current_A, initial_speed_rad_s, initial_angle_rad)
end

"""
    SynchronousReluctanceMachine(; winding=:wye, zero_sequence=:include, pole_pairs=4, stator_spec=:dq0,
         d_inductance_H=0.0031, q_inductance_H=0.004, zero_inductance_H=5e-4, self_inductance_H=0.0025,
         inductance_fluctuation_H=-3e-4, mutual_inductance_H=0.001, resistance_Ohm=0.7, rotor_angle=:d_axis,
         inertia_kg_m2=0.01, damping_N_m_s_rad=0, initial_d_current_A=0, initial_q_current_A=0,
         initial_zero_current_A=0, initial_speed_rad_s=0, initial_angle_rad=0)

Simscape Electrical Synchronous Reluctance Machine (Constant Ld and Lq)다. PMSM 식에서 ψm = 0이다:
T_e = (3/2) N i_d i_q (L_d − L_q). 철손 (자화 저항 기본값 ∞ = 손실 없음), 표 선택지, 열 포트는 없다.
"""
function SynchronousReluctanceMachine(; winding=:wye, zero_sequence=:include, pole_pairs=4, stator_spec=:dq0,
        d_inductance_H=0.0031, q_inductance_H=0.004, zero_inductance_H=5e-4, self_inductance_H=0.0025,
        inductance_fluctuation_H=-3e-4, mutual_inductance_H=0.001, resistance_Ohm=0.7, rotor_angle=:d_axis,
        inertia_kg_m2=0.01, damping_N_m_s_rad=0, initial_d_current_A=0, initial_q_current_A=0,
        initial_zero_current_A=0, initial_speed_rad_s=0, initial_angle_rad=0)
    return EESynchronousMachine(0.0, winding, zero_sequence, pole_pairs, stator_spec, d_inductance_H,
        q_inductance_H, zero_inductance_H, self_inductance_H, inductance_fluctuation_H, mutual_inductance_H,
        resistance_Ohm, rotor_angle, inertia_kg_m2, damping_N_m_s_rad, initial_d_current_A, initial_q_current_A,
        initial_zero_current_A, initial_speed_rad_s, initial_angle_rad)
end

function port_domains(component::EESynchronousMachine)
    if component.winding == :wye && component.zero_sequence
        return (Electrical, Electrical, Electrical, MechanicalRotational, MechanicalRotational, Electrical)
    end
    return (Electrical, Electrical, Electrical, MechanicalRotational, MechanicalRotational)
end
component_states(component::EESynchronousMachine) = component.zero_sequence ? 5 : 4
component_internals(::EESynchronousMachine) = 1
ee_machine_speed_state(component::EESynchronousMachine) = component.zero_sequence ? 4 : 3
momentum_states(component::EESynchronousMachine) = (ee_machine_speed_state(component),)
initial_states(component::EESynchronousMachine) = copy(component.initial_states)
# 상태 미분식의 포트 전압 계수가 회전자각 θ_r (상태)에 따라 바뀐다 (Park 변환).
has_state_dependent_coefficients(::EESynchronousMachine) = true

@inline function ee_machine_electrical_angle(component::EESynchronousMachine, view, point)
    angle_rad = state(point, view, component_states(component))
    return component.pole_pairs * angle_rad + component.angle_offset_rad
end

@inline function ee_machine_zero_current(component::EESynchronousMachine, view, point)
    if component.zero_sequence
        return state(point, view, 3)
    end
    return 0.0
end

# 역 Park 변환으로 권선 전류 (i_a, i_b, i_c)를 구한다.
@inline function ee_machine_winding_currents(component::EESynchronousMachine, view, point, electrical_rad)
    d_A = state(point, view, 1)
    q_A = state(point, view, 2)
    zero_A = ee_machine_zero_current(component, view, point)
    winding_a = cos(electrical_rad) * d_A - sin(electrical_rad) * q_A + zero_A
    winding_b = cos(electrical_rad - 2pi / 3) * d_A - sin(electrical_rad - 2pi / 3) * q_A + zero_A
    winding_c = cos(electrical_rad + 2pi / 3) * d_A - sin(electrical_rad + 2pi / 3) * q_A + zero_A
    return winding_a, winding_b, winding_c
end

# 주기 표 ∂ψ_a/∂θ_r를 기계각 angle_rad에서 선형 보간한다 (주기 = 표의 마지막 각).
@inline function ee_bldc_table_slope(component::EESynchronousMachine, angle_rad)
    angles = component.pm_angles_rad
    slopes = component.pm_slopes_Wb_rad
    position = mod(angle_rad, angles[end])
    k = searchsortedlast(angles, position)
    if k >= length(angles)
        return slopes[end]
    end
    weight = (position - angles[k]) / (angles[k + 1] - angles[k])
    return slopes[k] + weight * (slopes[k + 1] - slopes[k])
end

# 세 상의 ∂ψ_k/∂θ_r. 표는 d축 기준 전기각 θ_e로 정의하고 (기계각 θ_e/N), 상 b, c는 전기각 2π/3씩 늦다·빠르다.
@inline function ee_bldc_flux_slopes(component::EESynchronousMachine, electrical_rad)
    pole_pairs = component.pole_pairs
    slope_a = ee_bldc_table_slope(component, electrical_rad / pole_pairs)
    slope_b = ee_bldc_table_slope(component, (electrical_rad - 2pi / 3) / pole_pairs)
    slope_c = ee_bldc_table_slope(component, (electrical_rad + 2pi / 3) / pole_pairs)
    return slope_a, slope_b, slope_c
end

@inline function evaluate!(residual, jacobian, component::EESynchronousMachine, view, point, mode)
    electrical_rad = ee_machine_electrical_angle(component, view, point)
    winding_a, winding_b, winding_c = ee_machine_winding_currents(component, view, point, electrical_rad)
    if component.winding == :delta
        add_flow!(residual, view, 1, winding_a - winding_c)
        add_flow!(residual, view, 2, winding_b - winding_a)
        add_flow!(residual, view, 3, winding_c - winding_b)
    else
        add_flow!(residual, view, 1, winding_a)
        add_flow!(residual, view, 2, winding_b)
        add_flow!(residual, view, 3, winding_c)
        if component.zero_sequence
            add_flow!(residual, view, 6, -3 * ee_machine_zero_current(component, view, point))
        end
    end
    return ee_stamp_rotor!(residual, jacobian, view, point, 5, 4, 1, ee_machine_speed_state(component))
end

# 권선 전압 (v_a, v_b, v_c).
@inline function ee_machine_winding_voltages(component::EESynchronousMachine, view, point)
    port_a = across(point, view, 1)
    port_b = across(point, view, 2)
    port_c = across(point, view, 3)
    if component.winding == :delta
        return port_a - port_b, port_b - port_c, port_c - port_a
    end
    if component.zero_sequence
        neutral_V = across(point, view, 6)
        return port_a - neutral_V, port_b - neutral_V, port_c - neutral_V
    end
    return port_a, port_b, port_c
end

@inline function state_derivatives!(dx, component::EESynchronousMachine, view, point, mode)
    electrical_rad = ee_machine_electrical_angle(component, view, point)
    voltage_a, voltage_b, voltage_c = ee_machine_winding_voltages(component, view, point)
    speed_index = ee_machine_speed_state(component)
    speed_rad_s = state(point, view, speed_index)
    magnet_torque_N_m = 0.0
    if !isempty(component.pm_angles_rad)
        # BLDC: 상 k의 영구 자석 역기전력 e_k = (∂ψ_k/∂θ_r) ω를 빼고, 토크 Σ i_k ∂ψ_k/∂θ_r를 더한다.
        slope_a, slope_b, slope_c = ee_bldc_flux_slopes(component, electrical_rad)
        voltage_a -= slope_a * speed_rad_s
        voltage_b -= slope_b * speed_rad_s
        voltage_c -= slope_c * speed_rad_s
        current_a, current_b, current_c = ee_machine_winding_currents(component, view, point, electrical_rad)
        magnet_torque_N_m = current_a * slope_a + current_b * slope_b + current_c * slope_c
    end
    d_V = (2 / 3) * (cos(electrical_rad) * voltage_a + cos(electrical_rad - 2pi / 3) * voltage_b +
        cos(electrical_rad + 2pi / 3) * voltage_c)
    q_V = -(2 / 3) * (sin(electrical_rad) * voltage_a + sin(electrical_rad - 2pi / 3) * voltage_b +
        sin(electrical_rad + 2pi / 3) * voltage_c)
    d_A = state(point, view, 1)
    q_A = state(point, view, 2)
    electrical_speed = component.pole_pairs * speed_rad_s
    d_flux_Wb = component.d_inductance_H * d_A + component.flux_linkage_Wb
    dx[view.states[1]] = (d_V - component.resistance_Ohm * d_A + electrical_speed * component.q_inductance_H * q_A) /
        component.d_inductance_H
    dx[view.states[2]] = (q_V - component.resistance_Ohm * q_A - electrical_speed * d_flux_Wb) /
        component.q_inductance_H
    if component.zero_sequence
        zero_A = state(point, view, 3)
        # 델타 권선 전압의 합은 0이지만, BLDC는 역기전력을 뺀 뒤라 영상 역기전력 (3배수 고조파)이 남는다.
        zero_V = (voltage_a + voltage_b + voltage_c) / 3
        dx[view.states[3]] = (zero_V - component.resistance_Ohm * zero_A) / component.zero_inductance_H
    end
    torque_N_m = 1.5 * component.pole_pairs * (q_A * d_flux_Wb - d_A * q_A * component.q_inductance_H) +
        magnet_torque_N_m
    dx[view.states[speed_index]] = ee_rotor_acceleration(torque_N_m, speed_rad_s, internal(point, view, 1),
        component.inertia_kg_m2, component.damping_N_m_s_rad)
    dx[view.states[speed_index + 1]] = speed_rad_s
    return nothing
end

"""
    bldc_trapezoid_table(pole_pairs, flat_angle_rad, height_Wb_rad)

완전 사다리꼴 ∂ψ_a/∂θ_r의 표 (기계각, 값)를 만든다. 한 전기 주기 P = 2π/N에서 0 → −h (경사 θ_W), −h 유지 (θ_F),
−h → +h (2θ_W), +h 유지 (θ_F), +h → 0 (θ_W)이다. 반주기 π/N = θ_F + 2θ_W에서 θ_W = (π/N − θ_F)/2다.
"""
function bldc_trapezoid_table(pole_pairs, flat_angle_rad, height_Wb_rad)
    period_rad = 2pi / pole_pairs
    ramp_rad = (period_rad / 2 - flat_angle_rad) / 2
    if ramp_rad <= 0
        throw(ArgumentError("flat_angle_rad must be less than π/N"))
    end
    angles = [0.0, ramp_rad, ramp_rad + flat_angle_rad, 3ramp_rad + flat_angle_rad, period_rad - ramp_rad,
        period_rad]
    slopes = [0.0, -height_Wb_rad, -height_Wb_rad, height_Wb_rad, height_Wb_rad, 0.0]
    return angles, slopes
end

"""
    BLDC(; emf_profile=:max_flux, flux_linkage_Wb=0.03, flat_angle_rad=π/12, max_emf_V=9.6,
         emf_table_V=[0, -9.6, -9.6, 9.6, 9.6, 0], slope_table_Wb_rad=[0, -0.1528, -0.1528, 0.1528, 0.1528, 0],
         table_angles_deg=[0, 7.5, 22.5, 37.5, 52.5, 60], measurement_speed_rad_s=600π/30, pole_pairs=6,
         rotor_angle=:d_axis, winding=:wye, zero_sequence=:include, stator_spec=:dq0, d_inductance_H=2.2e-4,
         q_inductance_H=2.2e-4, zero_inductance_H=1.6e-4, self_inductance_H=2e-4, inductance_fluctuation_H=0,
         mutual_inductance_H=2e-5, resistance_Ohm=0.013, inertia_kg_m2=0.01, damping_N_m_s_rad=0,
         initial_d_current_A=0, initial_q_current_A=0, initial_zero_current_A=0, initial_speed_rad_s=0,
         initial_angle_rad=0)

Simscape Electrical BLDC (Constant Ld and Lq)다. 포트와 dq0 식은 `EESynchronousMachine` (ψm = 0)과 같고, 영구 자석
자속은 사다리꼴이다: 상 k 역기전력 e_k = (∂ψ_k/∂θ_r) ω, 토크 T += Σ i_k ∂ψ_k/∂θ_r.

Back EMF profile (`emf_profile`):
- `:max_flux`: 완전 사다리꼴, h = 2 ψ_max/(θ_F + θ_W) (`bldc_trapezoid_table`).
- `:max_emf`: 완전 사다리꼴, h = E_max/ω_meas.
- `:emf_table`: 표 e(θ)/ω_meas. `:slope_table`: 표 ∂ψ/∂θ.
표 각은 한 전기 주기 (0 ~ 360/N 도)를 덮어야 하고 d축 기준이다. 철손, 열 포트, 표 L_d·L_q는 없다.
"""
function BLDC(; emf_profile=:max_flux, flux_linkage_Wb=0.03, flat_angle_rad=pi / 12, max_emf_V=9.6,
        emf_table_V=[0, -9.6, -9.6, 9.6, 9.6, 0], slope_table_Wb_rad=[0, -0.1528, -0.1528, 0.1528, 0.1528, 0],
        table_angles_deg=[0, 7.5, 22.5, 37.5, 52.5, 60], measurement_speed_rad_s=600pi / 30, pole_pairs=6,
        rotor_angle=:d_axis, winding=:wye, zero_sequence=:include, stator_spec=:dq0, d_inductance_H=2.2e-4,
        q_inductance_H=2.2e-4, zero_inductance_H=1.6e-4, self_inductance_H=2e-4, inductance_fluctuation_H=0,
        mutual_inductance_H=2e-5, resistance_Ohm=0.013, inertia_kg_m2=0.01, damping_N_m_s_rad=0,
        initial_d_current_A=0, initial_q_current_A=0, initial_zero_current_A=0, initial_speed_rad_s=0,
        initial_angle_rad=0)
    if pole_pairs < 1
        throw(ArgumentError("pole_pairs must be at least 1"))
    end
    flat_rad = ee_positive_parameter(flat_angle_rad, :flat_angle_rad)
    if emf_profile == :max_flux
        ramp_rad = (pi / pole_pairs - flat_rad) / 2
        height = 2 * ee_positive_parameter(flux_linkage_Wb, :flux_linkage_Wb) / (flat_rad + ramp_rad)
        angles, slopes = bldc_trapezoid_table(pole_pairs, flat_rad, height)
    elseif emf_profile == :max_emf
        height = ee_positive_parameter(max_emf_V, :max_emf_V) /
            ee_positive_parameter(measurement_speed_rad_s, :measurement_speed_rad_s)
        angles, slopes = bldc_trapezoid_table(pole_pairs, flat_rad, height)
    elseif emf_profile == :emf_table || emf_profile == :slope_table
        angles = deg2rad.(Float64.(table_angles_deg))
        if emf_profile == :emf_table
            slopes = Float64.(emf_table_V) ./ ee_positive_parameter(measurement_speed_rad_s, :measurement_speed_rad_s)
        else
            slopes = Float64.(slope_table_Wb_rad)
        end
        if length(angles) != length(slopes) || length(angles) < 2
            throw(ArgumentError("table angles and values need the same length (at least 2)"))
        end
        if angles[1] != 0 || abs(angles[end] - 2pi / pole_pairs) > 1e-9
            throw(ArgumentError("table angles must cover one electrical period, 0 to 360/N degrees"))
        end
        if any(diff(angles) .<= 0)
            throw(ArgumentError("table angles must increase"))
        end
    else
        throw(ArgumentError("emf_profile must be :max_flux, :max_emf, :emf_table or :slope_table"))
    end
    return EESynchronousMachine(0.0, winding, zero_sequence, pole_pairs, stator_spec, d_inductance_H, q_inductance_H,
        zero_inductance_H, self_inductance_H, inductance_fluctuation_H, mutual_inductance_H, resistance_Ohm,
        rotor_angle, inertia_kg_m2, damping_N_m_s_rad, initial_d_current_A, initial_q_current_A,
        initial_zero_current_A, initial_speed_rad_s, initial_angle_rad, angles, slopes)
end
