# 작업 312m: AC Cable (Three-Phase).
#
# 식 출처: MathWorks 문서 (accablethreephase)의 부분 인덕턴스, 용량, 귀로 저항 식. 문서에 없는 것 (π 회로 한 구간,
# 상–자기 시스 상호 인덕턴스 M_asa = L_s)은 PC Simscape 측정 (docs/problems/312m-pc-probe.md)에서 찾았다.
# g 단자: Simscape는 시스–g 용량 전류를 Clarke 모드 회로로 나눠 g에 이어 키르히호프 전류 법칙이 깨진다. Nuri는 시스마다
# 같은 용량을 g에 잇고 직렬 귀로 전류도 g로 흐르게 한다 (물리 모델). g를 접지하면 상·시스 전류는 Simscape와 같다.

"""
    EECableLoops

길이 l인 3상 케이블의 직렬 고리 6개 (상 a, b, c와 시스 sa, sb, sc, 모두 땅으로 되돌아옴)다.
포트 (a1, b1, c1, sa1, sb1, sc1, g1, a2, b2, c2, sa2, sb2, sc2, g2). 고리 k의 전압과 전류 i_k (상태)는

    Δv_k = (v_k1 − v_g1) − (v_k2 − v_g2) = Σ_j R_kj i_j + Σ_j L_kj di_j/dt

이고 귀로 전류 Σ i는 g2로 들어가 g1로 나간다.
"""
struct EECableLoops <: Component
    resistance_Ohm::Vector{Float64}
    inverse_inductance_1_H::Vector{Float64}
end

port_domains(::EECableLoops) = ntuple(_ -> Electrical, 14)
component_states(::EECableLoops) = 6
initial_states(::EECableLoops) = zeros(6)

@inline function evaluate!(residual, jacobian, component::EECableLoops, view, point, mode)
    total_A = 0.0
    for k in 1:6
        current_A = state(point, view, k)
        add_flow!(residual, view, k, current_A)
        add_flow!(residual, view, k + 7, -current_A)
        total_A += current_A
    end
    add_flow!(residual, view, 7, -total_A)
    add_flow!(residual, view, 14, total_A)
    return nothing
end

@inline function state_derivatives!(dx, component::EECableLoops, view, point, mode)
    for row in 1:6
        rate = 0.0
        for column in 1:6
            drop_V = across(point, view, column) - across(point, view, 7) - across(point, view, column + 7) +
                     across(point, view, 14)
            for k in 1:6
                drop_V -= component.resistance_Ohm[(k - 1) * 6 + column] * state(point, view, k)
            end
            rate += component.inverse_inductance_1_H[(column - 1) * 6 + row] * drop_V
        end
        dx[view.states[row]] = rate
    end
    return nothing
end

"""
    ACCableThreePhase(; length_km=120, conductor_gmr_m=5e-3, sheath_radius_m=10e-3, outer_radius_m=20e-3,
        spacing_m=25e-3, formation=:trefoil, conductor_resistance_Ohm_km=1, sheath_resistance_Ohm_km=10,
        insulation_permittivity=2.4, return_permittivity=1, return_parameterization=:earth, frequency_Hz=60,
        earth_resistivity_Ohm_m=100, return_distance_m=1000, return_resistance_Ohm_km=0.1,
        parasitic_series_resistance_Ohm=1e-6)

AC Cable (Three-Phase) (Expanded three-phase ports)이다. 포트 (a1, b1, c1, sa1, sb1, sc1, g1, a2, b2, c2, sa2, sb2, sc2, g2).
μ₀/2π = 2e-7, r_a = GMR e^{1/4}, d_ab = 간격 (Trefoil) 또는 간격·2^{1/3} (Flat):

    부분 인덕턴스:  L_a = 2e-7 l [ln(2l/r_a) − 3/4],  L_s = 2e-7 l [ln(2l/r_s) − 3/4],
                    M_g = 2e-7 l [ln(2l/D) − 1],  M_ab = M_asb = M_sasb = 2e-7 l [ln(2l/d_ab) − 1],
                    M_asa = L_s (상과 자기 시스, PC Simscape 측정)
    고리 값:        D_a = L_a − M_g,  D_s = L_s − M_g,  δ = M_asa − M_g,  α = A = S = M_ab − M_g
    저항:           R_kk = R_k + R_g,  R_kj = R_g (k ≠ j),  R_g = R'_ret l
    귀로:           땅 (`:earth`) D = 1650 √(ρ/(2π f)), R'_ret = π² 1e-7 f;  거리 (`:distance`) D, R'_ret 직접
    용량:           C_asa = 2π ε_r ε₀ l/ln(r_s/r_a) (상–자기 시스), C_sag = 2π ε_env ε₀ l/ln(r_out/r_s) (시스–귀로)

π 회로 한 구간이다 (용량을 양 끝에 반씩, 시스–귀로 용량은 그 끝의 g 포트로). 용량마다 직렬 기생 저항이 있다.
"""
struct ACCableThreePhase <: CompositeComponent
    loops::EECableLoops
    phase_sheath_F::Float64
    sheath_return_F::Float64
    capacitor_resistance_Ohm::Float64
end

function ACCableThreePhase(; length_km=120, conductor_gmr_m=5e-3, sheath_radius_m=10e-3, outer_radius_m=20e-3,
        spacing_m=25e-3, formation=:trefoil, conductor_resistance_Ohm_km=1, sheath_resistance_Ohm_km=10,
        insulation_permittivity=2.4, return_permittivity=1, return_parameterization=:earth, frequency_Hz=60,
        earth_resistivity_Ohm_m=100, return_distance_m=1000, return_resistance_Ohm_km=0.1,
        parasitic_series_resistance_Ohm=1e-6)
    length_m = ee_positive_parameter(length_km, :length_km) * 1e3
    conductor_radius_m = ee_positive_parameter(conductor_gmr_m, :conductor_gmr_m) * exp(0.25)
    sheath_m = ee_positive_parameter(sheath_radius_m, :sheath_radius_m)
    outer_m = ee_positive_parameter(outer_radius_m, :outer_radius_m)
    if sheath_m <= conductor_radius_m
        throw(ArgumentError("sheath_radius_m must exceed the conductor radius GMR·e^(1/4)"))
    end
    if outer_m <= sheath_m
        throw(ArgumentError("outer_radius_m must exceed sheath_radius_m"))
    end
    spacing = ee_positive_parameter(spacing_m, :spacing_m)
    if formation == :trefoil
        distance_m = spacing
    elseif formation == :flat
        distance_m = spacing * cbrt(2)
    else
        throw(ArgumentError("formation must be :trefoil or :flat"))
    end
    if return_parameterization == :earth
        frequency = ee_positive_parameter(frequency_Hz, :frequency_Hz)
        return_m = 1650 * sqrt(ee_positive_parameter(earth_resistivity_Ohm_m, :earth_resistivity_Ohm_m) /
                               (2pi * frequency))
        return_Ohm = pi^2 * 1e-7 * frequency * length_m
    elseif return_parameterization == :distance
        return_m = ee_positive_parameter(return_distance_m, :return_distance_m)
        return_Ohm = ee_nonnegative_parameter(return_resistance_Ohm_km, :return_resistance_Ohm_km) * length_m / 1e3
    else
        throw(ArgumentError("return_parameterization must be :earth or :distance"))
    end
    # 부분 인덕턴스 [H].
    partial(radius_m, constant) = 2e-7 * length_m * (log(2 * length_m / radius_m) - constant)
    conductor_H = partial(conductor_radius_m, 0.75)
    sheath_H = partial(sheath_m, 0.75)
    return_H = partial(return_m, 1.0)
    neighbour_H = partial(distance_m, 1.0)
    # 상–자기 시스 상호 인덕턴스는 시스 부분 자기 인덕턴스와 같다 (PC Simscape 측정 312m: M_asa = L_s).
    # 고리 값.
    inductance = zeros(36)
    for row in 1:6, column in 1:6
        row_phase = row <= 3
        column_phase = column <= 3
        same_cable = mod1(row, 3) == mod1(column, 3)
        if row == column
            value = (row_phase ? conductor_H : sheath_H) - return_H
        elseif same_cable
            value = sheath_H - return_H
        else
            value = neighbour_H - return_H
        end
        inductance[(column - 1) * 6 + row] = value
    end
    conductor_Ohm = ee_nonnegative_parameter(conductor_resistance_Ohm_km, :conductor_resistance_Ohm_km) * length_m / 1e3
    sheath_Ohm = ee_nonnegative_parameter(sheath_resistance_Ohm_km, :sheath_resistance_Ohm_km) * length_m / 1e3
    resistance = fill(return_Ohm, 36)
    for k in 1:6
        resistance[(k - 1) * 6 + k] += k <= 3 ? conductor_Ohm : sheath_Ohm
    end
    loops = EECableLoops(resistance, ee_symmetric_inverse(inductance, 6))
    phase_sheath_F = 2pi * ee_positive_parameter(insulation_permittivity, :insulation_permittivity) * EE_CABLE_EPS0 *
                     length_m / log(sheath_m / conductor_radius_m)
    sheath_return_F = 2pi * ee_positive_parameter(return_permittivity, :return_permittivity) * EE_CABLE_EPS0 *
                      length_m / log(outer_m / sheath_m)
    return ACCableThreePhase(loops, phase_sheath_F, sheath_return_F,
        ee_nonnegative_parameter(parasitic_series_resistance_Ohm, :parasitic_series_resistance_Ohm))
end

composite_port_domains(::ACCableThreePhase) = ntuple(_ -> Electrical, 14)

function composite_parts(cable::ACCableThreePhase)
    parts = Tuple{String, Component, Tuple}[]
    push!(parts, ("loops", cable.loops, ntuple(identity, 14)))
    for (end_name, offset) in (("1", 0), ("2", 7))
        for k in 1:3
            phase = offset + k
            sheath = offset + k + 3
            push!(parts, ("phase_sheath_$(end_name)_$k", Capacitor(; capacitance_F=cable.phase_sheath_F / 2,
                series_resistance_Ohm=cable.capacitor_resistance_Ohm), (phase, sheath)))
            push!(parts, ("sheath_return_$(end_name)_$k", Capacitor(; capacitance_F=cable.sheath_return_F / 2,
                series_resistance_Ohm=cable.capacitor_resistance_Ohm), (sheath, offset + 7)))
        end
    end
    return parts
end
