# 등온 액체 (IL)와 유압 (H) 오리피스의 압력-유량 식을 정의한다. 모든 액체 밸브가 이 식을 쓴다.

"""
    liquid_orifice_mass_flow(fluid, area_m2, port_area_m2, discharge_coefficient, critical_reynolds,
        pressure_recovery, pressure_a_Pa, pressure_b_Pa)

등온 액체 오리피스의 질량 유량 ṁ [kg/s] (A → B)과 편미분 (∂ṁ/∂p_A, ∂ṁ/∂p_B)을 반환한다.

    ṁ = C_d S √(2 ρ̄/(λ (1 − r²))) Δp/(Δp² + Δp_c²)^(1/4)
    Δp_c = ρ̄/2 (Re_c ν/(C_d D_h))²,  D_h = √(4S/π)

Δp = p_A − p_B, ρ̄ = (ρ(p_A) + ρ(p_B))/2, r = S/A_port (A_port = Inf이면 0)다.
압력 회복이 없으면 λ = 1, 있으면 λ = (√(1 − r²(1 − C_d²)) − C_d r)/(√(1 − r²(1 − C_d²)) + C_d r)다.
"""
function liquid_orifice_mass_flow(fluid, area_m2, port_area_m2, discharge_coefficient, critical_reynolds,
        pressure_recovery, pressure_a_Pa, pressure_b_Pa)
    area_ratio = isinf(port_area_m2) ? 0.0 : area_m2 / port_area_m2
    loss_ratio = 1.0
    if pressure_recovery
        root = sqrt(1 - area_ratio^2 * (1 - discharge_coefficient^2))
        loss_ratio = (root - discharge_coefficient * area_ratio) / (root + discharge_coefficient * area_ratio)
    end
    difference_Pa = pressure_a_Pa - pressure_b_Pa
    average_density = (liquid_density(fluid, pressure_a_Pa) + liquid_density(fluid, pressure_b_Pa)) / 2
    # Δp_c = c ρ̄, c = π/4/(2S) (Re_c ν/C_d)² (D_h² = 4S/π를 넣은 꼴).
    velocity_scale = critical_reynolds * fluid.kinematic_viscosity_m2_s / discharge_coefficient
    critical_factor = π / 4 / (2 * area_m2) * velocity_scale^2
    critical_Pa = critical_factor * average_density
    # ṁ = M Δp S_p^(−1/4) √ρ̄, M = √(2/(λ (1 − r²))) C_d S, S_p = Δp² + Δp_c².
    flow_factor = sqrt(2 / (loss_ratio * (1 - area_ratio^2))) * discharge_coefficient * area_m2
    squared_sum = difference_Pa^2 + critical_Pa^2
    root_density = sqrt(average_density)
    mass_flow_kg_s = flow_factor * difference_Pa * squared_sum^(-1 / 4) * root_density
    # ∂ṁ/∂Δp = M √ρ̄ S_p^(−5/4) (S_p − Δp²/2).
    slope_difference = flow_factor * root_density * squared_sum^(-5 / 4) * (squared_sum - difference_Pa^2 / 2)
    # ∂ṁ/∂ρ̄ = M Δp S_p^(−5/4) (S_p/(2√ρ̄) − √ρ̄ c Δp_c/2).
    slope_density = flow_factor * difference_Pa * squared_sum^(-5 / 4) *
        (squared_sum / (2 * root_density) - root_density * critical_factor * critical_Pa / 2)
    slope_a = slope_difference + slope_density * liquid_density_slope(fluid, pressure_a_Pa) / 2
    slope_b = -slope_difference + slope_density * liquid_density_slope(fluid, pressure_b_Pa) / 2
    return mass_flow_kg_s, slope_a, slope_b
end

"""
    hydraulic_reynolds_orifice_flow(fluid, area_m2, discharge_coefficient, critical_reynolds, pressure_a_Pa,
        pressure_b_Pa)

유압 (H) 오리피스의 부피 유량 q [m³/s] (A → B)와 편미분 (∂q/∂p_A, ∂q/∂p_B)을 반환한다.

    q = C_d S √(2/ρ) Δp/(Δp² + p_cr²)^(1/4),  p_cr = ρ/2 (Re_cr ν/(C_d D_H))²,  D_H = √(4S/π)
"""
function hydraulic_reynolds_orifice_flow(fluid, area_m2, discharge_coefficient, critical_reynolds, pressure_a_Pa,
        pressure_b_Pa)
    return hydraulic_orifice_flow(fluid, area_m2, discharge_coefficient, :reynolds, 0.0, critical_reynolds,
        pressure_a_Pa, pressure_b_Pa)
end

"""
    liquid_orifice_settings(discharge_coefficient, critical_reynolds, port_area_m2, pressure_recovery)

등온 액체 오리피스의 공통 매개변수를 검사해 (C_d, Re_c, A_port, 압력 회복)으로 반환한다.
검사: C_d, Re_c, A_port > 0 (A_port = Inf 허용).
"""
function liquid_orifice_settings(discharge_coefficient, critical_reynolds, port_area_m2, pressure_recovery)
    discharge_coefficient = positive_valve_parameter(discharge_coefficient, :discharge_coefficient)
    critical_reynolds = positive_valve_parameter(critical_reynolds, :critical_reynolds)
    if !isa(port_area_m2, Real) || isnan(port_area_m2) || port_area_m2 <= 0
        throw(ArgumentError("port_area_m2 must be positive"))
    end
    pressure_recovery = liquid_flag(pressure_recovery, :pressure_recovery)
    return discharge_coefficient, critical_reynolds, Float64(port_area_m2), pressure_recovery
end
