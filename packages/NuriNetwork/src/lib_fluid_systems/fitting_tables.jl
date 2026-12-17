# 관 이음 (엘보, 굽은 관, 국부 저항, 단면 변화)이 함께 쓰는 Crane 표, 표 조회, 손실 계수 식이다.
# 표 값은 Crane Technical Paper 410과 Keller의 각도 보정이며 Simscape Fluids 문서의 표와 같다.

# 깨끗한 상용 강관의 완전 난류 마찰 계수 f_T와 공칭 지름 d [mm]의 표 (Crane).
const CRANE_FRICTION_DIAMETERS_MM = (5.0, 10.0, 15.0, 20.0, 25.0, 32.0, 40.0, 50.0, 72.5, 100.0, 125.0, 150.0,
    225.0, 350.0, 609.5)
const CRANE_FRICTION_FACTORS = (0.035, 0.029, 0.027, 0.025, 0.023, 0.022, 0.021, 0.019, 0.018, 0.017, 0.016,
    0.015, 0.014, 0.013, 0.012)

# 90° 굽은 관의 손실 계수 K/f_T와 굽힘 반지름 비 r/d의 표 (Crane).
const CRANE_BEND_RADIUS_RATIOS = (1.0, 1.5, 2.0, 3.0, 4.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 20.0, 24.0)
const CRANE_BEND_LOSS_RATIOS = (20.0, 14.0, 12.0, 12.0, 14.0, 17.0, 24.0, 30.0, 34.0, 38.0, 42.0, 50.0, 58.0)

# 꺾인 엘보 (miter)의 손실 계수 K/f_T와 꺾임 각 α [deg]의 표 (Crane).
const CRANE_MITER_ANGLES_DEG = (0.0, 15.0, 30.0, 45.0, 60.0, 75.0, 90.0)
const CRANE_MITER_LOSS_RATIOS = (2.0, 4.0, 8.0, 15.0, 25.0, 40.0, 60.0)

"""
    fitting_table_lookup(grid, values, x)

증가하는 격자 grid의 값 values를 x에서 선형 보간한다. 격자 밖에서는 가장 가까운 끝값을 쓴다 (nearest).
x는 이중수여도 된다 (보간 기울기가 편미분이 된다).
"""
function fitting_table_lookup(grid, values, x)
    if x <= grid[1]
        return zero(x) + values[1]
    end
    if x >= grid[end]
        return zero(x) + values[end]
    end
    index = 1
    while x > grid[index + 1]
        index += 1
    end
    # y = yᵢ + (yᵢ₊₁ − yᵢ)(x − xᵢ)/(xᵢ₊₁ − xᵢ).
    slope = (values[index + 1] - values[index]) / (grid[index + 1] - grid[index])
    return values[index] + slope * (x - grid[index])
end

"""
    check_fitting_table(grid, values, grid_name, values_name)

표 조회에 쓸 격자와 값을 Float64 튜플로 바꾼다. 검사: 같은 길이, 2점 이상, 유한한 값, 격자는 순증가.
"""
function check_fitting_table(grid, values, grid_name, values_name)
    if length(grid) != length(values)
        throw(ArgumentError("$values_name must have the same length as $grid_name"))
    end
    if length(grid) < 2
        throw(ArgumentError("$grid_name must have at least 2 points"))
    end
    grid = Tuple(liquid_parameter(x, grid_name) for x in grid)
    values = Tuple(liquid_parameter(y, values_name) for y in values)
    for i in 1:(length(grid) - 1)
        if grid[i + 1] <= grid[i]
            throw(ArgumentError("$grid_name must be strictly increasing"))
        end
    end
    return grid, values
end

"""
    mirror_fitting_table(grid, values)

Re 격자가 한쪽 (Re ≥ 0)만 있으면 음의 Re 쪽에 같은 값을 거울로 붙인다: K(−Re) = K(Re).
격자가 0에서 시작하면 0은 한 번만 쓴다. 격자에 음수가 있으면 그대로 돌려준다.
"""
function mirror_fitting_table(grid, values)
    if grid[1] < 0
        return collect(grid), collect(values)
    end
    first_mirrored = grid[1] == 0 ? 2 : 1
    mirrored = length(grid):-1:first_mirrored
    negative_grid = [-grid[i] for i in mirrored]
    negative_values = [values[i] for i in mirrored]
    return vcat(negative_grid, collect(grid)), vcat(negative_values, collect(values))
end

"""
    signed_fitting_table(grid, forward_values, reverse_values)

흐름 방향마다 값이 다른 표를 부호 있는 Re의 표 하나로 만든다. grid는 모두 양수다.
Re ≥ Re₁에서 정방향 값, Re ≤ −Re₁에서 역방향 값이고 |Re| < Re₁에서는 두 첫 값을 직선으로 잇는다.
"""
function signed_fitting_table(grid, forward_values, reverse_values)
    return vcat(-reverse(collect(grid)), collect(grid)), vcat(reverse(collect(reverse_values)), collect(forward_values))
end

"""
    crane_friction_factor(diameter_m)

지름 d [m]의 완전 난류 마찰 계수 f_T다. d를 mm로 바꾸어 Crane 표에서 선형 보간하고 표 밖은 끝값을 쓴다.
"""
crane_friction_factor(diameter_m) = fitting_table_lookup(CRANE_FRICTION_DIAMETERS_MM, CRANE_FRICTION_FACTORS,
    1000 * diameter_m)

"""
    keller_angle_correction(angle_deg)

90°가 아닌 굽힘의 손실 계수 보정 C_angle = 0.0148 θ − 3.9716·10⁻⁵ θ² (θ [deg], Keller)다.
"""
keller_angle_correction(angle_deg) = 0.0148 * angle_deg - 3.9716e-5 * angle_deg^2

# 엘보 손실 계수 K: `:smooth`는 30 f_T C_angle, `:miter`는 f_T × Crane 꺾임 표 (θ).
function elbow_loss_coefficient(elbow_type, diameter_m, angle_deg)
    friction_factor = crane_friction_factor(diameter_m)
    if elbow_type === :smooth
        return 30 * friction_factor * keller_angle_correction(angle_deg)
    end
    return friction_factor * fitting_table_lookup(CRANE_MITER_ANGLES_DEG, CRANE_MITER_LOSS_RATIOS, angle_deg)
end

"""
    fitting_mass_flow(pressure_difference_Pa, mean_density_kg_m3, area_m2, loss_coefficient, critical_Pa)

손실 계수 K인 이음을 지나는 질량 유량 [kg/s]이다. A에서 B로 흐르는 방향이 양이다.

    ṁ = S √(2 ρ̄/K) Δp / (Δp² + Δp_cr²)^(1/4)

|Δp| ≫ Δp_cr에서 Δp = K ṁ |ṁ|/(2 ρ̄ S²) (난류), |Δp| ≪ Δp_cr에서 ṁ ∝ Δp (층류)다.
인자는 이중수여도 된다.
"""
function fitting_mass_flow(pressure_difference_Pa, mean_density_kg_m3, area_m2, loss_coefficient, critical_Pa)
    squared_sum = pressure_difference_Pa^2 + critical_Pa^2
    return area_m2 * sqrt(2 * mean_density_kg_m3 / loss_coefficient) * pressure_difference_Pa / squared_sum^(1 / 4)
end

"""
    tabulated_fitting_residual(mass_flow, pressure_difference_Pa, mean_density_kg_m3, area_m2, loss, critical_Pa)

손실 계수 K(Re)가 ṁ에 따라 바뀌는 이음의 유량 식 잔차 ṁ √K − S √(2ρ̄) Δp/(Δp² + Δp_cr²)^(1/4)다.
`fitting_mass_flow`에 √K를 곱한 같은 식이다. K(Re) Re²이 Re에 따라 늘면 ṁ에 대한 편미분이 항상 양수다.
ṁ − ṁ(Δp, K(ṁ)) 꼴은 Newton 시도점에서 이 편미분이 0이 될 수 있다.
"""
function tabulated_fitting_residual(mass_flow, pressure_difference_Pa, mean_density_kg_m3, area_m2, loss, critical_Pa)
    return mass_flow * sqrt(loss) -
        fitting_mass_flow(pressure_difference_Pa, mean_density_kg_m3, area_m2, 1, critical_Pa)
end

"""
    fitting_critical_pressure(mean_density_kg_m3, loss_coefficient, viscosity_m2_s, critical_reynolds, diameter_m)

층류와 난류가 바뀌는 압력 차 Δp_cr = ρ̄/2 · K · (ν Re_cr/D)² [Pa]다.
"""
function fitting_critical_pressure(mean_density_kg_m3, loss_coefficient, viscosity_m2_s, critical_reynolds, diameter_m)
    return mean_density_kg_m3 / 2 * loss_coefficient * (viscosity_m2_s * critical_reynolds / diameter_m)^2
end

"""
    liquid_density_dual(fluid, pressure)

압력 이중수 p에서 ρ(p)의 값과 편미분 (dρ/dp)(∂p/∂z)를 가진 이중수를 만든다.
"""
function liquid_density_dual(fluid::IsothermalLiquidFluid, pressure::LocalDual)
    return chain(pressure, liquid_density(fluid, pressure.value), liquid_density_slope(fluid, pressure.value))
end

liquid_density_dual(fluid::IsothermalLiquidFluid, pressure_Pa::Real) = liquid_density(fluid, pressure_Pa)

"""
    check_liquid_angle(angle_deg, name, upper_deg)

각 [deg]이 0 < 각 ≤ upper_deg인지 검사하고 Float64로 돌려준다.
"""
function check_liquid_angle(angle_deg, name, upper_deg)
    angle_deg = liquid_parameter(angle_deg, name)
    if angle_deg <= 0 || angle_deg > upper_deg
        throw(ArgumentError("$name must be in (0, $upper_deg]"))
    end
    return angle_deg
end
