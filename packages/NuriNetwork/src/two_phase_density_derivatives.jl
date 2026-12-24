# 2상 유체 물성표에서 밀도의 편미분표 (∂ρ/∂p)_u, (∂ρ/∂u)_p를 만든다.
# 체적실의 압력식이 이 표를 쓴다. 방법은 Simscape Two-Phase Fluid Properties (2P) 블록의 설명과 같다:
# 표를 한 칸씩 늘린 뒤 log p와 정규화 내부 에너지 ũ 방향으로 3점 중심 차분을 하고, 표 가장자리는 안쪽 두 점에서
# 선형으로 연장한다.

"""
    central_difference_rows(values, grid)

행 방향 3점 중심 차분이다. 격자 xₖ (k = 1…K)에서 Δ₋ = xₖ − xₖ₋₁, Δ₊ = xₖ₊₁ − xₖ일 때
∂f/∂x(xₖ) ≈ −Δ₊/(Δ₋(Δ₋ + Δ₊)) fₖ₋₁ + (Δ₊ − Δ₋)/(Δ₊Δ₋) fₖ + Δ₋/(Δ₊(Δ₋ + Δ₊)) fₖ₊₁다.
안쪽 점 k = 2…K−1의 값 (K − 2행)을 반환한다.
"""
function central_difference_rows(values::AbstractMatrix, grid)
    count = length(grid)
    result = Matrix{Float64}(undef, count - 2, size(values, 2))
    for k in 2:(count - 1)
        step_minus = grid[k] - grid[k - 1]
        step_plus = grid[k + 1] - grid[k]
        weight_minus = -step_plus / step_minus / (step_plus + step_minus)
        weight_center = (step_plus - step_minus) / (step_plus * step_minus)
        weight_plus = step_minus / step_plus / (step_plus + step_minus)
        for column in axes(values, 2)
            result[k - 1, column] = weight_minus * values[k - 1, column] + weight_center * values[k, column] +
                weight_plus * values[k + 1, column]
        end
    end
    return result
end

# 벡터 (열 방향 값)의 중심 차분이다. 한 행짜리 행렬로 바꿔 쓴다.
central_difference_vector(values::AbstractVector, grid) = vec(central_difference_rows(reshape(values, :, 1), grid))

# 양 끝에 한 점씩 선형 연장한 벡터 [2v₁ − v₂; v; 2v_K − v_{K−1}]다.
extend_vector_linear(values) = [2 * values[1] - values[2]; values; 2 * values[end] - values[end - 1]]

# 행렬의 첫 행과 끝 행 앞뒤에 선형 연장 행을 붙인다.
extend_rows_linear(table) = [2 * table[1:1, :] - table[2:2, :]; table; 2 * table[end:end, :] - table[end - 1:end - 1, :]]

# 행렬의 첫 열과 끝 열 앞뒤에 선형 연장 열을 붙인다.
extend_columns_linear(table) = [2 * table[:, 1] - table[:, 2] table 2 * table[:, end] - table[:, end - 1]]

# 두 행 (x₁, x₂의 값)으로 x에서의 행을 선형 연장한다: z = (z₂ − z₁)/(x₂ − x₁) (x − x₁) + z₁.
extend_row_to(grid_pair, rows, x) =
    (rows[2:2, :] - rows[1:1, :]) ./ (grid_pair[2] - grid_pair[1]) .* (x - grid_pair[1]) + rows[1:1, :]

# 두 열 (y₁, y₂의 값)으로 y에서의 열을 선형 연장한다.
extend_column_to(grid_pair, columns, y) =
    (columns[:, 2] - columns[:, 1]) ./ (grid_pair[2] - grid_pair[1]) .* (y - grid_pair[1]) + columns[:, 1]

# 편미분표의 가장자리 (첫 행, 끝 행, 첫 열, 끝 열)를 안쪽 두 점에서 선형 연장한 값으로 바꾼다.
# 행을 먼저 바꾸고 열을 바꾼다 (모서리는 열 연장 값이다).
function fill_derivative_edges!(table, unorm, log_pressure; first_row=true, last_row=true)
    rows = size(table, 1)
    columns = size(table, 2)
    if first_row
        table[1:1, :] = extend_row_to(unorm[2:3], table[2:3, :], unorm[1])
    end
    if last_row
        table[rows:rows, :] = extend_row_to(unorm[(rows - 2):(rows - 1)], table[(rows - 2):(rows - 1), :], unorm[rows])
    end
    table[:, 1] = extend_column_to(log_pressure[2:3], table[:, 2:3], log_pressure[1])
    table[:, columns] = extend_column_to(log_pressure[(columns - 2):(columns - 1)], table[:, (columns - 2):(columns - 1)],
        log_pressure[columns])
    return table
end

"""
    liquid_density_derivatives(unorm, log_pressure, density, saturated_liquid_energy, u_min, u_max)

액체 표 (ũ = −1…0)의 (∂ρ/∂u)_logp와 (∂ρ/∂logp)_u를 반환한다. 액체에서 u = (ũ + 1)(u_sat,l − u_min) + u_min이므로
(∂ρ/∂u)_logp = (∂ρ/∂ũ)/(u_sat,l − u_min),
(∂ũ/∂logp)_u = −(ũ + 1) (du_sat,l/dlogp)/(u_sat,l − u_min),
(∂ρ/∂logp)_u = (∂ρ/∂ũ)(∂ũ/∂logp)_u + (∂ρ/∂logp)_ũ다.
"""
function liquid_density_derivatives(unorm, log_pressure, density, saturated_liquid_energy, u_min, u_max)
    rows = length(unorm)
    log_pressure_extended = extend_vector_linear(log_pressure)
    # 포화선 너머 (ũ > 0) 한 칸의 내부 에너지가 u_max를 넘으면 연장 칸을 u_max까지로 줄인다.
    extended_energy = (2 * unorm[rows] - unorm[rows - 1] + 1) .* (saturated_liquid_energy .- u_min) .+ u_min
    largest_energy, largest_column = findmax(extended_energy)
    if largest_energy <= u_max
        unorm_extended = extend_vector_linear(unorm)
        density_extended_unorm = extend_rows_linear(density)
    else
        unorm_limit = (u_max - u_min) / (saturated_liquid_energy[largest_column] - u_min) - 1
        unorm_extended = [2 * unorm[1] - unorm[2]; unorm; unorm_limit]
        density_extended_unorm = [2 * density[1:1, :] - density[2:2, :]; density;
            extend_row_to(unorm[(rows - 1):rows], density[(rows - 1):rows, :], unorm_limit)]
    end
    density_extended_pressure = extend_columns_linear(density)
    saturated_energy_slope = central_difference_vector(extend_vector_linear(saturated_liquid_energy), log_pressure_extended)
    density_slope_unorm = central_difference_rows(density_extended_unorm, unorm_extended)
    density_slope_log_pressure = permutedims(central_difference_rows(permutedims(density_extended_pressure),
        log_pressure_extended))
    energy_span = permutedims(saturated_liquid_energy .- u_min)
    unorm_slope_log_pressure = -(unorm .+ 1) .* permutedims(saturated_energy_slope) ./ energy_span
    slope_energy = density_slope_unorm ./ energy_span
    slope_log_pressure = density_slope_unorm .* unorm_slope_log_pressure .+ density_slope_log_pressure
    fill_derivative_edges!(slope_energy, unorm, log_pressure)
    fill_derivative_edges!(slope_log_pressure, unorm, log_pressure)
    return slope_energy, slope_log_pressure
end

"""
    vapor_density_derivatives(unorm, log_pressure, density, saturated_vapor_energy, u_min, u_max)

증기 표 (ũ = 1…2)의 편미분이다. 증기에서 u = (ũ − 2)(u_max − u_sat,v) + u_max이므로
(∂ρ/∂u)_logp = (∂ρ/∂ũ)/(u_max − u_sat,v), (∂ũ/∂logp)_u = (ũ − 2)(du_sat,v/dlogp)/(u_max − u_sat,v)다.
"""
function vapor_density_derivatives(unorm, log_pressure, density, saturated_vapor_energy, u_min, u_max)
    rows = length(unorm)
    log_pressure_extended = extend_vector_linear(log_pressure)
    # 포화선 아래 (ũ < 1) 한 칸의 내부 에너지가 u_min보다 작으면 연장 칸을 u_min까지로 줄인다.
    extended_energy = (2 * unorm[1] - unorm[2] - 2) .* (u_max .- saturated_vapor_energy) .+ u_max
    smallest_energy, smallest_column = findmin(extended_energy)
    if smallest_energy >= u_min
        unorm_extended = extend_vector_linear(unorm)
        density_extended_unorm = extend_rows_linear(density)
    else
        unorm_limit = (u_min - u_max) / (u_max - saturated_vapor_energy[smallest_column]) + 2
        unorm_extended = [unorm_limit; unorm; 2 * unorm[rows] - unorm[rows - 1]]
        density_extended_unorm = [extend_row_to(unorm[1:2], density[1:2, :], unorm_limit); density;
            2 * density[rows:rows, :] - density[(rows - 1):(rows - 1), :]]
    end
    density_extended_pressure = extend_columns_linear(density)
    saturated_energy_slope = central_difference_vector(extend_vector_linear(saturated_vapor_energy), log_pressure_extended)
    density_slope_unorm = central_difference_rows(density_extended_unorm, unorm_extended)
    density_slope_log_pressure = permutedims(central_difference_rows(permutedims(density_extended_pressure),
        log_pressure_extended))
    energy_span = permutedims(u_max .- saturated_vapor_energy)
    unorm_slope_log_pressure = (unorm .- 2) .* permutedims(saturated_energy_slope) ./ energy_span
    slope_energy = density_slope_unorm ./ energy_span
    slope_log_pressure = density_slope_unorm .* unorm_slope_log_pressure .+ density_slope_log_pressure
    fill_derivative_edges!(slope_energy, unorm, log_pressure)
    fill_derivative_edges!(slope_log_pressure, unorm, log_pressure)
    return slope_energy, slope_log_pressure
end

"""
    mixture_density_derivatives(unorm, log_pressure, saturated_liquid_volume, saturated_vapor_volume,
        saturated_liquid_energy, saturated_vapor_energy)

2상 혼합 영역 (ũ = 0…1)의 편미분이다. v = (1 − ũ) v_l + ũ v_v, u = u_l + ũ (u_v − u_l)이므로
(∂v/∂u)_logp = (v_v − v_l)/(u_v − u_l),
(∂ũ/∂logp)_u = ((ũ − 1) du_l/dlogp − ũ du_v/dlogp)/(u_v − u_l),
(∂v/∂logp)_u = (v_v − v_l)(∂ũ/∂logp)_u + (1 − ũ) dv_l/dlogp + ũ dv_v/dlogp,
∂ρ/∂(·) = −(∂v/∂(·))/v²다. 첫 행 (ũ = 0)은 안쪽 두 행에서 선형 연장한다.
"""
function mixture_density_derivatives(unorm, log_pressure, saturated_liquid_volume, saturated_vapor_volume,
        saturated_liquid_energy, saturated_vapor_energy)
    log_pressure_extended = extend_vector_linear(log_pressure)
    liquid_energy_slope = central_difference_vector(extend_vector_linear(saturated_liquid_energy), log_pressure_extended)
    vapor_energy_slope = central_difference_vector(extend_vector_linear(saturated_vapor_energy), log_pressure_extended)
    liquid_volume_slope = central_difference_vector(extend_vector_linear(saturated_liquid_volume), log_pressure_extended)
    vapor_volume_slope = central_difference_vector(extend_vector_linear(saturated_vapor_volume), log_pressure_extended)
    # 열 방향 (압력) 값을 행 벡터로 바꾼다.
    liquid_volume = permutedims(saturated_liquid_volume)
    vapor_volume = permutedims(saturated_vapor_volume)
    liquid_energy = permutedims(saturated_liquid_energy)
    vapor_energy = permutedims(saturated_vapor_energy)
    volume_slope_unorm = vapor_volume .- liquid_volume
    volume_slope_log_pressure_unorm = (1 .- unorm) .* permutedims(liquid_volume_slope) .+
        unorm .* permutedims(vapor_volume_slope)
    unorm_slope_log_pressure = ((unorm .- 1) .* permutedims(liquid_energy_slope) .-
        unorm .* permutedims(vapor_energy_slope)) ./ (vapor_energy .- liquid_energy)
    volume_slope_energy = volume_slope_unorm ./ (vapor_energy .- liquid_energy)
    volume_slope_log_pressure = volume_slope_unorm .* unorm_slope_log_pressure .+ volume_slope_log_pressure_unorm
    volume = (1 .- unorm) .* liquid_volume .+ unorm .* vapor_volume
    slope_energy = -volume_slope_energy ./ volume .^ 2
    slope_log_pressure = -volume_slope_log_pressure ./ volume .^ 2
    slope_energy[1:1, :] = extend_row_to(unorm[2:3], slope_energy[2:3, :], unorm[1])
    slope_log_pressure[1:1, :] = extend_row_to(unorm[2:3], slope_log_pressure[2:3, :], unorm[1])
    return slope_energy, slope_log_pressure
end

"""
    two_phase_density_derivatives(unorm_liquid, unorm_vapor, unorm_mixture, pressures_Pa, critical_pressure_Pa,
        liquid_volume, vapor_volume, saturated_liquid_energy, saturated_vapor_energy, u_min, u_max)

액체, 증기, 혼합 영역의 (∂ρ/∂u)_p [kg²/(m³·J)]와 (∂ρ/∂p)_u [kg/(m³·Pa)] 표를 NamedTuple로 반환한다.
임계 압력 이상의 열에서 혼합 영역의 표는 액체 표의 끝 값과 증기 표의 첫 값을 직선으로 잇는다.
log p = log₁₀ p 방향 차분을 (∂ρ/∂p)_u = (∂ρ/∂logp)_u / (p ln 10)으로 바꾼다.
필드: density_energy_liquid, density_energy_vapor, density_energy_mixture,
density_pressure_liquid, density_pressure_vapor, density_pressure_mixture.
"""
function two_phase_density_derivatives(unorm_liquid, unorm_vapor, unorm_mixture, pressures_Pa, critical_pressure_Pa,
        liquid_volume, vapor_volume, saturated_liquid_energy, saturated_vapor_energy, u_min, u_max)
    log_pressure = log10.(pressures_Pa)
    liquid_energy, liquid_log_pressure = liquid_density_derivatives(unorm_liquid, log_pressure, 1 ./ liquid_volume,
        saturated_liquid_energy, u_min, u_max)
    vapor_energy, vapor_log_pressure = vapor_density_derivatives(unorm_vapor, log_pressure, 1 ./ vapor_volume,
        saturated_vapor_energy, u_min, u_max)
    mixture_energy, mixture_log_pressure = mixture_density_derivatives(unorm_mixture, log_pressure,
        liquid_volume[end, :], vapor_volume[1, :], saturated_liquid_energy, saturated_vapor_energy)
    # 임계 압력부터는 혼합 영역의 폭이 0이다. 액체 표의 끝과 증기 표의 처음을 이어 표를 채운다.
    for column in findall(pressures_Pa .>= critical_pressure_Pa)
        mixture_energy[:, column] = (1 .- unorm_mixture) .* liquid_energy[end, column] .+
            unorm_mixture .* vapor_energy[1, column]
        mixture_log_pressure[:, column] = (1 .- unorm_mixture) .* liquid_log_pressure[end, column] .+
            unorm_mixture .* vapor_log_pressure[1, column]
    end
    pressure_factor = permutedims(pressures_Pa .* log(10))
    return (density_energy_liquid=liquid_energy, density_energy_vapor=vapor_energy,
        density_energy_mixture=mixture_energy,
        density_pressure_liquid=liquid_log_pressure ./ pressure_factor,
        density_pressure_vapor=vapor_log_pressure ./ pressure_factor,
        density_pressure_mixture=mixture_log_pressure ./ pressure_factor)
end
