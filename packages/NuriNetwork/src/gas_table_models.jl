# 표로 주는 기체 물성: 반완전 기체 (온도의 표)와 실제 기체 (온도와 압력의 표). 표 사이와 표 밖은 직선으로 잇는다.

"""
    SemiperfectGas(; gas_constant_J_kgK, compressibility_factor, temperatures_K, enthalpies_J_kg, specific_heats_J_kgK,
        viscosities_Pa_s, conductivities_W_mK)

반완전 기체다. 밀도는 완전 기체처럼 ρ = p/(Z R T)이고, h, c_p, μ, k는 온도의 표다.
Pr = c_p μ/k, 음속 a = √(c_p/(c_p − Z R) Z R T), ∫dh/T는 표의 점에서 구해 두고 직선으로 잇는다
(Simscape의 semiperfect gas와 같은 식).
"""
struct SemiperfectGas <: GasModel
    gas_constant_J_kgK::Float64
    compressibility_factor::Float64
    temperatures_K::Vector{Float64}
    log_temperatures::Vector{Float64}
    enthalpies_J_kg::Vector{Float64}
    specific_heats_J_kgK::Vector{Float64}
    viscosities_Pa_s::Vector{Float64}
    conductivities_W_mK::Vector{Float64}
    prandtl_numbers::Vector{Float64}
    sound_speeds_m_s::Vector{Float64}
    entropy_integrals_J_kgK::Vector{Float64}
end

function SemiperfectGas(; gas_constant_J_kgK, compressibility_factor, temperatures_K, enthalpies_J_kg,
        specific_heats_J_kgK, viscosities_Pa_s, conductivities_W_mK)
    temperature = increasing_gas_grid(temperatures_K, :temperatures_K)
    column(values, name) = gas_table(values, (length(temperature),), name)
    enthalpy = increasing_gas_grid(column(enthalpies_J_kg, :enthalpies_J_kg), :enthalpies_J_kg; positive=false)
    specific_heat = column(specific_heats_J_kgK, :specific_heats_J_kgK)
    viscosity = positive_gas_table(column(viscosities_Pa_s, :viscosities_Pa_s), :viscosities_Pa_s)
    conductivity = positive_gas_table(column(conductivities_W_mK, :conductivities_W_mK), :conductivities_W_mK)
    constant = compressibility_factor * gas_constant_J_kgK
    if any(<=(constant), specific_heat)
        throw(ArgumentError("specific_heats_J_kgK must exceed compressibility_factor * gas_constant_J_kgK"))
    end
    log_temperature = log.(temperature)
    sound_speed = sqrt.(specific_heat ./ (specific_heat .- constant) .* constant .* temperature)
    entropy_integral = [0.0; cumsum(diff(enthalpy) ./ diff(temperature) .* diff(log_temperature))]
    return SemiperfectGas(gas_constant_J_kgK, compressibility_factor, temperature, log_temperature, enthalpy,
        specific_heat, viscosity, conductivity, specific_heat .* viscosity ./ conductivity, sound_speed, entropy_integral)
end

"""
    RealGas(; temperatures_K, pressures_Pa, densities_kg_m3, entropies_J_kgK, enthalpies_J_kg, specific_heats_J_kgK,
        viscosities_Pa_s, conductivities_W_mK, bulk_moduli_Pa, expansion_coefficients_1_K)

실제 기체다. 물성은 온도 (행)와 압력 (열)의 표다. β는 등온 체적 탄성 계수, α는 등압 열팽창 계수다.
- c_v = c_p − T α² β/ρ, a = √(c_p/c_v β/ρ),
- ∂ρ/∂p = ρ/β, ∂ρ/∂T = −ρ α, ∂(ρu)/∂p = ρ h/β − T α, ∂(ρu)/∂T = ρ (c_p − h α).
ρ와 그 편미분은 (ln T, ln p)에서 로그 값을, 엔트로피는 (ln T, ln p)에서, 나머지는 (T, p)에서 직선으로 잇는다
(Simscape의 real gas와 같은 식).
"""
struct RealGas <: GasModel
    temperatures_K::Vector{Float64}
    pressures_Pa::Vector{Float64}
    log_temperatures::Vector{Float64}
    log_pressures::Vector{Float64}
    log_densities::Matrix{Float64}
    entropies_J_kgK::Matrix{Float64}
    enthalpies_J_kg::Matrix{Float64}
    specific_heats_J_kgK::Matrix{Float64}
    viscosities_Pa_s::Matrix{Float64}
    conductivities_W_mK::Matrix{Float64}
    prandtl_numbers::Matrix{Float64}
    sound_speeds_m_s::Matrix{Float64}
    log_density_pressure_slopes::Matrix{Float64}
    log_density_temperature_slopes::Matrix{Float64}
    energy_pressure_slopes::Matrix{Float64}
    energy_temperature_slopes_J_m3K::Matrix{Float64}
end

function RealGas(; temperatures_K, pressures_Pa, densities_kg_m3, entropies_J_kgK, enthalpies_J_kg, specific_heats_J_kgK,
        viscosities_Pa_s, conductivities_W_mK, bulk_moduli_Pa, expansion_coefficients_1_K)
    temperature = increasing_gas_grid(temperatures_K, :temperatures_K)
    pressure = increasing_gas_grid(pressures_Pa, :pressures_Pa)
    grid(values, name) = gas_table(values, (length(temperature), length(pressure)), name)
    positive(values, name) = positive_gas_table(grid(values, name), name)
    density = positive(densities_kg_m3, :densities_kg_m3)
    enthalpy = grid(enthalpies_J_kg, :enthalpies_J_kg)
    specific_heat = positive(specific_heats_J_kgK, :specific_heats_J_kgK)
    viscosity = positive(viscosities_Pa_s, :viscosities_Pa_s)
    conductivity = positive(conductivities_W_mK, :conductivities_W_mK)
    modulus = positive(bulk_moduli_Pa, :bulk_moduli_Pa)
    expansion = positive(expansion_coefficients_1_K, :expansion_coefficients_1_K)
    volume_heat = specific_heat .- temperature .* expansion .^ 2 .* modulus ./ density
    if any(<=(0), volume_heat)
        throw(ArgumentError("the real gas tables give a nonpositive specific heat at constant volume"))
    end
    return RealGas(temperature, pressure, log.(temperature), log.(pressure), log.(density),
        grid(entropies_J_kgK, :entropies_J_kgK), enthalpy, specific_heat, viscosity, conductivity,
        specific_heat .* viscosity ./ conductivity, sqrt.(specific_heat ./ volume_heat .* modulus ./ density),
        log.(density ./ modulus), log.(density .* expansion), density .* enthalpy ./ modulus .- temperature .* expansion,
        density .* (specific_heat .- enthalpy .* expansion))
end

# 표를 배열로 바꾸고 크기와 값을 검사한다. 케이스 파일의 2차원 표는 행의 목록이다.
function gas_table(values, sizes, name)
    if values isa AbstractVector && !isempty(values) && first(values) isa AbstractVector
        if any(row -> length(row) != length(first(values)), values)
            throw(ArgumentError("$name rows must have equal lengths"))
        end
        values = permutedims(reduce(hcat, values))
    end
    if !isa(values, AbstractArray) || size(values) != sizes
        throw(ArgumentError("$name must have size $(join(sizes, " x "))"))
    end
    table = Array{Float64}(values)
    if !all(isfinite, table)
        throw(ArgumentError("$name must be finite"))
    end
    return table
end

function positive_gas_table(table, name)
    if any(<=(0), table)
        throw(ArgumentError("$name must be positive"))
    end
    return table
end

function increasing_gas_grid(values, name; positive=true)
    if !isa(values, AbstractVector) || length(values) < 2
        throw(ArgumentError("$name must have at least two values"))
    end
    grid = gas_table(values, (length(values),), name)
    if any(<=(0), diff(grid)) || (positive && first(grid) <= 0)
        throw(ArgumentError("$name must be " * (positive ? "positive and " : "") * "strictly increasing"))
    end
    return grid
end

# x가 든 칸의 번호와 칸 안의 위치 (표 밖에서는 0보다 작거나 1보다 크다). `limited`면 표의 끝값에서 멈춘다.
@inline function gas_table_position(grid, x, limited)
    if limited && x < grid[1]
        x = grid[1] + zero(x)
    elseif limited && x > grid[end]
        x = grid[end] + zero(x)
    end
    cell = clamp(searchsortedlast(grid, dual_value(x)), 1, length(grid) - 1)
    return cell, (x - grid[cell]) / (grid[cell + 1] - grid[cell])
end

@inline function gas_table_value(grid::Vector{Float64}, table::Vector{Float64}, x; limited=false)
    cell, u = gas_table_position(grid, x, limited)
    return table[cell] + (table[cell + 1] - table[cell]) * u
end

@inline function gas_table_value(rows::Vector{Float64}, columns::Vector{Float64}, table::Matrix{Float64}, x, y; limited=false)
    i, u = gas_table_position(rows, x, limited)
    j, w = gas_table_position(columns, y, limited)
    first_column = table[i, j] + (table[i + 1, j] - table[i, j]) * u
    second_column = table[i, j + 1] + (table[i + 1, j + 1] - table[i, j + 1]) * u
    return first_column + (second_column - first_column) * w
end

specific_gas_constant(model::SemiperfectGas) = model.compressibility_factor * model.gas_constant_J_kgK

gas_density(model::SemiperfectGas, T, p) = exp(protected_log(p) - log(specific_gas_constant(model)) - protected_log(T))
gas_density(model::RealGas, T, p) =
    exp(gas_table_value(model.log_temperatures, model.log_pressures, model.log_densities, protected_log(T), protected_log(p)))

gas_enthalpy(model::SemiperfectGas, T, p) = gas_table_value(model.temperatures_K, model.enthalpies_J_kg, T)
gas_enthalpy(model::RealGas, T, p) =
    gas_table_value(model.temperatures_K, model.pressures_Pa, model.enthalpies_J_kg, T, p)

gas_sound_speed(model::SemiperfectGas, T, p) = gas_table_value(model.temperatures_K, model.sound_speeds_m_s, T)
gas_sound_speed(model::RealGas, T, p) =
    gas_table_value(model.temperatures_K, model.pressures_Pa, model.sound_speeds_m_s, T, p)

gas_entropy(model::SemiperfectGas, T, p) =
    gas_table_value(model.log_temperatures, model.entropy_integrals_J_kgK, protected_log(T)) -
    specific_gas_constant(model) * protected_log(p)
gas_entropy(model::RealGas, T, p) =
    gas_table_value(model.log_temperatures, model.log_pressures, model.entropies_J_kgK, protected_log(T), protected_log(p))

gas_specific_heat(model::SemiperfectGas, T, p) = gas_table_value(model.temperatures_K, model.specific_heats_J_kgK, T)
gas_specific_heat(model::RealGas, T, p) =
    gas_table_value(model.temperatures_K, model.pressures_Pa, model.specific_heats_J_kgK, T, p)

# 점성 계수, 열전도도, Prandtl 수는 표 밖에서 끝값을 쓴다.
gas_dynamic_viscosity(model::SemiperfectGas, T, p) =
    gas_table_value(model.temperatures_K, model.viscosities_Pa_s, T; limited=true)
gas_dynamic_viscosity(model::RealGas, T, p) =
    gas_table_value(model.temperatures_K, model.pressures_Pa, model.viscosities_Pa_s, T, p; limited=true)
gas_conductivity(model::SemiperfectGas, T, p) =
    gas_table_value(model.temperatures_K, model.conductivities_W_mK, T; limited=true)
gas_conductivity(model::RealGas, T, p) =
    gas_table_value(model.temperatures_K, model.pressures_Pa, model.conductivities_W_mK, T, p; limited=true)
gas_prandtl(model::SemiperfectGas, T, p) = gas_table_value(model.temperatures_K, model.prandtl_numbers, T; limited=true)
gas_prandtl(model::RealGas, T, p) =
    gas_table_value(model.temperatures_K, model.pressures_Pa, model.prandtl_numbers, T, p; limited=true)

"""
    gas_volume_slopes(model, T, p) -> (∂ρ/∂p, ∂ρ/∂T, ∂(ρu)/∂p, ∂(ρu)/∂T)

단위 부피의 질량 ρ와 내부 에너지 ρu = ρh − p의 압력·온도 편미분이다.
"""
function gas_volume_slopes(model::Union{PerfectGas, SemiperfectGas}, T, p)
    density = gas_density(model, T, p)
    enthalpy = gas_enthalpy(model, T, p)
    return density / p, -density / T, enthalpy / (specific_gas_constant(model) * T) - 1,
        density * (gas_specific_heat(model, T, p) - enthalpy / T)
end

function gas_volume_slopes(model::RealGas, T, p)
    log_value(table) = exp(gas_table_value(model.log_temperatures, model.log_pressures, table, protected_log(T), protected_log(p)))
    value(table) = gas_table_value(model.temperatures_K, model.pressures_Pa, table, T, p)
    return log_value(model.log_density_pressure_slopes), -log_value(model.log_density_temperature_slopes),
        value(model.energy_pressure_slopes), value(model.energy_temperature_slopes_J_m3K)
end
