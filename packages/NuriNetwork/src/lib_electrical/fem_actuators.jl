# 작업 313d: Simscape Electrical FEM-Parameterized Linear Actuator, FEM-Parameterized Rotary Actuator.
# 식은 PC 측정 docs/problems/313c-pc-probe.md 1, 2절과 기록 fa_ 8사례에서 찾았다.
# 표 보간 (선형, smooth = 수정 Akima 쌍삼차 Hermite)은 이 파일 안에만 쓴다 (다른 갈래의 FEM 표 보간과 겹치지 않게).

# ---------------------------------------------------------------------------------------------------------------
# 2차원 표 (전류, 위치)

"""
    FEMActuatorSurface

FEM 액추에이터의 2차원 표 z(i, x)다 (행: 전류, 열: 위치). 보간은 선형 (축마다 직선) 또는 smooth (쌍삼차 Hermite,
수정 Akima 기울기)이고, 표 밖은 `:linear` (직선으로 늘림) 또는 `:nearest` (끝 값)다.

- smooth의 기울기: ∂z/∂i는 열마다, ∂z/∂x는 행마다 makima 기울기다. 혼합 기울기 ∂²z/∂i∂x는 절점 둘레 네 칸의
  혼합 차분 D = Δ²z/(Δi Δx)를 두 방향 makima 가중치로 평균한다 (끝에서는 D₀ = 2D₁ − D₂로 늘린다).
  한 방향의 가중치 합이 0이면 (예: 모두 0인 i = 0 행) 혼합 기울기는 0이다 (기록 fa_l_smooth의 전압에서 찾음).
  기록 fa_l_smooth, fa_r_smooth와 맞는다.
- smooth의 직선 외삽: 표 끝 점의 값과 두 기울기 (모서리 밖은 혼합 기울기 항까지)로 늘린다.
- 주기 축 (`period` > 0): 위치를 [x₁, x₁ + P)로 접는다. P = x_n − x₁이다. 기울기와 혼합 차분도 주기로 잇는다.
"""
struct FEMActuatorSurface
    currents::Vector{Float64}
    positions::Vector{Float64}
    values::Matrix{Float64}
    current_slopes::Matrix{Float64}
    position_slopes::Matrix{Float64}
    cross_slopes::Matrix{Float64}
    smooth::Bool
    nearest::Bool
    period::Float64
end

# 구간 기울기를 양 끝으로 두 칸씩 늘인다. 주기 축은 반대쪽 끝의 기울기를 잇는다.
function fem_actuator_extended_secants(secants, periodic)
    count = length(secants)
    if periodic
        return vcat(secants[count - 1], secants[count], secants, secants[1], secants[2])
    end
    return vcat(3 * secants[1] - 2 * secants[2], 2 * secants[1] - secants[2], secants,
        2 * secants[count] - secants[count - 1], 3 * secants[count] - 2 * secants[count - 1])
end

"""
    fem_actuator_makima_weights(points, values, periodic)

격자선 하나의 절점마다 정규화한 makima 가중치 (왼쪽 구간 기울기의 무게, 오른쪽 구간 기울기의 무게)를 돌려준다.
절점 k의 왼쪽 기울기 δ_{k−1}, 오른쪽 기울기 δ_k에 대해

    w_오른쪽 = |δ_{k+1} − δ_k| + |δ_{k+1} + δ_k|/2,   w_왼쪽 = |δ_{k−1} − δ_{k−2}| + |δ_{k−1} + δ_{k−2}|/2
    기울기 d_k = (w_오른쪽 δ_{k−1} + w_왼쪽 δ_k)/(w_오른쪽 + w_왼쪽)

이다. 두 무게가 모두 0이면 (0, 0)을 돌려준다 (기울기는 두 구간 기울기의 평균, 혼합 기울기는 0이 된다).
끝의 기울기는 δ₀ = 2δ₁ − δ₂처럼 직선으로 늘린다 (주기 축은 잇는다).
"""
function fem_actuator_makima_weights(points, values, periodic)
    count = length(points)
    secants = [(values[k + 1] - values[k]) / (points[k + 1] - points[k]) for k in 1:(count - 1)]
    extended = fem_actuator_extended_secants(secants, periodic)
    weights = Vector{NTuple{2, Float64}}(undef, count)
    for k in 1:count
        weight_right = abs(extended[k + 3] - extended[k + 2]) + abs(extended[k + 3] + extended[k + 2]) / 2
        weight_left = abs(extended[k + 1] - extended[k]) + abs(extended[k + 1] + extended[k]) / 2
        total = weight_right + weight_left
        if total == 0
            weights[k] = (0.0, 0.0)
        else
            weights[k] = (weight_right / total, weight_left / total)
        end
    end
    return weights, extended
end

# 격자선 하나의 makima 절점 기울기.
function fem_actuator_makima_slopes(points, values, periodic)
    weights, extended = fem_actuator_makima_weights(points, values, periodic)
    slopes = zeros(length(points))
    for k in eachindex(points)
        if weights[k] == (0.0, 0.0)
            slopes[k] = (extended[k + 1] + extended[k + 2]) / 2
        else
            slopes[k] = weights[k][1] * extended[k + 1] + weights[k][2] * extended[k + 2]
        end
    end
    return slopes
end

function fem_actuator_axis(points, name)
    values = Float64.(collect(points))
    if length(values) < 2 || !all(isfinite, values)
        throw(ArgumentError("$name needs at least two finite points"))
    end
    if any(diff(values) .<= 0)
        throw(ArgumentError("$name must be strictly increasing"))
    end
    return values
end

function FEMActuatorSurface(currents, positions, values; interpolation=:linear, extrapolation=:linear, period=0.0)
    if interpolation ∉ (:linear, :smooth)
        throw(ArgumentError("interpolation must be :linear or :smooth"))
    end
    if extrapolation ∉ (:linear, :nearest)
        throw(ArgumentError("extrapolation must be :linear or :nearest"))
    end
    current_count = length(currents)
    position_count = length(positions)
    if size(values) != (current_count, position_count)
        throw(ArgumentError("table must have size (length(currents), length(positions))"))
    end
    if !all(isfinite, values)
        throw(ArgumentError("table values must be finite"))
    end
    periodic = period > 0
    current_slopes = zeros(current_count, position_count)
    position_slopes = zeros(current_count, position_count)
    cross_slopes = zeros(current_count, position_count)
    smooth = interpolation === :smooth
    if smooth
        if current_count < 3 || position_count < 3
            throw(ArgumentError("smooth interpolation needs at least three points on each axis"))
        end
        for column in 1:position_count
            current_slopes[:, column] = fem_actuator_makima_slopes(currents, values[:, column], false)
        end
        for row in 1:current_count
            position_slopes[row, :] = fem_actuator_makima_slopes(positions, values[row, :], periodic)
        end
        # 칸의 혼합 차분 ((전류 칸 + 2) × (위치 칸 + 2)): 전류 쪽은 직선으로, 위치 쪽은 주기면 이어서 늘린다.
        cells = [(values[row + 1, column + 1] - values[row, column + 1] - values[row + 1, column] +
                  values[row, column]) / ((currents[row + 1] - currents[row]) * (positions[column + 1] - positions[column]))
                 for row in 1:(current_count - 1), column in 1:(position_count - 1)]
        cells = vcat(transpose(2 * cells[1, :] - cells[2, :]), cells,
            transpose(2 * cells[end, :] - cells[end - 1, :]))
        if periodic
            cells = hcat(cells[:, end], cells, cells[:, 1])
        else
            cells = hcat(2 * cells[:, 1] - cells[:, 2], cells, 2 * cells[:, end] - cells[:, end - 1])
        end
        for row in 1:current_count
            for column in 1:position_count
                weight_current = fem_actuator_makima_weights(currents, values[:, column], false)[1][row]
                weight_position = fem_actuator_makima_weights(positions, values[row, :], periodic)[1][column]
                total = 0.0
                for side_current in 1:2
                    for side_position in 1:2
                        total += weight_current[side_current] * weight_position[side_position] *
                            cells[row + side_current - 1, column + side_position - 1]
                    end
                end
                cross_slopes[row, column] = total
            end
        end
    end
    return FEMActuatorSurface(Float64.(collect(currents)), Float64.(collect(positions)), Matrix{Float64}(values),
        current_slopes, position_slopes, cross_slopes, smooth, extrapolation === :nearest, Float64(period))
end

# 축 위치: 구간 번호와 구간 안의 비율 (표 밖이면 비율이 0보다 작거나 1보다 크다).
@inline function fem_actuator_cell(points, value)
    count = length(points)
    k = clamp(searchsortedlast(points, dual_value(value)), 1, count - 1)
    return k, (value - points[k]) / (points[k + 1] - points[k])
end

@inline function fem_actuator_clip(value, low, high)
    if value < low
        return zero(value) + low
    elseif value > high
        return zero(value) + high
    end
    return value
end

# 쌍삼차 Hermite 값 (표 안).
function fem_actuator_hermite(surface::FEMActuatorSurface, current, position)
    row, u = fem_actuator_cell(surface.currents, current)
    column, ratio = fem_actuator_cell(surface.positions, position)
    width_current = surface.currents[row + 1] - surface.currents[row]
    width_position = surface.positions[column + 1] - surface.positions[column]
    # Hermite 기저 (왼쪽 값, 왼쪽 기울기, 오른쪽 값, 오른쪽 기울기).
    basis_current = ((1 + 2u) * (1 - u)^2, u * (1 - u)^2, u^2 * (3 - 2u), u^2 * (u - 1))
    basis_position = ((1 + 2ratio) * (1 - ratio)^2, ratio * (1 - ratio)^2, ratio^2 * (3 - 2ratio),
        ratio^2 * (ratio - 1))
    values = surface.values
    total = zero(u * ratio)
    for offset in 0:1
        index = column + offset
        along = basis_current[1] * values[row, index] + basis_current[2] * width_current * surface.current_slopes[row, index] +
            basis_current[3] * values[row + 1, index] +
            basis_current[4] * width_current * surface.current_slopes[row + 1, index]
        slope = basis_current[1] * surface.position_slopes[row, index] +
            basis_current[2] * width_current * surface.cross_slopes[row, index] +
            basis_current[3] * surface.position_slopes[row + 1, index] +
            basis_current[4] * width_current * surface.cross_slopes[row + 1, index]
        total += basis_position[2offset + 1] * along + basis_position[2offset + 2] * width_position * slope
    end
    return total
end

"""
    fem_actuator_surface_value(surface, current, position)

표 값 z(i, x)다. 식은 `FEMActuatorSurface`에 있다. current, position은 실수 또는 이중수 (`LocalDual`)다.
"""
function fem_actuator_surface_value(surface::FEMActuatorSurface, current, position)
    currents = surface.currents
    positions = surface.positions
    if surface.period > 0
        # 주기 축: x₁ + mod(x − x₁, P).
        turns = floor((dual_value(position) - positions[1]) / surface.period)
        position = position - turns * surface.period
    end
    if surface.nearest
        current = fem_actuator_clip(current, currents[1], currents[end])
        position = fem_actuator_clip(position, positions[1], positions[end])
    end
    if surface.smooth
        current_inside = fem_actuator_clip(current, currents[1], currents[end])
        position_inside = fem_actuator_clip(position, positions[1], positions[end])
        inside = fem_actuator_hermite(surface, current_inside, position_inside)
        current_outside = dual_value(current) != dual_value(current_inside)
        position_outside = dual_value(position) != dual_value(position_inside)
        if !current_outside && !position_outside
            return inside
        end
        # 표 밖: 끝 점의 두 기울기로 늘린다.
        seeds = seed_duals((dual_value(current_inside), dual_value(position_inside)))
        edge = fem_actuator_hermite(surface, seeds[1], seeds[2])
        extended = inside + edge.partials[1] * (current - current_inside) +
            edge.partials[2] * (position - position_inside)
        if current_outside && position_outside
            row = current < currents[1] ? 1 : length(currents)
            column = position < positions[1] ? 1 : length(positions)
            extended += surface.cross_slopes[row, column] * (current - current_inside) * (position - position_inside)
        end
        return extended
    end
    row, u = fem_actuator_cell(currents, current)
    column, ratio = fem_actuator_cell(positions, position)
    values = surface.values
    lower = values[row, column] + (values[row + 1, column] - values[row, column]) * u
    upper = values[row, column + 1] + (values[row + 1, column + 1] - values[row, column + 1]) * u
    return lower + (upper - lower) * ratio
end

# ---------------------------------------------------------------------------------------------------------------
# 표 준비

# 행렬 또는 행 벡터의 벡터 (케이스 파일)를 (전류 수 × 위치 수) 행렬로 바꾼다.
function fem_actuator_matrix(table, currents, positions, name)
    matrix = ee_table_matrix(table)
    if size(matrix) != (length(currents), length(positions))
        throw(ArgumentError("$name must have size (length(currents), length(positions))"))
    end
    if !all(isfinite, matrix)
        throw(ArgumentError("$name must be finite"))
    end
    return matrix
end

"""
    fem_actuator_mirror(currents, table, parity)

전류 벡터가 0에서 시작하면 표를 음의 전류로 펼친다. `parity`가 1이면 짝함수 (힘, ∂Φ/∂i), −1이면 홀함수
(∂Φ/∂x, Φ)다. 펼친 표의 값은 s·z(|i|, x) (s = sign(i), 짝함수는 s 없음)와 같다. 전류 벡터에 음수가 있으면 그대로다.
"""
function fem_actuator_mirror(currents, table, parity)
    if currents[1] != 0
        return currents, table
    end
    count = length(currents)
    mirrored_currents = vcat(-reverse(currents[2:count]), currents)
    mirrored_table = vcat(parity .* table[count:-1:2, :], table)
    return mirrored_currents, mirrored_table
end

"""
    fem_actuator_position_slopes(positions, fluxes, periodic)

자속 표 Φ(i, x)의 격자점 ∂Φ/∂x다. 안쪽 점은 양쪽 구간 기울기의 단순 평균, 양 끝은 한쪽 구간 기울기다
(주기 축은 끝에서도 이어서 평균한다). 측정 문서 2절.
"""
function fem_actuator_position_slopes(positions, fluxes, periodic)
    current_count, position_count = size(fluxes)
    slopes = zeros(current_count, position_count)
    for row in 1:current_count
        secants = [(fluxes[row, k + 1] - fluxes[row, k]) / (positions[k + 1] - positions[k])
                   for k in 1:(position_count - 1)]
        for k in 1:position_count
            if periodic && (k == 1 || k == position_count)
                slopes[row, k] = (secants[1] + secants[position_count - 1]) / 2
            elseif k == 1
                slopes[row, k] = secants[1]
            elseif k == position_count
                slopes[row, k] = secants[position_count - 1]
            else
                slopes[row, k] = (secants[k - 1] + secants[k]) / 2
            end
        end
    end
    return slopes
end

"""
    fem_actuator_calculated_force(currents, position_slopes)

공동 에너지로 만든 힘 표 F(i_k, x) = ∫ ∂Φ/∂x di (격자점에서 전류로 사다리꼴 적분)다. 첫 전류에서 0으로 시작하고,
전류 벡터에 0이 있으면 그 행이 0이 되게 맞춘다.
"""
function fem_actuator_calculated_force(currents, position_slopes)
    current_count, position_count = size(position_slopes)
    forces = zeros(current_count, position_count)
    for k in 2:current_count
        width = currents[k] - currents[k - 1]
        forces[k, :] = forces[k - 1, :] .+ width .* (position_slopes[k, :] .+ position_slopes[k - 1, :]) ./ 2
    end
    zero_row = findfirst(==(0.0), currents)
    if zero_row !== nothing
        forces = forces .- transpose(forces[zero_row, :])
    end
    return forces
end

# ---------------------------------------------------------------------------------------------------------------
# 부품

"""
    EEFEMActuator

FEM-Parameterized Linear·Rotary Actuator의 공통 코어다. 포트 (+, −, R, C): 전기 +, 전기 −, 이동자 (축), 케이스.
아래는 직선형 기호이고 회전형은 x → θ [rad], F → T [N·m], m → J다. 상태는 권선 전류 i, 위치 x (R − C, 처음 위치
포함), 속도 u = dx/dt이고, 내부 미지수는 R 절점이 이동자에 주는 힘 f다. 생성자는 `FEMLinearActuator`,
`FEMRotaryActuator`다.

- 미분 표 방식: v = R i + Φ_i(i, x) di/dt + Φ_x(i, x) u. Φ_i는 짝, Φ_x는 홀로 읽는다 (`fem_actuator_mirror`).
- 자속 표 방식: v = R i + dΦ/dt, Φ = Φ(i, x) (홀). 보간한 자속을 바로 미분한다: Φ_i = ∂Φ/∂i, Φ_x = ∂Φ/∂x.
- 힘: 힘 표 F(i, x) (짝) 또는 공동 에너지 표 (`fem_actuator_calculated_force`).
- 운동: m du/dt = F − λ u + f + F_멈춤. 직선형의 끝 멈춤은 x < x_min이면 −K (x − x_min) − D u,
  x > x_max이면 −K (x − x_max) − D u다. 닿는 순간 D u가 바로 걸리고 당기는 힘도 자르지 않는다.
- 단자 전류 (+에서 −로) = i + v/R_m (자화 저항은 두 단자에 병렬, 권선 저항의 바깥쪽).
"""
struct EEFEMActuator <: Component
    rotary::Bool
    flux_model::Bool
    resistance_Ohm::Float64
    magnetizing_conductance_S::Float64
    inductance::FEMActuatorSurface
    motion::FEMActuatorSurface
    force::FEMActuatorSurface
    mass::Float64
    damping::Float64
    position_min::Float64
    position_max::Float64
    stop_stiffness::Float64
    stop_damping::Float64
    initial_current_A::Float64
    initial_position::Float64
    initial_speed::Float64
    instrumented::Bool
end

function EEFEMActuator(rotary, parameterization, resistance_Ohm, magnetizing_resistance_Ohm, currents, positions,
        current_derivatives, position_derivatives, fluxes, forces, force_model, interpolation, extrapolation,
        period, mass, damping, stops, initial_current_A, initial_position, initial_speed, instrumented, names)
    if parameterization ∉ (:derivative, :flux)
        throw(ArgumentError("parameterization must be :derivative or :flux"))
    end
    if force_model ∉ (:table, :calculated)
        throw(ArgumentError("force_model must be :table or :calculated"))
    end
    current_axis = fem_actuator_axis(currents, :currents_A)
    position_axis = fem_actuator_axis(positions, names.positions)
    periodic = period > 0
    if periodic && abs(position_axis[end] - position_axis[1] - period) > 1e-12 * max(1.0, period)
        throw(ArgumentError("periodic tables need the period to equal the last minus the first angle"))
    end
    flux_model = parameterization === :flux
    function surface(table, parity)
        mirrored_currents, mirrored_table = fem_actuator_mirror(current_axis, table, parity)
        return FEMActuatorSurface(mirrored_currents, position_axis, mirrored_table; interpolation, extrapolation,
            period)
    end
    if flux_model
        flux_table = fem_actuator_matrix(fluxes, current_axis, position_axis, :fluxes_Wb)
        position_table = fem_actuator_position_slopes(position_axis, flux_table, periodic)
        inductance = surface(flux_table, -1.0)
    else
        inductance_table = fem_actuator_matrix(current_derivatives, current_axis, position_axis, names.current_derivative)
        position_table = fem_actuator_matrix(position_derivatives, current_axis, position_axis,
            names.position_derivative)
        inductance = surface(inductance_table, 1.0)
    end
    if force_model === :calculated
        force_table = fem_actuator_calculated_force(current_axis, position_table)
    else
        force_table = fem_actuator_matrix(forces, current_axis, position_axis, names.forces)
    end
    if periodic
        for (name, table) in ((names.forces, force_table), (:tables, position_table))
            if maximum(abs, table[:, 1] .- table[:, end]) > 1e-12 * max(1.0, maximum(abs, table))
                throw(ArgumentError("periodic table $name must have equal first and last columns"))
            end
        end
    end
    resistance = ee_nonnegative_parameter(resistance_Ohm, :resistance_Ohm)
    magnetizing = Float64(magnetizing_resistance_Ohm)
    if isnan(magnetizing) || magnetizing <= 0
        throw(ArgumentError("magnetizing_resistance_Ohm must be positive (Inf for none)"))
    end
    position_min = Float64(stops.minimum)
    position_max = Float64(stops.maximum)
    if position_max <= position_min
        throw(ArgumentError("$(names.stroke) must be increasing"))
    end
    return EEFEMActuator(rotary, flux_model, resistance, 1 / magnetizing, inductance, surface(position_table, -1.0),
        surface(force_table, 1.0), ee_positive_parameter(mass, names.mass), ee_nonnegative_parameter(damping, names.damping),
        position_min, position_max, ee_nonnegative_parameter(stops.stiffness, names.stiffness),
        ee_nonnegative_parameter(stops.damping, names.stop_damping),
        finite_electrical_parameter(initial_current_A, :initial_current_A),
        finite_electrical_parameter(initial_position, names.initial_position),
        finite_electrical_parameter(initial_speed, names.initial_speed), Bool(instrumented))
end

"""
    FEMLinearActuator(; parameterization=:derivative, resistance_Ohm=14, magnetizing_resistance_Ohm=Inf,
        currents_A=[0, 0.4, 1], positions_m=[0, 0.5, 1, 2] .* 1e-3, flux_current_derivative_Wb_A,
        flux_position_derivative_Wb_m, fluxes_Wb, forces_N, force_model=:table, interpolation=:linear,
        extrapolation=:linear, mass_kg=0.05, damping_N_s_m=1, stroke_m=[0, 2e-4], stop_stiffness_N_m=1e8,
        stop_damping_N_s_m=1e4, initial_current_A=0, initial_position_m=0, initial_speed_m_s=0, instrumented=false)

Simscape Electrical FEM-Parameterized Linear Actuator다. 포트 (+, −, R, C). 표는 (전류, 위치) 순서의 행렬이다.

    v = R i + Φ_i(i, x) di/dt + Φ_x(i, x) u,   m du/dt = F(i, x) − λ u + f + F_멈춤

`parameterization`은 `:derivative` (Φ_i = `flux_current_derivative_Wb_A`, Φ_x = `flux_position_derivative_Wb_m`)
또는 `:flux` (Φ = `fluxes_Wb`를 보간해 바로 미분)다. `force_model`은 `:table` (`forces_N`) 또는 `:calculated`
(Φ_x를 전류로 적분)다. 전류 벡터가 0에서 시작하면 음의 전류는 대칭으로 읽는다. 끝 멈춤은 `stroke_m` = [x_min, x_max]
밖에서 −K (x − x_끝) − D u다. 나머지 식은 `EEFEMActuator`에 있다. 기본 표는 측정 스크립트의 예시 표다.
`instrumented=true`이면 출력 (권선 전류 [A], 위치 [m], 속도 [m/s], 자기력 [N], 자속 [Wb])을 낸다
(미분 표 방식의 자속은 0).
열 포트는 없다.
"""
function FEMLinearActuator(; parameterization=:derivative, resistance_Ohm=14, magnetizing_resistance_Ohm=Inf,
        currents_A=[0, 0.4, 1], positions_m=[0, 0.5, 1, 2] .* 1e-3,
        flux_current_derivative_Wb_A=[0.10 0.08 0.07 0.06; 0.09 0.075 0.06 0.05; 0.05 0.045 0.04 0.03],
        flux_position_derivative_Wb_m=[0 0 0 0; -20 -14 -9 -5; -40 -30 -22 -10],
        fluxes_Wb=[0 0 0 0; 0.038 0.031 0.026 0.022; 0.080 0.067 0.056 0.046],
        forces_N=[0 0 0 0; -3 -2 -1.5 -1; -9 -7 -4 -2], force_model=:table, interpolation=:linear,
        extrapolation=:linear, mass_kg=0.05, damping_N_s_m=1, stroke_m=[0, 2e-4], stop_stiffness_N_m=1e8,
        stop_damping_N_s_m=1e4, initial_current_A=0, initial_position_m=0, initial_speed_m_s=0, instrumented=false)
    names = (; positions=:positions_m, current_derivative=:flux_current_derivative_Wb_A,
        position_derivative=:flux_position_derivative_Wb_m, forces=:forces_N, mass=:mass_kg, damping=:damping_N_s_m,
        stroke=:stroke_m, stiffness=:stop_stiffness_N_m, stop_damping=:stop_damping_N_s_m,
        initial_position=:initial_position_m, initial_speed=:initial_speed_m_s)
    if length(stroke_m) != 2
        throw(ArgumentError("stroke_m must have two values"))
    end
    stops = (; minimum=stroke_m[1], maximum=stroke_m[2], stiffness=stop_stiffness_N_m, damping=stop_damping_N_s_m)
    return EEFEMActuator(false, parameterization, resistance_Ohm, magnetizing_resistance_Ohm, currents_A, positions_m,
        flux_current_derivative_Wb_A, flux_position_derivative_Wb_m, fluxes_Wb, forces_N, force_model, interpolation,
        extrapolation, 0.0, mass_kg, damping_N_s_m, stops, initial_current_A, initial_position_m, initial_speed_m_s,
        instrumented, names)
end

"""
    FEMRotaryActuator(; parameterization=:derivative, resistance_Ohm=10, magnetizing_resistance_Ohm=Inf,
        currents_A=[0, 0.4, 1], angles_rad=deg2rad.([0, 40, 90, 180]), flux_current_derivative_Wb_A,
        flux_angle_derivative_Wb_rad, fluxes_Wb, torques_N_m, force_model=:table, interpolation=:linear,
        extrapolation=:linear, periodic=true, inertia_kg_m2=5e-5, damping_N_m_s_rad=1e-4, initial_current_A=0,
        initial_angle_rad=0, initial_speed_rad_s=0, instrumented=false)

Simscape Electrical FEM-Parameterized Rotary Actuator다. 포트 (+, −, R, C). 식은 `FEMLinearActuator`와 같고
x → θ, F → T, m → J다:

    v = R i + Φ_i(i, θ) di/dt + Φ_θ(i, θ) ω,   J dω/dt = T(i, θ) − λ ω + τ

`periodic=true` (기본)이면 각을 주기 P = θ_n − θ₁로 접는다. 표의 첫 열과 마지막 열은 같아야 한다.
끝 멈춤은 없다. `instrumented=true`이면 출력 (권선 전류 [A], 각 [rad], 각속도 [rad/s], 자기 토크 [N·m], 자속 [Wb])을 낸다.
"""
function FEMRotaryActuator(; parameterization=:derivative, resistance_Ohm=10, magnetizing_resistance_Ohm=Inf,
        currents_A=[0, 0.4, 1], angles_rad=deg2rad.([0, 40, 90, 180]),
        flux_current_derivative_Wb_A=[0.10 0.08 0.06 0.10; 0.09 0.075 0.05 0.09; 0.05 0.045 0.03 0.05],
        flux_angle_derivative_Wb_rad=[0 0 0 0; 0.02 -0.05 0.03 0.02; 0.06 -0.11 0.07 0.06],
        fluxes_Wb=[0 0 0 0; 0.03 0.02 0.035 0.03; 0.06 0.045 0.07 0.06],
        torques_N_m=[0 0 0 0; 5 -9 4 5; 20 -35 15 20] .* 1e-3, force_model=:table, interpolation=:linear,
        extrapolation=:linear, periodic=true, inertia_kg_m2=5e-5, damping_N_m_s_rad=1e-4, initial_current_A=0,
        initial_angle_rad=0, initial_speed_rad_s=0, instrumented=false)
    names = (; positions=:angles_rad, current_derivative=:flux_current_derivative_Wb_A,
        position_derivative=:flux_angle_derivative_Wb_rad, forces=:torques_N_m, mass=:inertia_kg_m2,
        damping=:damping_N_m_s_rad, stroke=:angles_rad, stiffness=:stop_stiffness, stop_damping=:stop_damping,
        initial_position=:initial_angle_rad, initial_speed=:initial_speed_rad_s)
    angles = fem_actuator_axis(angles_rad, :angles_rad)
    period = Bool(periodic) ? angles[end] - angles[1] : 0.0
    stops = (; minimum=-Inf, maximum=Inf, stiffness=0.0, damping=0.0)
    return EEFEMActuator(true, parameterization, resistance_Ohm, magnetizing_resistance_Ohm, currents_A, angles,
        flux_current_derivative_Wb_A, flux_angle_derivative_Wb_rad, fluxes_Wb, torques_N_m, force_model,
        interpolation, extrapolation, period, inertia_kg_m2, damping_N_m_s_rad, stops, initial_current_A,
        initial_angle_rad, initial_speed_rad_s, instrumented, names)
end

function port_domains(component::EEFEMActuator)
    if component.rotary
        return (Electrical, Electrical, MechanicalRotational, MechanicalRotational)
    end
    return (Electrical, Electrical, MechanicalTranslational, MechanicalTranslational)
end
component_states(::EEFEMActuator) = 3
component_internals(::EEFEMActuator) = 1
momentum_states(::EEFEMActuator) = (3,)
initial_states(component::EEFEMActuator) =
    [component.initial_current_A, component.initial_position, component.initial_speed]
has_state_dependent_coefficients(::EEFEMActuator) = true
component_outputs(component::EEFEMActuator) = component.instrumented ? 5 : 0

# 끝 멈춤 모드: 0 사이, 1 x < x_min, 2 x > x_max. 감시 함수는 x − x_min, x − x_max (양쪽 방향)다.
fem_actuator_has_stops(component::EEFEMActuator) = isfinite(component.position_min) || isfinite(component.position_max)
component_guards(component::EEFEMActuator) = fem_actuator_has_stops(component) ? 2 : 0
guard_directions(component::EEFEMActuator) = fem_actuator_has_stops(component) ? (0, 0) : ()

function fem_actuator_stop_mode(component::EEFEMActuator, position)
    if position < component.position_min
        return 1
    elseif position > component.position_max
        return 2
    end
    return 0
end

initial_mode(component::EEFEMActuator) = fem_actuator_stop_mode(component, component.initial_position)
settled_mode(component::EEFEMActuator, view, point, mode) = fem_actuator_stop_mode(component, state(point, view, 2))

function next_mode(::EEFEMActuator, mode, guard)
    if guard == 1
        return mode == 1 ? 0 : 1
    end
    return mode == 2 ? 0 : 2
end

@inline function guards!(values, component::EEFEMActuator, view, point, mode)
    if fem_actuator_has_stops(component)
        position = state(point, view, 2)
        values[view.guards[1]] = position - component.position_min
        values[view.guards[2]] = position - component.position_max
    end
    return nothing
end

"""
    fem_actuator_flux_slopes(component, current, position)

전압 식의 (Φ_i, Φ_x)를 돌려준다. 미분 표 방식은 두 표를 읽고, 자속 표 방식은 보간한 자속을 이중수로 바로 미분한다.
"""
function fem_actuator_flux_slopes(component::EEFEMActuator, current, position)
    if component.flux_model
        seeds = seed_duals((Float64(current), Float64(position)))
        flux = fem_actuator_surface_value(component.inductance, seeds[1], seeds[2])
        return flux.partials[1], flux.partials[2]
    end
    return fem_actuator_surface_value(component.inductance, current, position),
        fem_actuator_surface_value(component.motion, current, position)
end

"""
    fem_actuator_force(component, current, position)

자기력 (회전형은 토크) F(i, x)다. 양수는 x가 커지는 쪽이다.
"""
fem_actuator_force(component::EEFEMActuator, current, position) =
    fem_actuator_surface_value(component.force, current, position)

# 끝 멈춤 힘 (모드로 고른다).
function fem_actuator_stop_force(component::EEFEMActuator, position, speed, mode)
    if mode == 1
        return -component.stop_stiffness * (position - component.position_min) - component.stop_damping * speed
    elseif mode == 2
        return -component.stop_stiffness * (position - component.position_max) - component.stop_damping * speed
    end
    return 0.0
end

@inline function evaluate!(residual, jacobian, component::EEFEMActuator, view, point, mode)
    voltage_V = across(point, view, 1) - across(point, view, 2)
    current_A = state(point, view, 1) + component.magnetizing_conductance_S * voltage_V
    add_flow!(residual, view, 1, current_A)
    add_flow!(residual, view, 2, -current_A)
    stamp_conductance!(jacobian, view, 1, 2, component.magnetizing_conductance_S)
    return ee_stamp_rotor!(residual, jacobian, view, point, 4, 3, 1, 3)
end

@inline function state_derivatives!(dx, component::EEFEMActuator, view, point, mode)
    current_A = state(point, view, 1)
    position = state(point, view, 2)
    speed = state(point, view, 3)
    voltage_V = across(point, view, 1) - across(point, view, 2)
    current_slope, position_slope = fem_actuator_flux_slopes(component, current_A, position)
    dx[view.states[1]] = (voltage_V - component.resistance_Ohm * current_A - position_slope * speed) / current_slope
    dx[view.states[2]] = speed
    force = fem_actuator_force(component, current_A, position)
    stop = fem_actuator_stop_force(component, position, speed, mode)
    dx[view.states[3]] = (force - component.damping * speed + internal(point, view, 1) + stop) / component.mass
    return nothing
end

@inline function component_outputs!(y, component::EEFEMActuator, view, point, mode)
    if component.instrumented
        current_A = state(point, view, 1)
        position = state(point, view, 2)
        y[view.outputs[1]] = current_A
        y[view.outputs[2]] = position
        y[view.outputs[3]] = state(point, view, 3)
        y[view.outputs[4]] = fem_actuator_force(component, current_A, position)
        flux = component.flux_model ? fem_actuator_surface_value(component.inductance, current_A, position) : 0.0
        y[view.outputs[5]] = flux
    end
    return nothing
end
