# 도는 물체의 고유 진동: 원심 연화와 코리올리 힘 (자이로 효과)을 넣은 진동수와 진동 모양.

"""
    RotatingModes

물체와 함께 도는 좌표에서 구한 진동에 붙는 값. 모드마다 하나씩 있다.

- `speed_rad_s`: 도는 빠르기 Ω (rad/s).
- `quadrature_modes`: 모드 모양의 허수부. 움직임은 u(t) = `modes` cos(ωt) − `quadrature_modes` sin(ωt)다.
- `growth_rates_1_s`: 진폭이 커지는 빠르기 (1/s). 0이면 안정하고, 0보다 크면 진동이 저절로 커진다.
- `wave_numbers`: 도는 방향으로 센 둘레의 물결 수 m. 진동이 exp(i(ωt + mθ))로 변한다 (θ는 물체와 함께 도는 각).
- `wave_shares`: 그 물결 수가 운동 에너지에서 차지하는 몫. 축 대칭인 물체면 1에 가깝다.
- `standing_frequencies_hz`: 서 있는 사람이 보는 진동수 |ω − mΩ| / 2π (Hz).
"""
struct RotatingModes
    speed_rad_s::Float64
    quadrature_modes::Matrix{Float64}
    growth_rates_1_s::Vector{Float64}
    wave_numbers::Vector{Int}
    wave_shares::Vector{Float64}
    standing_frequencies_hz::Vector{Float64}
end

"""
    whirl_direction(rotating, frequency_hz, mode) -> 1, 0, -1

서 있는 사람이 볼 때 모드의 물결이 도는 방향. `frequency_hz`는 도는 좌표의 진동수다. 1이면 물체와 같은 쪽 (forward), −1이면 반대쪽 (backward), 물결이 없으면 0이다.
"""
function whirl_direction(rotating::RotatingModes, frequency_hz::Real, mode::Integer)
    wave = rotating.wave_numbers[mode]
    # 서 있는 좌표에서 exp(i(ω_s t + mθ)), ω_s = ω − mΩ이므로 물결의 빠르기는 −ω_s / m이다.
    return wave == 0 ? 0 : Int(sign((wave * rotating.speed_rad_s - 2 * pi * frequency_hz) / wave) * sign(rotating.speed_rad_s))
end

# 부분 공간에 처음 넣는 모드의 수는 구할 모드의 두 배에 이 수를 더한 값이다.
const EXTRA_ROTATING_MODES = 4
# 잔차가 만드는 ω의 상대 오차는 이 값의 제곱쯤이다.
const ROTATING_MODE_TOLERANCE = 1e-5
const MAX_ROTATING_ITERATIONS = 60
# 반올림 오차와 구별하는 커지는 빠르기의 문턱 (Ω와 |λ| 가운데 큰 값에 곱한다).
const GROWTH_RATIO = 1e-5
# 물결 수를 이 수까지 찾는다.
const MAX_WAVE_NUMBER = 8

"""
    component_factors(mass, factor) -> SparseMatrixCSC

질량 행렬 (절점 사이의 3 × 3 블록이 m_ab I)에서 블록을 m_ab `factor`로 바꾼 행렬. 자리는 그대로다.
"""
function component_factors(mass::SparseMatrixCSC, factor::AbstractMatrix)
    entries = nonzeros(mass)
    result = similar(entries)
    for column in axes(mass, 2)
        j = mod1(column, 3)
        first_column = column - j + 1
        for (entry, source) in zip(nzrange(mass, column), nzrange(mass, first_column))
            i = mod1(rowvals(mass)[entry], 3)
            result[entry] = factor[i, j] * entries[source - i + 1]
        end
    end
    return SparseMatrixCSC(size(mass)..., mass.colptr, rowvals(mass), result)
end

"""
    rotating_matrices(stiffness, mass, rotation) -> (강성, 코리올리 행렬)

물체와 함께 도는 좌표의 운동 방정식은 M ü + C u̇ + (K_T − Ω² M_⊥) u = 0이다. a는 축의 단위 벡터다.

    C v = 2 Ω ∫ ρ N (a × v) dV,   M_⊥ u = ∫ ρ N (u − (a · u) a) dV.

M_⊥는 물체가 축에서 멀어지면 원심력이 커지는 효과 (원심 연화), C는 코리올리 힘이다. C는 반대칭이라 일을 하지 않는다.
"""
function rotating_matrices(stiffness::SparseMatrixCSC, mass::SparseMatrixCSC, rotation::Rotation)
    ax, ay, az = rotation.axis
    axis = [ax, ay, az]
    cross_matrix = [0.0 -az ay; az 0.0 -ax; -ay ax 0.0]
    softening = component_factors(mass, Matrix{Float64}(I, 3, 3) - axis * transpose(axis))
    coriolis = component_factors(mass, 2 * rotation.speed_rad_s .* cross_matrix)
    return shifted_matrix(stiffness, softening, -rotation.speed_rad_s^2), coriolis
end

"""
    rotating_eigenpairs(solver, stiffness, coriolis, mass, mode_count, shift) -> (λ, φ, 반복 수)

(λ² M + λ C + K) φ = 0에서 |Im λ|가 작은 `mode_count`개. λ = σ + iω이고 φᴴ M φ = 1이다.

1. C를 뺀 문제 K φ = μ M φ의 가장 작은 모드들로 부분 공간 V를 만든다 (빠뜨린 모드가 없는지 센다).
2. V에 투영한 작은 문제를 푼다 (Rayleigh–Ritz).
3. 잔차 r = (λ² M + λ C + K) φ에서 (K + s M)⁻¹ r을 구해 V에 이어 붙인다. √(rᴴ (K + s M)⁻¹ r / φᴴ (K + s M) φ)가 $(ROTATING_MODE_TOLERANCE)보다 작아질 때까지 되풀이한다.

K는 임계 속도를 넘으면 음의 고윳값을 갖지만, 이동 s를 Ω²보다 크게 하면 K + s M은 양이다.
"""
function rotating_eigenpairs(solver::AbstractLinearSolver, stiffness, coriolis, mass, mode_count::Integer, shift::Real)
    first_count = min(2 * mode_count + EXTRA_ROTATING_MODES, size(mass, 1))
    still = smallest_eigenpairs(solver, stiffness, mass, _ -> first_count; shift=shift)
    factorization = factorize_stiffness(solver, shifted_matrix(stiffness, mass, shift))
    compact_mass, compact_coriolis = dropzeros(mass), dropzeros(coriolis)
    basis = still.vectors
    images = map(matrix -> matrix * basis, (compact_mass, compact_coriolis, stiffness))
    for iteration in 1:MAX_ROTATING_ITERATIONS
        values, combination = projected_rotating_modes(basis, images, mode_count)
        mass_part, coriolis_part, stiffness_part = map(image -> image * combination, images)
        residual = mass_part .* transpose(values .^ 2) .+ coriolis_part .* transpose(values) .+ stiffness_part
        correction = solve_factored(factorization, hcat(real(residual), imag(residual)))
        count = length(values)
        corrections = complex.(correction[:, 1:count], correction[:, (count + 1):end])
        vectors = basis * combination
        errors = map(1:count) do k
            energy = real(dot(vectors[:, k], stiffness_part[:, k] .+ shift .* mass_part[:, k]))
            return sqrt(abs(real(dot(residual[:, k], corrections[:, k]))) / energy)
        end
        rough = findall(>(ROTATING_MODE_TOLERANCE), errors)
        if isempty(rough)
            return values, vectors, still.iterations + iteration
        end
        fresh, mass_fresh = orthonormal_block(hcat(real(corrections[:, rough]), imag(corrections[:, rough])), basis, images[1], compact_mass)
        basis = hcat(basis, fresh)
        images = (hcat(images[1], mass_fresh), hcat(images[2], compact_coriolis * fresh), hcat(images[3], stiffness * fresh))
    end
    throw(ErrorException("the modes of the rotating body did not converge in $(MAX_ROTATING_ITERATIONS) steps"))
end

# 부분 공간 V (Vᵀ M V = I)에 투영한 문제 (λ² + λ Vᵀ C V + Vᵀ K V) z = 0. 1차식 두 개로 바꿔 푼다. λ는 √|VᵀKV|로 나눠 크기를 맞춘다.
function projected_rotating_modes(basis::Matrix{Float64}, images, mode_count::Integer)
    count = size(basis, 2)
    coriolis = transpose(basis) * images[2]
    stiffness = transpose(basis) * images[3]
    scale = sqrt(opnorm(stiffness, 1))
    linear = [zeros(count, count) Matrix{Float64}(I, count, count);
              -(stiffness + transpose(stiffness)) ./ (2 * scale^2) -(coriolis - transpose(coriolis)) ./ (2 * scale)]
    decomposition = eigen(linear)
    # 켤레 쌍은 Im λ > 0인 쪽만, 실수 쌍 ±σ (흔들리지 않고 벗어남)은 σ > 0인 쪽만 남긴다.
    chosen = filter(k -> imag(decomposition.values[k]) > 0 || (imag(decomposition.values[k]) == 0 && real(decomposition.values[k]) > 0),
                    eachindex(decomposition.values))
    chosen = first(sort(chosen; by=k -> (imag(decomposition.values[k]), -real(decomposition.values[k]))), mode_count)
    combination = complex(decomposition.vectors[1:count, chosen])
    return complex(scale .* decomposition.values[chosen]), combination ./ sqrt.(sum(abs2, combination; dims=1))
end

"""
    circumferential_waves(problem, rotation, mode) -> (물결 수 m, 몫)

모드의 원기둥 성분 (반지름, 둘레, 축 방향)을 축에서의 거리와 높이가 같은 고리마다 exp(imθ)로 나눈다.
운동 에너지 ∫ ρ |φ|² dV에서 가장 큰 몫을 갖는 m을 고른다.
"""
function circumferential_waves(problem::SolidProblem, rotation::Rotation, mode::AbstractVector{<:Complex})
    axis = rotation.axis
    start = abs(axis[1]) < 0.9 ? (1.0, 0.0, 0.0) : (0.0, 1.0, 0.0)
    across = unit_axis(sub3(start, scale3(axis, dot3(start, axis))))
    aside = cross3(axis, across)
    waves = -MAX_WAVE_NUMBER:MAX_WAVE_NUMBER
    size_m = problem.mesh.element_size_m
    sums = Dict{Tuple{Int, Int}, Matrix{ComplexF64}}()
    volumes = Dict{Tuple{Int, Int}, Float64}()
    total = 0.0
    for (position, rule) in enumerate(problem.rules)
        element = problem.mesh.active_elements[position]
        motion = element_displacement_matrix(mode, problem.element_dofs[position])
        for (reference, shape_values, weight_m3, is_physical) in zip(rule.reference_points, rule.shape_values, rule.weights_m3, rule.is_physical)
            if !is_physical
                continue
            end
            place = reference_to_physical(problem.mesh, element, reference)
            arm = axis_arm(axis, rotation.center, place)
            x, y = dot3(arm, across), dot3(arm, aside)
            angle = atan(y, x)
            u = transpose(motion) * shape_values
            ux, uy, uz = (sum(u[i] * direction[i] for i in 1:3) for direction in (across, aside, axis))
            cosine, sine = cos(angle), sin(angle)
            parts = (cosine * ux + sine * uy, cosine * uy - sine * ux, uz)
            ring = (floor(Int, hypot(x, y) / size_m), floor(Int, dot3(sub3(place, rotation.center), axis) / size_m))
            ring_sums = get!(() -> zeros(ComplexF64, 3, length(waves)), sums, ring)
            volumes[ring] = get(volumes, ring, 0.0) + weight_m3
            total += weight_m3 * sum(abs2, parts)
            for (column, wave) in enumerate(waves), i in 1:3
                ring_sums[i, column] += weight_m3 * parts[i] * cis(-wave * angle)
            end
        end
    end
    shares = [sum(sum(abs2, view(ring_sums, :, column)) / volumes[ring] for (ring, ring_sums) in sums) / total for column in eachindex(waves)]
    # 고리에 적분점이 4개뿐이면 m과 m ± 4를 구별하지 못한다. 그때는 작은 물결 수를 고른다.
    largest = maximum(shares)
    candidates = findall(>=(0.999 * largest), shares)
    column = argmin(k -> abs(waves[k]), candidates)
    return waves[column], shares[column]
end

# 도는 물체의 고유 진동. `stiffness`는 원심력을 받은 상태의 접선 강성이다.
function solve_rotating_modes(problem::SolidProblem, rotation::Rotation, stiffness, mass, free_map, mode_count, unit, solver)
    speed = rotation.speed_rad_s
    rotating_stiffness, coriolis = rotating_matrices(stiffness, mass, rotation)
    values, vectors, iterations = try
        rotating_eigenpairs(solver, rotating_stiffness, coriolis, mass, mode_count, speed^2 + EIGEN_SHIFT_RATIO * unit)
    catch failure
        if failure isa DomainError
            throw(ArgumentError(BUCKLED_STATE_MESSAGE))
        end
        rethrow()
    end
    mass_kg, effective_fraction = effective_masses(mass, vectors)
    modes = free_map === nothing ? vectors : free_map * vectors
    modal_masses_kg = ones(length(values))
    for (column, mode) in enumerate(eachcol(modes))
        amplitude, _ = largest_physical_displacement(problem, mode)
        # 실수부가 가장 커지는 위상으로 돌린다.
        mode .*= cis(-angle(sum(abs2.(mode) .* cis.(2 .* angle.(mode)))) / 2) / amplitude
        modal_masses_kg[column] = 1 / amplitude^2
    end
    waves = [circumferential_waves(problem, rotation, mode) for mode in eachcol(modes)]
    growth = [abs(real(value)) > GROWTH_RATIO * max(abs(value), abs(speed)) ? real(value) : 0.0 for value in values]
    standing_hz = [abs(imag(value) - first(wave) * speed) / (2 * pi) for (value, wave) in zip(values, waves)]
    rotating = RotatingModes(speed, imag(modes), growth, first.(waves), last.(waves), standing_hz)
    return ModalResult(problem, imag.(values) ./ (2 * pi), real(modes), modal_masses_kg, effective_fraction, mass_kg, 0, iterations, rotating)
end
