# 불규칙한 바닥 진동의 응답: 가속도의 세기 (파워 스펙트럼 밀도)를 주파수마다 받아, 변위와 응력의 1σ와 스펙트럼의 모멘트를 구한다.
# 한 진동수의 응답 (`HarmonicResult`)을 세기로 곱해 진동수로 적분한다.

"""
    AccelerationSpectrum(frequencies_hz, densities)

바닥 가속도의 한쪽 파워 스펙트럼 밀도 ((m/s²)²/Hz). 적은 점 사이는 두 축이 모두 로그인 직선이고, 범위 밖은 0이다.
"""
struct AccelerationSpectrum
    frequencies_hz::Vector{Float64}
    densities::Vector{Float64}

    function AccelerationSpectrum(frequencies_hz, densities)
        if length(frequencies_hz) != length(densities) || length(densities) < 2
            throw(ArgumentError("an acceleration spectrum needs at least two [frequency, density] points"))
        elseif frequencies_hz[1] <= 0 || any(<=(0), diff(frequencies_hz))
            throw(ArgumentError("spectrum frequencies must be positive and increasing, got $(frequencies_hz)"))
        elseif any(density -> !isfinite(density) || density <= 0, densities)
            throw(ArgumentError("spectrum densities must be positive, got $(densities)"))
        end
        return new(collect(Float64, frequencies_hz), collect(Float64, densities))
    end
end

# 점 `k`와 `k + 1` 사이의 기울기: G ∝ f^기울기
log_slope(spectrum::AccelerationSpectrum, k) =
    log(spectrum.densities[k + 1] / spectrum.densities[k]) / log(spectrum.frequencies_hz[k + 1] / spectrum.frequencies_hz[k])

"""
    density_at(spectrum, frequency_hz) -> Float64
"""
function density_at(spectrum::AccelerationSpectrum, frequency_hz::Real)
    frequencies = spectrum.frequencies_hz
    if frequency_hz < frequencies[1] || frequency_hz > frequencies[end]
        return 0.0
    end
    k = clamp(searchsortedlast(frequencies, frequency_hz), 1, length(frequencies) - 1)
    return spectrum.densities[k] * (frequency_hz / frequencies[k])^log_slope(spectrum, k)
end

"""
    rms_acceleration(spectrum) -> Float64

스펙트럼 전체의 1σ 가속도 (m/s²). 구간마다 식으로 적분한다.
"""
function rms_acceleration(spectrum::AccelerationSpectrum)
    total = sum(1:(length(spectrum.frequencies_hz) - 1)) do k
        first_hz, last_hz, density, slope = spectrum.frequencies_hz[k], spectrum.frequencies_hz[k + 1], spectrum.densities[k], log_slope(spectrum, k)
        return abs(slope + 1) < 1e-9 ? density * first_hz * log(last_hz / first_hz) :
               density * first_hz / (slope + 1) * ((last_hz / first_hz)^(slope + 1) - 1)
    end
    return sqrt(total)
end

"""
    RandomResponse

- `unit_response`: 바닥 가속도의 크기가 1 m/s²일 때의 응답 (`HarmonicResult`).
- `direction`: 흔드는 방향 (단위 벡터).
- `spectrum`: 바닥 가속도의 세기.
- `fields`: 움직임을 나눈 모양. 행이 모양, 열이 절점 자유도다. 모양 j의 시간에 따른 크기를 y_j라 하면 u = Σ_j y_j `fields[j, :]`이다.
- `moments`: y의 모멘트 행렬 Mₙ = ∫ fⁿ Re(y yᴴ) df, n = 0, 1, 2, 4.
- `turn`: 모드의 크기를 y로 바꾸는 행렬 (`shape_motions`).
- `residual_energy_j`: 넣지 않은 높은 모드의 몫을 맞추는 변형 에너지 (`scaled_motions`).
- `surface_points`: 부품마다, 요소마다의 표면 점. 응력을 여러 가지로 재므로 한 번 찾은 점을 다시 쓴다.

조립품이면 `P`가 `SolidAssembly`다. 응력은 부품마다 `part_response(response, 번호)`로 잰다.
"""
struct RandomResponse{P <: SolidSystem}
    unit_response::HarmonicResult{P}
    direction::Point3
    spectrum::AccelerationSpectrum
    fields::Matrix{Float64}
    moments::NTuple{4, Matrix{Float64}}
    turn::Matrix{Float64}
    residual_energy_j::Float64
    surface_points::Vector{ElementSurfacePoints}
end

solved_problem(response::RandomResponse) = response.unit_response.modal.problem

const MOMENT_ORDERS = (0, 1, 2, 4)
# 버린 모양이 만드는 제곱 평균의 비율.
const DROPPED_SHAPE_SHARE = 1e-10

"""
    solve_random(problem, direction, spectrum; damping_ratio, loaded_state=nothing, coarse=nothing) -> RandomResponse

고정한 자리를 `direction`으로 불규칙하게 흔들 때의 응답. `loaded_state`와 `coarse`는 `solve_harmonic`과 같다 (`coarse`는 `RandomResponse`).

진동수 f의 단위 응답을 모드 K+1개로 적는다: u(f) = Σ_k q_k(f) ψ_k. ψ_0은 넣지 않은 높은 모드의 몫 (정적 해에서 모드의 몫을 뺀 것)이다.
변위와 응력은 q에 선형이므로 C_n = ∫ fⁿ Re(q qᴴ) G df만 알면 어느 자리의 1σ든 구한다. 모드끼리의 상관이 그대로 들어간다.
"""
function solve_random(problem::SolidProblem, direction, spectrum::AccelerationSpectrum; damping_ratio::Real,
                      loaded_state::Union{Nothing, SolidSolution}=nothing, coarse::Union{Nothing, RandomResponse}=nothing)
    length_of = norm(collect(direction))
    if length_of <= 0
        throw(ArgumentError("the shaking direction must not be zero"))
    end
    unit = point3(collect(direction) ./ length_of)
    if any(!=(0), problem.external_force)
        throw(ArgumentError("solve_random shakes the supports only; give steady loads through loaded_state"))
    end
    response = solve_harmonic(problem, (spectrum.frequencies_hz[1], spectrum.frequencies_hz[end]); damping_ratio=damping_ratio,
                              base_acceleration_m_s2=unit, loaded_state=loaded_state, coarse=coarse === nothing ? nothing : coarse.unit_response)
    return random_response(response, unit, spectrum)
end

"""
    random_response(unit_response, direction, spectrum) -> RandomResponse

크기가 1인 하중의 응답에 세기를 준다. 하중이 바닥의 흔들림이 아니라 힘이면 `spectrum`은 그 힘의 배수의 세기 (1/Hz)다.
`unit_response`는 부품 하나의 응답이거나 조립품의 응답이다.
"""
function random_response(response::HarmonicResult, direction::Point3, spectrum::AccelerationSpectrum;
                         surface_points::Vector{ElementSurfacePoints}=[no_surface_points(part.mesh) for part in system_problems(response.modal.problem)],
                         residual_energy_j::Union{Nothing, Real}=nothing)
    modal = response.modal
    stiffnesses = (2 * pi .* modal.frequencies_hz) .^ 2 .* modal.modal_masses_kg
    residual = response.static_displacement .- modal.modes * (response.modal_loads_n ./ stiffnesses)
    residual_energy = residual_energy_j === nothing ? residual_energy_of(response, residual, direction, stiffnesses) : Float64(residual_energy_j)
    covariances = [zeros(length(stiffnesses) + 1, length(stiffnesses) + 1) for _ in MOMENT_ORDERS]
    frequencies_hz, weights = spectrum_quadrature(spectrum, modal.frequencies_hz, response.damping_ratio)
    motions = reduce(hcat, [scaled_motions(response, residual_energy, frequency_hz) for frequency_hz in frequencies_hz])
    for (covariance, order) in zip(covariances, MOMENT_ORDERS)
        scaled = motions .* transpose(sqrt.(weights .* frequencies_hz .^ order))
        covariance .= real(scaled) * transpose(real(scaled)) .+ imag(scaled) * transpose(imag(scaled))
    end
    # 거의 흔들리지 않는 모양은 버린다. 모양을 1 J의 변형 에너지로 맞췄으므로 크기를 서로 견줄 수 있다.
    shapes = eigen(Symmetric(sum(covariance ./ tr(covariance) for covariance in covariances)))
    dropped = cumsum(max.(shapes.values, 0.0)) ./ sum(shapes.values)
    turn = shapes.vectors[:, dropped .> DROPPED_SHAPE_SHARE]
    scales = [1 / sqrt(residual_energy); 1 ./ sqrt.(stiffnesses)]
    fields = transpose(hcat(residual, modal.modes) * (scales .* turn))
    return RandomResponse(response, direction, spectrum, Matrix(fields), Tuple(transpose(turn) * covariance * turn for covariance in covariances), turn, residual_energy, surface_points)
end

# 넣지 않은 높은 모드의 몫이 가진 변형 에너지. 모양의 크기를 맞출 때만 쓴다.
function residual_energy_of(response::HarmonicResult, residual, direction::Point3, stiffnesses)
    problem, free_map = response.modal.problem, free_dof_map(response.modal.problem)
    energy = dot(free_map === nothing ? residual : residual[free_dofs(problem)], shaking_force(problem, direction, free_map))
    return energy > 0 ? energy : maximum(abs2.(response.modal_loads_n) ./ stiffnesses)
end

"""
    part_response(response, number) -> RandomResponse{SolidProblem}

조립품의 응답에서 부품 `number`의 몫만 담은 응답. 모양마다의 크기 (`moments`, `turn`)는 조립품 전체의 것 그대로다.
"""
part_response(response::RandomResponse{SolidAssembly}, number::Integer) =
    RandomResponse(part_response(response.unit_response, number), response.direction, response.spectrum, response.fields[:, part_dof_ranges(solved_problem(response))[number]],
                   response.moments, response.turn, response.residual_energy_j, response.surface_points[number:number])

# 변형 에너지로 맞춘 모드의 크기. 첫째는 넣지 않은 모드의 몫이라 진동수에 따라 바뀌지 않는다.
function scaled_motions(response::HarmonicResult, residual_energy, frequency_hz)
    omega = 2 * pi * frequency_hz
    motions = map(response.modal.frequencies_hz, response.modal_loads_n, response.modal.modal_masses_kg) do natural_hz, load_n, mass_kg
        natural = 2 * pi * natural_hz
        return natural * load_n / sqrt(mass_kg) / complex(natural^2 - omega^2, 2 * response.damping_ratio * natural * omega)
    end
    return [complex(sqrt(residual_energy)); motions]
end

"""
    shape_motions(response, frequency_hz) -> Vector{ComplexF64}

바닥이 1 m/s²로 흔들릴 때 모양 (`fields`)마다의 복소 크기.
"""
shape_motions(response::RandomResponse, frequency_hz::Real) = transpose(response.turn) * scaled_motions(response.unit_response, response.residual_energy_j, frequency_hz)

# 공진 둘레의 구간을 나누는 자리: f_k (1 ± ζ t). 봉우리는 t = 1에서 절반이 된다.
const RESONANCE_GRADES = (0.0, 0.5, 1.0, 1.75, 3.0, 5.0, 9.0, 16.0, 30.0, 60.0)
const LARGEST_FREQUENCY_STEP = 1.1

# 세기 × 응답을 적분하는 진동수와 가중값 (세기를 곱한 값). 공진의 봉우리마다 촘촘히 나눈 구간에 가우스 점 3개를 놓는다.
function spectrum_quadrature(spectrum::AccelerationSpectrum, natural_hz, damping_ratio)
    first_hz, last_hz = spectrum.frequencies_hz[1], spectrum.frequencies_hz[end]
    edges = [spectrum.frequencies_hz; [natural * (1 + side * damping_ratio * grade) for natural in natural_hz for grade in RESONANCE_GRADES for side in (-1, 1)]]
    even_count = ceil(Int, log(last_hz / first_hz) / log(LARGEST_FREQUENCY_STEP))
    append!(edges, first_hz .* (last_hz / first_hz) .^ range(0, 1; length=even_count + 1))
    edges = sort!(unique(filter(edge -> first_hz <= edge <= last_hz, edges)))
    frequencies_hz, weights = Float64[], Float64[]
    for (lower, upper) in zip(edges[1:(end - 1)], edges[2:end]), (place, weight) in ((-sqrt(0.6), 5 / 9), (0.0, 8 / 9), (sqrt(0.6), 5 / 9))
        frequency_hz = (lower + upper) / 2 + place * (upper - lower) / 2
        push!(frequencies_hz, frequency_hz)
        push!(weights, weight * (upper - lower) / 2 * density_at(spectrum, frequency_hz))
    end
    return frequencies_hz, weights
end

"""
    rms_displacements(response) -> Vector{Float64}

절점 자유도마다의 1σ 변위 (m). 바닥에 대한 상대 변위다.
"""
rms_displacements(response::RandomResponse) = [sqrt(max(dot(field, response.moments[1], field), 0.0)) for field in eachcol(response.fields)]

"""
    RandomStress(moments, mean_pa, steady_pa)

한 자리의 응력.

- `moments`: 등가 von Mises 응력 (Preumont, Piéfort 1994)의 모멘트 (Pa²·Hzⁿ). 1σ는 von Mises 응력의 제곱 평균과 같다.
- `mean_pa`: 피로에서 평균 응력으로 볼 일정한 응력 (`mean_stress`).
- `steady_pa`: 일정한 하중의 von Mises 응력.
"""
struct RandomStress
    moments::SpectralMoments
    mean_pa::Float64
    steady_pa::Float64
end

# 불규칙한 진동의 최대 값으로 보는 1σ의 배수. 정규 분포면 이보다 큰 순간은 전체 시간의 0.27%다.
const PEAK_SIGMA_COUNT = 3.0

rms_stress(stress::RandomStress) = rms_of(stress.moments)
# 일정한 응력과 흔들리는 응력의 방향이 같다고 보고 더한다. 실제 값은 이보다 클 수 없다 (삼각 부등식).
peak_stress(stress::RandomStress) = stress.steady_pa + PEAK_SIGMA_COUNT * rms_stress(stress)

# 피로에 나쁜 정도. 평균 응력의 영향은 가장 큰 되풀이 (3σ)의 크기에서 잰 비율로 넣는다.
function random_harm(sensitivity; slope::Integer=HARM_SLOPE)
    return function (stress::RandomStress)
        amplitude_pa = PEAK_SIGMA_COUNT * rms_stress(stress)
        growth = stress.mean_pa <= 0 || amplitude_pa <= 0 ? 1.0 : equivalent_amplitude(sensitivity, amplitude_pa, stress.mean_pa) / amplitude_pa
        return harmful_stress(stress.moments; slope=slope) * growth
    end
end

# 모양마다의 변형 기울기 [모양, i, j].
function shape_gradients(fields::Matrix{Float64}, dofs, gradients)
    count = size(fields, 1)
    found = zeros(count, 3, 3)
    @inbounds for axis in 1:3, i in 1:3, node in axes(gradients, 1)
        dof, slope = dofs[3 * (node - 1) + i], gradients[node, axis]
        @simd for shape in 1:count
            found[shape, i, axis] += fields[shape, dof] * slope
        end
    end
    return found
end

# 모양마다의 응력을 여섯 수로 적는다. 여섯 수의 제곱의 합이 von Mises 응력의 제곱이다.
function stress_rows(material::LinearElastic, slopes::Array{Float64, 3}, steady_gradient)
    rows = zeros(size(slopes, 1), 6)
    twice_shear = 2 * material.shear_modulus_pa
    for shape in axes(slopes, 1)
        slope(i, j) = @inbounds slopes[shape, i, j] + (steady_gradient === nothing ? 0.0 :
                                steady_gradient[1, i] * slopes[shape, 1, j] + steady_gradient[2, i] * slopes[shape, 2, j] + steady_gradient[3, i] * slopes[shape, 3, j])
        xx, yy, zz = slope(1, 1), slope(2, 2), slope(3, 3)
        middle = (xx + yy + zz) / 3
        for (column, value) in enumerate((xx - middle, yy - middle, zz - middle))
            rows[shape, column] = sqrt(1.5) * twice_shear * value
        end
        for (column, (i, j)) in enumerate(((1, 2), (2, 3), (1, 3)))
            rows[shape, 3 + column] = sqrt(3) * twice_shear * (slope(i, j) + slope(j, i)) / 2
        end
    end
    return rows
end

squared_mean(rows, moment) = max(sum(dot(row, moment, row) for row in eachcol(rows)), 0.0)

# 요소 하나의 한 자리에서 잰 응력. `steady_gradient`는 일정한 하중의 변위 기울기다 (없으면 `nothing`).
function random_stress(response::RandomResponse, dofs, gradients, steady_gradient)
    material, state = solved_problem(response).material, response.unit_response.loaded_state
    rows = stress_rows(material, shape_gradients(response.fields, dofs, gradients), steady_gradient)
    moments = SpectralMoments(map(moment -> squared_mean(rows, moment), response.moments)...)
    if steady_gradient === nothing
        return RandomStress(moments, 0.0, 0.0)
    end
    steady = second_piola_stress(material, strain_measure(steady_gradient, state.nonlinear))
    return RandomStress(moments, mean_stress(steady), von_mises_stress(steady))
end

"""
    sample_random_stress(response, sampler, point, normal) -> (변위, RandomStress, 여섯 응력, 1σ 변위) 또는 nothing

표면의 점에서 잰 값. 변위는 가장 크게 흔들리는 모양의 변위 (m)다 (1σ 크기). 여섯 응력은 모양마다의 응력이다 (`stress_density_at`).
1σ 변위는 모든 모양을 더한 크기 (m)다.
"""
function sample_random_stress(response::RandomResponse, sampler::SurfaceSampler, point::Point3, normal::Point3)
    problem, state = solved_problem(response), response.unit_response.loaded_state
    position = surface_position(sampler, point, normal)
    if position == 0
        return nothing
    end
    source = haskey(sampler.sources, position) ? nearest_source(problem.mesh, sampler.sources[position], point) : position
    dofs, gradients = problem.element_dofs[source], shape_at(problem.mesh, source, point)[2]
    steady_gradient = state === nothing ? nothing : displacement_gradient(element_displacement_matrix(state.u, dofs), gradients)
    values = shape_at(problem.mesh, position, point)[1]
    moved = transpose(element_displacement_matrix(sampler.solution.u, problem.element_dofs[position])) * values
    rows = stress_rows(problem.material, shape_gradients(response.fields, dofs, gradients), steady_gradient)
    return (moved[1], moved[2], moved[3]), random_stress(response, dofs, gradients, steady_gradient), rows, rms_displacement_at(response, problem.element_dofs[position], values)
end

# 요소 안의 한 자리에서 세 방향을 합친 1σ 변위 (m). `values`는 절점마다의 모양 함수다.
function rms_displacement_at(response::RandomResponse, dofs, values)
    total = sum(1:3) do axis
        sizes = view(response.fields, :, dofs[axis:3:end]) * values
        return dot(sizes, response.moments[1], sizes)
    end
    return sqrt(max(total, 0.0))
end

"""
    random_sampler(response, motion=main_motion(response)) -> SurfaceSampler

`sample_random_stress`가 쓰는 도구. 변위로 가장 크게 흔들리는 모양을 담는다. 조립품을 함께 그릴 때는 전체의 `main_motion`에서 그 부품의 몫을 준다.
"""
random_sampler(response::RandomResponse{SolidProblem}, motion::AbstractVector=main_motion(response)) =
    SurfaceSampler(SolidSolution(solved_problem(response), collect(motion), false, 1, 1))

# 가장 크게 흔들리는 모양의 1σ 변위.
function main_motion(response::RandomResponse)
    parts = eigen(Symmetric(response.moments[1]))
    # 변위가 큰 모양을 고른다. 변형 에너지가 커도 변위는 작을 수 있다.
    motions = [sqrt(max(value, 0.0)) .* (transpose(response.fields) * vector) for (value, vector) in zip(parts.values, eachcol(parts.vectors))]
    return argmax(motion -> maximum(abs, motion), motions)
end

"""
    stress_density_at(response, rows, frequency_hz) -> Float64

`sample_random_stress`가 준 여섯 응력 `rows`의 자리에서 등가 von Mises 응력의 세기 (Pa²/Hz).
"""
stress_density_at(response::RandomResponse, rows, frequency_hz::Real) =
    sum(abs2, transpose(rows) * shape_motions(response, frequency_hz)) * density_at(response.spectrum, frequency_hz)

"""
    MeasuredRandom(response, measure)

`measure(RandomStress)`가 큰 자리를 찾는 응답.
"""
struct MeasuredRandom{F}
    response::RandomResponse{SolidProblem}
    measure::F
end

solved_problem(result::MeasuredRandom) = solved_problem(result.response)

# `smallest_fraction`: 최대값만 찾으면 크게 주어 볼 요소를 줄인다.
function element_stress_peaks(result::MeasuredRandom, exclusion::Union{Nothing, StressExclusion}=nothing; smallest_fraction::Real=REFINED_STRESS_FRACTION)
    response, problem = result.response, solved_problem(result)
    state = response.unit_response.loaded_state
    function stress_at(position, gradients, _)
        dofs = problem.element_dofs[position]
        steady_gradient = state === nothing ? nothing : displacement_gradient(element_displacement_matrix(state.u, dofs), gradients)
        return result.measure(random_stress(response, dofs, gradients, steady_gradient))
    end
    return element_stress_peaks(problem, stress_at, exclusion; surface_points=only(response.surface_points), smallest_fraction=smallest_fraction)
end

element_stress_peaks(response::RandomResponse, exclusion::Union{Nothing, StressExclusion}=nothing) = element_stress_peaks(MeasuredRandom(response, rms_stress), exclusion)
