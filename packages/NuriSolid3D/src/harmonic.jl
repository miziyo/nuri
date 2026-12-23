# 흔들리는 하중에 대한 응답: 하중 Re(F e^{iωt}) 또는 바닥 가속도 Re(a e^{iωt})를 오래 받은 구조의 변위와 응력.
# 고유 진동 모드를 더해서 구하고, 넣지 않은 높은 모드의 몫은 정적 해로 채운다.

"""
    HarmonicResult

- `modal`: 쓴 고유 진동 모드 (`ModalResult`).
- `damping_ratio`: 감쇠비 ζ (모든 모드에 같다).
- `static_displacement`: 하중을 천천히 줄 때의 변위 u_s (절점 자유도).
- `modal_loads_n`: 모드마다 하중의 몫 p_k = φ_kᵀ F (N).
- `frequencies_hz`: 응답을 구한 진동수 (Hz), 작은 것부터.
- `displacement_amplitudes_m`: 진동수마다 형상 안 절점의 가장 큰 변위 크기 (m).
"""
struct HarmonicResult{S <: SolidSystem}
    modal::ModalResult{S}
    damping_ratio::Float64
    static_displacement::Vector{Float64}
    modal_loads_n::Vector{Float64}
    frequencies_hz::Vector{Float64}
    displacement_amplitudes_m::Vector{Float64}
end

# 구할 진동수의 이 배수까지 모드를 넣는다. 그 위의 모드는 거의 정적으로 따라가므로 정적 해로 충분하다.
const MODE_RANGE_FACTOR = 3.0
const MAX_MODE_COUNT = 200
# 공진 하나 둘레에서 보는 자리: f_k (1 + ζ t). 공진 봉우리의 반폭이 f_k ζ다.
const RESONANCE_OFFSETS = (-16.0, -8.0, -4.0, -2.0, -1.0, -0.5, 0.0, 0.5, 1.0, 2.0, 4.0, 8.0, 16.0)
const EVEN_FREQUENCY_COUNT = 60

"""
    solve_harmonic(problem, frequency_range_hz; damping_ratio, base_acceleration_m_s2=(0,0,0), solver=MultifrontalLDLT())
        -> HarmonicResult

`problem`은 부품 하나 (`SolidProblem`) 또는 이은 부품들 (`SolidAssembly`)이다. 그 하중 (면 하중과 중력)을 크기로 보고, 진동수 범위 (f₁, f₂)에서 같은 박자로 흔들 때의 응답을 구한다.
`base_acceleration_m_s2`는 고정한 자리를 함께 흔드는 가속도의 크기다. 이때 변위는 바닥에 대한 상대 변위다.

운동 방정식 M ü + C u̇ + K u = F e^{iωt}의 답을 모드로 나눈다 (φ_kᵀ C φ_k = 2 ζ ω_k m_k):

    u(ω) = u_s + Σ_k φ_k (p_k / m_k) [1 / (ω_k² − ω² + 2 i ζ ω_k ω) − 1 / ω_k²],   K u_s = F.

모드는 $(MODE_RANGE_FACTOR) f₂까지 넣는다. 바닥이 흔들리면 F = −M r a (r은 모든 절점이 함께 움직이는 벡터)다.
"""
function solve_harmonic(problem::SolidSystem, frequency_range_hz; damping_ratio::Real,
                        base_acceleration_m_s2=(0.0, 0.0, 0.0), solver::AbstractLinearSolver=MultifrontalLDLT())
    first_hz, last_hz = Float64.(frequency_range_hz)
    if first_hz < 0 || last_hz <= first_hz
        throw(ArgumentError("frequency range must satisfy 0 <= f1 < f2, got $(frequency_range_hz)"))
    end
    if damping_ratio <= 0 || damping_ratio >= 1
        throw(ArgumentError("damping_ratio must be between 0 and 1, got $(damping_ratio)"))
    end
    if any(support -> any(!=(0), support.displacement_m), Iterators.flatten(part.supports for part in system_problems(problem)))
        throw(ArgumentError("harmonic analysis needs supports with zero displacement; use the base acceleration to shake them"))
    end
    modal = modes_up_to(problem, MODE_RANGE_FACTOR * last_hz, solver)
    if modal.rigid_mode_count > 0
        throw(ArgumentError("harmonic analysis needs supports that stop all rigid body motion ($(modal.rigid_mode_count) rigid modes found)"))
    end

    free_map = free_dof_map(problem)
    to_free(vector) = free_map === nothing ? vector : transpose(free_map) * vector
    acceleration = point3(base_acceleration_m_s2)
    force = to_free(external_force(problem))
    if any(!=(0), acceleration)
        motion = [acceleration[mod1(dof, 3)] for dof in eachindex(force)]
        force = force .- assemble_mass(problem) * motion
    end
    if all(iszero, force)
        throw(ArgumentError("harmonic analysis needs a load or a base acceleration"))
    end
    stiffness = free_stiffness(problem, zeros(dof_count(problem)), false, free_map)
    free_static = solve_factored(factorize_stiffness(solver, stiffness), force)
    static_displacement = free_map === nothing ? free_static : free_map * free_static
    free_modes = free_map === nothing ? modal.modes : modal.modes[free_dofs(problem), :]
    modal_loads_n = transpose(free_modes) * force

    frequencies_hz = response_frequencies(first_hz, last_hz, modal.frequencies_hz, damping_ratio)
    result = HarmonicResult(modal, damping_ratio, static_displacement, modal_loads_n, frequencies_hz, Float64[])
    append!(result.displacement_amplitudes_m, nodal_amplitudes(result))
    return result
end

# 가장 높은 진동수가 `top_hz`를 넘을 때까지 모드 수를 늘린다.
function modes_up_to(problem, top_hz, solver)
    mode_count = 6
    while true
        modal = solve_modes(problem; mode_count=mode_count, solver=solver)
        if modal.rigid_mode_count > 0 || modal.frequencies_hz[end] >= top_hz || mode_count >= MAX_MODE_COUNT ||
           length(modal.frequencies_hz) < mode_count
            return modal
        end
        mode_count = min(2 * mode_count, MAX_MODE_COUNT)
    end
end

# 고른 간격의 진동수에 공진 둘레의 촘촘한 진동수를 더한다.
function response_frequencies(first_hz, last_hz, natural_hz, damping_ratio)
    frequencies = collect(range(first_hz, last_hz; length=EVEN_FREQUENCY_COUNT))
    for natural in natural_hz, offset in RESONANCE_OFFSETS
        push!(frequencies, natural * (1 + damping_ratio * offset))
    end
    return sort!(unique(filter(frequency -> first_hz <= frequency <= last_hz, frequencies)))
end

# 모드마다 곱하는 복소수 (p_k / m_k) [1 / (ω_k² − ω² + 2 i ζ ω_k ω) − 1 / ω_k²]
function modal_factors(result::HarmonicResult, frequency_hz::Real)
    omega = 2 * pi * frequency_hz
    return map(result.modal.frequencies_hz, result.modal_loads_n, result.modal.modal_masses_kg) do natural_hz, load_n, mass_kg
        natural = 2 * pi * natural_hz
        load_n / mass_kg * (1 / complex(natural^2 - omega^2, 2 * result.damping_ratio * natural * omega) - 1 / natural^2)
    end
end

"""
    vibration_at(result, frequency_hz) -> Vector{ComplexF64}

진동수 `frequency_hz`에서 절점 자유도의 복소 변위 u. 시간에 따른 변위는 Re(u e^{iωt})다.
"""
vibration_at(result::HarmonicResult, frequency_hz::Real) =
    result.static_displacement .+ result.modal.modes * modal_factors(result, frequency_hz)

"""
    vibration_at(result, frequency_hz, point) -> NTuple{3, ComplexF64}

점 `point`의 복소 변위 (m). 조립품이면 그 점이 든 부품의 변위다.
"""
vibration_at(result::HarmonicResult, frequency_hz::Real, point) = only(vibrations_at_point(result, [frequency_hz], point))

function vibrations_at_point(result::HarmonicResult, frequencies_hz, point)
    problem, dofs = part_at(result.modal.problem, point)
    value_of(u) = displacement_at(SolidSolution(problem, u[dofs], false, 1, 1), point)
    static_value = value_of(result.static_displacement)
    mode_values = [value_of(result.modal.modes[:, mode]) for mode in axes(result.modal.modes, 2)]
    return map(frequencies_hz) do frequency_hz
        factors = modal_factors(result, frequency_hz)
        return ntuple(i -> complex(static_value[i]) + sum(factor * value[i] for (factor, value) in zip(factors, mode_values)), 3)
    end
end

# 진동수마다 형상 안 절점의 가장 큰 변위 크기. 부품이 절점 사이에 들어가 안쪽 절점이 없으면 그 부품은 적분점에서 찾는다.
function nodal_amplitudes(result::HarmonicResult)
    parts = collect(zip(system_problems(result.modal.problem), part_dof_ranges(result.modal.problem)))
    nodes_of = [physical_nodes(part.mesh) for (part, _) in parts]
    dofs = [first(range) - 1 + 3 * (node - 1) + i for ((_, range), nodes) in zip(parts, nodes_of) for node in nodes for i in 1:3]
    static_values = result.static_displacement[dofs]
    mode_values = result.modal.modes[dofs, :]
    amplitudes = zeros(length(result.frequencies_hz))
    Threads.@threads for index in eachindex(amplitudes)
        values = static_values .+ mode_values * modal_factors(result, result.frequencies_hz[index])
        amplitudes[index] = maximum(k -> vector_amplitude(values[k], values[k + 1], values[k + 2]), 1:3:length(values); init=0.0)
    end
    for ((part, range), nodes) in zip(parts, nodes_of)
        if isempty(nodes)
            part_amplitudes = [largest_physical_displacement(part, vibration_at(result, frequency_hz)[range])[1] for frequency_hz in result.frequencies_hz]
            amplitudes .= max.(amplitudes, part_amplitudes)
        end
    end
    return amplitudes
end

# 형상 안 (표면 포함)의 절점. 안 요소의 절점은 거리를 재지 않는다.
function physical_nodes(mesh::SolidMesh)
    is_inside = falses(mesh.node_count)
    is_cut_node = falses(mesh.node_count)
    for element in mesh.active_elements
        target = mesh.state[element] == :inside ? is_inside : is_cut_node
        target[element_nodes(mesh, element)] .= true
    end
    coordinates = node_coordinates(mesh)
    unknown = findall(is_cut_node .& .~is_inside)
    # 스레드마다 다른 자리에 쓰도록 비트 배열이 아닌 배열에 받는다.
    distances = zeros(length(unknown))
    Threads.@threads for index in eachindex(unknown)
        node = unknown[index]
        distances[index] = signed_distance(mesh.shape, (coordinates[node, 1], coordinates[node, 2], coordinates[node, 3]))
    end
    is_inside[unknown[distances .<= 1e-9 * mesh.element_size_m]] .= true
    return findall(is_inside)
end

# 응력을 확인하는 봉우리의 수.
const STRESS_PEAK_COUNT = 5

"""
    largest_vibration_stress(result) -> (stress_pa, point, frequency_hz)

진동수 범위 안에서 한 주기의 최대 von Mises 응력이 가장 큰 값, 자리, 진동수.
변형 에너지가 큰 봉우리 $(STRESS_PEAK_COUNT)개까지 응력을 재서 가장 큰 것을 고른다. 응력은 변위보다 높은 진동수에서 클 수 있기 때문이다.
"""
function largest_vibration_stress(result::HarmonicResult)
    problem = result.modal.problem
    frequencies = result.frequencies_hz
    natural = 2 * pi .* result.modal.frequencies_hz
    # 흔들리는 모드의 변형 에너지 Σ_k ½ ω_k² m_k |q_k|². q_k는 정적 몫까지 더한 모드의 크기다.
    energies = map(frequencies) do frequency_hz
        amplitudes = modal_factors(result, frequency_hz) .+ result.modal_loads_n ./ (result.modal.modal_masses_kg .* natural .^ 2)
        return sum(natural .^ 2 .* result.modal.modal_masses_kg .* abs2.(amplitudes)) / 2
    end
    is_peak(k) = (k == 1 || energies[k] >= energies[k - 1]) && (k == length(energies) || energies[k] >= energies[k + 1])
    peaks = sort!(filter(is_peak, eachindex(energies)); by=k -> energies[k], rev=true)
    candidates = map(first(peaks, STRESS_PEAK_COUNT)) do k
        u = vibration_at(result, frequencies[k])
        stress_pa, point = argmax(first, [largest_amplitude_stress(part, u[range])
                                          for (part, range) in zip(system_problems(problem), part_dof_ranges(problem))])
        return stress_pa, point, frequencies[k]
    end
    return argmax(first, candidates)
end

# 복소 변위 u가 만드는, 한 주기의 최대 von Mises 응력이 가장 큰 값과 자리.
function largest_amplitude_stress(problem::SolidProblem, u::AbstractVector)
    displacements = [element_displacement_matrix(u, dofs) for dofs in problem.element_dofs]
    stress_at(position, gradients) = von_mises_stress(linear_stress(problem.material, displacement_gradient(displacements[position], gradients)))
    return argmax(first, element_stress_peaks(problem, stress_at, nothing))
end
