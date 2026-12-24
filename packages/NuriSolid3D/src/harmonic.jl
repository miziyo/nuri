# 흔들리는 하중에 대한 응답: 하중 Re(F e^{iωt}) 또는 바닥 가속도 Re(a e^{iωt})를 오래 받은 구조의 변위와 응력.
# 고유 진동 모드를 더해서 구하고, 넣지 않은 높은 모드의 몫은 정적 해로 채운다.

"""
    HarmonicResult

- `modal`: 쓴 고유 진동 모드 (`ModalResult`).
- `loaded_state`: 일정한 하중을 받은 상태 (부품 하나는 `SolidSolution`, 조립품은 `ContactSolution`). 없으면 `nothing`.
  조립품에서는 응력을 합칠 때만 쓴다 (`with_steady_state`).
- `damping_ratio`: 감쇠비 ζ (모든 모드에 같다).
- `static_displacement`: 하중을 천천히 줄 때의 변위 u_s (절점 자유도).
- `modal_loads_n`: 모드마다 하중의 몫 p_k = φ_kᵀ F (N).
- `frequencies_hz`: 응답을 구한 진동수 (Hz), 작은 것부터.
- `displacement_amplitudes_m`: 진동수마다 형상 안 절점의 가장 큰 변위 크기 (m).
"""
struct HarmonicResult{S <: SolidSystem}
    modal::ModalResult{S}
    loaded_state::Union{Nothing, SolidSolution, ContactSolution}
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
    solve_harmonic(problem, frequency_range_hz; damping_ratio, base_acceleration_m_s2=(0,0,0), loaded_state=nothing,
                   coarse=nothing, solver=MultifrontalLDLT()) -> HarmonicResult

`problem`은 부품 하나 (`SolidProblem`) 또는 이은 부품들 (`SolidAssembly`)이다. 그 하중 (면 하중과 중력)을 크기로 보고, 진동수 범위 (f₁, f₂)에서 같은 박자로 흔들 때의 응답을 구한다.
`base_acceleration_m_s2`는 고정한 자리를 함께 흔드는 가속도의 크기다. 이때 변위는 바닥에 대한 상대 변위다.

구조가 일정한 하중도 받으면 `loaded_state`에 그 하중의 정적 해를 준다 (격자, 재료, 고정이 같은 문제의 해). K는 그 상태의 접선 강성이 되고,
답은 그 상태에서 더 움직인 몫이다. 조립품은 `loaded_state`를 받지 않는다. 일정한 하중의 접촉 해로 `SolidAssembly`를 만들고 `with_loads`로 흔드는 하중을, `with_load_stress`로 일정한 응력을 준다.

운동 방정식 M ü + C u̇ + K u = F e^{iωt}의 답을 모드로 나눈다 (φ_kᵀ C φ_k = 2 ζ ω_k m_k):

    u(ω) = u_s + Σ_k φ_k (p_k / m_k) [1 / (ω_k² − ω² + 2 i ζ ω_k ω) − 1 / ω_k²],   K u_s = F.

`coarse`에 요소를 나누기 전 격자의 응답 (같은 하중과 진동수 범위)을 주면 모드를 처음부터 찾지 않고 그 모드를 고친다 (`refined_modes`).

모드는 $(MODE_RANGE_FACTOR) f₂까지 넣는다. 바닥이 흔들리면 F = −M r a (r은 모든 절점이 함께 움직이는 벡터)다.
"""
function solve_harmonic(problem::SolidSystem, frequency_range_hz; damping_ratio::Real,
                        base_acceleration_m_s2=(0.0, 0.0, 0.0), loaded_state::Union{Nothing, SolidSolution}=nothing,
                        coarse::Union{Nothing, HarmonicResult}=nothing, solver::AbstractLinearSolver=MultifrontalLDLT())
    first_hz, last_hz = Float64.(frequency_range_hz)
    if first_hz < 0 || last_hz <= first_hz
        throw(ArgumentError("frequency range must satisfy 0 <= f1 < f2, got $(frequency_range_hz)"))
    end
    if damping_ratio <= 0 || damping_ratio >= 1
        throw(ArgumentError("damping_ratio must be between 0 and 1, got $(damping_ratio)"))
    end
    # 정해진 변위는 일정한 하중이다. 그것이 만든 상태를 모르면 뜻이 없다.
    knows_state = loaded_state !== nothing || (problem isa SolidAssembly && (has_contact_state(problem) || problem.loaded_parts !== nothing))
    if !knows_state && any(support -> any(!=(0), support.displacement_m), Iterators.flatten(part.supports for part in system_problems(problem)))
        throw(ArgumentError("a support with a nonzero displacement is a steady load and needs loaded_state; use the base acceleration to shake the supports"))
    end
    check_loaded_state(problem, loaded_state)
    free_map = free_dof_map(problem)
    steady_displacement = loaded_state === nothing ? zeros(dof_count(problem)) : loaded_state.u
    stiffness = free_stiffness(problem, steady_displacement, loaded_state !== nothing, free_map)
    factorization = coarse === nothing ? nothing : factorize_stiffness(solver, stiffness)
    modal = coarse === nothing ? modes_up_to(problem, MODE_RANGE_FACTOR * last_hz, loaded_state, solver) :
            refined_modes(coarse.modal, problem, stiffness, factorization, free_map)
    if modal.rigid_mode_count > 0
        throw(ArgumentError("harmonic analysis needs supports that stop all rigid body motion ($(modal.rigid_mode_count) rigid modes found)"))
    end

    force = shaking_force(problem, point3(base_acceleration_m_s2), free_map)
    if all(iszero, force)
        throw(ArgumentError("harmonic analysis needs a load or a base acceleration"))
    end
    # 모드를 찾을 때 강체 운동이 없음을 확인한 뒤에 분해한다.
    free_static = solve_factored(factorization === nothing ? factorize_stiffness(solver, stiffness) : factorization, force)
    static_displacement = free_map === nothing ? free_static : free_map * free_static
    free_modes = free_map === nothing ? modal.modes : modal.modes[free_dofs(problem), :]
    modal_loads_n = transpose(free_modes) * force

    frequencies_hz = response_frequencies(first_hz, last_hz, modal.frequencies_hz, damping_ratio)
    result = HarmonicResult(modal, loaded_state, damping_ratio, static_displacement, modal_loads_n, frequencies_hz, Float64[])
    append!(result.displacement_amplitudes_m, nodal_amplitudes(result))
    return result
end

# 하중과, 바닥 가속도 a가 만드는 힘 −M r a의 합 (걸린 절점을 뺀 자유도).
function shaking_force(problem::SolidSystem, acceleration::Point3, free_map=free_dof_map(problem))
    force = free_map === nothing ? external_force(problem) : transpose(free_map) * external_force(problem)
    if any(!=(0), acceleration)
        motion = [acceleration[mod1(dof, 3)] for dof in eachindex(force)]
        force = force .- assemble_mass(problem) * motion
    end
    return force
end

# 가장 높은 진동수가 `top_hz`를 넘을 때까지 모드 수를 늘린다.
function modes_up_to(problem, top_hz, loaded_state, solver)
    mode_count = 6
    while true
        modal = solve_modes(problem; mode_count=mode_count, loaded_state=loaded_state, solver=solver)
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
    largest_vibration_stress(result, exclusion=nothing) -> (stress_pa, point, frequency_hz)

진동수 범위 안에서 한 주기의 최대 von Mises 응력이 가장 큰 값, 자리, 진동수.
변형 에너지가 큰 봉우리 $(STRESS_PEAK_COUNT)개까지 응력을 재서 가장 큰 것을 고른다. 응력은 변위보다 높은 진동수에서 클 수 있기 때문이다.
흔들림이 만든 응력만 잰다. 일정한 하중의 응력은 더하지 않는다.
부품 하나의 결과에는 `exclusion` (`StressExclusion`)을 줄 수 있다. 그러면 뺀 자리 밖의 가장 큰 응력이다.
"""
function largest_vibration_stress(result::HarmonicResult, exclusion::Union{Nothing, StressExclusion}=nothing)
    problem = result.modal.problem
    candidates = map(stress_peak_frequencies(result)) do frequency_hz
        u = vibration_at(result, frequency_hz)
        stress_pa, point = argmax(first, [argmax(first, amplitude_stress_peaks(part, u[range], state, exclusion))
                                          for (part, range, state) in zip(system_problems(problem), part_dof_ranges(problem), part_states(result))])
        return stress_pa, point, frequency_hz
    end
    return argmax(first, candidates)
end

# 부품마다 일정한 하중을 받은 상태.
function part_states(result::HarmonicResult)
    state = result.loaded_state
    return state isa ContactSolution ? state.solutions : fill(state, length(system_problems(result.modal.problem)))
end

# 변형 에너지가 큰 봉우리의 진동수 (Hz), 큰 것부터 많아야 STRESS_PEAK_COUNT개.
function stress_peak_frequencies(result::HarmonicResult)
    frequencies = result.frequencies_hz
    natural = 2 * pi .* result.modal.frequencies_hz
    # 흔들리는 모드의 변형 에너지 Σ_k ½ ω_k² m_k |q_k|². q_k는 정적 몫까지 더한 모드의 크기다.
    energies = map(frequencies) do frequency_hz
        amplitudes = modal_factors(result, frequency_hz) .+ result.modal_loads_n ./ (result.modal.modal_masses_kg .* natural .^ 2)
        return sum(natural .^ 2 .* result.modal.modal_masses_kg .* abs2.(amplitudes)) / 2
    end
    is_peak(k) = (k == 1 || energies[k] >= energies[k - 1]) && (k == length(energies) || energies[k] >= energies[k + 1])
    peaks = sort!(filter(is_peak, eachindex(energies)); by=k -> energies[k], rev=true)
    return frequencies[first(peaks, STRESS_PEAK_COUNT)]
end

"""
    element_stress_peaks(result::HarmonicResult{SolidProblem}, exclusion=nothing) -> Vector{Tuple{Float64, Point3}}

`mesh.active_elements` 순서로 요소마다 한 주기의 최대 von Mises 응력 (Pa)이 가장 큰 값과 그 자리. `largest_vibration_stress`가 보는 진동수를 모두 본다.
"""
function element_stress_peaks(result::HarmonicResult{SolidProblem}, exclusion::Union{Nothing, StressExclusion}=nothing)
    peaks = [amplitude_stress_peaks(result.modal.problem, vibration_at(result, frequency_hz), result.loaded_state, exclusion)
             for frequency_hz in stress_peak_frequencies(result)]
    return [argmax(first, candidates) for candidates in zip(peaks...)]
end

solved_problem(result::HarmonicResult{SolidProblem}) = result.modal.problem

# 복소 변위 기울기 ∇u가 만드는, 한 주기의 최대 von Mises 응력. `steady_gradient`는 일정한 하중의 ∇u₀이다 (없으면 `nothing`).
function amplitude_stress(material::LinearElastic, gradient, steady_gradient)
    shaking = steady_gradient === nothing ? gradient : gradient + transpose(steady_gradient) * gradient
    return von_mises_stress(linear_stress(material, shaking))
end

"""
    vibration_sampler(result) -> SurfaceSampler

`sample_vibration`이 쓰는 도구. 부품 하나의 결과에만 쓴다.
"""
vibration_sampler(result::HarmonicResult{SolidProblem}) = SurfaceSampler(SolidSolution(result.modal.problem, result.static_displacement, false, 1, 1))

"""
    sample_vibration(result, sampler, u, point, normal) -> (displacement_m, von_mises_pa) 또는 nothing

`u` (`vibration_at(result, 진동수)`)로 흔들릴 때 표면의 점 (m)의 복소 변위와, 한 주기의 최대 von Mises 응력. `normal`은 바깥 방향이고, 안쪽의 점이면 (0, 0, 0)이다.
"""
function sample_vibration(result::HarmonicResult{SolidProblem}, sampler::SurfaceSampler, u::AbstractVector, point::Point3, normal::Point3)
    material, state = result.modal.problem.material, result.loaded_state
    return sample_with(sampler, u, point, normal) do gradient, gradient_of
        amplitude_stress(material, gradient, state === nothing ? nothing : gradient_of(state.u))
    end
end

# 복소 변위 u가 만드는, 한 주기의 최대 von Mises 응력의 요소별 최대값과 자리.
# 하중을 받은 상태 (변위 u₀, F = I + ∇u₀)에서 더 움직이면 둘째 피올라 응력이 C : sym(Fᵀ ∇u)만큼 바뀐다. 재료와 함께 도는 좌표에서 잰 응력이다.
function amplitude_stress_peaks(problem::SolidProblem, u::AbstractVector, loaded_state::Union{Nothing, SolidSolution},
                                exclusion::Union{Nothing, StressExclusion}=nothing)
    displacements = [element_displacement_matrix(u, dofs) for dofs in problem.element_dofs]
    steady = loaded_state === nothing ? nothing : [element_displacement_matrix(loaded_state.u, dofs) for dofs in problem.element_dofs]
    stress_at(position, gradients, _) =
        amplitude_stress(problem.material, displacement_gradient(displacements[position], gradients),
                         steady === nothing ? nothing : displacement_gradient(steady[position], gradients))
    return element_stress_peaks(problem, stress_at, exclusion)
end

"""
    overloaded_contact_share(result, contact_state, frequency_hz) -> Float64

흔들림이 이음의 가정 (떨어지거나 미끄러지지 않음)을 넘는 넓이의 비율. 떨어질 수 있는 접촉 가운데 가장 큰 값이다.
진동수 `frequency_hz`에서 다음 가운데 하나면 센다.

- 흔들리는 법선 응력의 크기가 누르는 압력보다 크다 (한 주기에 한 번 떨어진다).
- 마찰: 흔들리는 접선 응력이 한 주기의 어느 순간에 그때의 한도 μp보다 크다 (p도 흔들린다). 일정한 접선 응력은 넣지 않는다.
  누르기만 해도 가장자리는 한도에 닿아 있어서, 넣으면 멀쩡한 이음도 넘는 것으로 센다.
- 마찰: 접촉 전체의 접선 힘 (일정한 몫 + 흔들리는 몫)이 어느 순간에 μ × 그때 누르는 힘보다 크다. 이때는 비율이 1이다.
"""
function overloaded_contact_share(result::HarmonicResult{SolidAssembly}, contact_state::ContactSolution, frequency_hz::Real)
    assembly = result.modal.problem
    u = vibration_at(result, frequency_hz)[free_dofs(assembly)]
    numberings = part_numberings(assembly.parts)
    shares = [overloaded_share(pair, contact_rows(pair, numberings), connected, summary, u)
              for (pair, connected, summary) in zip(assembly.pairs, assembly.connected, contact_state.contacts) if pair.kind != :bonded]
    return maximum(shares; init=0.0)
end

# 한 주기를 나누어 보는 위상의 수. 진폭의 오차는 많아야 1 − cos(π/72) ≈ 0.1 %다.
const CYCLE_PHASE_COUNT = 72

# 접선 힘이 한 주기의 어느 순간에 그때의 마찰 한도를 넘는지. `shaking_*`은 복소 진폭이다.
function slips_in_cycle(friction_coefficient, pressing, shaking_pressing, shear, shaking_shear)
    return any(1:CYCLE_PHASE_COUNT) do step
        turn = cispi(2 * step / CYCLE_PHASE_COUNT)
        return norm(shear .+ real.(shaking_shear .* turn)) > friction_coefficient * max(pressing + real(shaking_pressing * turn), 0.0)
    end
end

function overloaded_share(pair::ContactPair, all_rows, connected, summary::ContactSummary, u)
    overloaded_m2, pressed_m2, pressed_n = 0.0, 0.0, 0.0
    shaking_pressed_n = 0.0im
    steady_shear_n, shaking_shear_n = zeros(3), zeros(ComplexF64, 3)
    row_count = rows_per_point(pair.kind)
    for (patch, rows, is_joined, pressures, shears) in zip(pair.patches, all_rows, connected, summary.pressures_pa, summary.shear_pa)
        tractions = pair.stiffness_pa_m .* gap_changes(rows, u)
        for point in findall(is_joined)
            weight_m2 = patch.weights_m2[point]
            point_rows = (row_count * (point - 1) + 1):(row_count * point)
            # A가 B를 미는 힘과 끄는 힘은 벌어진 변위를 되돌리는 쪽이다.
            shaking_pressure = -tractions[point_rows[1]]
            is_overloaded = abs(shaking_pressure) > pressures[point]
            if pair.kind == :friction
                directions = row_directions(pair.kind, patch.normals[point])
                shaking_shear = -sum(tractions[point_rows[k]] .* collect(directions[k]) for k in 2:3)
                is_overloaded |= slips_in_cycle(pair.friction_coefficient, pressures[point], shaking_pressure, zeros(3), shaking_shear)
                shaking_shear_n .+= weight_m2 .* shaking_shear
                steady_shear_n .+= weight_m2 .* collect(shears[point])
            end
            pressed_n += weight_m2 * pressures[point]
            shaking_pressed_n += weight_m2 * shaking_pressure
            pressed_m2 += weight_m2
            overloaded_m2 += is_overloaded ? weight_m2 : 0.0
        end
    end
    if pressed_m2 == 0
        return 0.0
    end
    slides = pair.kind == :friction &&
             slips_in_cycle(pair.friction_coefficient, pressed_n, shaking_pressed_n, steady_shear_n, shaking_shear_n)
    return slides ? 1.0 : overloaded_m2 / pressed_m2
end
