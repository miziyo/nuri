# 최대 응력 근처의 요소만 나누며 다시 푼다. 최대 응력이 더 바뀌지 않으면 멈춘다.
# 이론 응력이 무한대인 자리 (오목한 날카로운 모서리, 고정 면 가장자리)는 둘레를 빼고 나머지의 최대 응력을 찾는다.
# 까닭을 모르는 자리에서 계속 커지면 믿을 수 없다고 경고한다.

"""
    StressRefinementStep

나누기 한 단계의 결과: 풀이한 자유도 수 (걸린 절점 제외), 쓰인 요소 수, 최대 von Mises 응력 (Pa)과 그 자리.
`separate_pa`는 따로 수렴해야 하는 응력들이다 (`separate_stresses`). 보통은 최대 응력 하나다.
"""
struct StressRefinementStep
    dof_count::Int
    element_count::Int
    stress_pa::Float64
    point::Point3
    separate_pa::Vector{Float64}
end

StressRefinementStep(dof_count, element_count, stress_pa, point) = StressRefinementStep(dof_count, element_count, stress_pa, point, [stress_pa])

"""
    StressRefinement

- `steps`: 단계마다의 결과. 자리를 뺐으면 마지막으로 뺀 뒤의 단계만 있다 (첫 단계는 나누지 않은 격자).
- `exclusion`: 최대 응력에서 뺀 영역 (`StressExclusion`). 뺀 자리의 목록은 `exclusion.spots`다.
- `status`: `:converged` (응력이 더 바뀌지 않음), `:growing` (계속 커져서 믿을 수 없음), `:limit` (한도에서 멈춤).
- `reason`: 판단 기록에 적는 설명.
"""
struct StressRefinement
    steps::Vector{StressRefinementStep}
    exclusion::StressExclusion
    status::Symbol
    reason::String
end

"""
    stress_changes(steps) -> Vector{Float64}

단계 사이 최대 응력의 상대 변화 (s_{k+1} − s_k) / s_k. 따로 수렴해야 하는 응력이 여럿이면 가장 많이 바뀐 것의 변화다.
"""
stress_changes(steps) = [argmax(abs, steps[k + 1].separate_pa ./ steps[k].separate_pa .- 1) for k in 1:(length(steps) - 1)]

# 따로 수렴해야 하는 응력 (Pa). 여러 응력을 한 값으로 묶어 요소를 나눌 때, 묶은 값만 보면 작은 응력의 변화를 놓친다.
separate_stresses(solution, exclusion, stress_pa) = [stress_pa]

# 이 비율 × 최대 응력보다 큰 응력이 있는 요소를 나눈다.
const REFINED_STRESS_FRACTION = 0.7
# 나눌 때마다 이보다 많이 커지고, 커지는 정도가 앞 단계의 GROWTH_PERSISTENCE배보다 줄지 않으면 무한대 응력으로 본다.
# 직각 오목 모서리는 요소를 반으로 줄일 때마다 약 37 % 커진다 (응력 ∝ r^−0.4555).
const SINGULAR_GROWTH = 0.1
const GROWTH_PERSISTENCE = 0.6
# 이만큼 나눈 뒤에는 변화 하나만 작아도 멈춘다.
const ENOUGH_REFINEMENTS = 4

"""
    stress_refinement_status(changes, tolerance) -> Symbol

- `:converged`: 마지막 두 변화의 크기가 모두 `tolerance` 이하. 한 번만 보면 오차가 우연히 비슷한 두 격자에서 일찍 멈춘다.
  $(ENOUGH_REFINEMENTS)번 이상 나눴으면 마지막 변화 하나만 본다.
- `:growing`: 세 번 이상 나눴고 마지막 두 변화가 모두 $(SINGULAR_GROWTH)보다 크며 줄지 않는다.
- `:continue`: 그 밖.
"""
function stress_refinement_status(changes::AbstractVector, tolerance::Real)
    needed = length(changes) >= ENOUGH_REFINEMENTS ? 1 : 2
    if length(changes) >= needed && all(change -> abs(change) <= tolerance, changes[(end - needed + 1):end])
        return :converged
    end
    if length(changes) >= 3 && all(>(SINGULAR_GROWTH), changes[(end - 1):end]) && changes[end] >= GROWTH_PERSISTENCE * changes[end - 1]
        return :growing
    end
    return :continue
end

"""
    solve_stress_refined(problem_for, mesh; tolerance=0.03, max_refinements=4, max_dofs=300_000,
                         singular_distance_m=automatic_singular_distance(mesh.shape)[1],
                         solver=MultifrontalLDLT()) -> (solution, StressRefinement)
    solve_stress_refined(solve, mesh, exclusion; tolerance, max_refinements, max_dofs) -> (solution, StressRefinement)

최대 von Mises 응력을 목표로 요소를 나누며 선형 해를 구한다. `problem_for(mesh)`는 격자에서 `SolidProblem`을 만든다.
둘째 꼴은 `solve(mesh)`가 준 해 (`SolidSolution`이나 부품 하나의 `HarmonicResult`)를 쓰고, `exclusion`에서 시작한다.

1. 선형 해를 풀고 요소마다 뺀 영역 밖의 최대 응력을 잰다 (`element_stress_peaks`).
2. 최대 응력이 응력이 무한대인 자리에 있으면 그 둘레 (`singular_distance_m` 안)를 빼고 처음 격자에서 다시 시작한다
   (`exclude_singular_spot!`). 뺀 자리를 나눈 요소는 필요 없고, 나머지는 아직 나누지 않았기 때문이다.
3. `stress_refinement_status`가 `:converged` 또는 `:growing`이면 멈춘다.
4. 최대 응력의 $(REFINED_STRESS_FRACTION)배보다 큰 응력이 있는 요소를 나누고 (`refine_elements`) 1로 돌아간다.

나누기 횟수가 `max_refinements`이거나 다음 격자의 자유도가 `max_dofs`를 넘으면 멈추고 `:limit`으로 알린다.
"""
function solve_stress_refined(problem_for, mesh::SolidMesh; tolerance::Real=0.03, max_refinements::Integer=4,
                              max_dofs::Integer=300_000, singular_distance_m::Real=automatic_singular_distance(mesh.shape)[1],
                              solver::AbstractLinearSolver=MultifrontalLDLT())
    return solve_stress_refined(mesh -> solve_linear(problem_for(mesh); solver=solver)[1], mesh, StressExclusion(mesh.shape, singular_distance_m);
                                tolerance=tolerance, max_refinements=max_refinements, max_dofs=max_dofs)
end

function solve_stress_refined(solve, mesh::SolidMesh, exclusion::StressExclusion; tolerance::Real=0.03, max_refinements::Integer=4,
                              max_dofs::Integer=300_000)
    if tolerance <= 0
        throw(ArgumentError("stress tolerance must be positive, got $(tolerance)"))
    end
    first_mesh = mesh
    steps = StressRefinementStep[]
    limit = "나누기 $(max_refinements)번"
    first_solution = nothing
    while true
        if mesh === first_mesh && first_solution !== nothing
            # 자리를 빼고 다시 시작했다. 처음 격자의 해는 그대로다.
            solution = first_solution
        else
            solution = solve(mesh)
        end
        if mesh === first_mesh
            first_solution = solution
        end
        while true
            # 뺀 자리가 없으면 `nothing`으로 불러 모든 점을 센다.
            used = isempty(exclusion.spots) ? nothing : exclusion
            peaks = element_stress_peaks(solution, used)
            stress_pa, point = argmax(first, peaks)
            push!(steps, StressRefinementStep(free_dof_count(mesh), length(mesh.active_elements), stress_pa, point, separate_stresses(solution, used, stress_pa)))
            status = stress_refinement_status(stress_changes(steps), tolerance)
            if exclude_singular_spot!(exclusion, solution, steps, status, max_refinements)
                empty!(steps)
                if mesh === first_mesh
                    continue
                end
                mesh = first_mesh
                break
            end
            finer = nothing
            if status == :continue && length(steps) <= max_refinements && stress_pa > 0
                finer = refine_elements(mesh, [mesh.active_elements[position] for (position, peak) in enumerate(peaks)
                                               if peak[1] > REFINED_STRESS_FRACTION * stress_pa])
                if free_dof_count(finer) > max_dofs
                    limit = "자유도 $(max_dofs)개"
                    finer = nothing
                end
            end
            if finer === nothing
                final_status = status == :continue ? :limit : status
                reason = stress_refinement_reason(steps, exclusion, final_status, tolerance, limit)
                return solution, StressRefinement(steps, exclusion, final_status, reason)
            end
            mesh = finer
            break
        end
    end
end

free_dof_count(mesh::SolidMesh) = 3 * (mesh.node_count - length(mesh.hanging_nodes))

"""
    exclude_singular_spot!(exclusion, solution, steps, status, max_refinements) -> Bool

마지막 단계의 최대 응력이 이론 응력이 무한대인 자리에 있으면 그 자리를 `exclusion`에 더하고 참을 돌려준다.

- 오목한 날카로운 모서리: 응력이 언제나 무한대이므로 바로 뺀다. 형상의 다른 날카로운 모서리도 함께 뺀다.
- 면에 나란한 변위를 잡은 고정 면: 응력이 정말로 계속 커질 때만 뺀다. 푸아송 비와 형상에 따라 유한할 수도 있다.
- 남는 곳이 없으면 빼지 않는다.
"""
function exclude_singular_spot!(exclusion::StressExclusion, solution, steps, status::Symbol, max_refinements::Integer)
    last_step = steps[end]
    trigger_m = exclusion.distance_m / 2
    if last_step.stress_pa <= 0
        return false
    end
    if !exclusion.sharp_corners && near_sharp_corner(exclusion, last_step.point, trigger_m)
        exclusion.sharp_corners = true
        push!(exclusion.spots, ExcludedStress("둥글기가 없는 오목한 모서리", last_step.stress_pa, last_step.point))
        if anything_left(exclusion, solution)
            return true
        end
        exclusion.sharp_corners = false
        pop!(exclusion.spots)
    end
    changes = stress_changes(steps)
    unsettled = status == :continue && length(changes) >= max_refinements && !isempty(changes) && changes[end] > SINGULAR_GROWTH
    if status != :growing && !unsettled
        return false
    end
    supports = solved_problem(solution).supports
    numbers = [number for (number, support) in enumerate(supports)
               if restrains_tangent(support) && face_distance(support.face.selector, last_step.point) <= trigger_m]
    if isempty(numbers)
        return false
    end
    kept_faces = copy(exclusion.faces)
    append!(exclusion.faces, [supports[number].face.selector for number in numbers])
    push!(exclusion.spots, ExcludedStress("고정 면 (fixed $(join(numbers, ", ")))", last_step.stress_pa, last_step.point))
    if anything_left(exclusion, solution)
        return true
    end
    exclusion.faces = kept_faces
    pop!(exclusion.spots)
    return false
end

solved_problem(solution::SolidSolution) = solution.problem
anything_left(exclusion, solution) = maximum(first, element_stress_peaks(solution, exclusion)) > 0

function stress_refinement_reason(steps, exclusion, status, tolerance, limit)
    percent(value) = string(value >= 0 ? "+" : "−", round(100 * abs(value); sigdigits=2), "%")
    changes = join(map(percent, stress_changes(steps)), ", ")
    place = isempty(exclusion.spots) ? "" : "뺀 자리 밖 "
    history = "최대 응력 근처의 요소를 $(length(steps) - 1)번 나눔, 자유도 $(steps[1].dof_count) → $(steps[end].dof_count), $(place)최대 응력의 변화 $(isempty(changes) ? "없음" : changes)"
    if status == :converged
        return history * " → 변화가 $(round(100 * tolerance; sigdigits=2))% 안이라 멈춤"
    elseif status == :growing
        return "경고: 최대 응력을 믿을 수 없음. " * history * ". 요소를 줄일수록 계속 커짐: 날카로운 오목 모서리나 고정 면의 가장자리로 보임. " *
               "모서리에 실제 둥글기를 넣거나, 그 자리에서 떨어진 곳의 응력을 봐야 함"
    end
    return "경고: 최대 응력이 아직 정해지지 않음. " * history * ". 한도 ($(limit))에서 멈춤"
end

"""
    excluded_stress_reason(exclusion, spot) -> String

뺀 자리 하나를 판단 기록에 적는 설명.
"""
function excluded_stress_reason(exclusion::StressExclusion, spot::ExcludedStress)
    return "경고: $(spot.description)에서 $(round(exclusion.distance_m; sigdigits=3)) m 안은 최대 응력에서 뺌. " *
           "이론 응력이 무한대라 요소를 줄일수록 커짐 (마지막 값 $(round(spot.stress_pa; sigdigits=4)) Pa, 자리 $(point_text_m(spot.point)) m). " *
           "이 자리의 강도는 실제 둥글기나 실제 고정 방법을 넣어 따로 확인해야 함"
end

# 뺀 영역의 경계에서 이 비율 안에 최대 응력이 있으면 값이 뺀 거리에 따라 달라진다고 알린다.
const EXCLUSION_BORDER_RATIO = 1.2

"""
    depends_on_distance(exclusion, point) -> Bool

최대 응력의 자리가 뺀 영역의 바로 바깥이면 참. 이때 최대 응력은 "뺀 거리에서 잰 값"이다.
"""
depends_on_distance(exclusion::StressExclusion, point::Point3) =
    is_excluded(exclusion, point; distance_m=EXCLUSION_BORDER_RATIO * exclusion.distance_m)
