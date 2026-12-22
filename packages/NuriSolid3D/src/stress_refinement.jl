# 최대 응력 근처의 요소만 나누며 다시 푼다. 최대 응력이 더 바뀌지 않으면 멈춘다.
# 계속 커지면 이론 응력이 무한대인 자리 (오목한 날카로운 모서리, 고정 면 가장자리)로 보고 경고한다.

"""
    StressRefinementStep

나누기 한 단계의 결과: 풀이한 자유도 수 (걸린 절점 제외), 쓰인 요소 수, 최대 von Mises 응력 (Pa)과 그 자리.
"""
struct StressRefinementStep
    dof_count::Int
    element_count::Int
    stress_pa::Float64
    point::Point3
end

"""
    StressRefinement

- `steps`: 단계마다의 결과 (첫 단계는 나누지 않은 격자).
- `status`: `:converged` (응력이 더 바뀌지 않음), `:growing` (계속 커져서 믿을 수 없음), `:limit` (한도에서 멈춤).
- `reason`: 판단 기록에 적는 설명.
"""
struct StressRefinement
    steps::Vector{StressRefinementStep}
    status::Symbol
    reason::String
end

"""
    stress_changes(steps) -> Vector{Float64}

단계 사이 최대 응력의 상대 변화 (s_{k+1} − s_k) / s_k.
"""
stress_changes(steps) = [steps[k + 1].stress_pa / steps[k].stress_pa - 1 for k in 1:(length(steps) - 1)]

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
                         solver=MultifrontalLDLT()) -> (solution, StressRefinement)

최대 von Mises 응력을 목표로 요소를 나누며 선형 해를 구한다. `problem_for(mesh)`는 격자에서 `SolidProblem`을 만든다.

1. 선형 해를 풀고 요소마다 최대 응력을 잰다 (`element_stress_peaks`).
2. `stress_refinement_status`가 `:converged` 또는 `:growing`이면 멈춘다.
3. 최대 응력의 $(REFINED_STRESS_FRACTION)배보다 큰 응력이 있는 요소를 나누고 (`refine_elements`) 1로 돌아간다.

나누기 횟수가 `max_refinements`이거나 다음 격자의 자유도가 `max_dofs`를 넘으면 멈추고 `:limit`으로 알린다.
"""
function solve_stress_refined(problem_for, mesh::SolidMesh; tolerance::Real=0.03, max_refinements::Integer=4,
                              max_dofs::Integer=300_000, solver::AbstractLinearSolver=MultifrontalLDLT())
    if tolerance <= 0
        throw(ArgumentError("stress tolerance must be positive, got $(tolerance)"))
    end
    steps = StressRefinementStep[]
    limit = "나누기 $(max_refinements)번"
    while true
        solution, _ = solve_linear(problem_for(mesh); solver=solver)
        peaks = element_stress_peaks(solution)
        stress_pa, point = argmax(first, peaks)
        push!(steps, StressRefinementStep(free_dof_count(mesh), length(mesh.active_elements), stress_pa, point))
        status = stress_refinement_status(stress_changes(steps), tolerance)
        finer = nothing
        if status == :continue && length(steps) <= max_refinements && stress_pa > 0
            chosen = [mesh.active_elements[position] for (position, peak) in enumerate(peaks) if peak[1] > REFINED_STRESS_FRACTION * stress_pa]
            finer = refine_elements(mesh, chosen)
            if free_dof_count(finer) > max_dofs
                limit = "자유도 $(max_dofs)개"
                finer = nothing
            end
        end
        if finer === nothing
            final_status = status == :continue ? :limit : status
            return solution, StressRefinement(steps, final_status, stress_refinement_reason(steps, final_status, tolerance, limit))
        end
        mesh = finer
    end
end

free_dof_count(mesh::SolidMesh) = 3 * (mesh.node_count - length(mesh.hanging_nodes))

function stress_refinement_reason(steps, status, tolerance, limit)
    percent(value) = string(value >= 0 ? "+" : "−", round(100 * abs(value); sigdigits=2), "%")
    changes = join(map(percent, stress_changes(steps)), ", ")
    history = "최대 응력 근처의 요소를 $(length(steps) - 1)번 나눔, 자유도 $(steps[1].dof_count) → $(steps[end].dof_count), 최대 응력의 변화 $(isempty(changes) ? "없음" : changes)"
    if status == :converged
        return history * " → 변화가 $(round(100 * tolerance; sigdigits=2))% 안이라 멈춤"
    elseif status == :growing
        return "경고: 최대 응력을 믿을 수 없음. " * history * ". 요소를 줄일수록 계속 커짐: 날카로운 오목 모서리나 고정 면의 가장자리로 보임. " *
               "모서리에 실제 둥글기를 넣거나, 그 자리에서 떨어진 곳의 응력을 봐야 함"
    end
    return "경고: 최대 응력이 아직 정해지지 않음. " * history * ". 한도 ($(limit))에서 멈춤"
end
