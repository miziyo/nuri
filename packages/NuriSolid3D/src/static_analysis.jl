# 정적 해석의 Julia API: 선형으로 먼저 풀고, 큰 변형 필요 여부를 판단한 뒤 필요하면 큰 변형으로 다시 푼다.
# 설정 "geometric_nonlinearity"는 "auto" (툴이 판단), "off" (선형), "on" (큰 변형)이다.

"""
    StaticResult

- `solution`: 최종 해 (자동 판단이 켜면 큰 변형 해).
- `linear_solution`: 처음 푼 선형 해 (비교용).
- `assessment`: 큰 변형 판단 (`NonlinearityAssessment`).
- `buckling`: 선형 좌굴 해석 결과 (`BucklingResult`). 좌굴 확인을 끄면 `nothing`.
- `decisions`: 설정 판단 기록 (`NuriCore.DecisionLog`).
- `defeaturing`: 영향 기준 defeaturing 판단 (`SolidDefeaturingPlan`). 케이스에 목표와 `[defeaturing]`이 없으면 `nothing`.
- `stress_refinement`: 최대 응력 근처의 요소를 나눈 기록 (`StressRefinement`). 나누지 않았으면 `nothing`.
- `points`: 정한 점 (`[[point]]`)의 변위와 응력 (`PointValues`).
- `sections`: 정한 단면 (`[[section]]`)에 걸리는 힘 (`SectionForces`).
"""
struct StaticResult
    solution::SolidSolution
    linear_solution::SolidSolution
    assessment::NonlinearityAssessment
    buckling::Union{Nothing, BucklingResult}
    decisions::NuriCore.DecisionLog
    defeaturing::Union{Nothing, SolidDefeaturingPlan}
    stress_refinement::Union{Nothing, StressRefinement}
    points::Vector{PointValues}
    sections::Vector{SectionForces}
end

StaticResult(solution, linear_solution, assessment, buckling, decisions, defeaturing, stress_refinement) =
    StaticResult(solution, linear_solution, assessment, buckling, decisions, defeaturing, stress_refinement, PointValues[], SectionForces[])

StaticResult(solution, linear_solution, assessment, buckling, decisions) =
    StaticResult(solution, linear_solution, assessment, buckling, decisions, nothing, nothing)

const GEOMETRIC_NONLINEARITY_VALUES = ("auto", "off", "on")
const BUCKLING_CHECK_VALUES = ("auto", "off", "on")

"""
    solve_static(problem; geometric_nonlinearity="auto", tolerance=0.01, buckling_check="auto",
                 solver=MultifrontalLDLT(), linear_solution=nothing, log=DecisionLog()) -> StaticResult

1. 선형 해 K₀ u = f를 푼다. 같은 문제의 선형 해가 이미 있으면 `linear_solution`으로 준다.
2. `assess_geometric_nonlinearity`로 큰 변형의 영향 η를 추정한다.
3. 설정값에 따라 큰 변형 해석을 한다:
   - `"auto"`: η > `tolerance`이면 켠다. 고른 값과 이유를 `analysis.geometric_nonlinearity`로 기록한다.
   - `"off"`: 선형 해를 쓴다. η > `tolerance`이면 켜기를 추천 (`:suggest`)으로 기록한다.
   - `"on"`: 큰 변형으로 푼다.
4. `buckling_check`가 `"auto"` 또는 `"on"`이면 선형 좌굴 하중 계수 λ₁을 구해 `analysis.buckling_load_factor`로 기록한다.
   $(BUCKLING_SEARCH_LIMIT)보다 크면 값을 구하지 않고 `Inf`로 적는다
   (`buckling_reason`: λ₁ < 10이면 경고). 큰 변형 판단은 완전한 형상의 평형만 보므로, 좌굴 하중 아래에서
   가까운 경우는 이 확인으로 잡는다. `"off"`이면 계산하지 않는다.
5. 재료에 항복 곡선이 있으면 마지막 해를 `solve_plastic`으로 푼다 (`load_factors`, `load_steps`). 좌굴 확인은 탄성 재료로 한다.
   `coarser_problems` (성긴 것부터)가 있으면 `solve_plastic_levels`로 격자를 고른다. 이때 `solution`의 격자는 `linear_solution`의 것보다 성길 수 있다.
"""
function solve_static(problem::SolidProblem; geometric_nonlinearity="auto", tolerance::Real=0.01,
                      buckling_check="auto", buckling_mode_count::Integer=1, max_buckling_load_factor::Real=BUCKLING_SEARCH_LIMIT,
                      solver::AbstractLinearSolver=MultifrontalLDLT(),
                      linear_solution::Union{Nothing, SolidSolution}=nothing, load_factors=nothing, load_steps=nothing,
                      coarser_problems=SolidProblem[], exclusion::Union{Nothing, StressExclusion}=nothing,
                      log::NuriCore.DecisionLog=NuriCore.DecisionLog())
    if geometric_nonlinearity ∉ GEOMETRIC_NONLINEARITY_VALUES
        throw(ArgumentError("geometric_nonlinearity must be one of $(GEOMETRIC_NONLINEARITY_VALUES), got $(repr(geometric_nonlinearity))"))
    end
    if buckling_check ∉ BUCKLING_CHECK_VALUES
        throw(ArgumentError("buckling_check must be one of $(BUCKLING_CHECK_VALUES), got $(repr(buckling_check))"))
    end
    if problem.yield_curve === nothing && (load_factors !== nothing || load_steps !== nothing)
        throw(ArgumentError("load_factors and load_steps need a material with plastic_stress"))
    end
    if linear_solution === nothing
        linear_solution = solve_linear(problem; solver=solver)[1]
    elseif linear_solution.problem !== problem || linear_solution.nonlinear
        throw(ArgumentError("linear_solution must be the linear solution of the same problem"))
    end
    assessment = assess_geometric_nonlinearity(linear_solution; tolerance=tolerance, solver=solver)
    settings = Dict{String, Any}("geometric_nonlinearity" => geometric_nonlinearity)
    choice = NuriCore.decide_setting!(log, settings, "geometric_nonlinearity";
                                      name="analysis.geometric_nonlinearity") do
        problem.yield_curve === nothing ? (assessment.needed ? "on" : "off", assessment.reason) : ("on", "소성이 있으면 변형이 커질 수 있으므로 큰 변형으로 풂")
    end
    if choice == "off" && assessment.needed
        push!(log, NuriCore.SettingDecision("analysis.geometric_nonlinearity", "on", :suggest,
            "추천: " * assessment.reason; estimate=assessment.estimate))
    end
    # 판단 기록에 추정 영향을 붙인다 (마지막 판단이 이 설정이다).
    last_decision = log.decisions[end]
    if last_decision.estimate === nothing
        log.decisions[end] = NuriCore.SettingDecision(last_decision.name, last_decision.value, last_decision.mode,
                                                      last_decision.reason; estimate=assessment.estimate)
    end
    buckling = nothing
    buckling_settings = Dict{String, Any}("buckling_check" => buckling_check)
    check = NuriCore.decide_setting!(log, buckling_settings, "buckling_check"; name="analysis.buckling_check") do
        ("on", "압축이 있으면 좌굴할 수 있으므로 좌굴 하중 계수를 계산함")
    end
    if check == "on"
        buckling = linear_buckling(linear_solution; mode_count=buckling_mode_count, max_load_factor=max_buckling_load_factor, solver=solver)
        warning, reason = buckling_reason(buckling)
        factor = isempty(buckling.load_factors) ? Inf : buckling.load_factors[1]
        push!(log, NuriCore.SettingDecision("analysis.buckling_load_factor", factor, :auto,
                                            warning ? "경고: " * reason : reason))
    end
    record_fictitious_stiffness!(log, linear_solution, buckling)
    if problem.yield_curve !== nothing
        solution = solve_plastic_levels([coarser_problems; problem], exclusion, log) do level
            solve_plastic(level; nonlinear=choice == "on", load_factors=something(load_factors, [1.0]), first_step=1 / something(load_steps, 10), solver=solver)
        end
    elseif choice == "on"
        solution = solve_large_deformation(problem; solver=solver)
    else
        solution = linear_solution
    end
    return StaticResult(solution, linear_solution, assessment, buckling, log)
end

# 형상 밖의 가상 강성이 변형 에너지의 이 비율을 넘으면 알린다.
const FICTITIOUS_ENERGY_LIMIT = 0.01

# 정적 해와 첫 좌굴 모드에서 가상 강성의 몫을 잰다. 판이 요소보다 아주 얇으면 답이 너무 뻣뻣하다.
function record_fictitious_stiffness!(log::NuriCore.DecisionLog, solution::SolidSolution, buckling)
    problem = solution.problem
    share = fictitious_energy_share(problem, solution.u)
    if buckling !== nothing && !isempty(buckling.load_factors)
        share = max(share, fictitious_energy_share(problem, view(buckling.modes, :, 1)))
    end
    if share > FICTITIOUS_ENERGY_LIMIT
        push!(log, NuriCore.SettingDecision("mesh.fictitious_stiffness", smallest_element_size(problem.mesh) / 2, :suggest,
            "경고: 얇은 곳에 견줘 요소가 너무 큼. 요소의 빈 자리에 둔 작은 강성이 변형 에너지의 $(solid_percent_text(share))를 맡아서 답이 그만큼 뻣뻣함. " *
            "[mesh] element_size를 절반으로 줄이거나, 선형 해석이면 fictitious_weight를 1e-6으로 줄여야 함"; estimate=share))
    end
    return log
end
