# 정적 해석의 Julia API: 선형으로 먼저 풀고, 큰 변형 필요 여부를 판단한 뒤 필요하면 큰 변형으로 다시 푼다.
# 설정 "geometric_nonlinearity"는 "auto" (툴이 판단), "off" (선형), "on" (큰 변형)이다.

"""
    StaticResult

- `solution`: 최종 해 (자동 판단이 켜면 큰 변형 해).
- `linear_solution`: 처음 푼 선형 해 (비교용).
- `assessment`: 큰 변형 판단 (`NonlinearityAssessment`).
- `decisions`: 설정 판단 기록 (`NuriCore.DecisionLog`).
"""
struct StaticResult
    solution::SolidSolution
    linear_solution::SolidSolution
    assessment::NonlinearityAssessment
    decisions::NuriCore.DecisionLog
end

const GEOMETRIC_NONLINEARITY_VALUES = ("auto", "off", "on")

"""
    solve_static(problem; geometric_nonlinearity="auto", tolerance=0.01, solver=SkylineLDLT(),
                 log=DecisionLog()) -> StaticResult

1. 선형 해 K₀ u = f를 푼다.
2. `assess_geometric_nonlinearity`로 큰 변형의 영향 η를 추정한다.
3. 설정값에 따라 큰 변형 해석을 한다:
   - `"auto"`: η > `tolerance`이면 켠다. 고른 값과 이유를 `analysis.geometric_nonlinearity`로 기록한다.
   - `"off"`: 선형 해를 쓴다. η > `tolerance`이면 켜기를 추천 (`:suggest`)으로 기록한다.
   - `"on"`: 큰 변형으로 푼다.
"""
function solve_static(problem::SolidProblem; geometric_nonlinearity="auto", tolerance::Real=0.01,
                      solver::AbstractLinearSolver=SkylineLDLT(),
                      log::NuriCore.DecisionLog=NuriCore.DecisionLog())
    if !(geometric_nonlinearity in GEOMETRIC_NONLINEARITY_VALUES)
        throw(ArgumentError("geometric_nonlinearity must be one of $(GEOMETRIC_NONLINEARITY_VALUES), got $(repr(geometric_nonlinearity))"))
    end
    linear_solution, _ = solve_linear(problem; solver=solver)
    assessment = assess_geometric_nonlinearity(linear_solution; tolerance=tolerance, solver=solver)
    settings = Dict{String, Any}("geometric_nonlinearity" => geometric_nonlinearity)
    choice = NuriCore.decide_setting!(log, settings, "geometric_nonlinearity";
                                      name="analysis.geometric_nonlinearity") do
        (assessment.needed ? "on" : "off", assessment.reason)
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
    if choice == "on"
        solution = solve_large_deformation(problem; solver=solver)
    else
        solution = linear_solution
    end
    return StaticResult(solution, linear_solution, assessment, log)
end
