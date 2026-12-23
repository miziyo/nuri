# 솔버 실행 함수와 결과 요약 함수를 등록하고 조회한다.
# 입출력은 각 함수에 명시한 SI 단위를 사용한다.

const SOLVERS = Dict{String, Any}()

"""
    register_solver!(name::String, callback; summary=nothing, methods=nothing)

케이스 실행 함수와 선택적 결과 요약 함수를 등록한다.
같은 이름의 기존 등록을 덮어쓰고 `nothing`을 반환한다.

# 인자
- `name`: 솔버 이름.
- `callback`: SI 단위의 `Case`를 받아 결과를 계산하는 함수.
- `summary`: 결과를 문자열로 바꾸는 함수. 생략하면 기본 표현을 사용한다.
- `methods`: 케이스의 `params`를 받아 바꿔 끼울 수 있는 자리 (`MethodUse`)를 돌려주는 함수. 없으면 `[method]` 표를 보지 않는다.
"""
function register_solver!(name::String, callback; summary=nothing, methods=nothing)
    SOLVERS[name] = (run=callback, summary=summary, methods=methods)
    return nothing
end

"""
    result_summary(case::Case, result) -> String

케이스에 등록된 요약 함수로 SI 단위의 계산 결과를 문자열로 바꾼다.
요약 함수가 없으면 일반 텍스트 표현을 반환한다.
솔버가 등록되지 않았으면 사용 가능한 이름을 포함한 `ArgumentError`를 던진다.
"""
function result_summary(case::Case, result)
    if !haskey(SOLVERS, case.solver)
        throw(ArgumentError(
            "unknown solver $(repr(case.solver)); available solvers: $(join(available_solvers(), ", "))"))
    end
    summary = SOLVERS[case.solver].summary
    return isnothing(summary) ? repr(MIME"text/plain"(), result) : Base.invokelatest(summary, result)
end

"""
    method_use(solver, params) -> MethodUse 또는 nothing

이 케이스에서 바꿔 끼울 수 있는 자리. 솔버에 그런 자리가 없으면 `nothing`이다.
"""
function method_use(solver::AbstractString, params::AbstractDict)
    methods = SOLVERS[solver].methods
    return methods === nothing ? nothing : methods(params)
end

"""
    available_solvers() -> Vector{String}

등록된 솔버 이름을 정렬한 새 문자열 벡터로 반환한다.
"""
function available_solvers()
    return sort!(collect(keys(SOLVERS)))
end

"""
    run_case(case::Case)

등록된 솔버에 `case.params`의 SI 단위 입력을 전달하고 계산 결과를 반환한다.
케이스의 `[method]` 표나 사용자가 정한 기본값이 폴더의 방법을 고르면, 풀기 전에 그 코드를 읽는다 (`prepare_methods!`).
미등록 솔버에는 `ArgumentError`를 던지며, 등록된 솔버의 오류는 그대로 전달한다.
"""
function run_case(case::Case)
    if !haskey(SOLVERS, case.solver)
        throw(ArgumentError(
            "unknown solver $(repr(case.solver)); available solvers: $(join(available_solvers(), ", "))"))
    end
    use = method_use(case.solver, case.params)
    if use !== nothing
        prepare_methods!(case.params, use)
    end
    # 방금 읽은 방법의 함수가 보이게 한다.
    return Base.invokelatest(SOLVERS[case.solver].run, case)
end

function run_echo_case(case)
    return case.params
end

register_solver!("echo", run_echo_case)
