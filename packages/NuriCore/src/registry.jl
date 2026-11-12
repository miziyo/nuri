# 솔버 실행 함수와 결과 요약 함수를 등록하고 조회한다.
# 입출력은 각 함수에 명시한 SI 단위를 사용한다.

const SOLVERS = Dict{String, Any}()

"""
    register_solver!(name::String, callback; summary=nothing)

케이스 실행 함수와 선택적 결과 요약 함수를 등록한다.
같은 이름의 기존 등록을 덮어쓰고 `nothing`을 반환한다.

# 인자
- `name`: 솔버 이름.
- `callback`: SI 단위의 `Case`를 받아 결과를 계산하는 함수.
- `summary`: 결과를 문자열로 바꾸는 함수. 생략하면 기본 표현을 사용한다.
"""
function register_solver!(name::String, callback; summary=nothing)
    SOLVERS[name] = (run=callback, summary=summary)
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
    return isnothing(summary) ? repr(MIME"text/plain"(), result) : summary(result)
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
미등록 솔버에는 `ArgumentError`를 던지며, 등록된 솔버의 오류는 그대로 전달한다.
"""
function run_case(case::Case)
    if !haskey(SOLVERS, case.solver)
        throw(ArgumentError(
            "unknown solver $(repr(case.solver)); available solvers: $(join(available_solvers(), ", "))"))
    end
    return SOLVERS[case.solver].run(case)
end

function run_echo_case(case)
    return case.params
end

register_solver!("echo", run_echo_case)
