# 솔버 실행 함수와 결과 요약 함수를 등록하고 조회한다.
# 입출력은 각 함수에 명시한 SI 단위를 사용한다.

const SOLVERS = Dict{String, Any}()

"""
register_solver!(name::String, callback; summary=nothing)

케이스 실행 함수와 선택적 요약 함수를 등록한다.

수식: `SOLVERS[name] = (run=callback, summary=summary).`

인자와 단위: name은 문자열, callback(case)는 실행 함수, summary(result)는 선택적 문자열 생성 함수다.
반환값: nothing을 반환하며 같은 이름의 기존 등록을 덮어쓴다.
오류: 별도의 유효성 검사는 없다.
"""
function register_solver!(name::String, callback; summary=nothing)
    SOLVERS[name] = (run=callback, summary=summary)
    return nothing
end

"""
result_summary(case::Case, result) -> String

등록된 요약 함수로 결과를 문자열로 바꾼다.

수식: `text = summary(result); 요약 함수가 없으면 repr(MIME"text/plain"(), result).`

인자와 단위: case는 등록된 솔버 이름을 포함하며 result의 물리량은 SI 단위다.
반환값: 요약 문자열을 반환한다.
오류: 솔버가 등록되지 않았으면 사용 가능한 이름을 포함한 ArgumentError를 던진다.
"""
function result_summary(case::Case, result)
    if !(haskey(SOLVERS, case.solver))
        throw(ArgumentError(
            "unknown solver $(repr(case.solver)); available solvers: $(join(available_solvers(), ", "))"))
    end
    summary = SOLVERS[case.solver].summary
    return isnothing(summary) ? repr(MIME"text/plain"(), result) : summary(result)
end

"""
available_solvers() -> Vector{String}

등록된 솔버 이름을 정렬하여 조회한다.

수식: `names = sort(collect(keys(SOLVERS))).`

인자와 단위: 인자는 없으며 이름에는 물리 단위가 없다.
반환값: 새 문자열 벡터를 반환한다.
오류: 별도의 오류 조건은 없다.
"""
function available_solvers()
    return sort!(collect(keys(SOLVERS)))
end

"""
run_case(case::Case)

등록된 솔버로 케이스를 실행한다.

수식: `result = SOLVERS[case.solver].run(case).`

인자와 단위: case.params의 물리 매개변수는 SI 단위를 사용한다.
반환값: 솔버가 계산한 결과를 반환한다.
오류: 미등록 솔버에는 ArgumentError를 던지며, 등록된 솔버의 오류는 그대로 전달한다.
"""
function run_case(case::Case)
    if !(haskey(SOLVERS, case.solver))
        throw(ArgumentError(
            "unknown solver $(repr(case.solver)); available solvers: $(join(available_solvers(), ", "))"))
    end
    return SOLVERS[case.solver].run(case)
end

function run_echo_case(case)
    return case.params
end

register_solver!("echo", run_echo_case)
