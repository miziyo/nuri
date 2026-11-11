# TOML 케이스의 메타데이터와 물리 매개변수를 읽는다.
# 입출력은 각 함수에 명시한 SI 단위를 사용한다.

using TOML

"""
Case(name, solver, params)

케이스 이름, 솔버 이름과 나머지 입력값을 보관한다.

수식: `result = solver(case)의 입력을 나타낸다.`

인자와 단위: name과 solver는 문자열, params는 SI 단위를 사용하는 매개변수 사전이다.
반환값: 불변 메타데이터 객체를 반환한다.
오류: 생성자에는 별도 유효성 검사가 없다.
"""
struct Case
    name::String
    solver::String
    params::Dict{String, Any}
end

"""
load_case(path) -> Case

TOML 파일에서 케이스를 읽는다.

수식: `params = TOML 데이터에서 case.name과 case.solver를 제외한 항목.`

인자와 단위: path는 파일 경로이며 물리 매개변수는 SI 단위를 사용한다.
반환값: Case 객체를 반환한다.
오류: 필수 표나 문자열 키가 없으면 ArgumentError, 파일과 구문 문제는 TOML 읽기 오류를 던진다.
"""
function load_case(path)
    params = TOML.parsefile(path)
    metadata = get(params, "case", nothing)
    if !(metadata isa AbstractDict)
        throw(ArgumentError("missing required table [case] (case.name, case.solver)"))
    end
    for key in ("name", "solver")
        if !(haskey(metadata, key))
            throw(ArgumentError("missing required key case.$key"))
        end
        if !(metadata[key] isa String)
            throw(ArgumentError("case.$key must be a string"))
        end
    end
    name = pop!(metadata, "name")
    solver = pop!(metadata, "solver")
    if isempty(metadata)
        delete!(params, "case")
    end
    return Case(name, solver, params)
end
