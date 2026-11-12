# TOML 케이스의 메타데이터와 물리 매개변수를 읽는다.
# 입출력은 각 함수에 명시한 SI 단위를 사용한다.

using TOML

"""
    Case(name, solver, params)

케이스 이름, 솔버 이름과 입력 매개변수를 보관한다.
물리 매개변수는 SI 단위를 사용하며, 실제 계산은 등록된 솔버가 담당한다.

# 인자
- `name`: 케이스 이름.
- `solver`: 등록된 솔버 이름.
- `params`: SI 단위의 입력값을 담은 사전.
"""
struct Case
    name::String
    solver::String
    params::Dict{String, Any}
end

"""
    load_case(path) -> Case

TOML 파일에서 케이스를 읽고, `case.name`과 `case.solver`를 메타데이터로 분리한다.
나머지 표와 키는 SI 단위의 솔버 입력으로 보존한다.

`path`는 파일 경로다. 필수 표나 문자열 키가 없으면 `ArgumentError`를 던진다.
파일 접근과 구문 오류는 TOML 읽기 오류로 전달한다.
"""
function load_case(path)
    params = TOML.parsefile(path)
    metadata = get(params, "case", nothing)
    if !isa(metadata, AbstractDict)
        throw(ArgumentError("missing required table [case] (case.name, case.solver)"))
    end
    for key in ("name", "solver")
        if !haskey(metadata, key)
            throw(ArgumentError("missing required key case.$key"))
        end
        if !isa(metadata[key], String)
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
