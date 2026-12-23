# 솔버 목록과 케이스 키 설명.

const OTHER_SOLVER_TEXTS = Dict(
    "system" => "1D 블록 선도와 물리 회로망의 시간 해석. 블록은 block_list로 본다",
    "multibody" => "강체 여럿이 이어진 기계의 움직임",
    "heat1d_steady" => "막대의 1D 정상 열전도",
    "heat1d_transient" => "막대의 1D 비정상 열전도",
    "conjugate_heat3d" => "유체와 고체의 열전달을 함께 푼다",
    "circuit_part3d" => "1D 냉각 회로와 3D 부품을 잇는다",
    "crash3d" => "충돌 해석. 따로 설치한 OpenCourant가 필요하다",
    "grid3d_prepare" => "3D 격자만 만들어 본다",
    "echo" => "입력을 그대로 돌려준다 (시험용)",
)

code_root() = normpath(joinpath(@__DIR__, "..", "..", ".."))

function solver_list(project::Project, input)
    solvers = JsonRecord[]
    for name in NuriCore.available_solvers()
        schemas = case_schemas(name)
        text = isempty(schemas) ? get(OTHER_SOLVER_TEXTS, name, "") : join([schema.text for schema in schemas], " / ")
        push!(solvers, record("name" => name, "description" => text, "variants" => [schema.variant for schema in schemas if !isempty(schema.variant)],
                              "keys_checked" => !isempty(schemas)))
    end
    return record("solvers" => solvers)
end

function solver_describe(project::Project, input)
    name = input["solver"]
    if name ∉ NuriCore.available_solvers()
        throw(OperationError("not_found", "$(repr(name)) 솔버가 없습니다"; where="solver", hint=name_hint(name, NuriCore.available_solvers())))
    end
    schemas = case_schemas(name)
    if isempty(schemas)
        result = record("solver" => name, "description" => get(OTHER_SOLVER_TEXTS, name, ""), "keys_checked" => false,
                        "hint" => "이 솔버에는 아직 키 표가 없습니다. example_text를 따라 쓰십시오.")
        example_text = shortest_example("solver = \"$(name)\"")
        return isempty(example_text) ? result : push!(result, "example_text" => example_text)
    end
    wanted = get(input, "variant", "")
    variants = [schema.variant for schema in schemas]
    if isempty(wanted) && length(schemas) > 1
        return record("solver" => name, "keys_checked" => true, "hint" => "variant를 골라 다시 부르면 키를 모두 보입니다.",
                      "variants" => [record("variant" => schema.variant, "description" => schema.text) for schema in schemas])
    end
    position = findfirst(==(wanted), variants)
    if position === nothing
        throw(OperationError("not_found", "$(repr(wanted)) 갈래가 없습니다"; where="variant", hint=name_hint(wanted, variants)))
    end
    schema = schemas[position]
    result = schema_record(schema)
    example = joinpath(code_root(), schema.example)
    if isfile(example)
        push!(result, "example_text" => read(example, String))
    end
    return result
end

"""
    shortest_example(wanted) -> String

`wanted`라는 글이 든 가장 짧은 예제 케이스의 글. 없으면 빈 글이다. 에이전트는 저장소의 파일을 읽을 수 없으므로 글을 통째로 준다.
"""
function shortest_example(wanted::AbstractString)
    texts = String[]
    for (folder, _, files) in walkdir(joinpath(code_root(), "examples")), file in files
        if endswith(file, ".toml")
            text = read(joinpath(folder, file), String)
            if occursin(wanted, text)
                push!(texts, text)
            end
        end
    end
    return isempty(texts) ? "" : argmin(length, texts)
end
