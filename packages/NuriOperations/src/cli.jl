# 명령줄에서 조작을 부른다: `case_check`는 `nuri.jl case check <파일>`이 된다.

"""
    operations_cli(args; root=pwd()) -> Int 또는 nothing

명령줄 인자로 조작을 부르고 결과를 JSON으로 찍는다. 조작의 이름이 아니면 `nothing`을 돌려준다.
성공이면 0, 조작이 실패했거나 `case_check`가 문제를 찾았으면 1이다. 오류는 표준 오류로 찍는다.

- 이름 없는 인자는 꼭 필요한 칸에 차례대로 들어간다. 나머지는 `--칸 값`이다.
- `--input '{…}'`는 입력 전체를 JSON으로 준다. `--input -`는 표준 입력에서 읽는다.
- `--project <폴더>`는 프로젝트 폴더다. 적지 않으면 지금 폴더다.
"""
function operations_cli(args::AbstractVector{<:AbstractString}; root::AbstractString=pwd())
    if args == ["operations"]
        println(operations_help())
        return 0
    elseif length(args) < 2 || !haskey(OPERATIONS, "$(args[1])_$(args[2])")
        return nothing
    end
    operation = OPERATIONS["$(args[1])_$(args[2])"]
    if "--help" in args
        println(operation_help(operation))
        return 0
    end
    try
        input, folder = parse_cli_input(operation, args[3:end], root)
        value = call_operation(Project(folder), operation.name, input)
        println(json_text(value; indent=2))
        found_problem = value isa JsonRecord && haskey(value, "ok") && !value["ok"]
        return found_problem ? 1 : 0
    catch exception
        if !isa(exception, OperationError)
            rethrow()
        end
        println(stderr, json_text(record("error" => error_record(exception)); indent=2))
        return 1
    end
end

function parse_cli_input(operation::Operation, args, root)
    input = Dict{String, Any}()
    folder = root
    waiting = [field for field in operation.fields if field.required]
    position = 1
    while position <= length(args)
        argument = args[position]
        if !startswith(argument, "--")
            filter!(field -> !haskey(input, field.name), waiting)
            if isempty(waiting)
                throw(OperationError("invalid_input", "남는 인자입니다: $(argument)"; hint=operation_help(operation)))
            end
            input[waiting[1].name] = cli_value(waiting[1], argument)
            position += 1
            continue
        end
        name = replace(argument[3:end], '-' => '_')
        fields = [field for field in operation.fields if field.name == name]
        has_value = position < length(args)
        is_flag = !isempty(fields) && fields[1].type == :boolean && (!has_value || args[position + 1] ∉ ("true", "false"))
        if is_flag
            input[name] = true
            position += 1
            continue
        elseif !has_value
            throw(OperationError("invalid_input", "$(argument) 뒤에 값이 없습니다"; where=name))
        end
        text = args[position + 1]
        if name == "project"
            folder = text
        elseif name == "input"
            merge!(input, parse_input_object(text == "-" ? read(stdin, String) : text))
        elseif isempty(fields)
            throw(OperationError("invalid_input", "$(operation.name)에는 $(argument) 칸이 없습니다"; where=name, hint=operation_help(operation)))
        else
            input[name] = cli_value(fields[1], text)
        end
        position += 2
    end
    return input, folder
end

function parse_input_object(text)
    value = parse_json(text)
    if !isa(value, AbstractDict)
        throw(OperationError("invalid_input", "--input에는 JSON 객체가 옵니다"; where="input"))
    end
    return value
end

# 글은 그대로, 글의 목록은 쉼표로 나눠서, 나머지는 JSON으로 읽는다.
function cli_value(field::InputField, text::AbstractString)
    if field.type == :string
        return String(text)
    elseif field.type == :strings && !startswith(text, "[")
        return String.(split(text, ','))
    end
    return parse_json(text)
end

function operations_help()
    lines = ["조작 (자세한 것: nuri.jl <대상> <동작> --help)"]
    for operation in available_operations()
        push!(lines, "  $(rpad(replace(operation.name, '_' => ' '; count=1), 18)) $(operation.text)")
    end
    return join(lines, "\n")
end

function operation_help(operation::Operation)
    positional = join(["<$(field.name)>" for field in operation.fields if field.required], " ")
    lines = ["nuri.jl $(replace(operation.name, '_' => ' '; count=1)) $(positional)", operation.text]
    for field in operation.fields
        notes = field.required ? " (필요)" : field.default === nothing ? "" : " (기본 $(json_text(field.default)))"
        push!(lines, "  --$(rpad(field.name, 12)) $(field.text)$(notes)")
    end
    push!(lines, "  --input        입력 전체를 JSON으로 준다. -는 표준 입력", "  --project      프로젝트 폴더. 적지 않으면 지금 폴더")
    return join(lines, "\n")
end
