# 조작 등록표. CLI와 MCP는 이 표에서 이름, 설명, 입력 칸을 읽어 저절로 만들어진다.

"""
    InputField(name, type, text; required=false, default=nothing, choices=String[])

조작의 입력 칸. `type`은 `:string`, `:integer`, `:number`, `:boolean`, `:strings`, `:object`, `:objects`다.
"""
struct InputField
    name::String
    type::Symbol
    text::String
    required::Bool
    default::Any
    choices::Vector{String}
end

InputField(name, type::Symbol, text; required=false, default=nothing, choices=String[]) = InputField(name, type, text, required, default, choices)

"""
    Operation(name, text, fields, handler; read_only)

에이전트가 부르는 조작. `handler(project, input)`은 JSON으로 쓸 수 있는 값을 돌려주고, 실패하면 `OperationError`를 던진다.
`read_only`가 참이면 파일도 풀이도 바꾸지 않는다.
"""
struct Operation
    name::String
    text::String
    fields::Vector{InputField}
    handler::Any
    read_only::Bool
end

Operation(name, text, fields, handler; read_only::Bool) = Operation(name, text, fields, handler, read_only)

const OPERATIONS = Dict{String, Operation}()

"""
    register_operation!(operation)

조작을 등록한다. 이름은 `대상_동작` 꼴이다. 같은 이름이 있으면 오류를 던진다.
"""
function register_operation!(operation::Operation)
    if !occursin(r"^[a-z]+(_[a-z]+)+$", operation.name)
        throw(ArgumentError("operation name must look like target_action, got $(repr(operation.name))"))
    elseif haskey(OPERATIONS, operation.name)
        throw(ArgumentError("operation $(operation.name) is already registered"))
    end
    OPERATIONS[operation.name] = operation
    return nothing
end

"""
    available_operations() -> Vector{Operation}

이름 순서로 늘어놓은 모든 조작.
"""
available_operations() = [OPERATIONS[name] for name in sort!(collect(keys(OPERATIONS)))]

"""
    find_operation(name) -> Operation

이름으로 조작을 찾는다. 없으면 `unknown_operation` 오류를 던진다.
"""
function find_operation(name::AbstractString)
    if !haskey(OPERATIONS, name)
        throw(OperationError("unknown_operation", "$(repr(name)) 조작이 없습니다"; hint=name_hint(name, sort!(collect(keys(OPERATIONS))))))
    end
    return OPERATIONS[name]
end

"""
    call_operation(project, name, input) -> value

입력을 검사하고 조작을 부른다. 예상한 실패는 모두 `OperationError`로 바꿔 던진다.
"""
function call_operation(project::Project, name::AbstractString, input::AbstractDict)
    operation = find_operation(name)
    check_input(operation, input)
    try
        return operation.handler(project, input)
    catch exception
        if exception isa Union{ArgumentError, ErrorException, SystemError, Base.IOError, DimensionMismatch, KeyError}
            throw(OperationError("failed", sprint(showerror, exception)))
        end
        rethrow()
    end
end

function check_input(operation::Operation, input::AbstractDict)
    names = [field.name for field in operation.fields]
    for name in sort!(collect(keys(input)))
        if name ∉ names
            throw(OperationError("invalid_input", "$(operation.name)에는 $(repr(name)) 칸이 없습니다"; where=name, hint=name_hint(name, names)))
        end
    end
    for field in operation.fields
        if !haskey(input, field.name)
            if field.required
                throw(OperationError("invalid_input", "$(field.name) 칸이 필요합니다: $(field.text)"; where=field.name))
            end
        elseif !has_field_type(field.type, input[field.name])
            throw(OperationError("invalid_input", "$(field.name) 칸에는 $(FIELD_TEXTS[field.type])이(가) 와야 합니다"; where=field.name, hint=field.text))
        elseif !isempty(field.choices) && input[field.name] ∉ field.choices
            throw(OperationError("invalid_input", "$(field.name) 칸에 쓸 수 없는 값입니다"; where=field.name, hint=name_hint(string(input[field.name]), field.choices)))
        end
    end
end

const FIELD_TEXTS = Dict(:string => "글", :integer => "정수", :number => "수", :boolean => "true나 false", :strings => "글의 목록",
                         :object => "객체", :objects => "객체의 목록")

function has_field_type(type::Symbol, value)
    if type == :string
        return value isa AbstractString
    elseif type == :integer
        return value isa Integer && !isa(value, Bool)
    elseif type == :number
        return is_number(value)
    elseif type == :boolean
        return value isa Bool
    elseif type == :strings
        return value isa AbstractVector && all(item -> item isa AbstractString, value)
    elseif type == :object
        return value isa AbstractDict
    end
    return value isa AbstractVector && all(item -> item isa AbstractDict, value)
end

"""
    error_record(exception) -> JsonRecord

오류를 `{code, message, where, hint}`로 바꾼다. 예상하지 못한 오류의 `code`는 `"internal"`이다.
"""
error_record(exception::OperationError) =
    record("code" => exception.code, "message" => exception.message, "where" => exception.where, "hint" => exception.hint)
error_record(exception) = record("code" => "internal", "message" => first(sprint(showerror, exception), 2000), "where" => "", "hint" => "")
