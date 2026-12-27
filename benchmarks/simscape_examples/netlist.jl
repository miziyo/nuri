# PC에서 뽑은 Simscape 모델의 넷리스트 (`*.netlist.txt`)를 읽는다.

struct NetlistBlock
    path::String
    library::String                     # 라이브러리 블록이면 `fl_lib/...`, 아니면 빈 문자열
    type::String                        # Simulink 기본 블록이면 BlockType, 아니면 빈 문자열
    parameters::Dict{String, String}
    ports::Vector{Pair{String, String}} # Simscape 포트 (L1, R1, ...)와 마디 이름
    tables::Vector{Pair{String, String}} # 딸린 자료 이름과 CSV 경로
end

struct Netlist
    model::String
    folder::String
    settings::Dict{String, String}
    blocks::Dict{String, NetlistBlock}
    order::Vector{String}
    sources::Dict{Tuple{String, Int}, Tuple{String, Int}} # 신호선: 도착 (경로, 포트) => 출발 (경로, 포트)
    workspace::Dict{String, ExpressionValue}
    duplicates::Set{String}                              # 이름이 같은 블록이 둘 이상인 경로
end

# 경로의 `//`는 이름 안의 빗금이다. 구분하는 빗금은 하나뿐인 것이다.
const PATH_PATTERN = r"^(.*[^/])/((?:[^/](?:[^/]|//)*)?)$"s

function parent_path(path)
    found = match(PATH_PATTERN, path)
    return isnothing(found) ? path : String(found[1])
end

function signal_end(text)
    colon = findlast(':', text)
    if isnothing(colon) || colon == firstindex(text) || colon == lastindex(text)
        throw(ArgumentError("블록 경로와 포트 번호가 필요합니다"))
    end
    # 번호 뒤에 `(trigger)` 같은 설명이 붙으면 신호 포트가 아니라 제어 포트다. 0번으로 둔다.
    number = tryparse(Int, text[nextind(text, colon):end])
    return (String(text[1:prevind(text, colon)]), something(number, 0))
end

# 블록 이름 안에도 ' -> '가 올 수 있다. 포트 표기 뒤에서 다음 경로가 시작되는 자리만 고른다.
function signal_connection(line, model)
    parts = split(line, " -> "; limit=3)
    if length(parts) == 2
        return signal_end(parts[1]), signal_end(parts[2])
    end
    connection = nothing
    for arrow in findall(" -> ", line)
        from = SubString(line, firstindex(line), prevind(line, first(arrow)))
        to = SubString(line, nextind(line, last(arrow)))
        if !occursin(r":\d+(?: *\([^()]+\))?$", from) || !startswith(to, model * "/")
            continue
        end
        if !isnothing(connection)
            throw(ArgumentError("신호 연결을 나타내는 화살표가 여러 개입니다"))
        end
        connection = (signal_end(from), signal_end(to))
    end
    if isnothing(connection)
        throw(ArgumentError("신호 연결의 출발 포트와 도착 경로를 찾지 못했습니다"))
    end
    return connection
end

const DATA_FILE_PATTERN = r"(?:^| = )크기 \[([\d ]+)\], 값은 (data/.*?\.csv)|^(data/.*?\.csv)"

read_table(path) = readdlm(path, ',', Float64; comments=false)

# 내보내기 코드는 3차원 이상을 첫 축 × 나머지 축의 곱으로 적는다.
# MATLAB과 Julia가 같은 열 우선 순서를 쓰므로 reshape만으로 원래 축을 복원한다.
function read_multidimensional_table(path, sizes)
    if length(sizes) < 3 || any(size_value -> size_value <= 0, sizes)
        throw(ArgumentError("다차원 자료의 각 축 길이는 양수여야 합니다"))
    end
    return open(path, "r") do io
        header = match(r"^# 크기 \[([\d ]+)\],", readline(io))
        if isnothing(header) || parse.(Int, split(header[1])) != sizes
            throw(ArgumentError("다차원 자료의 머리글과 넷리스트의 크기가 다릅니다"))
        end
        flat = readdlm(io, ',', Float64; comments=false)
        columns = foldl(Base.checked_mul, sizes[2:end])
        if size(flat) != (sizes[1], columns)
            throw(DimensionMismatch("다차원 자료의 행 또는 열 수가 선언과 다릅니다"))
        end
        return reshape(flat, sizes...)
    end
end

function read_netlist(folder)
    model = basename(folder)
    settings = Dict{String, String}()
    blocks = Dict{String, NetlistBlock}()
    order = String[]
    sources = Dict{Tuple{String, Int}, Tuple{String, Int}}()
    workspace = Dict{String, ExpressionValue}()
    duplicates = Set{String}()
    section = "settings"
    block = nothing
    for line in eachline(joinpath(folder, "$model.netlist.txt"))
        if startswith(line, "## ")
            section = startswith(line, "## 블록") ? "blocks" : startswith(line, "## 신호") ? "signals" :
                contains(line, "작업 공간 변수") ? "workspace" : "other"
            if startswith(line, "## MATLAB Function: ") && haskey(blocks, line[21:end])
                section = "function"
                block = blocks[line[21:end]]
            end
        elseif section == "function"
            # MATLAB Function 블록의 표본 시각과 첫 줄 (이름, 입력, 매개변수)만 남긴다.
            if (found = match(r"^sample time: ([\d.]+)", line)) !== nothing
                block.parameters["SampleTime"] = found[1]
            elseif startswith(line, "function ") && !haskey(block.parameters, "#function")
                block.parameters["#function"] = strip(line)
            end
        elseif section == "settings" && contains(line, ": ")
            key, value = split(line, ": "; limit=2)
            settings[key] = value
        elseif section == "signals" && contains(line, " -> ")
            from, to = signal_connection(line, model)
            sources[to] = from
        elseif section == "workspace" && contains(line, " = ")
            name, text = split(line, " = "; limit=2)
            value = try_value(text, workspace, folder)
            if !isnothing(value)
                workspace[name] = value
            end
        elseif section == "blocks" && startswith(line, "### ")
            path = String(line[5:end])
            if haskey(blocks, path)
                # 줄바꿈이나 빈칸만 다른 이름은 넷리스트에서 같아진다. 어느 블록의 신호인지 알 수 없다.
                # Simscape 블록은 마디로 이어지므로 번호를 붙여 따로 둔다.
                push!(duplicates, path)
                path = "$path #$(count(==(path), order) + 1)"
            end
            block = NetlistBlock(path, "", "", Dict(), [], [])
            push!(order, path)
            blocks[path] = block
        elseif section == "blocks" && !isnothing(block)
            read_block_line!(blocks, block.path, line)
        end
    end
    return Netlist(model, folder, settings, blocks, order, sources, workspace, duplicates)
end

function read_block_line!(blocks, path, line)
    block = blocks[path]
    if startswith(line, "library: ")
        blocks[path] = NetlistBlock(path, line[10:end], block.type, block.parameters, block.ports, block.tables)
    elseif startswith(line, "type: ")
        blocks[path] = NetlistBlock(path, block.library, line[7:end], block.parameters, block.ports, block.tables)
    elseif (found = match(r"^  ([LR]\d+): (n\d+)", line)) !== nothing
        push!(block.ports, found[1] => found[2])
    elseif (found = match(r"^  자료 (.*?): (data/.*?\.csv)", line)) !== nothing
        push!(block.tables, found[1] => found[2])
    elseif (found = match(r"^  \(ssc 부품: ([\w.]+)\)", line)) !== nothing
        block.parameters["#ssc"] = found[1]
    elseif (found = match(r"^  (\w+): (.*)$", line)) !== nothing
        block.parameters[found[1]] = found[2]
    end
    return nothing
end

# 값의 글을 읽는다. 이미 계산한 값이 ` = ` 뒤에 있으면 그것을 쓴다. 숫자가 아니면 nothing이다.
# 계산한 값은 기본 작업 공간 `workspace`로 구한 것이다. 식의 이름을 마스크가 다른 값으로 가리면 식을 다시 계산한다.
function try_value(text, names, folder; workspace=names)
    found = match(DATA_FILE_PATTERN, text)
    if found !== nothing
        path = joinpath(folder, something(found[2], found[3]))
        sizes = isnothing(found[1]) ? Int[] : parse.(Int, split(found[1]))
        if length(sizes) > 2
            return read_multidimensional_table(path, sizes)
        end
        values = read_table(path)
        if length(sizes) == 2 && size(values) != Tuple(sizes) && length(values) == prod(sizes)
            values = reshape(values, sizes...)
        end
        return normalized(values)
    end
    equal = findlast(" = ", text)
    candidates = isnothing(equal) ? [text] : [text[last(equal)+1:end], text[1:first(equal)-1]]
    if length(candidates) == 2 && is_masked(candidates[2], names, workspace)
        reverse!(candidates)
    end
    for candidate in candidates
        try
            return evaluate_expression(candidate, names)
        catch error
            if !isa(error, Union{ArgumentError, DimensionMismatch, MethodError, DomainError})
                rethrow()
            end
        end
    end
    return nothing
end

# 식에 나오는 이름 가운데 마스크의 값이 기본 작업 공간의 값과 다른 것이 있는지 본다.
function is_masked(expression, names, workspace)
    return any(eachmatch(r"(?<![\w.])[A-Za-z]\w*", expression)) do found
        name = found.match
        haskey(names, name) && haskey(workspace, name) && !isequal(names[name], workspace[name])
    end
end

"""
    PhysicalValue

Simscape 매개변수 한 줄이다. `value`는 SI 값 (숫자, 행렬, 열거 이름, 논리값)이거나 읽지 못했으면 `nothing`이다.
`target`은 초기 목표가 아니면 `:none`, 켜졌으면 `:on`, 꺼졌으면 `:off`다.
"""
struct PhysicalValue
    value::Any
    target::Symbol
    priority::String
    text::String
end

function physical_value(netlist, block, text)
    target, priority = :none, ""
    body = text
    found = match(r"^(.*) \(specify (on|off), (\w+)\)$", text)
    if found !== nothing
        body, target, priority = found[1], Symbol(found[2]), found[3]
    end
    unit = ""
    found = match(r"^(.*) \[([^\[\]]*)\]$", body)
    if found !== nothing
        body, unit = found[1], found[2]
    end
    enumeration = match(r"= (\w+) \([\w.]+\)$", body)
    if enumeration !== nothing
        name = String(enumeration[1])
        value = name == "on" ? true : name == "off" ? false : name
    elseif (found = match(r"^(true|false) = [01]$", body)) !== nothing
        value = found[1] == "true"
    else
        value = try_value(body, block_names(netlist, block.path), netlist.folder; netlist.workspace)
        if !isnothing(value)
            value = to_si(value, unit)
        end
    end
    return PhysicalValue(value, target, priority, text)
end

# 마스크의 초기화 코드가 만드는 값. 코드는 자료에 없어서 뜻으로 정했다. 실린더의 안지름 D는 피스톤 면적 A에서 나온다.
# 7단 변속기의 처음 클러치 상태는 처음 단 (후진, 중립)의 클러치 표다.
const MASK_CODE_VALUES = Dict(
    "ActuationCircuitWithCustomPneumaticComponents/Double-Acting Pneumatic Actuator" => ("D" => "2*sqrt(A/pi)"),
    "TransmissionTestbed/Transmission/7-Speed Lepelletier/Actuator dynamics" => ("x_initial" => "[1 0 0 1 0 1]"),
    "TransmissionFaultDetection/7-Speed Lepelletier/Actuator dynamics" => ("x_initial" => "[0 0 0 1 0 1]"))

# 블록이 볼 수 있는 이름: 기본 작업 공간과 바깥 마스크의 매개변수. 안쪽 마스크가 바깥 것을 가린다.
function block_names(netlist, path)
    outer = contains(path, "/") ? parent_path(path) : ""
    if isempty(outer) || outer == path
        return netlist.workspace
    end
    names = block_names(netlist, outer)
    mask = get(netlist.blocks, outer, nothing)
    if isnothing(mask) || isempty(mask.parameters)
        return names
    end
    inner = copy(names)
    for (key, text) in mask.parameters
        value = try_value(text, names, netlist.folder; netlist.workspace)
        if !isnothing(value)
            inner[key] = value
        end
    end
    if haskey(MASK_CODE_VALUES, outer)
        name, text = MASK_CODE_VALUES[outer]
        inner[name] = try_value(text, inner, netlist.folder)
    end
    return inner
end
