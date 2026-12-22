# STEP 파일의 글자 형식 (ISO 10303-21)을 읽어 번호가 붙은 기록으로 바꾼다.
# 기하와 위상의 뜻은 다른 파일이 해석한다. 여기서는 문법만 다룬다.

"""
    StepReference(id)

다른 기록을 가리키는 값 `#id`.
"""
struct StepReference
    id::Int
end

"""
    StepEnumeration(name)

열거 값 `.NAME.`. 논리값 `.T.`, `.F.`도 이 형식이다.
"""
struct StepEnumeration
    name::String
end

"""
    StepOmitted()

값이 없음을 나타내는 `\$` 또는 `*`.
"""
struct StepOmitted end

"""
    StepRecord(name, arguments)

`NAME(인자, ...)` 하나. 인자는 수, 문자열, `StepReference`, `StepEnumeration`, 목록 (`Vector{Any}`),
타입이 붙은 값 (`StepRecord`), `StepOmitted` 가운데 하나다.
"""
struct StepRecord
    name::String
    arguments::Vector{Any}
end

# 읽는 자리. 바이트 단위로 읽는다 (구분 기호는 모두 ASCII다).
mutable struct StepScanner
    bytes::Vector{UInt8}
    position::Int
end

function step_syntax_error(scanner::StepScanner, message::AbstractString)
    line = count(==(UInt8('\n')), view(scanner.bytes, 1:min(scanner.position, length(scanner.bytes)))) + 1
    throw(ArgumentError("STEP file syntax error at line $(line): $(message)"))
end

at_end(scanner::StepScanner) = scanner.position > length(scanner.bytes)

function skip_blank!(scanner::StepScanner)
    bytes = scanner.bytes
    while !at_end(scanner)
        byte = bytes[scanner.position]
        if byte <= UInt8(' ')
            scanner.position += 1
        elseif byte == UInt8('/') && scanner.position < length(bytes) && bytes[scanner.position + 1] == UInt8('*')
            # 주석 /* ... */
            scanner.position += 2
            while scanner.position < length(bytes) &&
                  (bytes[scanner.position] != UInt8('*') || bytes[scanner.position + 1] != UInt8('/'))
                scanner.position += 1
            end
            scanner.position += 2
        else
            return nothing
        end
    end
    return nothing
end

function peek_byte(scanner::StepScanner)
    skip_blank!(scanner)
    if at_end(scanner)
        step_syntax_error(scanner, "unexpected end of file")
    end
    return scanner.bytes[scanner.position]
end

function expect_byte!(scanner::StepScanner, expected::Char)
    found = peek_byte(scanner)
    if found != UInt8(expected)
        step_syntax_error(scanner, "expected $(repr(expected)), got $(repr(Char(found)))")
    end
    scanner.position += 1
    return nothing
end

is_digit_byte(byte::UInt8) = UInt8('0') <= byte <= UInt8('9')

function is_name_byte(byte::UInt8)
    is_letter = UInt8('A') <= byte <= UInt8('Z') || UInt8('a') <= byte <= UInt8('z')
    return is_letter || is_digit_byte(byte) || byte == UInt8('_') || byte == UInt8('-') || byte == UInt8('!')
end

function read_while!(accept, scanner::StepScanner)
    start = scanner.position
    while !at_end(scanner) && accept(scanner.bytes[scanner.position])
        scanner.position += 1
    end
    return String(scanner.bytes[start:(scanner.position - 1)])
end

# 작은따옴표 문자열. 안의 ''는 ' 하나다. 국제 문자 코드 (\X2\ 등)는 바꾸지 않고 둔다.
function read_quoted!(scanner::StepScanner, quote_byte::UInt8)
    scanner.position += 1
    content = UInt8[]
    while true
        if at_end(scanner)
            step_syntax_error(scanner, "unterminated string")
        end
        byte = scanner.bytes[scanner.position]
        scanner.position += 1
        if byte == quote_byte
            if !at_end(scanner) && scanner.bytes[scanner.position] == quote_byte
                push!(content, quote_byte)
                scanner.position += 1
            else
                break
            end
        else
            push!(content, byte)
        end
    end
    text = String(content)
    return isvalid(text) ? text : String(map(byte -> byte < 0x80 ? byte : UInt8('?'), codeunits(text)))
end

function read_step_number!(scanner::StepScanner)
    accept(byte) = is_digit_byte(byte) || byte in (UInt8('+'), UInt8('-'), UInt8('.'), UInt8('e'), UInt8('E'))
    text = read_while!(accept, scanner)
    integer = tryparse(Int, text)
    if integer !== nothing
        return integer
    end
    value = tryparse(Float64, text)
    if value === nothing
        step_syntax_error(scanner, "bad number $(repr(text))")
    end
    return value
end

function read_step_value!(scanner::StepScanner)
    byte = peek_byte(scanner)
    if byte == UInt8('#')
        scanner.position += 1
        id = tryparse(Int, read_while!(is_digit_byte, scanner))
        if id === nothing
            step_syntax_error(scanner, "bad reference")
        end
        return StepReference(id)
    elseif byte == UInt8('(')
        return read_step_list!(scanner)
    elseif byte == UInt8('\'') || byte == UInt8('"')
        return read_quoted!(scanner, byte)
    elseif byte == UInt8('$') || byte == UInt8('*')
        scanner.position += 1
        return StepOmitted()
    elseif byte == UInt8('.')
        scanner.position += 1
        name = read_while!(is_name_byte, scanner)
        expect_byte!(scanner, '.')
        return StepEnumeration(uppercase(name))
    elseif is_digit_byte(byte) || byte == UInt8('+') || byte == UInt8('-')
        return read_step_number!(scanner)
    end
    return read_step_record!(scanner)
end

function read_step_list!(scanner::StepScanner)
    expect_byte!(scanner, '(')
    values = Any[]
    if peek_byte(scanner) == UInt8(')')
        scanner.position += 1
        return values
    end
    while true
        push!(values, read_step_value!(scanner))
        separator = peek_byte(scanner)
        scanner.position += 1
        if separator == UInt8(')')
            return values
        elseif separator != UInt8(',')
            step_syntax_error(scanner, "expected ',' or ')', got $(repr(Char(separator)))")
        end
    end
end

function read_step_record!(scanner::StepScanner)
    skip_blank!(scanner)
    name = uppercase(read_while!(is_name_byte, scanner))
    if isempty(name)
        step_syntax_error(scanner, "expected a name, got $(repr(Char(peek_byte(scanner))))")
    end
    return StepRecord(name, read_step_list!(scanner))
end

# `;`까지 건너뛴다. 문자열 안의 `;`는 끝이 아니다.
function skip_statement!(scanner::StepScanner)
    while !at_end(scanner)
        skip_blank!(scanner)
        if at_end(scanner)
            return nothing
        end
        byte = scanner.bytes[scanner.position]
        if byte == UInt8('\'')
            read_quoted!(scanner, byte)
        else
            scanner.position += 1
            if byte == UInt8(';')
                return nothing
            end
        end
    end
    return nothing
end

"""
    parse_step_text(bytes) -> Dict{Int, Vector{StepRecord}}

STEP 글자 파일의 `#번호 = ...;` 기록을 모두 읽는다. 단순 기록은 `StepRecord` 하나, 복합 기록
`#n = (A(...) B(...));`은 여러 개다. 머리말과 구역 표시는 건너뛴다.
"""
function parse_step_text(bytes::Vector{UInt8})
    scanner = StepScanner(bytes, 1)
    skip_blank!(scanner)
    if !startswith(String(bytes[scanner.position:min(scanner.position + 11, length(bytes))]), "ISO-10303-21")
        throw(ArgumentError("not a STEP file: it must start with ISO-10303-21"))
    end
    instances = Dict{Int, Vector{StepRecord}}()
    while true
        skip_blank!(scanner)
        if at_end(scanner)
            break
        end
        if scanner.bytes[scanner.position] != UInt8('#')
            skip_statement!(scanner)
            continue
        end
        reference = read_step_value!(scanner)
        expect_byte!(scanner, '=')
        records = StepRecord[]
        if peek_byte(scanner) == UInt8('(')
            scanner.position += 1
            while peek_byte(scanner) != UInt8(')')
                push!(records, read_step_record!(scanner))
            end
            scanner.position += 1
        else
            push!(records, read_step_record!(scanner))
        end
        expect_byte!(scanner, ';')
        instances[reference.id] = records
    end
    if isempty(instances)
        throw(ArgumentError("STEP file has no data records"))
    end
    return instances
end
