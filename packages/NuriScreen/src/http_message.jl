# HTTP/1.1 요청 하나를 읽고 답 하나를 쓴다. 표준 라이브러리만 쓴다. 답마다 연결을 닫는다.

const LONGEST_HEAD_BYTES = 32 * 1024
const LONGEST_BODY_BYTES = 32 * 1024^2

struct HttpRequest
    method::String
    path::String
    query::String
    headers::Dict{String, String}
    body::Vector{UInt8}
end

# 틀린 요청에 돌려줄 상태 번호.
struct HttpProblem <: Exception
    status::Int
    message::String
end

const STATUS_TEXTS = Dict(200 => "OK", 400 => "Bad Request", 403 => "Forbidden", 404 => "Not Found", 405 => "Method Not Allowed", 409 => "Conflict",
                          411 => "Length Required", 413 => "Content Too Large", 415 => "Unsupported Media Type", 431 => "Request Header Fields Too Large",
                          500 => "Internal Server Error")

"""
    read_request(io) -> HttpRequest 또는 nothing

요청을 읽는다. 상대가 아무것도 보내지 않고 닫으면 `nothing`이다. 너무 크거나 꼴이 틀리면 `HttpProblem`을 던진다.
"""
function read_request(io::IO)
    head = UInt8[]
    while !endswith_blank_line(head)
        if eof(io)
            return isempty(head) ? nothing : throw(HttpProblem(400, "요청이 끊겼습니다"))
        elseif length(head) >= LONGEST_HEAD_BYTES
            throw(HttpProblem(431, "요청의 머리가 너무 깁니다"))
        end
        push!(head, read(io, UInt8))
    end
    lines = split(String(head), "\r\n"; keepempty=false)
    parts = isempty(lines) ? SubString{String}[] : split(lines[1], ' ')
    if length(parts) != 3 || !startswith(parts[2], "/")
        throw(HttpProblem(400, "요청의 첫 줄이 틀렸습니다"))
    end
    headers = Dict{String, String}()
    for line in lines[2:end]
        name, value = split_once(line, ':')
        headers[lowercase(strip(name))] = strip(value)
    end
    path, query = split_once(parts[2], '?')
    return HttpRequest(parts[1], percent_decode(path), query, headers, read_body(io, headers))
end

endswith_blank_line(head) = length(head) >= 4 && view(head, length(head)-3:length(head)) == b"\r\n\r\n"

function split_once(text, separator)
    position = findfirst(separator, text)
    return position === nothing ? (String(text), "") : (String(text[1:prevind(text, position)]), String(text[nextind(text, position):end]))
end

function read_body(io::IO, headers)
    if haskey(headers, "transfer-encoding")
        throw(HttpProblem(411, "Content-Length가 필요합니다"))
    end
    count = tryparse(Int, get(headers, "content-length", "0"))
    if count === nothing || count < 0
        throw(HttpProblem(400, "Content-Length가 틀렸습니다"))
    elseif count > LONGEST_BODY_BYTES
        throw(HttpProblem(413, "요청이 너무 큽니다"))
    end
    body = read(io, count)
    if length(body) < count
        throw(HttpProblem(400, "요청이 끊겼습니다"))
    end
    return body
end

function percent_decode(text::AbstractString)
    bytes = UInt8[]
    source = codeunits(text)
    position = 1
    while position <= length(source)
        code = source[position] == UInt8('%') && position + 2 <= length(source) ? tryparse(UInt8, String(source[position+1:position+2]); base=16) : nothing
        push!(bytes, something(code, source[position]))
        position += code === nothing ? 1 : 3
    end
    decoded = String(bytes)
    if !isvalid(decoded) || occursin('\0', decoded)
        throw(HttpProblem(400, "주소에 쓸 수 없는 글자가 있습니다"))
    end
    return decoded
end

# 화면의 코드와 모양은 이 서버의 파일만 쓴다. 사용자가 넣은 CSS도 바깥 주소를 부르지 못한다.
const PAGE_RULES = "default-src 'self'; img-src 'self' data:; frame-ancestors 'none'; base-uri 'none'; form-action 'none'"

function write_response(io::IO, status::Integer, type::AbstractString, body; send_body::Bool=true)
    write(io, "HTTP/1.1 $(status) $(STATUS_TEXTS[status])\r\nContent-Type: $(type)\r\nContent-Length: $(sizeof(body))\r\n",
          "Cache-Control: no-cache\r\nX-Content-Type-Options: nosniff\r\nCross-Origin-Resource-Policy: same-origin\r\n",
          "Content-Security-Policy: $(PAGE_RULES)\r\nConnection: close\r\n\r\n", send_body ? body : "")
end
