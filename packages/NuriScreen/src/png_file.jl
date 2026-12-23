# 그림을 PNG 파일의 바이트로 바꾼다. 압축도 직접 한다.
# 출처: PNG <https://www.w3.org/TR/png-3/>, zlib RFC 1950, deflate RFC 1951 (정해진 허프만 부호, 3.2.6절).

# deflate의 길이와 거리 부호: (부호, 가장 작은 값, 덧붙는 비트 수)
function deflate_ranges(first_code, first_value, extra_bits)
    ranges = NTuple{3, Int}[]
    value = first_value
    for (index, bits) in enumerate(extra_bits)
        push!(ranges, (first_code + index - 1, value, bits))
        value += 1 << bits
    end
    return ranges
end

const LONGEST_MATCH = 258
const LENGTH_RANGES = push!(deflate_ranges(257, 3, [0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5]), (285, LONGEST_MATCH, 0))
const DISTANCE_RANGES = deflate_ranges(0, 1, [0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13])

# 비트를 낮은 자리부터 채우는 바이트 열.
mutable struct BitWriter
    bytes::Vector{UInt8}
    waiting::UInt64
    count::Int
end

BitWriter() = BitWriter(UInt8[], UInt64(0), 0)

function write_bits!(writer::BitWriter, value::Integer, count::Integer)
    writer.waiting |= UInt64(value) << writer.count
    writer.count += count
    while writer.count >= 8
        push!(writer.bytes, writer.waiting % UInt8)
        writer.waiting >>= 8
        writer.count -= 8
    end
    return writer
end

# 허프만 부호는 높은 자리부터 적는다.
write_code!(writer, code, count) = write_bits!(writer, bitreverse(UInt32(code)) >> (32 - count), count)

# 정해진 허프만 부호로 글자 (0~255), 끝 (256), 길이 (257~285)를 적는다.
function write_symbol!(writer, symbol)
    if symbol <= 143
        write_code!(writer, 0x30 + symbol, 8)
    elseif symbol <= 255
        write_code!(writer, 0x190 + symbol - 144, 9)
    elseif symbol <= 279
        write_code!(writer, symbol - 256, 7)
    else
        write_code!(writer, 0xc0 + symbol - 280, 8)
    end
end

function write_match!(writer, match_length, distance)
    code, smallest, bits = LENGTH_RANGES[findlast(range -> range[2] <= match_length, LENGTH_RANGES)]
    write_symbol!(writer, code)
    write_bits!(writer, match_length - smallest, bits)
    code, smallest, bits = DISTANCE_RANGES[findlast(range -> range[2] <= distance, DISTANCE_RANGES)]
    write_code!(writer, code, 5)
    write_bits!(writer, distance - smallest, bits)
end

"""
    zlib_bytes(data, distances) -> Vector{UInt8}

`data`를 zlib 꼴로 압축한다. 같은 글을 찾는 거리는 `distances` (바이트)뿐이다. 그림에서는 왼쪽 점과 윗줄이면 넉넉하다.
"""
function zlib_bytes(data::Vector{UInt8}, distances)
    writer = BitWriter()
    write_bits!(writer, 0x0178, 16) # zlib 머리: deflate, 창 32 KB
    write_bits!(writer, 0b011, 3)   # 마지막 묶음, 정해진 허프만 부호
    position = 1
    while position <= length(data)
        best_length, best_distance = 0, 0
        for distance in distances
            found = same_length(data, position, distance)
            if found > best_length
                best_length, best_distance = found, distance
            end
        end
        if best_length >= 3
            write_match!(writer, best_length, best_distance)
            position += best_length
        else
            write_symbol!(writer, Int(data[position]))
            position += 1
        end
    end
    write_symbol!(writer, 256)
    write_bits!(writer, 0, mod(-writer.count, 8))
    return append!(writer.bytes, reinterpret(UInt8, [hton(adler32(data))]))
end

function same_length(data, position, distance)
    if position <= distance
        return 0
    end
    longest = min(LONGEST_MATCH, length(data) - position + 1)
    count = 0
    while count < longest && data[position + count] == data[position + count - distance]
        count += 1
    end
    return count
end

function adler32(data)
    low, high = UInt32(1), UInt32(0)
    for byte in data
        low = (low + byte) % UInt32(65521)
        high = (high + low) % UInt32(65521)
    end
    return high << 16 | low
end

const CRC_TABLE = [foldl((value, _) -> isodd(value) ? 0xedb88320 ⊻ (value >> 1) : value >> 1, 1:8; init=UInt32(byte)) for byte in 0:255]

crc32(data) = ~foldl((value, byte) -> CRC_TABLE[((value ⊻ byte) & 0xff) + 1] ⊻ (value >> 8), data; init=0xffffffff)

"""
    png_bytes(pixels) -> Vector{UInt8}

`pixels[색 (빨강, 초록, 파랑), 가로, 세로]`를 PNG로 바꾼다. 세로는 위에서 아래로 센다.
"""
function png_bytes(pixels::Array{UInt8, 3})
    _, width, height = size(pixels)
    lines = zeros(UInt8, 1 + 3 * width, height) # 줄마다 앞의 0은 "거르지 않음"이다.
    lines[2:end, :] .= reshape(pixels, 3 * width, height)
    io = IOBuffer()
    write(io, UInt8[0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a])
    header = vcat(reinterpret(UInt8, hton.(UInt32[width, height])), UInt8[8, 2, 0, 0, 0])
    for (name, data) in ("IHDR" => header, "IDAT" => zlib_bytes(vec(lines), (3, size(lines, 1))), "IEND" => UInt8[])
        named = vcat(codeunits(name), data)
        write(io, hton(UInt32(length(data))), named, hton(crc32(named)))
    end
    return take!(io)
end
