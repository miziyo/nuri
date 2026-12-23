# 형상 그림: PNG 쓰기, 보이는 면과 번호, 강조, 조작 shape_image, MCP로 보내는 그림.

using Base64: base64decode
import Zlib_jll

# 표준 라이브러리의 zlib로 풀어 본다. 우리 압축 코드와 따로 만든 것이라 서로 확인이 된다.
function unpacked(data, size)
    result = zeros(UInt8, size)
    written = Ref{Culong}(size)
    status = ccall((:uncompress, Zlib_jll.libz), Cint, (Ptr{UInt8}, Ref{Culong}, Ptr{UInt8}, Culong), result, written, data, length(data))
    return status == 0 && written[] == size ? result : nothing
end

zlib_crc(data) = ccall((:crc32, Zlib_jll.libz), Culong, (Culong, Ptr{UInt8}, Cuint), 0, data, length(data))

# PNG를 읽어 pixels[색, 가로, 세로]로 돌려준다. 조각마다 검사 값을 본다.
function read_png(bytes)
    @test bytes[1:8] == UInt8[0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a]
    number(at) = Int(ntoh(reinterpret(UInt32, bytes[at:(at + 3)])[1]))
    chunks, at = Dict{String, Vector{UInt8}}(), 9
    while at < length(bytes)
        size = number(at)
        @test number(at + 8 + size) == zlib_crc(bytes[(at + 4):(at + 7 + size)])
        chunks[String(bytes[(at + 4):(at + 7)])] = bytes[(at + 8):(at + 7 + size)]
        at += 12 + size
    end
    width, height = Int.(ntoh.(reinterpret(UInt32, chunks["IHDR"][1:8])))
    lines = reshape(unpacked(chunks["IDAT"], (1 + 3 * width) * height), 1 + 3 * width, height)
    @test all(iszero, lines[1, :])
    return reshape(lines[2:end, :], 3, width, height)
end

# 크기가 size_mm인 상자의 STL (mm)
function box_stl(size_mm)
    corner(bits) = join([bits[axis] * size_mm[axis] for axis in 1:3], " ")
    lines = ["solid box"]
    for axis in 1:3, side in 0:1
        u, v = side == 1 ? (mod1(axis + 1, 3), mod1(axis + 2, 3)) : (mod1(axis + 2, 3), mod1(axis + 1, 3))
        at(first_bit, second_bit) = corner(ntuple(place -> place == axis ? side : place == u ? first_bit : second_bit, 3))
        for triangle in (((0, 0), (1, 0), (1, 1)), ((0, 0), (1, 1), (0, 1)))
            append!(lines, ["facet normal 0 0 0", "outer loop", ["vertex $(at(bits...))" for bits in triangle]..., "endloop", "endfacet"])
        end
    end
    return join(push!(lines, "endsolid box"), "\n")
end

@testset "PNG 쓰기" begin
    noisy = UInt8[(7 * x * y + 31 * color * x + y^2) % 256 for color in 1:3, x in 1:61, y in 1:37]
    flat = fill(0xc8, 3, 700, 500)
    flat[:, 100:300, 200:250] .= 0x10
    for pixels in (noisy, flat, fill(0x90, 3, 1, 1))
        @test read_png(NuriScreen.png_bytes(pixels)) == pixels
    end
    @test length(NuriScreen.png_bytes(flat)) < length(flat) ÷ 100
end

@testset "형상 그림" begin
    with_project() do project, folder
        write(joinpath(folder, "box.stl"), box_stl((40, 20, 10)))
        draw(; input...) = call(project, "shape_image"; path="box.stl", stl_scale=0.001, input...)
        pixels_of(answer) = read_png(read(joinpath(folder, answer["image_file"])))
        faces = Dict(face["number"] => face for face in call(project, "shape_inspect"; path="box.stl", stl_scale=0.001)["faces"])
        sees(face, axis, side) = isapprox(face["normal"][axis], side; atol=1e-9)
        number(axis, side) = only(number for (number, face) in faces if sees(face, axis, side))
        numbers_in(answer, view) = Set(face["label"] for face in answer["faces"] if view in face["views"])

        main = draw()
        @test main["size_mm"] ≈ [40, 20, 10]
        @test numbers_in(main, "front") == Set([number(2, -1)]) && numbers_in(main, "right") == Set([number(1, 1)]) && numbers_in(main, "top") == Set([number(3, 1)])
        @test numbers_in(main, "corner") == Set([number(2, -1), number(1, 1), number(3, 1)])
        opposite = draw(view="opposite")
        @test numbers_in(opposite, "back") == Set([number(2, 1)]) && numbers_in(opposite, "left") == Set([number(1, -1)]) && numbers_in(opposite, "bottom") == Set([number(3, -1)])
        @test numbers_in(opposite, "far_corner") == Set([number(2, 1), number(1, -1), number(3, -1)])
        @test size(pixels_of(main)) == (3, 1200, 900)

        # 앞에서 본 상자는 가로 1200점의 82%이고, 세로는 그 10/40이다. 강조한 면은 주황색이다.
        plain, orange = pixels_of(draw(view="front", numbers=false)), pixels_of(draw(view="front", numbers=false, faces=[string(number(2, -1))]))
        middle_row, middle_column = plain[1, :, 450], plain[1, 600, :]
        @test count(<(0xff), middle_row) ≈ 984 atol = 3
        @test count(<(0xff), middle_column) ≈ 246 atol = 3
        @test plain[1, 600, 450] <= plain[3, 600, 450] && orange[1, 600, 450] > 2 * orange[3, 600, 450]
        # 뒤의 면을 강조해도 앞에서는 보이지 않는다.
        @test pixels_of(draw(view="front", numbers=false, faces=[string(number(2, 1))])) == plain
        @test !haskey(draw(view="front", numbers=false), "faces")

        @test failure(project, "shape_image"; path="box.stl", faces=["nothing"]) == ("not_found", "faces")
        @test failure(project, "shape_image"; path="box.stl", view="inside") == ("invalid_input", "view")

        # 답에 그림이 있으면 MCP는 그림도 함께 보낸다.
        server = NuriOperations.McpServer(project, devnull)
        content = NuriOperations.mcp_call_result(server, "shape_image", Dict{String, Any}("path" => "parts/lap_joint.step"))["content"]
        @test [part["type"] for part in content] == ["text", "image"] && content[2]["mimeType"] == "image/png"
        file = NuriOperations.parse_json(content[1]["text"])["image_file"]
        @test base64decode(content[2]["data"]) == read(joinpath(folder, file))
        @test length(NuriOperations.mcp_call_result(server, "file_list", Dict{String, Any}())["content"]) == 1
    end
end

@testset "여러 부품의 그림" begin
    with_project() do project, folder
        part(name, step) = "[[part]]\nname = \"$(name)\"\n[part.geometry]\nstep = \"parts/$(step).step\"\n"
        write(joinpath(folder, "two.toml"), "[case]\nname = \"둘\"\nsolver = \"crash3d\"\n" * part("a", "stepped_plate") * part("b", "lap_joint"))
        shapes = call(project, "shape_mesh"; path="two.toml")["shapes"]
        # 번호는 부품을 넘어 이어서 센다. 답의 number는 그 부품 안의 면 번호다.
        for view in ("main", "opposite"), face in call(project, "shape_image"; path="two.toml", view)["faces"]
            is_second = face["shape"] == shapes[2]["name"]
            @test face["label"] == face["number"] + (is_second ? length(shapes[1]["faces"]) : 0)
        end
        # 강조할 면도 그림에 적힌 번호로 고른다.
        faces = NuriScreen.labeled_faces(shapes)
        @test NuriScreen.chosen_labels(faces, ["1", string(length(faces))]) == [1, length(faces)]
    end
end

@testset "CAD 모델의 그림" begin
    with_project() do project, folder
        write(joinpath(folder, "plate.toml"), call(project, "feature_describe")["example"])
        @test failure(project, "shape_image"; path="plate.toml") == ("not_built", "path")
        cp(joinpath(folder, "parts", "lap_joint.step"), joinpath(folder, "plate.step"))
        @test isempty(call(project, "shape_image"; path="plate.toml")["warnings"])
        sleep(0.05)
        touch(joinpath(folder, "plate.toml"))
        @test occursin("model_build", only(call(project, "shape_image"; path="plate.toml")["warnings"]))
        # 같은 그림은 파일 하나로 둔다.
        images = filter(endswith(".png"), readdir(joinpath(folder, ".nuri", "view")))
        @test length(images) == 1
    end
end
