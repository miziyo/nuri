# 화면에 보낼 표면이 원래 형상과 같은지 본다: 넓이, 법선, 모서리의 길이, 면 번호.

function read_array(project, shape, name)
    bytes = read(joinpath(project.root, shape["data_file"]))
    entry = only(filter(array -> array["name"] == name, shape["arrays"]))
    type = Dict("float32" => Float32, "int8" => Int8, "uint32" => UInt32)[entry["type"]]
    return ltoh.(reinterpret(type, bytes[entry["offset"]+1:entry["offset"]+entry["length"]*sizeof(type)]))
end

@testset "형상 그물" begin
    with_project() do project, folder
        answer = call(project, "shape_mesh"; path="parts/stepped_plate.step")
        shape = only(answer["shapes"])
        faces = shape["faces"]
        @test length(faces) == 11
        places = reshape(Float64.(read_array(project, shape, "positions")), 3, :) .+ Float64.(shape["origin_m"])
        normals = reshape(read_array(project, shape, "normals"), 4, :)
        vertex_face = read_array(project, shape, "vertex_face")
        triangles = reshape(Int.(read_array(project, shape, "triangles")) .+ 1, 3, :)
        edges = reshape(Int.(read_array(project, shape, "edges")) .+ 1, 2, :)
        @test size(places, 2) == size(normals, 2) == length(vertex_face)
        area = zeros(length(faces))
        turned = 0
        for (a, b, c) in eachcol(triangles)
            @test vertex_face[a] == vertex_face[b] == vertex_face[c]
            u, v = places[:, b] - places[:, a], places[:, c] - places[:, a]
            cross = [u[2] * v[3] - u[3] * v[2], u[3] * v[1] - u[1] * v[3], u[1] * v[2] - u[2] * v[1]]
            area[vertex_face[a]] += sqrt(sum(abs2, cross)) / 2
            turned += sum(cross .* normals[1:3, a]) <= 0
        end
        @test turned == 0
        @test all(isapprox(area[face["number"]], face["area_m2"]; rtol=1e-4) for face in faces)
        @testset "모서리는 두 면이 만나는 곳에만 있다" begin
            # 넓은 판 60 mm, 좁은 판 60 mm, 너비 60과 30 mm, 두께 10 mm, 반지름 8 mm 구멍인 계단 판의 모서리 길이.
            outline = 2 * (60 + 60 + 60)
            vertical = 8 * 10
            hole = 2 * 2pi * 8
            total = sum(sqrt(sum(abs2, places[:, a] - places[:, b])) for (a, b) in eachcol(edges))
            @test total ≈ (2 * outline + vertical + hole) * 1e-3 rtol = 2e-3
        end
        @testset "같은 형상은 저장한 것을 쓴다" begin
            stored = joinpath(project.root, shape["data_file"])
            before = mtime(stored)
            @test call(project, "shape_mesh"; path="parts/stepped_plate.step")["shapes"][1]["revision"] == shape["revision"]
            @test mtime(stored) == before
            cp(joinpath(folder, "parts", "lap_joint.step"), joinpath(folder, "parts", "stepped_plate.step"); force=true)
            @test call(project, "shape_mesh"; path="parts/stepped_plate.step")["shapes"][1]["revision"] != shape["revision"]
        end
        @testset "케이스 파일" begin
            write(joinpath(folder, "a.toml"), "[case]\nname = \"a\"\nsolver = \"x\"\n[[part]]\nname = \"위\"\ngeometry = { step = \"parts/lap_joint.step\" }\n" *
                                              "[[part]]\nname = \"상자\"\n[[part.geometry.shapes]]\ntype = \"box\"\ncenter = [0.0, 0.0, 0.0]\nsize = [1.0, 1.0, 1.0]\n")
            shapes = call(project, "shape_mesh"; path="a.toml")["shapes"]
            @test [part["name"] for part in shapes] == ["part 위", "part 상자"]
            @test haskey(shapes[1], "data_file") && !haskey(shapes[2], "data_file")
            @test occursin("그리지 못합니다", shapes[2]["faces_note"])
        end
        @testset "프로젝트 밖을 가리키는 링크에는 쓰지 않는다" begin
            mktempdir() do outside
                write(joinpath(outside, "keep.json"), "{}")
                rm(joinpath(folder, ".nuri"); recursive=true)
                mkpath(joinpath(folder, ".nuri"))
                symlink(outside, joinpath(folder, ".nuri", "view"))
                symlink(outside, joinpath(folder, ".nuri", "ui_history"))
                @test failure(project, "shape_mesh"; path="parts/lap_joint.step")[1] == "outside_project"
                @test failure(project, "ui_edit"; theme=Dict{String, Any}("accent" => "#fff"))[1] == "outside_project"
                @test readdir(outside) == ["keep.json"] && !ispath(joinpath(folder, "ui"))
                rm(joinpath(folder, ".nuri"); recursive=true)
            end
        end
        @test failure(project, "shape_mesh"; path="../x.step")[1] == "outside_project"
        @test failure(project, "shape_mesh"; path="none.step")[1] == "not_found"
        write(joinpath(folder, "a.txt"), "x")
        @test failure(project, "shape_mesh"; path="a.txt")[1] == "invalid_path"
    end
end
