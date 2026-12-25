# 케이스 파일의 표로 푸는 뼈대.

function frame_params()
    return Dict{String, Any}(
        "geometry" => Dict("points" => [[0.0, 0.0, 0.0], [0.0, 0.0, 2.0], [3.0, 0.0, 2.0], [3.0, 0.0, 0.0]]),
        "material" => Dict("youngs_modulus" => 210e9, "poisson_ratio" => 0.3, "density" => 7850.0),
        "beam" => [Dict("name" => "columns", "lines" => [[1, 2], [4, 3]], "section" => Dict("shape" => "rectangle", "width" => 0.05, "height" => 0.05)),
                   Dict("name" => "top", "lines" => [[2, 3]], "section" => Dict("shape" => "pipe", "diameter" => 0.06, "thickness" => 0.004))],
        "fixed" => [Dict("points" => [1, 4])],
        "load" => [Dict("beam" => "top", "force_per_length" => [0.0, 0.0, -2000.0]), Dict("points" => [2, 3], "force" => [500.0, 0.0, 0.0])],
        "point" => [Dict("name" => "middle", "position" => [1.5, 0.0, 2.0]), Dict("name" => "corner", "position" => [0.0, 0.0, 2.0])],
    )
end

run_frame(params) = run_thin3d_static_case(NuriCore.Case("frame", "thin3d_static", params))

@testset "문 모양 뼈대" begin
    result = run_frame(frame_params())
    total = reduce((a, b) -> a .+ b, [reaction.force_n for reaction in result.reactions])
    @test collect(total) ≈ [-500.0, 0.0, 6000.0] atol = 1e-6
    middle, corner = result.points
    @test middle.displacement_m[3] < corner.displacement_m[3] < 0
    @test corner.displacement_m[1] > 0
    top = only(filter(beam -> beam.name == "top", result.beams))
    @test top.stress_pa > 0
    # 나누는 수를 바꿔도 절점의 값은 같다.
    finer = run_frame(merge(frame_params(), Dict("mesh" => Dict("element_size" => 0.1))))
    @test collect(finer.points[1].displacement_m) ≈ collect(middle.displacement_m)
    text = thin3d_summary(result)
    @test occursin("Point middle", text)
    @test occursin("column_check", text)
end

@testset "VTK와 단위 하중" begin
    mktempdir() do folder
        path = joinpath(folder, "frame.vtk")
        result = run_frame(merge(frame_params(), Dict("output" => Dict("vtk" => path))))
        text = read(path, String)
        @test occursin("CELLS $(length(result.solution.mesh.beams))", text)
        @test occursin("VECTORS displacement double", text)
    end
end

@testset "정한 변위와 회전" begin
    params = frame_params()
    delete!(params, "load")
    params["fixed"] = [Dict("points" => [1]), Dict("points" => [4], "displacement" => [0.0, 0.0, -0.01])]
    result = run_frame(params)
    @test result.solution.u[NuriThin3D.node_dofs(4)] == [0.0, 0.0, -0.01, 0.0, 0.0, 0.0]
    @test sum(abs(reaction.force_n[3]) for reaction in result.reactions) > 0
end

@testset "잘못된 케이스" begin
    with(changes...) = merge(frame_params(), Dict(changes...))
    @test_throws "section" run_frame(with("beam" => [Dict("name" => "a", "lines" => [[1, 2]])]))
    @test_throws "unknown shape" run_frame(with("beam" => [Dict("lines" => [[1, 2]], "section" => Dict("shape" => "star"))]))
    @test_throws "unknown component" run_frame(with("fixed" => [Dict("points" => [1], "components" => ["w"])]))
    @test_throws "force_per_length" run_frame(with("load" => [Dict("beam" => "top")]))
    @test_throws "not on a beam" run_frame(with("point" => [Dict("position" => [1.0, 1.0, 1.0])]))
    @test_throws "the beams are" run_frame(with("load" => [Dict("beam" => "side", "force_per_length" => [0, 0, 1])]))
end
