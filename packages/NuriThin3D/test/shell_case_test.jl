# 케이스 파일의 표로 푸는 껍질.

function shelf_params()
    return Dict{String, Any}(
        "geometry" => Dict("points" => [[0.0, 0.0, 0.0], [0.4, 0.0, 0.0], [0.4, 1.0, 0.0], [0.0, 1.0, 0.0], [0.4, 0.0, 0.1], [0.4, 1.0, 0.1]]),
        "material" => Dict("youngs_modulus" => 200e9, "poisson_ratio" => 0.3, "density" => 7800.0),
        "shell" => [Dict("name" => "shelf", "corners" => [[1, 2, 3, 4], [2, 5, 6, 3]], "thickness" => 0.004)],
        "fixed" => [Dict("edges" => [[1, 4]])],
        "load" => [Dict("shells" => ["shelf"], "pressure" => 100.0)],
        "mesh" => Dict("element_size" => 0.1),
        "point" => [Dict("name" => "inside", "position" => [0.23, 0.41, 0.0]), Dict("name" => "skin", "position" => [0.2, 0.5, 0.002]), Dict("name" => "corner", "position" => [0.4, 0.0, 0.1])],
    )
end

run_shell(params) = run_thin3d_static_case(NuriCore.Case("shelf", "thin3d_static", params))

@testset "접은 선반" begin
    result = run_shell(shelf_params())
    # 압력은 법선의 반대쪽으로 민다: 바닥은 −z, 세운 턱의 법선은 (0, 1, 0) × (0, 0, 1)의 부호를 따른다.
    total = reduce((a, b) -> a .+ b, [reaction.force_n for reaction in result.reactions])
    @test total[3] ≈ 100 * 0.4 * 1.0
    @test abs(total[1]) ≈ 100 * 0.1 * 1.0
    @test only(result.reactions).name == "fixed 1"
    inside, skin, corner = result.points
    @test corner.displacement_m == node_displacement(result.solution, 5)
    @test inside.displacement_m[3] < 0
    @test length(skin.layers) == 1
    # 위쪽 면은 당겨진다 (외팔보를 아래로 누름).
    @test skin.layers[1][1][1, 1] > 0 > skin.layers[1][2][1, 1]
    shelf = only(result.shells)
    @test shelf.stress_pa >= tensor_von_mises(skin.layers[1][1])
    text = thin3d_summary(result)
    @test occursin("Shell shelf", text)
    @test occursin("deflection_check", text)
    @test_throws "nearest shell" run_shell(merge(shelf_params(), Dict("point" => [Dict("position" => [0.2, 0.5, 0.2])])))
end

@testset "자동 요소 크기" begin
    params = delete!(shelf_params(), "mesh")
    result = run_shell(params)
    decision = only(filter(entry -> entry.name == "mesh.element_size", result.decisions.decisions))
    @test occursin("최대 변위", decision.reason)
    fine = run_shell(merge(params, Dict("mesh" => Dict("element_size" => 0.025))))
    @test collect(result.points[3].displacement_m) ≈ collect(fine.points[3].displacement_m) rtol = 0.02
end

@testset "관, 접촉, 철근, VTK" begin
    params = Dict{String, Any}(
        "geometry" => Dict("points" => [[0.0, 0.0525, 0.2]]),
        "material" => Dict("youngs_modulus" => 70e9, "poisson_ratio" => 0.3),
        "shell" => [Dict("name" => "post", "thickness" => 0.002, "cylinder" => Dict("start" => [0, 0, 0], "stop" => [0, 0, 0.2], "radius" => 0.05)),
                    Dict("name" => "wall", "thickness" => 0.002, "cylinder" => Dict("start" => [0, 0, 0], "stop" => [0, 0, 0.2], "radius" => 0.0525))],
        "contact" => [Dict("first" => "post", "second" => "wall")],
        "fixed" => [Dict("ends" => ["post.start", "wall.start"])],
        "load" => [Dict("points" => [1], "force" => [0.0, -2000.0, 0.0])],
        "mesh" => Dict("element_size" => 0.04),
        "reinforcement" => [Dict("shell" => "wall", "yield_stress" => 300e6, "compressive_strength" => 100e6, "direction" => [0, 0, 1])],
    )
    mktempdir() do folder
        path = joinpath(folder, "tubes.vtk")
        result = run_shell(merge(params, Dict("output" => Dict("vtk" => path))))
        contact = only(result.contacts)
        # 바깥 관을 −y로 누르면 안쪽 관을 −y로 밀고, 바깥 관은 그 반작용을 +y로 받는다.
        @test contact.force_n[2] > 0
        @test contact.area_m2 > 0
        @test only(result.reinforcements).along > 0
        text = read(path, String)
        @test occursin("CELL_TYPES $(length(result.solution.mesh.shells))", text)
        @test occursin("\n28\n", text)
        @test occursin("Contact post-wall", thin3d_summary(result))
    end
    @test_throws "unknown end" run_shell(merge(params, Dict("fixed" => [Dict("ends" => ["post"])])))
end

@testset "잘못된 껍질 케이스" begin
    with(changes...) = merge(shelf_params(), Dict(changes...))
    @test_throws "corners or cylinder" run_shell(with("shell" => [Dict("name" => "a", "thickness" => 0.01)]))
    @test_throws "thickness or layer" run_shell(with("shell" => [Dict("name" => "a", "corners" => [[1, 2, 3, 4]])]))
    @test_throws "behavior must be" run_shell(with("shell" => [Dict("name" => "shelf", "corners" => [[1, 2, 3, 4]], "thickness" => 0.01, "behavior" => "soft")]))
    @test_throws "the shells are" run_shell(with("reinforcement" => [Dict("shell" => "roof", "yield_stress" => 1.0, "compressive_strength" => 1.0)]))
end
