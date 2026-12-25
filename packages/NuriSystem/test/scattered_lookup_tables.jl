# 산포 조회 표의 분할, 값, 사건, 할당량과 CLI 입력을 검증한다.

using LinearAlgebra: det, norm
using Random: Xoshiro
using NuriCore: TOML, load_case, result_summary, run_case
using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: scattered_locate, simulation_internal_state, simulation_output!

const SCATTERED_REPO = normpath(joinpath(@__DIR__, "..", "..", ".."))
include(joinpath(SCATTERED_REPO, "benchmarks", "scattered_lookup_fixtures.jl"))
using .ScatteredLookupFixtures: SCATTERED_MODELS, SCATTERED_STOP_S, SCATTERED_STEPS,
    SCATTERED_REFERENCE_LIMITS, SCATTERED_EVENT_COUNTS, scattered_fixture, build_scattered_system,
    scattered_reference, scattered_reference_events, scattered_reference_simplices,
    scattered_output_matrix, scattered_relative_error

const SCATTERED_TEST_METHODS = (DormandPrince, BDF, NDF)

function scattered_test_table(name; extrapolation=scattered_fixture(name).extrapolation)
    fixture = scattered_fixture(name)
    return ScatteredLookupTable(fixture.coordinates, fixture.values; extrapolation)
end

function scattered_test_value(block, u)
    y = zeros(1)
    outputs!(y, block, Float64[], u, 0.0)
    return only(y)
end

function simulate_scattered_test(system, method_type; rtol=1e-10, atol=1e-13)
    method = method_type(; relative_tolerance=rtol, absolute_tolerance=atol)
    return simulate(system, method; t_end=SCATTERED_STOP_S, n_steps=SCATTERED_STEPS)
end

function check_scattered_random_mesh(dimension, N)
    # 행은 축, 열은 점이다. 판정에는 구현의 외접구 행렬식을 쓰지 않는다.
    points = rand(Xoshiro(56), dimension, N)
    coordinates = [points[axis, :] for axis in 1:dimension]
    block = ScatteredLookupTable(coordinates, zeros(N))
    for simplex in block.mesh.simplices
        origin = points[:, simplex[1]]
        edges = points[:, collect(simplex[2:end])] .- origin
        squared_lengths = vec(sum(abs2, edges; dims=1))
        center_offset = edges' \ (squared_lengths / 2)
        radius_squared = sum(abs2, center_offset)
        for i in 1:N
            if i ∉ simplex
                distance_squared = sum(abs2, (points[:, i] - origin) - center_offset)
                @test distance_squared >= radius_squared * (1 - 1e-12)
            end
        end
    end

    # 모든 점의 평균은 껍질 내부에 있다. 내부점에서 각 경계 면으로 단체를 만든다.
    interior = vec(sum(points; dims=2)) / N
    hull_volume = 0.0
    for facet in block.mesh.facets
        edges = points[:, collect(facet.vertices)] .- interior
        hull_volume += abs(det(edges)) / factorial(dimension)
    end
    @test isapprox(sum(block.mesh.volumes), hull_volume; rtol=1e-12)
    return nothing
end

function scattered_allocations(block, u, mode)
    x = Float64[]
    y = zeros(1)
    guards = zeros(2)
    t = 0.0
    simulation_output!(y, block, x, u, t, mode, nothing)
    event_values!(guards, block, x, u, t, mode)
    output_bytes = @allocated simulation_output!(y, block, x, u, t, mode, nothing)
    event_bytes = @allocated event_values!(guards, block, x, u, t, mode)
    return output_bytes, event_bytes
end

function scattered_test_case(fixture)
    dimension = length(fixture.coordinates)
    blocks = Dict{String, Any}[]
    connections = Dict{String, String}[]
    for (axis, input) in enumerate(fixture.inputs)
        amplitude, bias, frequency_Hz, phase_rad = input
        push!(blocks, Dict("name"=>"u$axis", "type"=>"sine_wave", "amplitude"=>amplitude,
            "bias"=>bias, "frequency_SI"=>frequency_Hz, "phase"=>phase_rad))
        push!(connections, Dict("from"=>"u$axis:1", "to"=>"table:$axis"))
    end
    table = Dict{String, Any}("name"=>"table", "type"=>"ps_scattered_lookup_table_$(dimension)d",
        "f"=>fixture.values, "extrap_method"=>String(fixture.extrapolation))
    for (axis, coordinate) in enumerate(fixture.coordinates)
        table["x$axis"] = collect(coordinate)
    end
    push!(blocks, table)
    push!(blocks, Dict("name"=>"integral", "type"=>"integrator", "x0"=>0.0))
    push!(connections, Dict("from"=>"table:1", "to"=>"integral:1"))
    return Dict(
        "case"=>Dict("name"=>"scattered_lookup_test", "solver"=>"system"),
        "simulation"=>Dict("method"=>"bdf", "t_end"=>SCATTERED_STOP_S, "n_steps"=>SCATTERED_STEPS,
            "relative_tolerance"=>1e-8, "absolute_tolerance"=>1e-11),
        "block"=>blocks,
        "connection"=>connections,
    )
end

function run_scattered_test_case(path, params)
    open(path, "w") do stream
        TOML.print(stream, params)
    end
    return run_case(load_case(path))
end

@testset "산포 조회 표" begin
    @testset "1. 생성자 검사와 블록 인터페이스" begin
        coordinate = [0, 1, 0]
        second_coordinate = [0, 0, 1]
        values = zeros(3)
        @test_throws ArgumentError ScatteredLookupTable((coordinate,), values)
        @test_throws ArgumentError ScatteredLookupTable(ntuple(axis -> coordinate, 4), values)
        @test_throws ArgumentError ScatteredLookupTable((coordinate, [0, 1]), values)
        @test_throws ArgumentError ScatteredLookupTable((coordinate, second_coordinate), zeros(4))
        @test_throws ArgumentError ScatteredLookupTable(([0.0, 1.0, NaN], second_coordinate), values)
        @test_throws ArgumentError ScatteredLookupTable((coordinate, second_coordinate), [0.0, Inf, 0.0])
        @test_throws ArgumentError ScatteredLookupTable(([0, 1], [0, 1]), zeros(2))
        @test_throws ArgumentError ScatteredLookupTable((coordinate, second_coordinate, zeros(3)), values)
        @test_throws ArgumentError ScatteredLookupTable((coordinate, zeros(3)), values)
        @test_throws ArgumentError ScatteredLookupTable(([0, 1, 2], [0, 1, 2]), values)
        @test_throws ArgumentError ScatteredLookupTable(([0, 1, 0, 1], [0, 0, 1, 1], zeros(4)), zeros(4))
        @test_throws ArgumentError ScatteredLookupTable((coordinate, second_coordinate), values; extrapolation=:error)
        for name in SCATTERED_MODELS[1:4]
            fixture = scattered_fixture(name)
            block = scattered_test_table(name)
            @test n_inputs(block) == length(fixture.coordinates)
            @test n_outputs(block) == 1
            @test has_direct_feedthrough(block)
            @test n_events(block) == 2
            @test event_directions(block) == [-1, -1]
            @test event_terminal(block) == [true, true]
        end
    end

    @testset "2. MATLAB 연결 목록과 난수 점 분할" begin
        for name in SCATTERED_MODELS[1:4]
            block = scattered_test_table(name)
            @test Set(sort.(block.mesh.simplices)) == scattered_reference_simplices(name)
        end
        check_scattered_random_mesh(2, 200)
        check_scattered_random_mesh(3, 60)
    end

    @testset "3. 보간, 외삽과 껍질 꼭짓점" begin
        spike = scattered_test_table("S1")
        @test abs(scattered_test_value(spike, (1.0, 2.0)) - 2.2741670194347283) <= 1e-13
        @test abs(scattered_test_value(spike, (3.2, 2.05)) - 0.3135279377816732) <= 1e-13
        @test abs(scattered_test_value(spike, (6.5, 2.1)) - (-2.1191419523007866)) <= 1e-13
        spike_nearest = scattered_test_table("S1"; extrapolation=:nearest)
        @test abs(scattered_test_value(spike_nearest, (6.5, 2.1)) - (-1.8794154981989255)) <= 1e-13
        random_linear = scattered_test_table("S2"; extrapolation=:linear)
        @test abs(scattered_test_value(random_linear, (5.0, 5.0)) - 2.8758093256763058) <= 1e-13
        random_nearest = scattered_test_table("S2")
        @test abs(scattered_test_value(random_nearest, (5.0, 5.0)) - 2.4431975046920718) <= 1e-13
        random_volume = scattered_test_table("S3")
        @test abs(scattered_test_value(random_volume, (1.0, 1.0, 1.0)) - 1.3699254637323064) <= 1e-13
        @test abs(scattered_test_value(random_volume, (3.0, 3.0, 3.0)) - 3.4092779552818095) <= 1e-13

        coordinates = ([0.0, 2, 4, 0.5, 2.3, 4.2, 1, 3, 1.7], [0.0, 0.3, 0, 2, 2.1, 2.4, 4, 3.8, 1.1])
        values = [0.0, 1, 0.5, 2, 3, 1, 0, 2, 1.5]
        block = ScatteredLookupTable(coordinates, values; extrapolation=:nearest)
        @test 4 ∉ block.mesh.hull_vertices
        @test abs(scattered_test_value(block, (-0.9, 1.97))) <= 1e-13
    end

    @testset "4~5. 기준해와 사건 시각" begin
        for name in SCATTERED_MODELS
            system = build_scattered_system(scattered_fixture(name))
            reference = scattered_reference(name)
            reference_limits = getproperty(SCATTERED_REFERENCE_LIMITS, Symbol(name))
            expected_times = scattered_reference_events(name)
            expected_count = getproperty(SCATTERED_EVENT_COUNTS, Symbol(name))
            for (method_index, method_type) in enumerate(SCATTERED_TEST_METHODS)
                result = simulate_scattered_test(system, method_type)
                error = scattered_relative_error(scattered_output_matrix(result), reference.outputs)
                @test error <= reference_limits[method_index][3]
                times = sort!([event.time_s for event in result.events])
                @test length(times) == expected_count
                @test length(times) == length(expected_times) && maximum(abs, times .- expected_times) <= 1e-12
                if name == "S5"
                    @test abs(result.outputs["table"][1, 1] - 1.1124631805511509) <= 1e-13
                end
            end
        end
    end

    @testset "6. 시작 모드와 자료점 값" begin
        block = scattered_test_table("S1")
        mode = simulation_internal_state(block)
        x = Float64[]
        u = (2.4, 1.9)
        positive_probe = (2.41, 1.9)
        negative_probe = (2.39, 1.9)
        for probe in (positive_probe, negative_probe)
            start_mode!(mode, block, x, u, 0.0, x, probe, 1e-9)
            @test mode[] == scattered_locate(block, probe)
        end
        @test scattered_locate(block, positive_probe) != scattered_locate(block, negative_probe)
        start_mode!(mode, block, x, u, 0.0, x, u, 1e-9)
        @test mode[] > 0
        for name in SCATTERED_MODELS[1:4], extrapolation in (:linear, :nearest)
            fixture = scattered_fixture(name)
            table = scattered_test_table(name; extrapolation)
            for (i, value) in enumerate(fixture.values)
                point = map(axis -> axis[i], fixture.coordinates)
                @test abs(scattered_test_value(table, point) - value) <= 1e-12
            end
        end
    end

    @testset "7. 경계에서 모드 유지 허용 오차" begin
        block = scattered_test_table("S1")
        mode = simulation_internal_state(block)
        simplex = mode[]
        opposite, first_vertex, second_vertex = block.mesh.simplices[simplex]
        midpoint = (collect(block.points[first_vertex]) + collect(block.points[second_vertex])) / 2
        outward = midpoint - collect(block.points[opposite])
        outward /= norm(outward)
        L = block.mesh.diameter
        x = Float64[]
        near = midpoint + (1e-13 * L) * outward
        far = midpoint + (1e-6 * L) * outward
        refresh_mode!(mode, block, x, near, 0.0)
        @test mode[] == simplex
        refresh_mode!(mode, block, x, far, 0.0)
        @test mode[] == scattered_locate(block, far)
        @test mode[] != simplex
    end

    @testset "8. 안과 밖 모드의 할당량" begin
        block = scattered_test_table("S4")
        inside = [3.5, 2.0, 2.0]
        outside = [6.5, 2.0, 2.0]
        inside_mode = Ref(scattered_locate(block, inside))
        outside_mode = Ref(scattered_locate(block, outside))
        @test inside_mode[] > 0
        @test outside_mode[] < 0
        @test scattered_allocations(block, inside, inside_mode) == (0, 0)
        @test scattered_allocations(block, outside, outside_mode) == (0, 0)
    end

    @testset "9. CLI와 API의 일치" begin
        path = joinpath(SCATTERED_REPO, "examples", "system", "scattered_lookup_2d.toml")
        case = load_case(path)
        system = build_scattered_system(scattered_fixture("S1"))
        expected = simulate_scattered_test(system, BDF; rtol=1e-8, atol=1e-11)
        @test run_case(case) == expected
        cli = joinpath(SCATTERED_REPO, "bin", "nuri.jl")
        command = `$(Base.julia_cmd()) --startup-file=no --project=$SCATTERED_REPO $cli run $path`
        @test read(command, String) == "Case: scattered_lookup_2d (system)\n" * result_summary(case, expected) * "\n"

        mktempdir() do directory
            case_path = joinpath(directory, "scattered_lookup.toml")
            for name in SCATTERED_MODELS[2:end]
                fixture = scattered_fixture(name)
                result = simulate_scattered_test(build_scattered_system(fixture), BDF; rtol=1e-8, atol=1e-11)
                @test run_scattered_test_case(case_path, scattered_test_case(fixture)) == result
            end
            for (key, value) in (("extrap_method", "error"), ("x2", [0.0, 1.0]), ("x3", zeros(16)))
                params = scattered_test_case(scattered_fixture("S1"))
                params["block"][3][key] = value
                @test_throws ArgumentError run_scattered_test_case(case_path, params)
            end
        end
    end

    @testset "직사각형 칸은 점의 차례와 관계없이 같은 대각선으로 나눈다" begin
        corners = [(Float64(i), Float64(j)) for i in 1:4 for j in 1:3]
        cut(points) = Set(Set(points[k] for k in simplex) for simplex in NuriSystem.delaunay_mesh(points).simplices)
        expected = cut(corners)
        @test length(expected) == 12
        @test Set([(1.0, 1.0), (2.0, 1.0), (1.0, 2.0)]) in expected
        for shift in 1:11
            @test cut(circshift(corners, shift)) == expected
            @test cut(reverse(circshift(corners, shift))) == expected
        end
    end

    @testset "대수 고리 안의 표는 답이 있는 단체에서 시작한다" begin
        # u = g(u), g(u) = u − (u² − 30)을 정수 점에서 잇는다. 답은 5와 6 사이의 5 + 5/11이다.
        # 단체를 고를 때마다 u가 바뀌므로 (30, 6.3, 5.54, 5.4545) 한두 번만 고르면 틀린 단체에 머문다.
        grid = repeat(0.0:10.0, 2)
        table = ScatteredLookupTable((grid, repeat([0.0, 1.0]; inner=11)), @. grid - (grid^2 - 30))
        system = BlockSystem()
        add_block!(system, "row", Constant(0.25))
        add_block!(system, "unit", Gain(1.0))
        add_block!(system, "table", table)
        connect!(system, ("table", 1), ("unit", 1))
        connect!(system, ("unit", 1), ("table", 1))
        connect!(system, ("row", 1), ("table", 2))
        result = simulate(system, DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-10); t_end=1.0, n_steps=10)
        @test maximum(abs, result.outputs["table"] .- (5 + 5 / 11)) < 1e-8
    end
end
