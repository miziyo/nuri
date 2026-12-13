# 격자 조회 표의 값, 사건, 할당량과 TOML 입력을 검증한다.

using NuriCore: TOML, load_case, result_summary, run_case
using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulation_internal_state, simulation_output!

const LOOKUP_REPO = normpath(joinpath(@__DIR__, "..", "..", ".."))
include(joinpath(LOOKUP_REPO, "benchmarks", "lookup_table_fixtures.jl"))
using .LookupTableFixtures: LOOKUP_MODELS, LOOKUP_STOP_S, LOOKUP_STEPS, LOOKUP_REFERENCE_LIMITS,
    LOOKUP_EVENT_COUNTS, lookup_fixture, lookup_fixture_block, build_lookup_system,
    lookup_reference, lookup_output_matrix, lookup_relative_error, lookup_crossing_times

const LOOKUP_TEST_METHODS = (DormandPrince, BDF, NDF)

function lookup_test_value(block, u)
    y = zeros(1)
    outputs!(y, block, Float64[], u, 0.0)
    return only(y)
end

function simulate_lookup_test(system, method_type; rtol=1e-10, atol=1e-13)
    method = method_type(; relative_tolerance=rtol, absolute_tolerance=atol)
    return simulate(system, method; t_end=LOOKUP_STOP_S, n_steps=LOOKUP_STEPS)
end

function lookup_boundary_system(source; extrapolation=:error)
    system = BlockSystem()
    add_block!(system, "u", source)
    add_block!(system, "table", LookupTable(([1, 2, 3],), [0, 1, 0]; extrapolation))
    add_block!(system, "integral", Integrator(0.0))
    connect!(system, ("u", 1), ("table", 1))
    connect!(system, ("table", 1), ("integral", 1))
    return system
end

function lookup_event_pair!(x, block, u, t, mode)
    apply_event!(x, block, u, t, 1, mode)
    apply_event!(x, block, u, t, 2, mode)
    return nothing
end

function lookup_allocations(block)
    x = Float64[]
    y = zeros(1)
    u = [1.1, 0.75, 1.8, 2.7]
    g = zeros(n_events(block))
    t = 0.0
    mode = simulation_internal_state(block)
    start_mode!(mode, block, x, u, t, x, u, t)

    simulation_output!(y, block, x, u, t, mode, nothing)
    event_values!(g, block, x, u, t, mode)
    lookup_event_pair!(x, block, u, t, mode)
    output_bytes = @allocated simulation_output!(y, block, x, u, t, mode, nothing)
    event_bytes = @allocated event_values!(g, block, x, u, t, mode)
    apply_bytes = @allocated lookup_event_pair!(x, block, u, t, mode)
    return (output_bytes, event_bytes, apply_bytes)
end

# TOML의 바깥 배열부터 첫 번째 축, 두 번째 축 순으로 저장한다.
function nested_lookup_values(values, indices=())
    if length(indices) == ndims(values)
        return values[indices...]
    end
    return [nested_lookup_values(values, (indices..., i)) for i in axes(values, length(indices) + 1)]
end

function lookup_test_case(fixture)
    D = length(fixture.grids)
    blocks = Dict{String, Any}[]
    connections = Dict{String, String}[]
    for (axis, input) in enumerate(fixture.inputs)
        amplitude, bias, frequency_Hz, phase_rad = input
        push!(blocks, Dict("name"=>"u$axis", "type"=>"sine_wave", "amplitude"=>amplitude,
            "bias"=>bias, "frequency_SI"=>frequency_Hz, "phase"=>phase_rad))
        push!(connections, Dict("from"=>"u$axis:1", "to"=>"table:$axis"))
    end
    table = Dict{String, Any}("name"=>"table", "type"=>"ps_lookup_table_$(D)d",
        "f"=>nested_lookup_values(fixture.values))
    if fixture.interpolation != :linear
        table["interp_method"] = String(fixture.interpolation)
    end
    if fixture.extrapolation != :linear
        table["extrap_method"] = String(fixture.extrapolation)
    end
    for (axis, grid) in enumerate(fixture.grids)
        key = D == 1 ? "x" : "x$axis"
        table[key] = grid
    end
    push!(blocks, table)
    push!(blocks, Dict("name"=>"integral", "type"=>"integrator", "x0"=>0.0))
    push!(connections, Dict("from"=>"table:1", "to"=>"integral:1"))
    return Dict(
        "case"=>Dict("name"=>"lookup_test", "solver"=>"system"),
        "simulation"=>Dict("method"=>"bdf", "t_end"=>LOOKUP_STOP_S, "n_steps"=>LOOKUP_STEPS,
            "relative_tolerance"=>1e-8, "absolute_tolerance"=>1e-11),
        "block"=>blocks,
        "connection"=>connections,
    )
end

function run_lookup_test_case(path, params)
    open(path, "w") do io
        TOML.print(io, params)
    end
    return run_case(load_case(path))
end

@testset "056a. 격자 조회 표" begin
    @testset "1. 생성자 검사" begin
        @test_throws ArgumentError LookupTable((), Float64[])
        @test_throws ArgumentError LookupTable(ntuple(i -> [0, 1], 5), ones(2, 2, 2, 2, 2))
        @test_throws ArgumentError LookupTable(([1, NaN],), [0, 1])
        @test_throws ArgumentError LookupTable(([1, 1, 2],), [0, 1, 2])
        @test_throws ArgumentError LookupTable(([1, 3, 2],), [0, 1, 2])
        @test_throws ArgumentError LookupTable(([1],), [0])
        @test_throws ArgumentError LookupTable(([1, 2],), [0, 1]; interpolation=:smooth)
        @test_throws ArgumentError LookupTable(([1, 2],), [0, 1, 2])
        @test_throws ArgumentError LookupTable(([1, 2],), [0, Inf])
        @test_throws ArgumentError LookupTable(([1, 2],), [0, 1]; interpolation=:cubic)
        @test_throws ArgumentError LookupTable(([1, 2, 3], [1, 2, 3]), ones(3, 3); interpolation=:smooth)
        @test_throws ArgumentError LookupTable(([1, 2],), [0, 1]; extrapolation=:clip)
        for name in LOOKUP_MODELS
            @test lookup_fixture_block(lookup_fixture(name)) isa LookupTable
        end
        @test LookupTable([[2, 1]], [2, 1]) isa LookupTable{1}
        @test LookupTable(([1, 2],), [0, 1]) isa LookupTable{1}
        @test LookupTable(([1, 2, 3],), [0, 1, 2]; interpolation=:smooth) isa LookupTable{1}
    end

    @testset "2. 포트와 사건 구조" begin
        for (D, name) in enumerate(("T1", "T4", "T5", "T6"))
            block = lookup_fixture_block(lookup_fixture(name))
            @test n_inputs(block) == D
            @test n_outputs(block) == 1
            @test has_direct_feedthrough(block)
            @test n_events(block) == 2 * D
            @test event_directions(block) == repeat([1, -1], D)
            @test event_terminal(block) == fill(true, 2 * D)
        end
    end

    @testset "3. 보간과 외삽 값" begin
        # 기준값은 명세의 MATLAB R2026a 결과다.
        grid = [1, 2, 2.5, 4, 5]
        values = [0, 3, 1, 1.5, 4]
        smooth = LookupTable((grid,), values; interpolation=:smooth)
        expected_slopes = [4.875, -1.80508474576271, -1.06766917293233, 1.45454545454545, 3.17512077294686]
        @test all(abs.(smooth.slopes .- expected_slopes) .<= 1e-13)
        for (u, expected) in ((1.3, 1.47834533898305), (2.2, 2.21728201860584),
                (3.7, 1.11747915242652), (4.6, 2.80241897233201),
                (0.5, 4.875 * (-0.5)), (6.0, 4 + 3.17512077294686))
            @test abs(lookup_test_value(smooth, [u]) - expected) <= 1e-13
        end
        fixture = lookup_fixture("T4")
        linear = lookup_fixture_block(fixture)
        nearest = LookupTable(fixture.grids, fixture.values; extrapolation=:nearest)
        @test abs(lookup_test_value(linear, [2.7, 1.1]) - 0.96) <= 1e-13
        @test abs(lookup_test_value(linear, [-0.4, 4.5]) - 3.7) <= 1e-13
        @test abs(lookup_test_value(linear, [5.6, -0.3]) - 0.7) <= 1e-13
        @test abs(lookup_test_value(nearest, [-0.4, 4.5]) - 2) <= 1e-13
        @test abs(lookup_test_value(nearest, [5.6, -0.3]) - 1) <= 1e-13

        descending = lookup_fixture_block(lookup_fixture("T3"))
        ascending = LookupTable((grid,), values; interpolation=:smooth, extrapolation=:nearest)
        for u in (-1.0, 0.5, 1.7, 3.3, 5.5)
            @test lookup_test_value(descending, [u]) == lookup_test_value(ascending, [u])
        end
    end

    @testset "4–5. 기준해와 해석 사건 시각" begin
        for name in LOOKUP_MODELS
            fixture = lookup_fixture(name)
            system = build_lookup_system(fixture)
            reference = lookup_reference(name).outputs
            expected_times_s = lookup_crossing_times(fixture)
            event_count = getproperty(LOOKUP_EVENT_COUNTS, Symbol(name))
            limits = getproperty(LOOKUP_REFERENCE_LIMITS, Symbol(name))
            for (i, method_type) in enumerate(LOOKUP_TEST_METHODS)
                @testset "$name $method_type" begin
                    result = simulate_lookup_test(system, method_type)
                    error = lookup_relative_error(lookup_output_matrix(result), reference)
                    @test error <= limits[i][3]
                    times_s = sort!([event.time_s for event in result.events])
                    @test length(times_s) == event_count
                    @test length(times_s) == length(expected_times_s)
                    @test all(abs(actual - expected) <= 1e-12
                        for (actual, expected) in zip(times_s, expected_times_s))
                end
            end
        end
    end

    @testset "6. 범위 오류와 경계값" begin
        frequency_Hz = 6 / (2π)
        crossing = SineWave(; amplitude=1.5, bias=2, frequency_Hz)
        inside = SineWave(; amplitude=0.9, bias=2, frequency_Hz)
        outside = SineWave(; amplitude=0.5, bias=5, frequency_Hz)
        @test_throws ArgumentError simulate_lookup_test(lookup_boundary_system(crossing), DormandPrince)
        @test_throws ArgumentError simulate_lookup_test(lookup_boundary_system(outside), DormandPrince)
        completed = simulate_lookup_test(lookup_boundary_system(inside), DormandPrince)
        @test completed.t[end] == LOOKUP_STOP_S
        for endpoint_value in (1, 3)
            result = simulate_lookup_test(lookup_boundary_system(Constant(endpoint_value)), DormandPrince)
            @test all(iszero, result.outputs["table"])
        end
        block = LookupTable(([1, 2, 3],), [0, 1, 0]; extrapolation=:error)
        @test_throws ArgumentError lookup_test_value(block, [0.5])
        @test_throws ArgumentError lookup_test_value(block, [3.5])
    end

    @testset "7. 격자점에서 시작" begin
        block = lookup_fixture_block(lookup_fixture("T6"))
        mode = simulation_internal_state(block)
        x = Float64[]
        u = zeros(n_inputs(block))
        u_probe = copy(u)
        for (axis, grid) in enumerate(block.grids)
            for (k, value) in enumerate(grid)
                u[axis] = value
                u_probe[axis] = value
                start_mode!(mode, block, x, u, 0.0, x, u_probe, 1e-9)
                @test mode.cells[axis] == min(k, length(grid) - 1)
                u_probe[axis] = prevfloat(value)
                start_mode!(mode, block, x, u, 0.0, x, u_probe, 1e-9)
                @test mode.cells[axis] == k - 1
                u_probe[axis] = nextfloat(value)
                start_mode!(mode, block, x, u, 0.0, x, u_probe, 1e-9)
                @test mode.cells[axis] == k
                u_probe[axis] = value
            end
        end

        upper_crossing = SineWave(; amplitude=1, bias=3, angular_frequency_rad_s=1)
        moving_left = SineWave(; amplitude=-1, bias=2, angular_frequency_rad_s=1)
        error_system = lookup_boundary_system(upper_crossing)
        left_system = lookup_boundary_system(moving_left; extrapolation=:linear)
        for method_type in LOOKUP_TEST_METHODS
            method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
            @test_throws ArgumentError simulate(error_system, method; t_end=0.1, n_steps=10)
            result = simulate(left_system, method; t_end=0.1, n_steps=10)
            @test isempty(result.events)
            @test abs(result.outputs["table"][1, end] - 0.9001665833531718) <= 1e-12
        end

        fixture = merge(lookup_fixture("T1"), (inputs=((3.0, 2.5, 1.5, 0.0),),))
        system = build_lookup_system(fixture)
        reference = simulate_lookup_test(system, DormandPrince; rtol=1e-12, atol=1e-15)
        for method_type in LOOKUP_TEST_METHODS
            result = simulate_lookup_test(system, method_type)
            @test length(result.events) == 14
            @test result.outputs["table"][1, 1] == 1
            @test lookup_relative_error(lookup_output_matrix(result), lookup_output_matrix(reference)) <= 1e-8
        end
    end

    @testset "8. 시뮬레이션 경로의 할당량" begin
        block = lookup_fixture_block(lookup_fixture("T6"))
        output_bytes, event_bytes, apply_bytes = lookup_allocations(block)
        @test output_bytes == 0
        @test event_bytes == 0
        @test apply_bytes == 0
    end

    @testset "9. TOML 예제와 API의 일치" begin
        path = joinpath(LOOKUP_REPO, "examples", "system", "lookup_table_2d.toml")
        system = build_lookup_system(lookup_fixture("T4"))
        expected = simulate_lookup_test(system, BDF; rtol=1e-8, atol=1e-11)
        case = load_case(path)
        @test run_case(case) == expected
        cli = joinpath(LOOKUP_REPO, "bin", "nuri.jl")
        command = `$(Base.julia_cmd()) --startup-file=no --project=$LOOKUP_REPO $cli run $path`
        @test read(command, String) == "Case: lookup_table_2d (system)\n" * result_summary(case, expected) * "\n"

        mktempdir() do directory
            case_path = joinpath(directory, "lookup.toml")
            for name in ("T1", "T2", "T3", "T5", "T6")
                fixture = lookup_fixture(name)
                expected = simulate_lookup_test(build_lookup_system(fixture), BDF; rtol=1e-8, atol=1e-11)
                @test run_lookup_test_case(case_path, lookup_test_case(fixture)) == expected
            end

            for (name, key, value) in (("T1", "interp_method", "cubic"), ("T1", "extrap_method", "clip"),
                    ("T4", "interp_method", "smooth"), ("T4", "f", [[0, 1, 0], [1, 3, 2, 0],
                        [2, 0, 1, 1], [0, 1, 3, 2], [1, 2, 0, 4]]))
                params = lookup_test_case(lookup_fixture(name))
                params["block"][length(lookup_fixture(name).grids) + 1][key] = value
                @test_throws ArgumentError run_lookup_test_case(case_path, params)
            end
        end
    end
end
