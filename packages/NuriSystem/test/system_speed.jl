# 블록 의존 구조, 제자리 우변, 회로망 조립과 케이스 파일의 동등성을 검증한다.

using NuriODE: BDF, ODEProblem, solve_ode

include("system_speed_fixtures.jl")

struct SpeedTestBlock <: Block end

NuriSystem.n_states(::SpeedTestBlock) = 2
NuriSystem.n_inputs(::SpeedTestBlock) = 1
NuriSystem.n_outputs(::SpeedTestBlock) = 1
NuriSystem.has_direct_feedthrough(::SpeedTestBlock) = true

function speed_test_pattern(rhs)
    return NuriSystem.system_jacobian_pattern(rhs.system, rhs.groups, rhs.ranges, rhs.input_sources)
end

function speed_check_loop_pattern(system)
    rhs, x = NuriSystem.prepare_simulation(system)
    pattern = speed_test_pattern(rhs)
    for sample in 1:3
        # 임의 대신 일정한 크기로 초기 상태를 흔들고 전진 차분을 구한다.
        state = [value + 0.37 * sample * index for (index, value) in enumerate(x)]
        base_rhs = similar(state)
        trial_rhs = similar(state)
        rhs(base_rhs, state, 0.0)
        scale = maximum(abs, base_rhs)
        for column in eachindex(state)
            original = state[column]
            state_scale = max(1.0, abs(original))
            step = sqrt(eps(Float64)) * state_scale
            state[column] += step
            rhs(trial_rhs, state, 0.0)
            state[column] = original
            threshold = 1e-8 * scale / state_scale
            for row in eachindex(state)
                derivative = (trial_rhs[row] - base_rhs[row]) / step
                if abs(derivative) > threshold
                    @test pattern[row, column] == 1.0
                end
            end
        end
    end
end

function speed_check_dense_equivalence(system, t_end_s)
    # 풀이마다 새 우변을 준비한다. 우변은 회로망 Newton의 시작값, 모드, 종속 상태 선택을 풀이 사이에 이어 가지므로
    # 같은 우변을 두 번 쓰면 둘째 풀이가 첫 풀이의 끝 상태에서 출발한다 (051 문제 기록. `simulate`는 매번 새로 준비한다).
    sparse_rhs, x = NuriSystem.prepare_simulation(system)
    dense_rhs, _ = NuriSystem.prepare_simulation(system)
    pattern = speed_test_pattern(sparse_rhs)
    method = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-8)
    t_span = (0.0, t_end_s)
    sparse_result = solve_ode(ODEProblem(sparse_rhs, x, t_span; jacobian_pattern=pattern), method)
    dense_result = solve_ode(ODEProblem(dense_rhs, x, t_span), method)
    # 각 성분의 끝 값에서 상대 차이를 비교한다. 차이가 1e-16 (atol 1e-8의 1e-8배) 이하이면 같다고 본다.
    # 풀이가 0으로 다루는 반올림 찌꺼기 (예: synchronizer 예제의 2e-45 상태)를 상대 차이로 비교하지 않기 위해서다 (050).
    for (sparse_value, dense_value) in zip(sparse_result.x[:, end], dense_result.x[:, end])
        scale = max(abs(sparse_value), abs(dense_value))
        difference = abs(sparse_value - dense_value)
        @test difference <= 1e-16 || difference / scale < 1e-8
    end
end

function speed_test_rhs_allocation(system)
    rhs, x = NuriSystem.prepare_simulation(system)
    dx = similar(x)
    rhs(dx, x, 0.0)
    return @allocated rhs(dx, x, 0.0)
end

function speed_test_grid_assembly_time(n)
    # 부품과 절점 조립만 재고 출력이나 블록 행렬은 만들지 않는다.
    return @elapsed speed_test_grid_network(n; add_outputs=false)
end

@testset "블록 편미분 구조의 기본값" begin
    @test derivative_dependencies(Gain(2.0)) == (Vector{Int}[], Vector{Int}[])
    @test output_dependencies(Gain(2.0)) == ([Int[]], [[1]])
    @test derivative_dependencies(Integrator(0.0)) == ([Int[]], [[1]])
    @test output_dependencies(Integrator(0.0)) == ([[1]], [Int[]])
    @test derivative_dependencies(SpeedTestBlock()) == ([[1, 2], [1, 2]], [[1], [1]])
    @test output_dependencies(SpeedTestBlock()) == ([[1, 2]], [[1]])
end

@testset "연결된 대수 절점의 온도 의존성" begin
    block = ThermalNetworkBlock(speed_mixed_thermal_network())
    # 두 대수 절점의 온도는 상태 1·2와 입력 1·2에 함께 의존한다.
    @test derivative_dependencies(block) == ([[1, 2], [1, 2], [3]], [[1, 2], [1, 2], Int[]])
    state_rows = [[1, 2], [1], Int[], Int[], [1, 2], [1, 2], [3]]
    input_rows = [[1, 2], Int[], Int[], [1], [1, 2], [1, 2], Int[]]
    @test output_dependencies(block) == (state_rows, input_rows)
end

@testset "블록 시스템 희소 구조의 위치" begin
    building_rhs, _ = NuriSystem.prepare_simulation(speed_test_building(10))
    building_pattern = speed_test_pattern(building_rhs)
    @test count(!iszero, building_pattern) == 28
    for row in 1:10
        for column in 1:10
            @test building_pattern[row, column] == (abs(row - column) <= 1)
        end
    end

    grid_rhs, _ = NuriSystem.prepare_simulation(speed_test_grid_system(5))
    grid_pattern = speed_test_pattern(grid_rhs)
    @test count(!iszero, grid_pattern) == 105
    for row in 1:25
        for column in 1:25
            # 번호에서 두 격자 좌표를 복원해 같은 절점과 상하좌우만 연결한다.
            horizontal = abs(mod(row - 1, 5) - mod(column - 1, 5))
            vertical = abs(div(row - 1, 5) - div(column - 1, 5))
            @test grid_pattern[row, column] == (horizontal + vertical <= 1)
        end
    end
    speed_check_loop_pattern(speed_mixed_thermal_system())
end

@testset "희소와 밀집 BDF 끝 값" begin
    examples = normpath(joinpath(@__DIR__, "..", "..", "..", "examples", "system"))
    for path in readdir(examples; join=true)
        if !endswith(path, ".toml")
            continue
        end
        case = load_case(path)
        if any(params -> params["type"] == "heat_rod", case.params["block"])
            continue
        end
        system = NuriSystem.system_from_case(case)
        if all(block -> n_states(block) == 0, system.blocks)
            continue
        end
        speed_check_dense_equivalence(system, case.params["simulation"]["t_end"])
    end
    speed_check_dense_equivalence(speed_test_building(10), 600.0)
    speed_check_dense_equivalence(speed_test_grid_system(10), 0.1)
    speed_check_dense_equivalence(speed_mixed_thermal_system(), 50.0)
end

@testset "열회로망 작업 공간의 독립성" begin
    system = test_thermal_system(test_two_capacity_network())
    block = only(system.blocks)
    @test simulate(system, BDF(); t_end=1.0, n_steps=5) ==
        simulate(system, BDF(); t_end=1.0, n_steps=5)
    workspace = simulation_workspace(block)
    x = initial_state(block)
    u = Float64[]
    dx = similar(x)
    reused_dx = similar(x)
    y = zeros(n_outputs(block))
    reused_y = similar(y)
    derivatives!(dx, block, x, u, 0.0)
    outputs!(y, block, x, u, 0.0)
    derivatives!(reused_dx, block, x .+ 2, u, 0.0, workspace)
    outputs!(reused_y, block, x .+ 2, u, 0.0, workspace)
    derivatives!(reused_dx, block, x, u, 0.0, workspace)
    outputs!(reused_y, block, x, u, 0.0, workspace)
    @test reused_dx == dx
    @test reused_y == y
end

@testset "열 격자의 제자리 우변 할당량" begin
    @test speed_test_rhs_allocation(speed_test_grid_system(10)) == 0
end

@testset "격자 회로망의 조립 시간" begin
    speed_test_grid_assembly_time(2)
    # CPU 속도가 도중에 바뀌어도 비가 흔들리지 않게, 두 격자를 번갈아 재고 짝마다 구한 비의 중앙값을 쓴다.
    # 부품 수는 4배다. 조립이 선형이면 비는 약 4, 제곱이면 약 16이다.
    ratios = Float64[]
    for repeat in 1:15
        small_s = speed_test_grid_assembly_time(50)
        large_s = speed_test_grid_assembly_time(100)
        push!(ratios, large_s / small_s)
    end
    sort!(ratios)
    median_ratio = ratios[8]
    println("격자 회로망 조립 시간의 비 (100×100 / 50×50) 중앙값 = $median_ratio, 범위 = $(ratios[1]) ~ $(ratios[end])")
    @test median_ratio < 8
end

@testset "실패한 열 부품과 출력 등록의 원자성" begin
    network = ThermalNetwork()
    add_component!(network, "mass", ThermalCapacitor(1.0, 300.0), "hot")
    add_component!(network, "boundary", FixedTemperature(290.0), "cold")
    sizes = (length(network.nodes), length(network.connections), length(network.outputs))

    @test argument_error_message(add_component!, network, "mass", HeatSource(0.0), "new") ==
        "ArgumentError: duplicate component mass"
    @test argument_error_message(add_component!, network, "wall", ThermalResistor(1.0), "new", "new") ==
        "ArgumentError: resistor wall has identical nodes new"
    @test argument_error_message(add_component!, network, "extra", ThermalCapacitor(1.0, 300.0), "hot") ==
        "ArgumentError: node hot has two capacitors: extra"
    @test argument_error_message(add_component!, network, "extra", ControlledTemperature(), "cold") ==
        "ArgumentError: node cold has two temperature sources: extra"
    @test argument_error_message(add_component!, network, "extra", ControlledTemperature(), "hot") ==
        "ArgumentError: node hot has a capacitor and a temperature source: extra"
    @test argument_error_message(add_component!, network, "extra", ThermalCapacitor(1.0, 300.0), "cold") ==
        "ArgumentError: node cold has a capacitor and a temperature source: extra"
    @test argument_error_message(add_temperature_output!, network, "new") ==
        "ArgumentError: unknown temperature output node new"
    @test argument_error_message(add_heat_flow_output!, network, "extra") ==
        "ArgumentError: unknown component extra"
    @test (length(network.nodes), length(network.connections), length(network.outputs)) == sizes
    @test network.node_indices == Dict("hot" => 1, "cold" => 2)
    @test network.component_indices == Dict("mass" => 1, "boundary" => 2)
    @test network.anchor_indices == Dict(1 => 1, 2 => 2)
end

@testset "격자 케이스와 Julia API의 동등성" begin
    root = normpath(joinpath(@__DIR__, "..", "..", ".."))
    generator = joinpath(root, "examples", "system", "make_heat_grid_case.jl")
    mktempdir() do directory
        path = joinpath(directory, "grid.toml")
        run(`$(Base.julia_cmd()) --startup-file=no --project=$root $generator 6 $path`)
        case_result = run_case(load_case(path))
        method = BDF(; relative_tolerance=1e-6, absolute_tolerance=1e-6)
        api_result = simulate(speed_test_grid_system(6), method; t_end=0.1, n_steps=1)
        @test case_result == api_result
    end
end
