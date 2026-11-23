# 막대 블록의 초기값, 한 단계 열전도, 연동 안정 한계와 케이스 입력을 검증한다.

using NuriSystem

function build_heat_test_rod_tank()
    grid = UniformGrid1D(1.0, 10)
    rod = HeatRodBlock(grid, 100.0, 1.0e5, 0.01, x -> 0.0,
        x -> 300.0, CrankNicolson(), 4)
    network = ThermalNetwork()
    add_component!(network, "mass", ThermalCapacitor(2000.0, 300.0), "tank")
    add_component!(network, "heater", ControlledHeatSource(), "tank")
    add_temperature_output!(network, "tank")
    system = BlockSystem()
    add_block!(system, "rod", rod)
    add_block!(system, "left", Constant(400.0))
    add_block!(system, "tank", ThermalNetworkBlock(network))
    connect!(system, ("left", 1), ("rod", 1))
    connect!(system, ("tank", 1), ("rod", 2))
    connect!(system, ("rod", 2), ("tank", 1))
    return system
end

function rod_case_error(params)
    exception = try
        run_case(Case("invalid_rod", "system", params))
        nothing
    catch caught_exception
        caught_exception
    end
    @test exception isa ArgumentError
    return sprint(showerror, exception)
end

@testset "막대 장 블록" begin
    grid = UniformGrid1D(1.0, 10)
    source = x -> 2.0 * x
    initial = x -> 300.0 + x^2
    rod = HeatRodBlock(grid, 1.0, 2.0, 0.01, source, initial, CrankNicolson(), 4)
    @test n_inputs(rod) == 2
    @test n_outputs(rod) == grid.N + 2
    @test n_states(rod) == 0
    @test !has_direct_feedthrough(rod)
    state = initial_cosimulation_state(rod)
    y = zeros(n_outputs(rod))
    cosimulation_outputs!(y, rod, state)
    @test y[1:2] == [0.0, 0.0]
    @test y[3:end] == initial.(cell_centers(grid))
    @test initial_cosimulation_state(rod).temperature_K !== state.temperature_K

    @testset "생성자 입력 오류" begin
        for area_m2 in (0.0, -1.0, Inf, -Inf, NaN)
            @test_throws ArgumentError HeatRodBlock(grid, 1.0, 2.0, area_m2, source, initial, CrankNicolson(), 4)
        end
        for substeps in (0, -1, 1.5)
            @test_throws ArgumentError HeatRodBlock(grid, 1.0, 2.0, 0.01, source, initial, CrankNicolson(), substeps)
        end
        for k in (0.0, -1.0, NaN)
            @test_throws ArgumentError HeatRodBlock(grid, k, 2.0, 0.01, source, initial, CrankNicolson(), 4)
        end
        for rho_c in (0.0, -1.0, NaN)
            @test_throws ArgumentError HeatRodBlock(grid, 1.0, rho_c, 0.01, source, initial, CrankNicolson(), 4)
        end
    end

    @testset "한 단계와 입력 보존" begin
        steady = SteadyHeat1D(grid, 1.0, source, 300.0, 400.0)
        temperature_K = initial.(cell_centers(grid))
        original_K = copy(temperature_K)
        for integrator in (ExplicitEuler(), ImplicitEuler(), CrankNicolson())
            stepped_K = advance_heat(steady, 2.0, temperature_K, 0.001, integrator)
            solved_K = solve(TransientHeat1D(steady, 2.0, initial, 0.001, 1), integrator)
            @test stepped_K == solved_K
            @test temperature_K == original_K
            @test stepped_K !== temperature_K

            # 열원이 있을 때도 경계 전달과 체적 발열의 합이 내부 에너지 증가와 같다.
            single_step_rod = HeatRodBlock(grid, 1.0, 2.0, 0.01, source, initial, integrator, 1)
            single_step_state = initial_cosimulation_state(single_step_rod)
            cosimulation_step!(single_step_state, single_step_rod, [300.0, 400.0], 0.0, 0.001)
            @test single_step_state.temperature_K == stepped_K
            energy_change_J = 2.0 * 0.01 * grid.dx * sum(stepped_K - original_K)
            source_heat_W = 0.01 * grid.dx * sum(source.(cell_centers(grid)))
            supplied_J = 0.001 * (single_step_state.left_heat_flow_W - single_step_state.right_heat_flow_W + source_heat_W)
            @test abs(energy_change_J - supplied_J) < 1e-12
        end
    end

    @testset "전진 Euler 내부 간격 안정 한계" begin
        system = BlockSystem()
        unstable_rod = HeatRodBlock(grid, 1.0, 1.0, 0.01, source, initial, ExplicitEuler(), 1)
        add_block!(system, "rod", unstable_rod)
        add_block!(system, "boundary", Constant(300.0))
        connect!(system, ("boundary", 1), ("rod", 1))
        connect!(system, ("boundary", 1), ("rod", 2))
        @test_throws ArgumentError simulate(system, RK4(); t_end=0.1, n_steps=1)
    end

    @testset "명시적 연동의 매크로 간격 안정 한계" begin
        system = build_heat_test_rod_tank()
        stable = simulate(system, RK4(); t_end=2.0e5, n_steps=400)
        tank_K = signal(stable, "tank")
        @test all((300.0 - 1e-9) .<= tank_K .<= (400.0 + 1e-9))
        unstable = simulate(system, RK4(); t_end=2.0e5, n_steps=50)
        tank_K = signal(unstable, "tank")
        @test any(tank_K .< (300.0 - 1e-9)) || any(tank_K .> (400.0 + 1e-9))
        @test simulate(system, RK4(); t_end=2.0e5, n_steps=400) == stable
    end

    @testset "케이스와 API 일치 및 입력 오류" begin
        root = normpath(joinpath(@__DIR__, "..", "..", ".."))
        case = load_case(joinpath(root, "examples", "system", "rod_tank.toml"))
        api = simulate(build_heat_test_rod_tank(), RK4(); t_end=1000.0, n_steps=40)
        result = run_case(case)
        @test signal(result, "tank") == signal(api, "tank")
        @test result == api
        for key in ("L", "N", "k", "rho_c", "area", "T0", "scheme", "substeps")
            params = deepcopy(case.params)
            delete!(params["block"][1], key)
            message = rod_case_error(params)
            @test occursin("rod", message)
            @test occursin(key, message)
        end
        params = deepcopy(case.params)
        params["block"][1]["scheme"] = "invalid"
        message = rod_case_error(params)
        @test occursin("rod", message)
        @test occursin("invalid", message)
        for scheme in ("explicit_euler", "implicit_euler", "crank_nicolson")
            @test occursin(scheme, message)
            params = deepcopy(case.params)
            params["block"][1]["scheme"] = scheme
            # 이름 해석 검사는 전진 Euler도 안정한 짧은 시간 구간에서 수행한다.
            params["simulation"]["t_end"] = 1.0
            @test run_case(Case("scheme", "system", params)) isa SimulationResult
        end
        params = deepcopy(case.params)
        delete!(params["block"][1], "q")
        @test run_case(Case("default_source", "system", params)) == result
    end
end

# 막대 블록은 BDF 경로에서도 매크로 시각마다 연동한다. NuriHeat가 NuriSystem에 의존하므로 작업 011에서 이 테스트를 NuriSystem에서 옮겼다.
@testset "BDF 매크로 시각의 연동 해석" begin
    root = normpath(joinpath(@__DIR__, "..", "..", ".."))
    case = load_case(joinpath(root, "examples", "system", "rod_tank.toml"))
    case.params["simulation"]["method"] = "bdf"
    result = run_case(case)
    @test result.t == collect(range(0.0, 1000.0; length=41))
    tank_temperature_K = signal(result, "tank")
    @test tank_temperature_K[1] == 300.0
    @test 300.0 < tank_temperature_K[end] < 400.0
    @test result == run_case(case)
end
