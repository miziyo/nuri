# 가변 단계로 기록 격자에 맞춰 전진하고 케이스 경로와 일치하는지 확인한다.

using NuriODE: BDF, NDF, DormandPrince

@testset "BDF 블록 시스템과 케이스 설정" begin
    root = normpath(joinpath(@__DIR__, "..", "..", ".."))
    case = load_case(joinpath(root, "examples", "system", "thermal_rc_bdf.toml"))
    system = test_thermal_system(test_rc_network())
    method = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-10)
    result = simulate(system, method; t_end=1.0, n_steps=100)
    @test result == simulate(system, method; t_end=1.0, n_steps=100)
    @test result == run_case(case)
    @test result.t == collect(range(0.0, 1.0; length=101))

    mktempdir() do directory
        path = joinpath(directory, "fixed_order.toml")
        source = read(joinpath(root, "examples", "system", "thermal_rc_bdf.toml"), String)
        write(path, replace(source, "[simulation]" => "[simulation]\nvariable_order = false"))
        fixed_method = BDF(; variable_order=false, relative_tolerance=1e-8, absolute_tolerance=1e-10)
        @test run_case(load_case(path)) == simulate(system, fixed_method; t_end=1.0, n_steps=100)
    end

    params = deepcopy(case.params)
    params["simulation"]["method"] = "rk4"
    for key in ("order", "variable_order")
        simulation = Dict("method" => "rk4", "t_end" => 1.0, "n_steps" => 100, key => 1)
        params["simulation"] = simulation
        @test_throws ArgumentError("simulation key $key is only for methods bdf and ndf") run_case(
            Case("invalid", "system", params))
    end
    for key in ("relative_tolerance", "absolute_tolerance")
        simulation = Dict("method" => "rk4", "t_end" => 1.0, "n_steps" => 100, key => 1)
        params["simulation"] = simulation
        @test_throws ArgumentError("simulation key $key is only for methods bdf, ndf and dopri5") run_case(
            Case("invalid", "system", params))
    end
    params["simulation"]["method"] = "invalid"
    @test_throws ArgumentError("unknown method invalid; available methods: euler, heun, rk4, bdf, ndf, dopri5") run_case(
        Case("invalid", "system", params))
end

@testset "NDF 블록 시스템과 케이스 설정" begin
    root = normpath(joinpath(@__DIR__, "..", "..", ".."))
    case = load_case(joinpath(root, "examples", "system", "thermal_rc_ndf.toml"))
    system = test_thermal_system(test_rc_network())
    method = NDF(; relative_tolerance=1e-8, absolute_tolerance=1e-10)
    result = simulate(system, method; t_end=1.0, n_steps=100)
    @test result == run_case(case)
    exact_temperature_K = 300 .+ 100 .* exp.(-2 .* result.t)
    @test maximum(abs, signal(result, "room") - exact_temperature_K) < 1e-4

    simulation = deepcopy(case.params["simulation"])
    simulation["order"] = 3
    simulation["variable_order"] = false
    params = deepcopy(case.params)
    params["simulation"] = simulation
    fixed_method = NDF(; order=3, variable_order=false, relative_tolerance=1e-8, absolute_tolerance=1e-10)
    @test run_case(Case("ndf_fixed", "system", params)) ==
        simulate(system, fixed_method; t_end=1.0, n_steps=100)

    simulation["method"] = "rk4"
    delete!(simulation, "order")
    delete!(simulation, "relative_tolerance")
    delete!(simulation, "absolute_tolerance")
    @test_throws ArgumentError("simulation key variable_order is only for methods bdf and ndf") run_case(
        Case("invalid", "system", params))
end

@testset "자동 절대 허용치 케이스 설정" begin
    for (name, method_type) in (("dopri5", DormandPrince), ("bdf", BDF), ("ndf", NDF))
        simulation = Dict("method" => name, "t_end" => 1.0, "n_steps" => 100)
        @test !NuriSystem.simulation_method(simulation).auto_scale_absolute_tolerance
        simulation["auto_scale_absolute_tolerance"] = true
        method = NuriSystem.simulation_method(simulation)
        @test method isa method_type
        @test method.auto_scale_absolute_tolerance
        simulation["auto_scale_absolute_tolerance"] = "yes"
        @test_throws ArgumentError("simulation key auto_scale_absolute_tolerance must be true or false") NuriSystem.simulation_method(
            simulation)
    end
    simulation = Dict("method" => "euler", "t_end" => 1.0, "n_steps" => 100, "auto_scale_absolute_tolerance" => true)
    @test_throws ArgumentError("simulation key auto_scale_absolute_tolerance is only for methods bdf, ndf and dopri5") NuriSystem.simulation_method(
        simulation)
end
