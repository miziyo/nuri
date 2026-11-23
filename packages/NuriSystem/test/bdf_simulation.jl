# 가변 단계로 기록 격자에 맞춰 전진하고 케이스 경로와 일치하는지 확인한다.

using NuriODE: BDF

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
    for key in ("order", "relative_tolerance", "absolute_tolerance", "variable_order")
        simulation = Dict("method" => "rk4", "t_end" => 1.0, "n_steps" => 100, key => 1)
        params["simulation"] = simulation
        @test_throws ArgumentError("simulation key $key is only for methods bdf and ndf") run_case(
            Case("invalid", "system", params))
    end
    params["simulation"]["method"] = "invalid"
    @test_throws ArgumentError("unknown method invalid; available methods: euler, heun, rk4, bdf, ndf") run_case(
        Case("invalid", "system", params))
end
