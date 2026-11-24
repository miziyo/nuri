# BDF의 수렴 차수, 강성 문제의 정확도와 블록 연동 경로를 검증한다.

using NuriODE
using NuriSystem

include("ivp_testset_problems.jl")

function prothero_robinson_orders(lambda_per_s, order, step_sizes_s)
    function prothero_robinson_rhs!(dx, x, t)
        dx[1] = lambda_per_s * (x[1] - sin(t)) + cos(t)
        return nothing
    end
    problem = ODEProblem(prothero_robinson_rhs!, [0.0], (0.0, 2.0))
    errors = Float64[]
    for step_s in step_sizes_s
        history = [[sin(n * step_s)] for n in (order - 1):-1:0]
        state = NuriODE.bdf_fixed_step(problem, order, step_s, history)
        push!(errors, abs(only(state) - sin(2.0)))
    end
    return observed_order(step_sizes_s, errors)
end

@testset "BDF Prothero–Robinson" begin
    # 제조해 sin(t)를 사용한다. 비강성의 모든 차수와 강성의 마지막 차수에 [q−0.1,q+0.2]를 적용한다.
    step_sizes_s = [0.1, 0.05, 0.025, 0.0125]
    for q in 1:5
        nonstiff = prothero_robinson_orders(-1.0, q, step_sizes_s)
        stiff = prothero_robinson_orders(-1e4, q, step_sizes_s)
        println("BDF Prothero–Robinson order ", q, " nonstiff: ", nonstiff, " stiff: ", stiff)
        @test all((q - 0.1) .<= nonstiff .<= (q + 0.2))
        @test q - 0.1 <= stiff[end] <= q + 0.2
    end
end

function check_ivp_accuracy(entry, references, method_type, variable_order, variant)
    differences = Float64[]
    for grid_index in entry.grid
        rtol, atol = ivp_tolerances(entry, grid_index)
        method = method_type(; variable_order, relative_tolerance=rtol, absolute_tolerance=atol)
        solution = solve_ode(entry.problem, method)
        scd, mescd = ivp_accuracy(solution, entry.exact, rtol, atol)
        matlab_scd = references[(entry.name, ivp_tolerance_key(rtol))]
        push!(differences, scd - matlab_scd)
        exponent = entry.exponent_offset + grid_index / 4
        if grid_index == 0 || exponent == 7 || exponent == 10
            println("BDF ", variant, " ", uppercase(entry.name), " rtol=", rtol, " scd=", scd,
                " mescd=", mescd, " statistics=", solution.statistics)
        end
    end
    # MATLAB R2026a ode15s NDF와 비교한다. NDF의 BEAM 평균만 −0.3, 나머지는 −0.1이다.
    # 모든 설정에서 최악 차이는 −2.0 이상이어야 한다.
    mean_difference = sum(differences) / length(differences)
    worst_difference = minimum(differences)
    println("BDF ", variant, " ", uppercase(entry.name), " mean scd difference: ", mean_difference,
        " worst scd difference: ", worst_difference)
    average_limit = method_type === NDF && entry.name == "beam" ? -0.3 : -0.1
    @test mean_difference >= average_limit
    @test worst_difference >= -2.0
end

@testset "BDF IVP Test Set" begin
    references = ode15s_ndf_accuracy()
    for (method_type, variable_order, variant) in (
            (BDF, true, "bdf variable"), (BDF, false, "bdf fixed"), (NDF, true, "ndf variable"))
        for entry in ivp_testset_problems()
            @testset "$(entry.name) $variant" begin
                check_ivp_accuracy(entry, references, method_type, variable_order, variant)
            end
        end
    end
end

@testset "BDF 블록 시스템" begin
    # R = 0.5 K/W, C = 1 J/K인 회로의 해는 300 + 100 exp(−2t) K다.
    # 기록 격자 전체에서 최대 오차가 1e-4 K 미만이어야 한다.
    case_path = joinpath(@__DIR__, "..", "examples", "system", "thermal_rc_bdf.toml")
    thermal_rc = run_case(load_case(case_path))
    exact_temperature_K = 300 .+ 100 .* exp.(-2 .* thermal_rc.t)
    temperature_error_K = linf_error(signal(thermal_rc, "room"), exact_temperature_K)
    println("BDF Thermal RC maximum error [K]: ", temperature_error_K)
    @test temperature_error_K < 1e-4

    # 009의 분리형 해 t = ln(y₀/y) + (3/2)(y₀² − y²)에서 y = 0.5이면 x = 0.625다.
    # 40개 기록 구간 후 x의 오차가 1e-6 미만이어야 한다.
    method = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-10)
    cubic = simulate(build_integrated_cubic_loop_system(), method; t_end=log(2) + 1.125, n_steps=40)
    state_error = abs(signal(cubic, "x")[end] - 0.625)
    println("BDF Integrated cubic loop final error: ", state_error)
    @test state_error < 1e-6
end
