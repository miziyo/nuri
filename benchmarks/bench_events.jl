# 두 층에서 ARGESIM C21의 튐 시각과 접촉 극값을 검증한다.

using NuriODE: solve_events
using NuriSystem: simulate

include("c21_problems.jl")

function bench_c21_bounce_output(layer, problem, rtol, bounces, error_s, target_s; atol=rtol)
    limit_error_s = isempty(bounces) ? NaN : abs(last(bounces) - target_s)
    println("EVENTS $layer $problem dopri5 rtol=$rtol atol=$atol count=$(length(bounces)) " *
        "error_s=$error_s limit_error_s=$limit_error_s scd=$(-log10(error_s))")
    return limit_error_s
end

function bench_c21_ode_bounces(method; options...)
    return c21_bounce_times(solve_events(c21_bounce_problem(; options...), method))
end

function bench_c21_system_bounces(case, method)
    result = simulate(case.system, method; t_end=case.t_end, n_steps=case.n_steps)
    return event_times(result, "ball")
end

function bench_c21_bounces(reference)
    linear_system = c21_system_case("bounce_drag"; without_drag=true)
    drag_system = c21_system_case("bounce_drag")
    target_count = 0
    # E1~E4의 기준값은 닫힌 해와 식 (16)에서 온다. 허용 오차는 명세 015의 값이다.
    for rtol in c21_tolerances()
        method = DormandPrince(; relative_tolerance=rtol, absolute_tolerance=rtol)
        linear_ode = bench_c21_ode_bounces(method; drag_per_m=0.0)
        linear_block = bench_c21_system_bounces(linear_system, method)
        for (layer, bounces) in (("NuriODE", linear_ode), ("NuriSystem", linear_block))
            first_error_s = c21_bounce_error(bounces, reference.linear_times_s, 100)
            limit_error_s = bench_c21_bounce_output(layer, "bounce_linear", rtol, bounces,
                first_error_s, C21_LINEAR_LIMIT_S)
            @test length(bounces) == 244
            @test first_error_s <= 1e-10
            @test limit_error_s <= 1e-9
        end

        drag_ode = bench_c21_ode_bounces(method)
        drag_block = bench_c21_system_bounces(drag_system, method)
        ode_limit_error_s = bench_c21_bounce_output("NuriODE", "bounce_drag", rtol, drag_ode,
            c21_bounce_error(drag_ode, reference.drag_times_s), C21_DRAG_LIMIT_S)
        block_limit_error_s = bench_c21_bounce_output("NuriSystem", "bounce_drag", rtol, drag_block,
            c21_bounce_error(drag_block, reference.drag_times_s), C21_DRAG_LIMIT_S)
        @test length(drag_ode) == 243
        @test length(drag_block) == 243

        if isapprox(rtol, 1e-10; rtol=1e-12)
            target_count += 1
            @test ode_limit_error_s <= 2e-8
            @test block_limit_error_s <= 1e-7
            corrected = bench_c21_ode_bounces(method; v0_m_s=C21_COMPENSATING_SPEED_M_S)
            corrected_error_s = isempty(corrected) ? NaN : abs(last(corrected) - C21_LINEAR_LIMIT_S)
            bench_c21_bounce_output("NuriODE", "bounce_compensated", rtol, corrected,
                corrected_error_s, C21_LINEAR_LIMIT_S)
            @test corrected_error_s <= 1e-7
        end
    end
    @test target_count == 1
    return nothing
end

function bench_c21_contact_output(layer, solver, rtol, atol, heights, depressions, reference)
    error = c21_contact_error(heights, depressions, reference)
    println("EVENTS $layer contact $solver rtol=$rtol atol=$atol heights=$(length(heights)) " *
        "depressions=$(length(depressions)) error=$error scd=$(-log10(error))")
    return error
end

function bench_c21_contact(reference)
    case = c21_system_case("contact")
    target_count = 0
    for rtol in c21_tolerances()
        if !isapprox(rtol, 1e-10; rtol=1e-12)
            continue
        end
        target_count += 1
        atol = 1e-3 * rtol
        # E5·E6은 닫힌 해의 극값에 대한 최대 상대 오차를 명세 015와 비교한다.
        for (name, constructor, limit) in (("dopri5", DormandPrince, 1e-7),
                ("bdf", BDF, 1e-6), ("ndf", NDF, 1e-6))
            method = constructor(; relative_tolerance=rtol, absolute_tolerance=atol)
            heights_m = [10.0]
            depressions_m = Float64[]
            solve_events(c21_contact_problem(heights_m, depressions_m), method)
            @test bench_c21_contact_output("NuriODE", name, rtol, atol,
                heights_m, depressions_m, reference) <= limit
            result = simulate(case.system, method; t_end=case.t_end, n_steps=case.n_steps)
            block_heights_m, block_depressions_m = c21_system_extrema(result)
            @test bench_c21_contact_output("NuriSystem", name, rtol, atol,
                block_heights_m, block_depressions_m, reference) <= limit
        end
    end
    @test target_count == 1
    return nothing
end

@testset "C21 상태 이벤트" begin
    reference = c21_reference_data()
    bench_c21_bounces(reference)
    bench_c21_contact(reference)
end
