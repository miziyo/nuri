# 시간에 따라 변하는 온도와 열을 이론 해와 견준다.

@testset "시간에 따라 변하는 조건" begin
    k, rho, c, length_m = 50.0, 7800.0, 460.0, 0.1
    diffusivity = k / (rho * c)
    side(x, values...) = Dict{String, Any}("region" => Dict{String, Any}("type" => "box", "center" => [x, 0.0, 0.0], "size" => [1e-6, 1.0, 1.0]), values...)
    params(boundaries, end_time_s, extra...) = Dict{String, Any}(
        "geometry" => Dict{String, Any}("shapes" => Any[Dict{String, Any}("type" => "box", "center" => [length_m / 2, 0.0, 0.0], "size" => [length_m, 0.04, 0.02])]),
        "material" => Dict{String, Any}("conductivity" => k, "density" => rho, "specific_heat" => c),
        "boundary" => boundaries, "defeaturing" => Dict{String, Any}("mode" => "off"),
        "time" => Dict{String, Any}("initial_temperature" => 300.0, "end_time" => end_time_s), extra...)
    at(result, number, x) = surface_temperature(result.space, result.transient.temperatures_K[number], (x, 0.0, 0.0))

    # 양쪽 온도가 300 + 50 sin(ωt) K로 흔들리는 판. 처음의 영향이 사라진 뒤: 50 Im[e^{iωt} cosh(λ(x − L/2)) / cosh(λL/2)], λ = √(iω/α)
    period_s = 200.0
    omega = 2pi / period_s
    lambda = sqrt(im * omega / diffusivity)
    wave(x, t) = 300 + 50 * imag(cis(omega * t) * cosh(lambda * (x - length_m / 2)) / cosh(lambda * length_m / 2))
    sine = Dict{String, Any}("type" => "sine", "frequency_hz" => 1 / period_s, "amplitude" => 50.0, "mean" => 300.0)
    shaken = run_heat3d_case(params(Any[side(x, "kind" => "temperature", "time_profile" => sine) for x in (0.0, length_m)], 5 * period_s); transient=true)
    times_s = shaken.transient.times_s
    @test length(times_s) >= 50 && !NuriHeat3D.misses_change(shaken.time_step_change)
    largest_K = maximum(abs(at(shaken, number, x) - wave(x, times_s[number])) for number in eachindex(times_s) if times_s[number] > 4 * period_s for x in (0.01, 0.03, 0.05))
    @test largest_K < 0.5

    # 사방이 막힌 판의 한쪽에 10초만 열을 준다. 열은 모두 부품에 남는다. 전체 시간의 1/60인 짧은 열도 놓치지 않는다.
    pulse = Dict{String, Any}("type" => "table", "times" => [0.0, 100.0, 100.0, 110.0, 110.0], "factors" => [0.0, 0.0, 1.0, 1.0, 0.0])
    flux_W_m2 = 4e5
    heated = run_heat3d_case(params(Any[side(0.0, "kind" => "heat_flux", "flux" => flux_W_m2, "time_profile" => pulse)], 600.0); transient=true)
    rise_K = flux_W_m2 * 10.0 / (rho * c * length_m)
    @test at(heated, lastindex(heated.transient.times_s), 0.05) ≈ 300 + rise_K rtol = 2e-3
    # 두꺼운 물체의 표면: 2q√(αt/π)/k. 가장 뜨거운 때는 열을 끄는 순간이고, 그때의 온도를 남긴다.
    hottest = argmax(at(heated, number, 0.0) for number in eachindex(heated.transient.times_s))
    @test heated.transient.times_s[hottest] ≈ 110.0 atol = 1.0
    @test at(heated, hottest, 0.0) - 300 ≈ 2 * flux_W_m2 * sqrt(diffusivity * 10.0 / pi) / k rtol = 0.03
    # 자동 간격은 열을 켜고 끄는 시각이 단계의 끝에 오게 고른다. 50, 51, …단계 가운데 그 시각이 모두 단계의 끝인 첫 수는 60이다.
    step_s = heated.transient.time_step_s
    @test all(time_s -> isapprox(time_s / step_s, round(time_s / step_s); atol=1e-6), (100.0, 110.0)) && isinteger(round(600.0 / step_s) / 60)
    # 간격을 직접 길게 정하면 열을 놓칠 수 있다고 알린다.
    missed = params(Any[side(0.0, "kind" => "heat_flux", "flux" => flux_W_m2, "time_profile" => pulse)], 600.0)
    missed["time"]["time_step"] = 60.0
    @test NuriHeat3D.misses_change(run_heat3d_case(missed; transient=true).time_step_change)

    # 뜨거운 바람이 처음 10% 안에만 분다. 부품은 바람의 온도에 닿지 않는다. 그래도 두 간격의 가장 높은 온도가 다르면 그 차이를 잰다.
    puff = Dict{String, Any}("type" => "table", "times" => [0.0, 10.0, 10.0], "values" => [600.0, 600.0, 300.0])
    puffed = params(Any[side(0.0, "kind" => "convection", "h" => 500.0, "time_profile" => puff)], 600.0)
    puffed["time"]["time_step"] = 5.0
    problem, = heat3d_problem_from_case(puffed; transient=true)
    space = Q1Space(problem, heat_octree(problem.shape; root_size_m=0.02, interior_level=0, surface_level=0))
    fine, coarse = (solve_transient(problem, space; end_time_s=600.0, time_step_s=step_s) for step_s in (5.0, 10.0))
    peak(result) = maximum(NuriHeat3D.temperature_extremes(space, temperature_K).highest[1] for temperature_K in result.temperatures_K)
    @test peak(fine) < 599 && abs(peak(fine) - peak(coarse)) > 0.1
    @test NuriHeat3D.time_step_change(fine, coarse, 5.0, 10.0).largest_K >= abs(peak(fine) - peak(coarse))

    # 하중을 조건마다 나눠 조립해도 시각마다 조립한 것과 같다.
    mixed = params(Any[side(0.0, "kind" => "convection", "h" => 100.0, "time_profile" => sine), side(length_m, "kind" => "heat_flux", "flux" => 10.0, "time_profile" => pulse)],
                   600.0, "source" => Dict{String, Any}("volumetric" => 1e5, "time_profile" => Dict{String, Any}("type" => "sine", "frequency_hz" => 0.01, "amplitude" => 1.0)))
    problem, = heat3d_problem_from_case(mixed; transient=true)
    operator = assemble_operator(problem, Q1Space(problem, heat_octree(problem.shape; root_size_m=0.02, interior_level=0, surface_level=0)))
    load_at = load_in_time(operator)
    @test all(load_at(t) ≈ assemble_load(operator, t) for t in (0.0, 37.0, 105.0))
    # 특징의 영향을 어림할 때는 처음 온도와 0에서 가장 먼 값을 쓴다.
    farthest = NuriHeat3D.problem_values(NuriHeat3D.with_farthest_values(problem))
    @test farthest[1] ≈ 2e5 && farthest[2] in (250.0, 350.0) && farthest[3] ≈ 10.0

    @test_throws "steady case has no time" run_heat3d_case(mixed; transient=false)
    both = side(0.0, "kind" => "temperature", "temperature" => 300.0, "time_profile" => sine)
    @test_throws "boundary 1: write either temperature or time_profile" run_heat3d_case(params(Any[both], 10.0); transient=true)
end
