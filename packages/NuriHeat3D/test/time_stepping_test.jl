# 비정상 해석의 시간 간격을 자동으로 정하고, 두 배로 했을 때의 변화를 잰다.

@testset "자동 시간 간격" begin
    # 두께 L인 판의 양쪽을 t = 0에 갑자기 100 K 올린다. 해석해: 1 − Σ 4/((2n+1)π) sin((2n+1)πx/L) exp(−((2n+1)π/L)² α t)
    k, rho, c, length_m = 50.0, 7800.0, 460.0, 0.1
    rise(x, t) = 1 - sum(4 / (m * pi) * sin(m * pi * x / length_m) * exp(-(m * pi / length_m)^2 * k / (rho * c) * t) for m in 1:2:99)
    side(x) = Dict{String, Any}("kind" => "temperature", "temperature" => 400.0,
                                "region" => Dict{String, Any}("type" => "box", "center" => [x, 0.0, 0.0], "size" => [1e-6, 1.0, 1.0]))
    params(time...) = Dict{String, Any}(
        "geometry" => Dict{String, Any}("shapes" => Any[Dict{String, Any}("type" => "box", "center" => [length_m / 2, 0.0, 0.0], "size" => [length_m, 0.04, 0.02])]),
        "material" => Dict{String, Any}("conductivity" => k, "density" => rho, "specific_heat" => c),
        "boundary" => Any[side(0.0), side(length_m)], "defeaturing" => Dict{String, Any}("mode" => "off"),
        "time" => Dict{String, Any}("initial_temperature" => 300.0, "end_time" => 100.0, time...),
        "probe" => Any[Dict{String, Any}("name" => "middle", "point" => [length_m / 2, 0.0, 0.0])])
    result = run_heat3d_case(params(); transient=true)
    history = result.transient
    @test length(history.times_s) == 51
    for number in (6, 16, 51), x in (0.01, 0.03, 0.05)
        found_K = surface_temperature(result.space, history.temperatures_K[number], (x, 0.0, 0.0))
        @test found_K ≈ 300 + 100 * rise(x, history.times_s[number]) atol = 0.3
    end
    @test surface_temperatures(result.space, history.temperatures_K, result.probe_points_m[1])[end] ≈ result.probe_values_K[1]
    @test change_share(result.time_step_change) <= 0.01
    @test only(entry for entry in result.decisions.decisions if entry.name == "time.time_step").mode == :auto
    @test coarser_temperature_change(result).largest_K < 2.0

    # 사용자가 정한 간격은 그대로 쓰고, 두 배로도 풀어서 변화를 잰다. 단계의 수가 홀수면 재지 못한다.
    chosen = run_heat3d_case(params("time_step" => 10.0); transient=true)
    @test chosen.transient.time_step_s == 10.0 && length(chosen.transient.times_s) == 11
    @test change_share(chosen.time_step_change) > change_share(result.time_step_change)
    @test run_heat3d_case(params("time_step" => 20.0, "save_every" => 5); transient=true).time_step_change === nothing
    @test_throws ArgumentError run_heat3d_case(params("save_every" => 5); transient=true)
end
