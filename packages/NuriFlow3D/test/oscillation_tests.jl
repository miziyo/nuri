# 시간 간격은 원래의 실제 시각으로 구한다. 교차 수가 같아도 관측 구간에서의 분포는 다를 수 있다.
@testset "양력의 평균선 교차 분포" begin
    uniform_times = collect(0.0:9.0)
    uniform = repeat([-1.0, 1.0], 5)
    regular = oscillation_diagnostics(uniform_times, uniform)
    @test regular == (crossings=5, coverage=8/9, longest_gap_periods=1.0, period_cv=0.0)
    @test oscillation_diagnostics(2 .* uniform_times .+ 7, 5 .* uniform .- 1) == regular
    @test oscillation_diagnostics(uniform_times, uniform; start_time=2.0) ==
        (crossings=4, coverage=6/7, longest_gap_periods=1.0, period_cv=0.0)
    @test oscillation_statistics(uniform_times, uniform) ==
        (maximum=1.0, minimum=-1.0, mean=0.0, frequency_hz=0.5)

    # 상향 교차는 0.125, 0.625, 1.125, 1.625초다. 마지막부터 기록 끝까지는 18.75주기다.
    times = [-9.0, -8.0, 0.0, 0.25, 0.5, 0.75, 1.0, 1.25, 1.5, 1.75, 10.0, 11.0]
    signal = [-1.0, -1.0, -1.0, 1.0, -1.0, 1.0, -1.0, 1.0, -1.0, 1.0, 1.0, 1.0]
    @test oscillation_statistics(times, signal).frequency_hz == 2
    @test oscillation_diagnostics(times, signal) ==
        (crossings=4, coverage=0.075, longest_gap_periods=18.75, period_cv=0.0)
    reverse_cluster = oscillation_diagnostics(-reverse(times), -reverse(signal))
    @test reverse_cluster.longest_gap_periods == 18.75
    @test reverse_cluster.coverage == 0.075
    uneven = oscillation_diagnostics([0, 1, 2, 3, 8, 9], uniform[1:6])
    @test uneven.longest_gap_periods == 1.5
    @test uneven.period_cv == 0.5
    @test uneven.coverage == 8/9

    flat = oscillation_diagnostics(times, fill(1.0, length(times)))
    @test flat.crossings == 0
    @test flat.coverage == 0
    @test isnan(flat.period_cv)
    @test isnan(flat.longest_gap_periods)
    @test isnan(oscillation_diagnostics([1.0], [1.0]).coverage)
    @test oscillation_diagnostics([1.0, 2.0], [1.0, 2.0]).crossings == 1
    @test isnan(oscillation_diagnostics(0:3, uniform[1:4]).period_cv)
    @test_throws ArgumentError oscillation_diagnostics(times, signal; start_time=12.0)
    @test_throws ArgumentError oscillation_diagnostics([1.0, 1.0], [1.0, 2.0])
    @test_throws ArgumentError oscillation_diagnostics([2.0, 1.0], [1.0, 2.0])
    @test_throws ArgumentError oscillation_diagnostics([1.0, Inf], [1.0, 2.0])
    @test_throws ArgumentError oscillation_diagnostics([1.0, 2.0], [NaN, 2.0])
    @test_throws DimensionMismatch oscillation_diagnostics([1.0], [1.0, 2.0])

    recorder = (; times, forces=[(1.0, y, 0.0) for y in signal], surface_times=uniform_times,
        surface_forces=[(1.0, y, 0.0) for y in uniform])
    for method in ("surface", "control_volume"), scale in (nothing, 4.0)
        report = Pair{String, Float64}[]
        table = Dict("reference_velocity" => 2.0, "reference_length" => 0.5)
        result = Dict(NuriFlow3D.push_transient_report!(report, recorder, table, scale, method, -Inf))
        from_surface = method == "surface"
        @test result["frequency_y_crossings"] == (from_surface ? 5 : 4)
        @test result["frequency_y_coverage"] == (from_surface ? 8/9 : 0.075)
        @test result["frequency_y_longest_gap_periods"] == (from_surface ? 1.0 : 18.75)
        @test result["frequency_y_period_cv"] == 0
        @test result["frequency_y_hz"] == (from_surface ? 0.5 : 2)
        @test result["strouhal_y"] == (from_surface ? 0.125 : 0.5)
    end
end
