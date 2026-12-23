# 풀린 온도를 읽는 함수의 시험: 답을 아는 막대 (한쪽 끝 400 K, 다른 쪽 끝 대류, 옆면 단열).

@testset "가장 뜨겁고 찬 자리, 표면의 온도, 칸을 키웠을 때의 변화" begin
    # 1차원 답: 열유속 q = (400 − 300) / (L/k + 1/h), T(x) = 400 − q (x + L/2) / k
    length_m = 0.1
    q = 100 / (length_m / 50 + 1 / 1000)
    exact(x) = 400 - q * (x + length_m / 2) / 50
    region(x) = Dict{String, Any}("type" => "box", "center" => [x, 0.0, 0.0], "size" => [1e-9, 0.1, 0.1])
    case(boundary) = Dict{String, Any}(
        "geometry" => Dict{String, Any}("shapes" => Any[Dict{String, Any}("type" => "box", "center" => [0.0, 0.0, 0.0], "size" => [length_m, 0.02, 0.02])]),
        "material" => Dict{String, Any}("conductivity" => 50.0), "boundary" => boundary)
    hot = Dict{String, Any}("kind" => "temperature", "temperature" => 400.0, "region" => region(-length_m / 2))
    cold = Dict{String, Any}("kind" => "convection", "h" => 1000.0, "ambient" => 300.0, "region" => region(length_m / 2))
    result = run_heat3d_case(case([hot, cold]))

    extremes = temperature_extremes(result.space, result.temperature_K)
    @test extremes.highest[1] ≈ 400 atol = 1e-3
    @test extremes.highest[2][1] ≈ -length_m / 2 atol = 1e-3
    @test extremes.lowest[1] ≈ exact(length_m / 2) atol = 1e-3
    @test extremes.lowest[2][1] ≈ length_m / 2 atol = 1e-3
    for x in (-0.03, 0.0, 0.041)
        @test surface_temperature(result.space, result.temperature_K, (x, 0.01, 0.003)) ≈ exact(x) atol = 1e-3
    end
    @test surface_temperature(result.space, result.temperature_K, (0.0, 0.5, 0.0)) === nothing

    change = coarser_temperature_change(result)
    @test change.span_K ≈ 100 atol = 1e-3
    @test 0 <= change.highest_K <= change.largest_K <= 1e-3

    # 들어오는 열만으로는 온도의 높이가 정해지지 않는다.
    heated = Dict{String, Any}("kind" => "heat_flux", "flux" => 100.0)
    @test_throws ArgumentError run_heat3d_case(case([heated]))
end
