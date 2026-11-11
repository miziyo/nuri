# 알려진 이차 오차열로 관측 수렴 차수를 검증한다.
# 기준 차수는 2이며 허용 오차는 1e-12다.

@testset "오차 차수 계산 기준 해" begin
    # 출처: 작업 001. 해석 오차 err = C*h^2의 차수는 2이며 허용 오차는 1e-12다.
    h_m = [0.1, 0.05, 0.025]
    err = 1.0 .* h_m.^2
    orders = observed_order(h_m, err)
    @test all(isapprox.(orders, 2.0; atol=1e-12, rtol=0))
    println("Observed orders: ", orders)
end
