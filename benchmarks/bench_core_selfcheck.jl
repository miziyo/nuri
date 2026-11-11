@testset "Core convergence selfcheck" begin
    # Reference: task 001, analytic err = C*h^2 gives p = 2; tolerance 1e-12.
    h_m = [0.1, 0.05, 0.025]
    err = 1.0 .* h_m.^2
    orders = observed_order(h_m, err)
    @test all(isapprox.(orders, 2.0; atol=1e-12, rtol=0))
    println("Observed orders: ", orders)
end
