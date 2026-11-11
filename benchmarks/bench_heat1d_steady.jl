using NuriHeat

@testset "Steady heat 1D" begin
    # References: task 002 analytic solutions of -k*T'' = q on [0,1].
    # Fixed grids and tolerances below are the acceptance criteria 4–7.
    grid = UniformGrid1D(1., 10)
    numerical = solve(SteadyHeat1D(grid, 1., x -> 0., 300., 400.))
    linear_error = linf_error(numerical, 300 .+ 100 .* cell_centers(grid))
    @test linear_error < 1e-10
    println("Linear maximum error [K]: ", linear_error)

    for (name, k, q, boundary_K, exact) in (
        ("Uniform source", 2., x -> 1000., 300., x -> 300 + 1000x * (1-x) / 4),
        ("MMS", 1., x -> pi^2 * sin(pi*x), 0., x -> sin(pi*x)))
        grids = [20, 40, 80, 160]
        errors = Float64[]
        spacings_m = Float64[]
        for N in grids
            grid = UniformGrid1D(1., N)
            numerical = solve(SteadyHeat1D(grid, k, q, boundary_K, boundary_K))
            push!(errors, l2_error(numerical, exact.(cell_centers(grid)), fill(grid.dx, N)))
            push!(spacings_m, grid.dx)
            if name == "Uniform source" && N == 40
                flux_left_W_m2 = -k * (numerical[1] - boundary_K) / (grid.dx/2)
                flux_right_W_m2 = -k * (boundary_K - numerical[end]) / (grid.dx/2)
                relative_balance = abs(flux_right_W_m2 - flux_left_W_m2 - 1000.) / 1000.
                @test relative_balance < 1e-10
                println("Energy relative difference: ", relative_balance)
            end
        end
        orders = observed_order(spacings_m, errors)
        @test all(orders .>= 1.9)
        if name == "MMS"
            @test all(orders .<= 2.1)
        end
        println(name, " grids: ", grids)
        println(name, " L2 errors [K]: ", errors)
        println(name, " observed orders: ", orders)
    end
    @test isfile(joinpath(@__DIR__, "..", "docs", "reports", "002-heat1d-steady.md"))
end
