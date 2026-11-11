using NuriHeat

@testset "Transient heat 1D" begin
    # Task 003 criteria 6-9: fixed grids, steps, reference solutions and bounds.
    # For the cell-centered FVM sine eigenvector, lambda_h = 4/dx^2*sin(pi*dx/2)^2.
    steps = [40, 80, 160, 320]
    grid = UniformGrid1D(1., 10)
    steady = SteadyHeat1D(grid, 1., x -> 0., 0., 0.)
    exact = sin.(pi .* cell_centers(grid)) .* exp(-4/grid.dx^2 * sin(pi*grid.dx/2)^2 * 0.1)
    first_errors = Dict{String,Float64}()
    for (integrator, low, high) in ((ExplicitEuler(), 0.9, 1.1),
                                   (ImplicitEuler(), 0.9, 1.1),
                                   (CrankNicolson(), 1.9, 2.1))
        errors = [linf_error(solve(TransientHeat1D(steady, 1., x -> sin(pi*x), 0.1, n), integrator), exact) for n in steps]
        orders = observed_order(0.1 ./ steps, errors)
        @test all(low .<= orders .<= high)
        name = string(typeof(integrator))
        first_errors[name] = errors[1]
        println(name, " steps: ", steps)
        println(name, " Linf errors [K]: ", errors)
        println(name, " observed orders: ", orders)
    end
    # Task 003 criterion 7: CN error must be smaller than IE error / 50.
    @test first_errors["CrankNicolson"] < first_errors["ImplicitEuler"] / 50
    grids = [20, 40, 80, 160]
    errors = Float64[]
    for N in grids
        grid = UniformGrid1D(1., N)
        steady = SteadyHeat1D(grid, 1., x -> 0., 0., 0.)
        numerical = solve(TransientHeat1D(steady, 1., x -> sin(pi*x), 0.1, N), CrankNicolson())
        exact = sin.(pi .* cell_centers(grid)) .* exp(-pi^2 * 0.1)
        push!(errors, l2_error(numerical, exact, fill(grid.dx, N)))
    end
    orders = observed_order(1. ./ grids, errors)
    @test all(1.9 .<= orders .<= 2.1)
    println("Space-time grids / steps: ", grids)
    println("Space-time L2 errors [K]: ", errors)
    println("Space-time observed orders: ", orders)
    # Task 003 criterion 9: steady-state maximum difference < 1e-8 K.
    steady = SteadyHeat1D(UniformGrid1D(1., 20), 2., x -> 1000., 300., 300.)
    numerical = solve(TransientHeat1D(steady, 2., x -> 300., 5., 50), ImplicitEuler())
    difference_K = linf_error(numerical, solve(steady))
    println("Steady-state maximum difference [K]: ", difference_K)
    @test difference_K < 1e-8
end
