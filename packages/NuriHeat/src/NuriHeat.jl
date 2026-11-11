module NuriHeat

import NuriCore

export UniformGrid1D, cell_centers, SteadyHeat1D, solve, solve_tridiagonal

"""
    UniformGrid1D(L, N)

Uniform cells on length `L` [m], with `dx = L/N` [m] and `N ≥ 2`.
"""
struct UniformGrid1D
    L::Float64
    N::Int
    dx::Float64
    function UniformGrid1D(L::Real, N::Integer)
        N >= 2 || throw(ArgumentError("N must be at least 2"))
        L > 0 || throw(ArgumentError("L [m] must be positive"))
        new(Float64(L), Int(N), Float64(L / N))
    end
end

"""Return cell centers `x_i = (i - 1/2) dx` in metres."""
cell_centers(grid::UniformGrid1D) = [(i - 0.5) * grid.dx for i in 1:grid.N]

"""
    SteadyHeat1D(grid, k, q, T_left, T_right)

Define `-d/dx(k dT/dx) = q(x)` with Dirichlet temperatures [K].
`k` is positive conductivity [W/(m K)]; `q(x)` is a source [W/m³]
evaluated at positions `x` [m].
"""
struct SteadyHeat1D{Q}
    grid::UniformGrid1D
    k::Float64
    q::Q
    T_left::Float64
    T_right::Float64
    function SteadyHeat1D(grid::UniformGrid1D, k::Real, q::Q,
                          T_left::Real, T_right::Real) where {Q}
        k > 0 || throw(ArgumentError("k [W/(m K)] must be positive"))
        new{Q}(grid, Float64(k), q, Float64(T_left), Float64(T_right))
    end
end

"""
    solve_tridiagonal(lower, diag, upper, rhs)

Solve `lower[i-1] x[i-1] + diag[i] x[i] + upper[i] x[i+1] = rhs[i]`
by Thomas elimination without modifying inputs. Off-diagonals have length
`length(diag)-1`. Coefficients and RHS must use consistent SI units.
"""
function solve_tridiagonal(lower, diag, upper, rhs)
    n = length(diag)
    n >= 1 || throw(ArgumentError("empty tridiagonal system"))
    length(lower) == length(upper) == n - 1 && length(rhs) == n ||
        throw(ArgumentError("inconsistent tridiagonal dimensions"))
    d = Float64.(diag)
    b = Float64.(rhs)
    for i in 2:n
        iszero(d[i-1]) && throw(ArgumentError("zero Thomas pivot"))
        factor = lower[i-1] / d[i-1]
        d[i] -= factor * upper[i-1]
        b[i] -= factor * b[i-1]
    end
    iszero(d[n]) && throw(ArgumentError("zero Thomas pivot"))
    x = Vector{Float64}(undef, n)
    x[n] = b[n] / d[n]
    for i in n-1:-1:1
        x[i] = (b[i] - upper[i] * x[i+1]) / d[i]
    end
    return x
end

"""
    solve(problem::SteadyHeat1D) -> Vector{Float64}

Return cell temperatures [K] from `F_right - F_left = q(x_i) dx`,
where `F = -k dT/dx` [W/m²]. Boundary faces use distance `dx/2` [m].
"""
function solve(problem::SteadyHeat1D)
    grid = problem.grid
    conductance = problem.k / grid.dx
    lower = fill(-conductance, grid.N - 1)
    upper = copy(lower)
    diag = fill(2conductance, grid.N)
    diag[1] = diag[end] = 3conductance
    rhs = Float64[problem.q(x_m) * grid.dx for x_m in cell_centers(grid)]
    rhs[1] += 2conductance * problem.T_left
    rhs[end] += 2conductance * problem.T_right
    return solve_tridiagonal(lower, diag, upper, rhs)
end

function run_heat_case(case::NuriCore.Case)
    params = case.params
    grid = UniformGrid1D(params["grid"]["L"], params["grid"]["N"])
    q_W_m3 = params["source"]["q"]
    boundary = params["boundary"]
    return solve(SteadyHeat1D(grid, params["material"]["k"], x_m -> q_W_m3,
                              boundary["T_left"], boundary["T_right"]))
end

function __init__()
    NuriCore.register_solver!("heat1d_steady", run_heat_case)
end

end
