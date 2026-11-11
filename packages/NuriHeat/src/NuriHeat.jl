module NuriHeat

import NuriCore

export UniformGrid1D, cell_centers, SteadyHeat1D, solve, solve_tridiagonal
export assemble, TransientHeat1D, TimeIntegrator, ExplicitEuler, ImplicitEuler, CrankNicolson, theta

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
solve(problem::SteadyHeat1D) = solve_tridiagonal(assemble(problem)...)

"""Assemble `A T = b` from `-∂x(k ∂x T) = q`, using SI units."""
function assemble(problem::SteadyHeat1D)
    grid = problem.grid
    conductance = problem.k / grid.dx
    lower = fill(-conductance, grid.N - 1)
    upper = copy(lower)
    diag = fill(2conductance, grid.N)
    diag[1] = diag[end] = 3conductance
    rhs = Float64[problem.q(x_m) * grid.dx for x_m in cell_centers(grid)]
    rhs[1] += 2conductance * problem.T_left
    rhs[end] += 2conductance * problem.T_right
    return lower, diag, upper, rhs
end

"""Time integration of `ρc ∂t T = ∂x(k ∂x T) + q` in SI units."""
abstract type TimeIntegrator end
"""Forward Euler with `θ = 0`, first order in time."""
struct ExplicitEuler <: TimeIntegrator end
"""Backward Euler with `θ = 1`, first order in time."""
struct ImplicitEuler <: TimeIntegrator end
"""Crank–Nicolson with `θ = 1/2`, second order in time."""
struct CrankNicolson <: TimeIntegrator end
"""Return dimensionless `θ` in `(m I + θ A) Tnew = (m I - (1-θ) A) T + b`."""
theta(::ExplicitEuler) = 0.0
theta(::ImplicitEuler) = 1.0
theta(::CrankNicolson) = 0.5

"""
    TransientHeat1D(steady, rho_c, T0, t_end, n_steps)

Define `ρc ∂t T = ∂x(k ∂x T) + q`. Heat capacity `rho_c` uses
[J/(m³ K)], `T0(x)` returns [K] at `x` [m], and `t_end` uses [s].
Uniform time steps satisfy `dt = t_end/n_steps` [s].
"""
struct TransientHeat1D{S<:SteadyHeat1D,F}
    steady::S
    rho_c::Float64
    T0::F
    t_end::Float64
    n_steps::Int
    function TransientHeat1D(steady::S, rho_c::Real, T0::F,
                             t_end::Real, n_steps::Integer) where {S<:SteadyHeat1D,F}
        rho_c > 0 || throw(ArgumentError("rho_c [J/(m³ K)] must be positive"))
        t_end > 0 || throw(ArgumentError("t_end [s] must be positive"))
        n_steps >= 1 || throw(ArgumentError("n_steps must be at least 1"))
        new{S,F}(steady, Float64(rho_c), T0, Float64(t_end), Int(n_steps))
    end
end

"""
    solve(problem::TransientHeat1D, integrator::TimeIntegrator)

Return cell temperatures [K] at `t_end` [s] using
`(m I + θ A) Tnew = (m I - (1-θ) A) T + b`, `m = ρc dx/dt`.
Explicit Euler requires `dt ≤ ρc dx²/(2k)` [s].
"""
function solve(problem::TransientHeat1D, integrator::TimeIntegrator)
    steady = problem.steady
    grid = steady.grid
    dt_s = problem.t_end / problem.n_steps
    θ = theta(integrator)
    limit_s = problem.rho_c * grid.dx^2 / (2steady.k)
    if iszero(θ) && dt_s > limit_s
        throw(ArgumentError("dt = $dt_s s exceeds stability limit = $limit_s s"))
    end
    lower, diag, upper, source = assemble(steady)
    m = problem.rho_c * grid.dx / dt_s
    lhs_lower, lhs_diag, lhs_upper = θ .* lower, m .+ θ .* diag, θ .* upper
    temperature_K = Float64[problem.T0(x_m) for x_m in cell_centers(grid)]
    rhs = similar(temperature_K)
    for _ in 1:problem.n_steps
        for i in 1:grid.N
            action = diag[i] * temperature_K[i]
            i > 1 && (action += lower[i-1] * temperature_K[i-1])
            i < grid.N && (action += upper[i] * temperature_K[i+1])
            rhs[i] = m * temperature_K[i] - (1-θ) * action + source[i]
        end
        temperature_K = solve_tridiagonal(lhs_lower, lhs_diag, lhs_upper, rhs)
    end
    return temperature_K
end

function steady_from_case(case::NuriCore.Case)
    params = case.params
    grid = UniformGrid1D(params["grid"]["L"], params["grid"]["N"])
    q_W_m3 = params["source"]["q"]
    boundary = params["boundary"]
    return SteadyHeat1D(grid, params["material"]["k"], x_m -> q_W_m3,
                        boundary["T_left"], boundary["T_right"])
end

run_heat_case(case::NuriCore.Case) = solve(steady_from_case(case))

function run_transient_case(case::NuriCore.Case)
    params = case.params
    time = params["time"]
    scheme = time["scheme"]
    integrator = if scheme == "explicit_euler"
        ExplicitEuler()
    elseif scheme == "implicit_euler"
        ImplicitEuler()
    elseif scheme == "crank_nicolson"
        CrankNicolson()
    else
        throw(ArgumentError("unknown scheme $(repr(scheme)); available schemes: explicit_euler, implicit_euler, crank_nicolson"))
    end
    initial_K = params["initial"]["T"]
    problem = TransientHeat1D(steady_from_case(case), params["material"]["rho_c"],
                              x_m -> initial_K, time["t_end"], time["n_steps"])
    return solve(problem, integrator)
end

heat_summary(result) = "Cells: $(length(result))\nMinimum temperature [K]: $(minimum(result))\nMaximum temperature [K]: $(maximum(result))"

function __init__()
    NuriCore.register_solver!("heat1d_steady", run_heat_case; summary=heat_summary)
    NuriCore.register_solver!("heat1d_transient", run_transient_case; summary=heat_summary)
end

end
