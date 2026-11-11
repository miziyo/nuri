module NuriCore

using TOML

export Case, l2_error, linf_error, observed_order, load_case,
       register_solver!, run_case, available_solvers

"""
    l2_error(numerical, exact, weights)

Return `sqrt(sum(weights .* (numerical - exact).^2) / sum(weights))`.
The error has the same SI units as the input field; weights share common units.
"""
l2_error(numerical, exact, weights) =
    sqrt(sum(weights .* (numerical .- exact).^2) / sum(weights))

"""
    linf_error(numerical, exact)

Return `maximum(abs.(numerical - exact))`, in the input field's SI units.
"""
linf_error(numerical, exact) = maximum(abs.(numerical .- exact))

"""
    observed_order(h, err)

Return dimensionless adjacent orders `p[i] = log(err[i]/err[i+1]) / log(h[i]/h[i+1])`.
Grid spacings `h` use metres and errors use common field units. Both vectors
must have equal length of at least two, and all errors must be positive.
"""
function observed_order(h::AbstractVector, err::AbstractVector)
    length(h) == length(err) || throw(ArgumentError("h and err must have equal lengths"))
    length(h) >= 2 || throw(ArgumentError("h and err need at least two entries"))
    all(>(0), err) || throw(ArgumentError("err must contain only positive values"))
    return [log(err[i] / err[i+1]) / log(h[i] / h[i+1]) for i in 1:length(h)-1]
end

"""
    Case(name, solver, params)

Immutable case metadata and remaining TOML parameters. A solver evaluates
`result = f(case)`; physical parameter values use SI units.
"""
struct Case
    name::String
    solver::String
    params::Dict{String,Any}
end

"""
    load_case(path) -> Case

Read TOML metadata `case.name` and `case.solver`. Remaining entries form
`params = TOML data minus {case.name, case.solver}`; physical values use SI units.
"""
function load_case(path)
    params = TOML.parsefile(path)
    metadata = get(params, "case", nothing)
    metadata isa AbstractDict || throw(ArgumentError("missing required table [case] (case.name, case.solver)"))
    for key in ("name", "solver")
        haskey(metadata, key) || throw(ArgumentError("missing required key case.$key"))
        metadata[key] isa String || throw(ArgumentError("case.$key must be a string"))
    end
    name, solver = pop!(metadata, "name"), pop!(metadata, "solver")
    isempty(metadata) && delete!(params, "case")
    return Case(name, solver, params)
end

const SOLVERS = Dict{String,Any}()

"""
    register_solver!(name::String, f)

Register the mapping `SOLVERS[name] = f`, where `f(case::Case)` returns a result.
"""
register_solver!(name::String, f) = (SOLVERS[name] = f; nothing)

"""
    available_solvers() -> Vector{String}

Return sorted names `{name : name ∈ keys(SOLVERS)}`.
"""
available_solvers() = sort!(collect(keys(SOLVERS)))

"""
    run_case(case::Case)

Evaluate `result = SOLVERS[case.solver](case)` using SI case parameters.
An unknown solver raises an error listing available solver names.
"""
function run_case(case::Case)
    haskey(SOLVERS, case.solver) || throw(ArgumentError(
        "unknown solver $(repr(case.solver)); available solvers: $(join(available_solvers(), ", "))"))
    return SOLVERS[case.solver](case)
end

register_solver!("echo", case -> case.params)

end
