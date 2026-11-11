module NuriSystem

using NuriCore
export Block, n_inputs, n_outputs, n_states, initial_state, has_direct_feedthrough,
       derivatives!, outputs!, Constant, Step, Gain, Sum, Integrator, BlockSystem,
       add_block!, connect!, ODEMethod, Euler, Heun, RK4, simulate, SimulationResult,
       signal, register_block_type!

"""Signal block: dx/dt = f(x,u,t), y = g(x,u,t), with t in seconds."""
abstract type Block end
"""Number of scalar input ports in u."""
function n_inputs end
"""Number of scalar output ports in y = g(x,u,t)."""
function n_outputs end
"""Number of states in dx/dt = f(x,u,t); defaults to zero."""
n_states(::Block) = 0
"""Initial state x(0), in the block's SI units."""
initial_state(::Block) = Float64[]
"""Whether y = g(x,u,t) depends directly on u."""
function has_direct_feedthrough end
"""Evaluate dx/dt = f(x,u,t), t in seconds; stateless default does nothing."""
derivatives!(dx, ::Block, x, u, t) = nothing
"""Evaluate y = g(x,u,t), t in seconds, into y."""
function outputs! end

"""Constant signal y = value (signal SI units)."""
struct Constant <: Block
    value::Float64
end
"""Step y = t < t_step ? before : after; t_step in seconds."""
struct Step <: Block
    t_step::Float64
    before::Float64
    after::Float64
end
"""Gain y = k*u, with k in output/input SI units."""
struct Gain <: Block
    k::Float64
end
"""Signed sum y = sum(signs .* u), with signs equal to +1 or -1."""
struct Sum <: Block
    signs::Vector{Int}
    function Sum(signs)
        isempty(signs) && throw(ArgumentError("Sum signs must not be empty"))
        all(s -> s == 1 || s == -1, signs) || throw(ArgumentError("Sum signs must be +1 or -1"))
        new(Int[signs...])
    end
end
"""Integrator dx/dt = u, y = x, initially x0; t in seconds."""
struct Integrator <: Block
    x0::Float64
end
n_inputs(::Union{Constant,Step}) = 0
n_inputs(::Union{Gain,Integrator}) = 1
n_inputs(b::Sum) = length(b.signs)
n_outputs(::Union{Constant,Step,Gain,Sum,Integrator}) = 1
n_states(::Integrator) = 1
initial_state(b::Integrator) = [b.x0]
has_direct_feedthrough(::Union{Constant,Step,Integrator}) = false
has_direct_feedthrough(::Union{Gain,Sum}) = true
outputs!(y, b::Constant, x, u, t) = (y[1] = b.value; nothing)
outputs!(y, b::Step, x, u, t) = (y[1] = t < b.t_step ? b.before : b.after; nothing)
outputs!(y, b::Gain, x, u, t) = (y[1] = b.k*u[1]; nothing)
outputs!(y, b::Sum, x, u, t) = (y[1] = sum(b.signs .* u); nothing)
outputs!(y, ::Integrator, x, u, t) = (y[1] = x[1]; nothing)
derivatives!(dx, ::Integrator, x, u, t) = (dx[1] = u[1]; nothing)

"""Named blocks and directed scalar connections defining dX/dt = F(X,t)."""
struct BlockSystem
    names::Vector{String}
    blocks::Vector{Block}
    connections::Dict{Tuple{Int,Int},Tuple{Int,Int}}
end
BlockSystem() = BlockSystem(String[], Block[], Dict{Tuple{Int,Int},Tuple{Int,Int}}())
"""Add a uniquely named block to the model dX/dt = F(X,t)."""
function add_block!(sys::BlockSystem, name::String, block::Block)
    name in sys.names && throw(ArgumentError("duplicate block $name"))
    push!(sys.names, name)
    push!(sys.blocks, block)
    return sys
end
function block_index(sys, name)
    i = findfirst(==(name), sys.names)
    isnothing(i) && throw(ArgumentError("unknown block $name"))
    return i
end
"""Connect y_from[out_port] to u_to[in_port], with one source per input."""
function connect!(sys::BlockSystem, from, to)
    a, b = block_index(sys, from[1]), block_index(sys, to[1])
    from[2] isa Integer && 1 <= from[2] <= n_outputs(sys.blocks[a]) ||
        throw(ArgumentError("invalid output port $(from[2]) on $(from[1])"))
    to[2] isa Integer && 1 <= to[2] <= n_inputs(sys.blocks[b]) ||
        throw(ArgumentError("invalid input port $(to[2]) on $(to[1])"))
    key = (b, to[2])
    haskey(sys.connections, key) && throw(ArgumentError("input $(to[1]):$(to[2]) already connected"))
    sys.connections[key] = (a, from[2])
    return sys
end

function execution_order(sys)
    for (i, b) in enumerate(sys.blocks), p in 1:n_inputs(b)
        haskey(sys.connections, (i,p)) || throw(ArgumentError("unconnected input $(sys.names[i]):$p"))
    end
    order, active, done = Int[], Int[], falses(length(sys.blocks))
    function visit(i)
        done[i] && return
        cycle = findfirst(==(i), active)
        isnothing(cycle) || throw(ArgumentError("algebraic loop: $(join(sys.names[active[cycle:end]], ", "))"))
        push!(active, i)
        if has_direct_feedthrough(sys.blocks[i])
            for p in 1:n_inputs(sys.blocks[i])
                visit(sys.connections[(i,p)][1])
            end
        end
        pop!(active)
        done[i] = true
        push!(order, i)
    end
    foreach(visit, eachindex(sys.blocks))
    return order
end

"""Fixed-step method for dX/dt = F(X,t), with t in seconds."""
abstract type ODEMethod end
"""Euler: X_next = X + dt*F(X,t)."""
struct Euler <: ODEMethod end
"""Heun: X_next = X + dt*(k1+k2)/2."""
struct Heun <: ODEMethod end
"""Classical RK4: X_next = X + dt*(k1+2k2+2k3+k4)/6."""
struct RK4 <: ODEMethod end
advance(::Euler, f, x, t, dt) = x + dt*f(x,t)
function advance(::Heun, f, x, t, dt)
    k1 = f(x,t)
    k2 = f(x+dt*k1,t+dt)
    return x + (dt/2)*(k1+k2)
end
function advance(::RK4, f, x, t, dt)
    k1 = f(x,t)
    k2 = f(x+(dt/2)*k1,t+dt/2)
    k3 = f(x+(dt/2)*k2,t+dt/2)
    k4 = f(x+dt*k3,t+dt)
    return x + (dt/6)*(k1+2k2+2k3+k4)
end
"""Recorded y(t_n) for every block at times t in seconds."""
struct SimulationResult
    t::Vector{Float64}
    outputs::Dict{String,Matrix{Float64}}
    names::Vector{String}
end
"""Return the scalar output trajectory y_name,port(t_n), in signal SI units."""
function signal(result::SimulationResult, name, port=1)
    haskey(result.outputs, name) || throw(ArgumentError("unknown block $name"))
    y = result.outputs[name]
    1 <= port <= size(y,1) || throw(ArgumentError("invalid output port $name:$port"))
    return vec(copy(y[port,:]))
end
"""Simulate dX/dt = F(X,t) from 0 to t_end [s], dt = t_end/n_steps."""
function simulate(sys::BlockSystem, method::ODEMethod; t_end, n_steps)
    isfinite(t_end) && t_end > 0 || throw(ArgumentError("t_end must be positive and finite"))
    n_steps isa Integer && n_steps >= 1 || throw(ArgumentError("n_steps must be a positive integer"))
    order = execution_order(sys)
    ranges = UnitRange{Int}[]
    x = Float64[]
    for b in sys.blocks
        start = length(x)+1
        state = initial_state(b)
        length(state) == n_states(b) || throw(ArgumentError("initial_state length must equal n_states"))
        append!(x, state)
        push!(ranges, start:length(x))
    end
    y = [zeros(n_outputs(b)) for b in sys.blocks]
    u = [zeros(n_inputs(b)) for b in sys.blocks]
    function inputs!(i)
        for p in eachindex(u[i])
            a, q = sys.connections[(i,p)]
            u[i][p] = y[a][q]
        end
    end
    function evaluate_outputs!(state, t)
        for i in order
            # Non-feedthrough outputs must not read their inputs.
            has_direct_feedthrough(sys.blocks[i]) && inputs!(i)
            outputs!(y[i], sys.blocks[i], view(state,ranges[i]), u[i], t)
        end
    end
    function rhs(state, t)
        evaluate_outputs!(state,t)
        dx = zeros(length(state))
        for i in eachindex(sys.blocks)
            inputs!(i)
            derivatives!(view(dx,ranges[i]), sys.blocks[i], view(state,ranges[i]), u[i], t)
        end
        return dx
    end
    times = collect(range(0., Float64(t_end), length=n_steps+1))
    recorded = Dict(name => zeros(n_outputs(b),n_steps+1) for (name,b) in zip(sys.names,sys.blocks))
    dt = Float64(t_end)/n_steps
    for n in eachindex(times)
        evaluate_outputs!(x,times[n])
        for i in eachindex(sys.blocks)
            recorded[sys.names[i]][:,n] = y[i]
        end
        n <= n_steps && (x = advance(method,rhs,x,times[n],dt))
    end
    return SimulationResult(times,recorded,copy(sys.names))
end

# Registration is the sole shared mutable configuration, matching NuriCore's
# solver registry; numerical state is always local to a simulation.
const BLOCK_TYPES = Dict{String,Any}()
"""Register constructor(params) -> Block defining dx/dt=f and y=g (SI units)."""
register_block_type!(name::String, constructor) = (BLOCK_TYPES[name] = constructor; nothing)
function required(params, key)
    haskey(params,key) || throw(ArgumentError("block $(get(params,"name","?")) missing key $key"))
    return params[key]
end
function endpoint(value)
    parts = split(value, ':')
    length(parts) == 2 || throw(ArgumentError("invalid block port $value"))
    port = tryparse(Int,parts[2])
    isnothing(port) && throw(ArgumentError("invalid block port $value"))
    return (String(parts[1]),port)
end
function run_system_case(case::NuriCore.Case)
    sys = BlockSystem()
    for params in get(case.params,"block",Any[])
        name = required(params,"name")
        kind = required(params,"type")
        haskey(BLOCK_TYPES,kind) || throw(ArgumentError("block $name unknown type $kind; available types: $(join(sort!(collect(keys(BLOCK_TYPES))), ", "))"))
        add_block!(sys,name,BLOCK_TYPES[kind](params))
    end
    for c in get(case.params,"connection",Any[])
        connect!(sys,endpoint(c["from"]),endpoint(c["to"]))
    end
    sim = case.params["simulation"]
    methods = (euler=Euler(), heun=Heun(), rk4=RK4())
    name = sim["method"]
    key = Symbol(name)
    haskey(methods,key) || throw(ArgumentError("unknown method $name; available methods: euler, heun, rk4"))
    return simulate(sys,methods[key]; t_end=sim["t_end"],n_steps=sim["n_steps"])
end
function system_summary(result)
    lines = ["Blocks: $(length(result.names))", "Final time [s]: $(result.t[end])"]
    for name in result.names, p in axes(result.outputs[name],1)
        push!(lines,"$name:$p = $(result.outputs[name][p,end])")
    end
    return join(lines,"\n")
end
function __init__()
    for (name, constructor, keys) in (
        ("constant",Constant,("value",)), ("step",Step,("t_step","before","after")),
        ("gain",Gain,("k",)), ("sum",Sum,("signs",)), ("integrator",Integrator,("x0",)))
        register_block_type!(name,p -> constructor((required(p,k) for k in keys)...))
    end
    NuriCore.register_solver!("system",run_system_case; summary=system_summary)
end
end
