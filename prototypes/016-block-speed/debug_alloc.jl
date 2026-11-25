ENV["NURI_VARIANT"]="grouped"
include(joinpath(@__DIR__, "typed_rhs.jl"))
include(joinpath(@__DIR__, "models.jl"))
m = prototype_models()["contact"]; system = m.build()
rhs, x = NS.prepare_simulation(system); dx = similar(x)
rhs(dx,x,0.0)
steps_r = getfield(rhs,:rhs_steps); steps_d = getfield(rhs,:derivative_steps)
run_steps!(kernel_output!, rhs, steps_r, x, 0.0, nothing)
run_steps!(kernel_derivatives!, rhs, steps_d, x, 0.0, dx)
println("out ", @allocated run_steps!(kernel_output!, rhs, steps_r, x, 0.0, nothing))
println("der ", @allocated run_steps!(kernel_derivatives!, rhs, steps_d, x, 0.0, dx))
println(typeof(getfield(rhs,:groups)))
groups = getfield(rhs,:groups); base = getfield(rhs,:base)
for (g, grp) in enumerate(groups)
    k = grp[1]
    kernel_output!(k, base, x, 0.0, nothing)
    a = @allocated kernel_output!(k, base, x, 0.0, nothing)
    println(g, " ", typeof(k).parameters[1], " out alloc ", a)
end
for g in 1:length(groups)
    run_in_group!(kernel_output!, groups, g, 1, base, x, 0.0, nothing)
    a = @allocated run_in_group!(kernel_output!, groups, g, 1, base, x, 0.0, nothing)
    println("depth ", g, " alloc ", a)
end
using InteractiveUtils
code_warntype(run_in_group!, (typeof(kernel_output!), typeof(groups), Int, Int, typeof(base), typeof(x), Float64, Nothing))
