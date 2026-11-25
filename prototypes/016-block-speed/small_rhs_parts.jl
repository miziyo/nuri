# 시제품 016: TwoMasses 우변의 각 부분을 따로 잰다.
ENV["NURI_VARIANT"] = "grouped"
include(joinpath(@__DIR__, "typed_rhs.jl"))
include(joinpath(@__DIR__, "models.jl"))
system = prototype_models()["two_masses"].build()
base, x = NS.prepare_simulation_dynamic(system)
typed = grouped_rhs(base)
dx = similar(x)
kernel = getfield(typed, :groups)[1][1]
per_call(f) = minimum([@elapsed(for c in 1:10000; f(); end) for n in 1:30]) / 10000 * 1e9
base(dx, x, 0.0); typed(dx, x, 0.0); kernel_derivatives!(kernel, base, x, 0.0, dx)
println("main rhs           ", round(per_call(() -> base(dx, x, 0.0)); digits=1), " ns")
println("grouped rhs        ", round(per_call(() -> typed(dx, x, 0.0)); digits=1), " ns")
println("kernel derivatives ", round(per_call(() -> kernel_derivatives!(kernel, base, x, 0.0, dx)); digits=1), " ns")
ws = base.workspaces[1]
block = system.blocks[1]
println("direct derivatives ", round(per_call(() -> NS.derivatives!(dx, block, x, Float64[], 0.0, ws)); digits=1), " ns")
