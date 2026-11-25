# 시제품 016: 묶음 만들기(grouped_rhs) 비용을 따로 잰다.
ENV["NURI_VARIANT"] = "grouped"
include(joinpath(@__DIR__, "typed_rhs.jl"))
include(joinpath(@__DIR__, "models.jl"))
for name in ["two_masses", "building100", "contact"]
    system = prototype_models()[name].build()
    base, x = NS.prepare_simulation_dynamic(system)
    grouped_rhs(base)
    base_s = minimum([@elapsed(NS.prepare_simulation_dynamic(system)) for n in 1:200])
    group_s = minimum([@elapsed(grouped_rhs(base)) for n in 1:200])
    println(name, " prepare_dynamic ", round(base_s * 1e6; digits=2), " us, grouped_rhs ", round(group_s * 1e6; digits=2), " us")
end
