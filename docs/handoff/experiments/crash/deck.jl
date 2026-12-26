using NuriCrash,NuriCore
cd(joinpath(@__DIR__, "..", "..", "..", ".."))
for (n,f) in (("w","copper_rod_impact"),("r","two_copper_rods")), h in parse.(Float64,ARGS)
 c=NuriCore.load_case("examples/crash3d/$f.toml"); c.params["mesh"]["element_size"]=h*1e-3
 p=wall_impact_from_params(c.params); d="/tmp/crash/v2/T$(n)$(h)"; mkpath(d); NuriCrash.write_opencourant_input(d,p)
 println(d," ",sum(element_count(q.mesh) for q in p.parts))
end
