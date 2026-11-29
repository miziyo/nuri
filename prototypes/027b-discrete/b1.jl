# 027b 시제품의 B1 측정과 Simscape 비교. 사용 (저장소 최상위): julia --project=. prototypes/027b-discrete/b1.jl [기준 CSV 출력 폴더]
include(joinpath(@__DIR__, "discrete_prototype.jl"))
include(joinpath(@__DIR__, "edges.jl"))
include(joinpath(@__DIR__, "simulate_hooks.jl"))
include(joinpath(@__DIR__, "reference_e2.jl"))
using DelimitedFiles
refs = Dict("E1" => Float64.(reference_e1()), "E2" => Float64.(reference_e2()))
sim2, _ = readdlm(joinpath(@__DIR__, "..", "..", "benchmarks", "data", "simscape_discrete_E2.csv"), ','; header=true)
sim1, _ = readdlm(joinpath(@__DIR__, "..", "..", "benchmarks", "data", "simscape_discrete_E1.csv"), ','; header=true)
println("E2 simscape vs ref: ", relative_error(permutedims(sim2[:, 2:end]), refs["E2"]))
println("E1 simscape vs ref: ", relative_error(permutedims(sim1[:, 2:end]), refs["E1"]))
builders = Dict("E1" => build_e1, "E2" => build_e2); outs = Dict("E1" => e1_outputs, "E2" => e2_outputs)
for name in ("E1", "E2")
    line = name
    for (label, mt) in (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF)), rtol in (1e-6, 1e-8, 1e-10)
        r = simulate_hooks(builders[name](), mt(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol); t_end=2.0, n_steps=100)
        line *= @sprintf(" %s %.0e %.2e", label, rtol, relative_error(outs[name](r), refs[name]))
        if rtol == 1e-10
            line *= " [ev $(length(r.events))]"
        end
    end
    println(line)
end
if !isempty(ARGS)
    labels = Dict("E1" => "rnd,lag_rnd,uni,lag_uni,cnt,lag_cnt,rsd,lag_rsd,rsc,lag_rsc",
        "E2" => "sh1,sh2,int_rise,int_fall,int_sat,tf_lag,tf_ll,tf_ll_int")
    for name in ("E1", "E2")
        open(joinpath(ARGS[1], "discrete_reference_$name.csv"), "w") do io
            println(io, "t_s," * labels[name])
            for (k, t) in enumerate(range(0, STOP_S[name]; length=101))
                println(io, join([@sprintf("%.17e", v) for v in vcat(t, refs[name][:, k])], ","))
            end
        end
    end
end
