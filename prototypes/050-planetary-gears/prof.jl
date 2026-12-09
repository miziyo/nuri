include("nuri_proto.jl")
# 변형: :as_is, :merged (바깥 관성에 기어 관성을 합침), :nogear (기어 관성 없음)
function build_variant(name, mode)
    m = build_model(name)
    inertia = copy(m.inertia)
    ext = copy(m.ext)
    if mode == :merged
        for (i, e) in enumerate(ext)
            if haskey(inertia, e.node)
                ext[i] = Ext(e.node, e.J + inertia[e.node], e.b, e.bias, e.amp, e.w)
                delete!(inertia, e.node)
            end
        end
    elseif mode == :nogear
        empty!(inertia)
    end
    return Model(m.name, m.parts, inertia, ext, m.thermal)
end
for name in split(get(ENV, "NAMES", "RV1,DP1,RV2,ST1"), ","), mode in (:as_is, :merged, :nogear)
    system, _ = nuri_system(name; model=build_variant(name, mode))
    method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
    simulate(system, method; t_end=4.0, n_steps=200)
    t = @elapsed for _ in 1:5
        simulate(system, method; t_end=4.0, n_steps=200)
    end
    @printf("%s %-7s %.4f s\n", name, mode, t / 5)
end
