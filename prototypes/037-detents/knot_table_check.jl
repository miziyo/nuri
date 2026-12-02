include(joinpath(@__DIR__, "detent_prototype.jl"))
using DelimitedFiles
wrapdeg(x) = mod(x + 180, 360) - 180
# 표 점마다 감아서 정렬한 한 표
function knot_table(xs, ys, centers; interp=:linear)
    X = Float64[]; Y = Float64[]
    for c in centers
        append!(X, wrapdeg.(c .+ xs)); append!(Y, ys)
    end
    order = sortperm(X)
    return DetentP(; parameterization=:table, xs=X[order] .* (pi / 180), ys=Y[order], interp=interp, centers=[0.0], viscous=0, ratio=0, wrap=false)
end
function worst(file, f)
    m = readdlm(joinpath(ENV["BB"], "detent_$file.csv"), ',')
    e = 0.0; at = 0.0
    for i in axes(m, 1)
        phi = -200 + 25 * m[i, 1]
        d = abs(f(phi) - m[i, 2])
        if d > e; e = d; at = phi; end
    end
    return (e, at)
end
v = [-10, -25 / 3, -20 / 3, -5, -10 / 3, -5 / 3, 0, 5 / 3, 10 / 3, 5, 20 / 3, 25 / 3, 10]
vv = [0, -0.25, -0.75, -1, -0.75, -0.25, 0, 0.25, 0.75, 1, 0.75, 0.25, 0]
kv = knot_table(v, vv, [0, 180])
sv = DetentP(; peak=1.0, width=20 * pi / 180, centers=[0.0, pi], viscous=0, ratio=0)
println("V 점마다 감은 표: ", worst("V", phi -> profile_value(kv, wrapdeg(phi) * pi / 180)))
println("V 노치별 합:      ", worst("V", phi -> detent_force(sv, phi * pi / 180)))
h = [-5, -3, 3, 5]; hv = [-0.3, -0.1, 0.1, 0.4]
kx = knot_table(h, hv, [-40, 178])
println("X 점마다 감은 표: ", worst("X", phi -> profile_value(kx, wrapdeg(phi) * pi / 180)))
for (file, xs, ys, centers, interp) in (("Q", h, hv, [0, 120, 240], :linear), ("U", h, hv, [-40, 0, 30, 85], :makima),
        ("R", [-5, -4, -3, -1, 1, 3, 4, 5], [0, 0, -0.25, -0.1, 0.1, 0.25, 0, 0], [0, 120, 240], :makima))
    k = knot_table(xs, ys, centers; interp)
    println(file, " 점마다 감은 표: ", worst(file, phi -> profile_value(k, wrapdeg(phi) * pi / 180)))
end
m = readdlm(joinpath(ENV["BB"], "detent_V.csv"), ',')
for deg in [178.5, 179, 179.5, 179.9, -179.9, -179.5, -179]
    i = argmin(abs.(-200 .+ 25 .* m[:, 1] .- deg))
    phi = -200 + 25 * m[i, 1]
    @printf("  V φ %8.3f  Simscape %+.4f  점표 %+.4f  합 %+.4f\n", phi, m[i, 2], profile_value(kv, wrapdeg(phi) * pi / 180), detent_force(sv, phi * pi / 180))
end
