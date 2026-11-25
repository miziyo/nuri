include("reference.jl")
a = report(256)
b = report(512)
setprecision(BigFloat, 512) do
    rel(x, y) = Float64(abs(x - y) / abs(y))
    println("256 vs 512: drag limit diff = ", Float64(abs(a.drag_limit - b.drag_limit)))
    println("256 vs 512: max rel diff h_max(1..15) = ", maximum(rel(a.apexes[n], b.apexes[n]) for n in 1:15))
    println("256 vs 512: max rel diff w_max(1..15) = ", maximum(rel(a.deepest[n], b.deepest[n]) for n in 1:15))
    println("256 vs 512: max diff contact times = ", Float64(maximum(abs.(a.contacts .- b.contacts))))
end
