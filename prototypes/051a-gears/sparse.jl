# 051a 시제품: 희소·조밀 회로망 비교 (DOPRI5 rtol 1e-10, atol 1e-13). 실행: julia --project=<저장소> sparse.jl
include(joinpath(@__DIR__, "nuri_proto.jl"))
method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
for name in MODEL_NAMES
    a, ra = nuri_columns(name, method; linear_solver=:sparse)
    b, rb = nuri_columns(name, method; linear_solver=:dense)
    scale = max(1.0, maximum(abs, b[:, 2:end]))
    @printf("%s diff %.2e (scale %.3g) events %d %d\n", name, maximum(abs, a .- b), scale, length(ra.events), length(rb.events))
end
