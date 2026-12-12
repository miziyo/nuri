# 051b 시험: 기준해 자체 수렴 (rtol, 감시 간격). 실행: julia --project=<저장소> self_convergence.jl <이 폴더의 절대 경로>
include(joinpath(ARGS[1], "reference.jl"))
relerr(a, b) = maximum(maximum(abs.(a[:, j] .- b[:, j])) / max(maximum(abs.(a[:, j])), 1e-300) for j in 2:size(a, 2))
for name in MODEL_NAMES
    base, _, _ = reference_solution(name; rtol=1e-12, atol=1e-14)
    loose, _, _ = reference_solution(name; rtol=1e-10, atol=1e-12)
    fine, _, _ = reference_solution(name; rtol=1e-12, atol=1e-14, check_step=2.5e-5)
    @printf("%s rtol 1e-10 vs 1e-12: %.2e   check 2.5e-5 vs 1e-4: %.2e\n", name, relerr(base, loose), relerr(base, fine))
end
