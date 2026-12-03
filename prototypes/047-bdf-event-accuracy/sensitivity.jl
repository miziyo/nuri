# 모델의 민감도: 처음 ω_H를 상대 1e-12만큼 바꾼 해와 원래 해의 차이 (둘 다 DOPRI5 rtol 1e-13). 실행: julia --project=. sensitivity.jl
using Printf
include(joinpath(@__DIR__, "..", "046-synchronizer", "reference.jl"))
const PERTURBATION = Ref(0.0)
original_initial = sy_initial
function sy_initial(name)
    base = name == "SY5" || name == "SY6" ? (w_h=10.0,) : (w_h=20.0,)
    if name == "SY5"
        return (dog_engaged=true, cone_state=:locked, dog_x=0.015, cone_x=0.0032, w_h=10.0 * (1 + PERTURBATION[]), w_r=10.0)
    elseif name == "SY6"
        return (dog_engaged=false, cone_state=:locked, dog_x=0.0042, cone_x=0.0035, w_h=10.0 * (1 + PERTURBATION[]), w_r=10.0)
    end
    return (dog_engaged=false, cone_state=:unlocked, dog_x=0.0, cone_x=0.0, w_h=20.0 * (1 + PERTURBATION[]), w_r=0.0)
end
method = DormandPrince(; relative_tolerance=1e-13, absolute_tolerance=1e-16)
for name in ("SY1", "SY2", "SY3", "SY4")
    PERTURBATION[] = 0.0
    _, a = sy_columns(name, method, 300)
    PERTURBATION[] = 1e-12
    _, b = sy_columns(name, method, 300)
    d = [maximum(abs.(a[:, i] .- b[:, i])) / maximum(abs.(a[:, i])) for i in 1:4]
    @printf("%s: 처음 ω_H 상대 1e-12 → 출력 상대 변화 %s (증폭 %.0f배)\n", name, join((@sprintf("%.1e", v) for v in d), ", "), maximum(d) / 1e-12)
end
