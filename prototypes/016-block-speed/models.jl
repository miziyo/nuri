# 시제품 016: 측정할 블록 모델 목록.
# 015의 C21 두 예제 (DOPRI5)와 013의 열 모델 (BDF)을 쓴다.

using NuriSystem
using NuriODE: DormandPrince, BDF

const BENCHMARK_FOLDER = joinpath(@__DIR__, "..", "..", "benchmarks")
include(joinpath(BENCHMARK_FOLDER, "c21_problems.jl"))
include(joinpath(BENCHMARK_FOLDER, "system_speed_models.jl"))

function prototype_models()
    models = Dict{String, Any}()
    contact = c21_system_case("contact")
    models["contact"] = (build=() -> c21_system_case("contact").system,
        method=DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11),
        t_end=contact.t_end, n_steps=contact.n_steps)
    bounce = c21_system_case("bounce")
    models["bounce"] = (build=() -> c21_system_case("bounce").system,
        method=DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-8),
        t_end=bounce.t_end, n_steps=bounce.n_steps)
    bdf = BDF(; relative_tolerance=1e-6, absolute_tolerance=1e-6)
    models["two_masses"] = (build=two_masses_system, method=bdf, t_end=1.0, n_steps=1)
    models["building10"] = (build=() -> building_system(10), method=bdf, t_end=600.0, n_steps=1)
    models["building100"] = (build=() -> building_system(100), method=bdf, t_end=600.0, n_steps=1)
    models["grid100"] = (build=() -> heat_grid_system(10), method=bdf, t_end=0.1, n_steps=1)
    models["grid10000"] = (build=() -> heat_grid_system(100), method=bdf, t_end=0.1, n_steps=1)
    return models
end
