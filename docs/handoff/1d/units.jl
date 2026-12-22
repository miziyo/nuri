# 저장소 루트에서 실행한다. 유체 분야의 모든 단위 시험을 한 모듈에서 읽는다.
using Test, LinearAlgebra, NuriNetwork, NuriSystem
using NuriCore: load_case, run_case, result_summary
using NuriODE: DormandPrince
const REPO = pwd()
@testset "Fluids units" begin
    include(joinpath(REPO, "packages", "NuriNetwork", "test", "lib_fluid_systems", "index.jl"))
end
