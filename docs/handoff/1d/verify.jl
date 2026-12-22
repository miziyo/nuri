# 2026-12-22 추가 유체 시험과 507a 보존 시험. 저장소 루트 기준으로 실행한다.
using Test, NuriNetwork, NuriSystem
using NuriCore: load_case, run_case
using LinearAlgebra
const ROOT_DIR = pwd()
const ROOT = ROOT_DIR
const files = ("phase_exchange", "receiver_2p", "three_zone_pipe", "refrigeration_cycle")
@testset "신규 11개 유체 블록" begin
    for name in (files..., "phase_plate")
        include(joinpath(ROOT_DIR,"packages","NuriNetwork","test","lib_fluid_systems",name*".jl"))
    end
end
@testset "신규 11개 비교" begin
    for name in (files..., "refrigeration_cycle_thermal")
        include(joinpath(ROOT_DIR,"benchmarks","lib_fluid_systems","bench_"*name*".jl"))
        flush(stdout)
    end
end
include(joinpath(ROOT_DIR,"packages","NuriNetwork","test","lib_fluid_systems","heat_transfer.jl"))
include(joinpath(ROOT_DIR,"benchmarks","lib_fluid_systems","bench_heat_transfer.jl"))
include(joinpath(ROOT_DIR,"test","cleanup.jl"))
