# 3D 해석끼리 잇는다 (로드맵 6단계). 지금은 내부 유동과 고체 열전도의 정상 열전달을 잇는다.
module NuriCoupling3D

using LinearAlgebra
using Printf
import NuriCore
using NuriGeometry
using NuriGrid3D
import NuriFlow3D
import NuriHeat3D

export ConjugateHeatSolution, solve_conjugate_heat, touching_faces
export ConjugateHeatCaseResult, run_conjugate_heat_case, conjugate_heat_summary

include("conjugate_heat.jl")
include("conjugate_heat_case.jl")
include("precompile_workload.jl")

end
