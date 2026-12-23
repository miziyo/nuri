# 여러 해석을 잇는다 (로드맵 6단계): 내부 유동과 고체 열전도의 정상 열전달, 1D 열액체 회로와 3D 부품의 정상 상태.
module NuriCoupling3D

using LinearAlgebra
using Printf
import NuriCore
using NuriGeometry
using NuriGrid3D
import NuriFlow3D
import NuriHeat3D
import NuriNetwork
import NuriSystem

export ConjugateHeatSolution, solve_conjugate_heat, touching_faces
export ConjugateHeatCaseResult, run_conjugate_heat_case, conjugate_heat_summary
export CircuitPartCaseResult, run_circuit_part_case, circuit_part_summary, couple_circuit, PartState, CircuitState, CouplingStep, SteadyCircuit,
       solve_steady_circuit!

include("conjugate_heat.jl")
include("conjugate_heat_case.jl")
include("circuit_part.jl")
include("circuit_part_case.jl")
include("precompile_workload.jl")

end
