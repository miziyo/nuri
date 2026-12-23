# NuriCrash의 공개 API와 주제별 구현 파일을 연결한다.
# 충돌 해석: Nuri가 격자와 입력을 만들고, 따로 설치한 바깥 솔버 (OpenCourant)를 실행하고, 결과를 읽어 검사한다.
module NuriCrash

import NuriCore
using Printf

export ShellMesh, box_tube_mesh, node_count, element_count
export PowerLawPlastic, plastic_stress, mean_flow_stress
export box_tube_mean_crush_force, box_tube_fold_length
export TubeImpact, tube_impact_mass, initial_kinetic_energy
export AbstractCrashSolver, OpenCourant, find_opencourant, solve_crash
export write_opencourant_input, read_opencourant_history
export CrashHistory, CrashResult, crash_warnings, energy_drift
export tube_impact_from_params, run_crash3d_case, crash3d_summary

include("shell_mesh.jl")
include("material.jl")
include("tube_theory.jl")
include("tube_impact.jl")
include("crash_result.jl")
include("opencourant_input.jl")
include("opencourant_output.jl")
include("opencourant_run.jl")
include("case_solver.jl")

end
