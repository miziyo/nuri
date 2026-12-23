# NuriCrash의 공개 API와 주제별 구현 파일을 연결한다.
# 충돌 해석: Nuri가 격자와 입력을 만들고, 따로 설치한 바깥 솔버 (OpenCourant)를 실행하고, 결과를 읽어 검사한다.
module NuriCrash

import NuriCore
import NuriGeometry
using LinearAlgebra: pinv
using NuriGeometry: FaceCatalog, Point3, Shape, TriangleMesh, FaceNeighborhood, FaceRegion
using NuriGeometry: boundary_faces, bounding_box, box_extent, closest_triangle, enclosed_volume, face_numbers
using NuriGeometry: assembly_solids, solid_number, unique_solid_names
using NuriGeometry: point3, shape_from_table, signed_distance, add3, cross3, dot3, norm3, scale3, sub3
using Printf

export CrashMesh, shell_mesh, solid_tetra_mesh, box_tube_mesh, node_count, element_count, is_shell
export PowerLawPlastic, plastic_stress, mean_flow_stress
export box_tube_mean_crush_force, box_tube_fold_length
export CrashPart, PartTie, SpotWelds, weld_count, WallImpact, box_tube_impact, part_impact, assembly_impact, impact_mass, initial_kinetic_energy
export ThinWall, find_thin_wall, find_gmsh, read_gmsh_mesh, shell_mesh_from_gmsh, tetra_mesh_from_gmsh, step_crash_mesh
export AbstractCrashSolver, OpenCourant, find_opencourant, solve_crash
export write_opencourant_input, read_opencourant_history
export CrashHistory, CrashResult, crash_warnings, energy_drift
export wall_impact_from_params, run_crash3d_case, crash3d_summary

include("crash_mesh.jl")
include("material.jl")
include("tube_theory.jl")
include("front_imperfection.jl")
include("crash_part.jl")
include("spot_welds.jl")
include("wall_impact.jl")
include("part_ties.jl")
include("crash_result.jl")
include("opencourant_input.jl")
include("opencourant_output.jl")
include("external_program.jl")
include("thin_wall.jl")
include("gmsh_mesh.jl")
include("opencourant_run.jl")
include("step_part.jl")
include("step_assembly.jl")
include("case_solver.jl")

end
