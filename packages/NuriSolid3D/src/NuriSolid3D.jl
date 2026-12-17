# NuriSolid3D의 공개 API와 주제별 구현 파일을 연결한다.
# 3D 정적 구조 해석: 배경 격자 위 2차 요소 (유한 셀 방법), 선형 탄성과 큰 변형, 큰 변형 자동 판단.
module NuriSolid3D

import NuriCore
using LinearAlgebra
using SparseArrays
using NuriGeometry
import NuriGeometry: Point3, point3
using NuriGrid3D: Octree, cut_cell_grid

export LinearElastic, second_piola_stress, von_mises_stress
export lagrange_quadratic, q2_shape, gauss_legendre, Q2_NODE_COUNT
export AbstractLinearSolver, SkylineLDLT, factorize_stiffness, solve_factored, negative_pivot_count
export SolidMesh, solid_mesh, element_nodes, node_coordinates, reference_to_physical
export ElementQuadrature, element_quadrature, mesh_quadrature
export FaceSelector, bounding_face, FaceQuadrature, face_quadrature, face_area
export FixedSupport, SurfaceLoad, surface_load_from_force, surface_load_from_pressure
export SolidProblem, dof_count, assemble_system, element_force_and_tangent
export SolidSolution, solve_linear, solve_large_deformation, nodal_displacements, max_displacement, displacement_at, max_von_mises
export NonlinearityAssessment, assess_geometric_nonlinearity, linear_kinematics_extremes
export geometric_stiffness, BucklingResult, linear_buckling, buckling_reason
export StaticResult, solve_static
export automatic_element_size, solid_problem_from_params, run_solid3d_static_case, solid3d_summary
export write_solid_vtk

include("material.jl")
include("q2_element.jl")
include("skyline_solver.jl")
include("background_mesh.jl")
include("quadrature.jl")
include("boundary.jl")
include("mechanics.jl")
include("static_solve.jl")
include("nonlinearity_check.jl")
include("buckling.jl")
include("static_analysis.jl")
include("case_solver.jl")
include("vtk.jl")

end
