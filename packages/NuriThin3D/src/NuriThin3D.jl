# NuriThin3D의 공개 API와 주제별 구현 파일을 연결한다.
# 얇은 부품의 정적 구조 해석: 두께 없는 선 (막대)과 면 (껍질)으로 그린다. 단면의 크기와 두께는 숫자로 준다.
module NuriThin3D

using LinearAlgebra
using SparseArrays
import NuriCore
import NuriGeometry
import NuriGeometry: Point3, point3, add3, sub3, scale3, dot3, norm3, cross3
import NuriSolid3D
import NuriSolid3D: LinearElastic, MultifrontalLDLT, factorize_stiffness, solve_factored

export BeamSection, circle_section, pipe_section, rectangle_section, shear_factor
export MemberForces, section_stress, largest_section_stress
export ShellLayer, ShellPart, CylinderFace, membrane_response
export BeamPart, ThinPlace, ThinSupport, ThinLoad, BeamLoad, ShellPressure, ShellContact, ThinModel, ThinMesh, thin_mesh
export ThinSolution, solve_thin, node_displacement, node_rotation, beam_end_forces, support_reactions, column_checks
export ShellNodeStress, shell_node_stresses, shell_part_results, tensor_von_mises
export ShellReinforcement, reinforcement_need
export ThinCaseResult, ThinPointValues, run_thin3d_static_case, thin3d_summary, write_thin_vtk

include("beam_section.jl")
include("beam_element.jl")
include("shell_section.jl")
include("shell_element.jl")
include("thin_model.jl")
include("thin_mesh.jl")
include("shell_mesh.jl")
include("thin_contact.jl")
include("thin_solve.jl")
include("beam_results.jl")
include("shell_results.jl")
include("reinforcement.jl")
include("vtk.jl")
include("case_solver.jl")

end
