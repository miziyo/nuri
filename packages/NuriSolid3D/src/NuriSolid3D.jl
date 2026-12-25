# NuriSolid3D의 공개 API와 주제별 구현 파일을 연결한다.
# 3D 구조 해석: 배경 격자 위 2차 요소 (유한 셀 방법), 선형 탄성과 큰 변형, 큰 변형 자동 판단, 고유 진동, 흔들리는 하중의 응답, 여러 부품의 접촉.
module NuriSolid3D

import NuriCore
using LinearAlgebra
using SparseArrays
using NuriGeometry
import NuriGeometry: Point3, point3, add3, sub3, scale3, norm3, cross3, dot3
import NuriGeometry: StepSolid, PlacedSolid, TriangleMesh, move_point
import NuriGeometry: assembly_solids, assembly_parts, entries_by_part, part_number, step_solid, surface_tolerance_m
using NuriGrid3D: Octree, OctreeKey, balance!, leaf_keys
# 잘린 칸의 정확한 자르기는 열전도와 함께 쓴다.
import NuriGrid3D
import NuriGrid3D: ImplicitRegion

export LinearElastic, second_piola_stress, von_mises_stress
export lagrange_quadratic, q2_shape, gauss_legendre, Q2_NODE_COUNT
export AbstractLinearSolver, SkylineLDLT, MultifrontalLDLT, factorize_stiffness, solve_factored, negative_pivot_count
export SolidMesh, solid_mesh, refine_elements, element_size, element_nodes, node_coordinates, reference_to_physical
export ElementQuadrature, element_quadrature, mesh_quadrature
export SurfaceSelector, CadFaceSelector, FaceSelector, bounding_face, FaceQuadrature, face_quadrature, face_area
export EdgeSelector, PointSelector
export FixedSupport, normal_support, SurfaceLoad, surface_load_from_force, surface_load_from_pressure, surface_load_from_torque
export Rotation, TemperatureRise, PointValues, point_values
export SolidProblem, dof_count, assemble_system, element_force_and_tangent
export SolidSolution, solve_linear, solve_large_deformation, nodal_displacements, max_displacement, displacement_at, max_von_mises, largest_von_mises
export StressRefinement, StressRefinementStep, solve_stress_refined
export StressExclusion, ExcludedStress, is_excluded, automatic_singular_distance
export NonlinearityAssessment, assess_geometric_nonlinearity, linear_kinematics_extremes
export HarmonicResult, solve_harmonic, vibration_at, largest_vibration_stress, overloaded_contact_share
export ShakingStress, StressPair, CombinedStress, equivalent_amplitude
export HarmonicCaseResult, run_solid3d_harmonic_case, solid3d_harmonic_summary
export SpectralMoments, CycleSpread, cycle_spread, cycle_density, mean_over_cycles, peak_rate, harmful_stress
export AccelerationSpectrum, density_at, rms_acceleration, RandomResponse, solve_random, random_response, rms_displacements, RandomStress
export RandomStressCheck, RandomPlace, RandomCaseResult, run_solid3d_random_case, solid3d_random_summary
export SolidAssembly, with_loads, with_load_stress, SolidPart, ContactPatch, ContactPair, find_contact, contact_area, ContactSummary, ContactSolution, solve_contact
export MovingContact, moving_contact, solve_moving_contact
export BoltSection, bolt_section, ContactHistory, solve_contact_history, solve_plastic_contact
export ContactCaseResult, run_solid3d_contact_case, solid3d_contact_summary, TouchingParts, touching_parts
export geometric_stiffness, BucklingResult, linear_buckling, buckling_reason
export StaticResult, solve_static
export YieldCurve, solve_plastic, largest_plastic_strain
export SectionForces, section_forces
export ModalResult, RotatingModes, whirl_direction, solve_modes, assemble_mass, ModalCaseResult, run_solid3d_modal_case, solid3d_modal_summary
export automatic_element_size, solid_problem_from_params, solid_goal_from_table, run_solid3d_static_case, solid3d_summary
export write_solid_vtk
export SolidGoal, RegionAverageDisplacement, RegionStressPNorm, SolidGoalEvaluation, evaluate_solid_goal
export FieldLocator, field_at
export SurfaceSampler, sample_surface
export SolidFeatureImpact, solid_feature_impact, SOLID_AUTO_DEFEATURING_VALIDATED
export SolidDefeaturingPlan, plan_solid_defeaturing!

include("material.jl")
include("q2_element.jl")
include("skyline_solver.jl")
include("multifrontal_solver.jl")
include("background_mesh.jl")
include("quadrature.jl")
include("body_loads.jl")
include("boundary.jl")
include("cad_face_quadrature.jl")
include("plasticity.jl")
include("mechanics.jl")
include("stress_exclusion.jl")
include("edge_quadrature.jl")
include("static_solve.jl")
include("positive_quadrature.jl")
include("plastic_solve.jl")
include("stress_refinement.jl")
include("goals.jl")
include("field_evaluation.jl")
include("surface_fields.jl")
include("point_values.jl")
include("section_forces.jl")
include("defeaturing_impact.jl")
include("defeaturing_plan.jl")
include("nonlinearity_check.jl")
include("buckling.jl")
include("static_analysis.jl")
include("eigen_solver.jl")
include("contact.jl")
include("contact_fields.jl")
include("cut_ties.jl")
include("moving_contact.jl")
include("bolt.jl")
include("plastic_contact.jl")
include("assembly.jl")
include("rotating_modes.jl")
include("modal.jl")
include("harmonic.jl")
include("heat_case.jl")
include("case_solver.jl")
include("vtk.jl")
include("size_check.jl")
include("contact_stress_check.jl")
include("contact_case.jl")
include("touching_parts.jl")
include("modal_case.jl")
include("combined_stress.jl")
include("vibration_stress.jl")
include("random_cycles.jl")
include("random_vibration.jl")
include("random_stress_check.jl")
include("random_joints.jl")
include("assembly_vibration_stress.jl")
include("harmonic_case.jl")
include("random_case.jl")
include("precompile_workload.jl")

end
