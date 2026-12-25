# NuriGrid3D의 공개 API와 주제별 구현 파일을 연결한다.
# 구현은 아래 include 순서대로 정의된다.
module NuriGrid3D

import NuriCore
using NuriGeometry
import NuriGeometry: Point3, add3, sub3, scale3, norm3, dot3, cross3

export OctreeKey, Octree, cell_size, cell_lower_corner, cell_center, leaf_keys, containing_leaf
export face_neighbors, refine!, balance!
export GeometricRefinement, may_be_cut, surface_curvature, is_sharp_edge, build_octree
export CutCellGrid, cell_volume_fraction, cut_cell_grid, aggregate_small_cells, active_volume, count_states
export touching_region
export write_vtk, PreparedGrid3D, prepare_grid3d, run_grid3d_prepare_case, grid3d_summary

include("octree.jl")
include("refinement.jl")
include("cut_cells.jl")
include("implicit_region.jl")
include("mesh_region.jl")
include("cut_quadrature.jl")
include("cut_signature.jl")
include("box_quadrature.jl")
include("touching_region.jl")
include("vtk.jl")
include("case_solver.jl")

end
