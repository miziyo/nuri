# 공개 인터페이스는 NuriCore.Case와 같은 형식이다. 기존 3D 케이스는 원래 등록된 풀이기를 쓴다.
module NuriFields
using LinearAlgebra
using SparseArrays
import TOML
import NuriCore
import NuriGeometry as Geo
import NuriGrid3D as Grid
import NuriHeat3D as Heat
import NuriSolid3D as Solid
import NuriFlow3D as Flow

export check_file, case_checks, solver_checks, solve_file, solve_heat_plane, solve_solid_plane, solve_flow_plane, thermal_point, structural_point

include("planar_geometry.jl")
include("planar_heat.jl")
include("planar_solid.jl")
include("planar_flow.jl")
include("quality.jl")
include("entry.jl")
include("window.jl")
include("audit.jl")
include("auto3d.jl")
include("thermal_shape.jl")
include("pressure_tube.jl")
include("stl_structure.jl")
include("mixed_faces.jl")
include("mixed_heat.jl")
include("thermal_transfer.jl")
include("thermoelastic.jl")
export mixed_temperature, write_mixed_field, read_mixed_field
include("duct_mac.jl")
include("frame3d.jl")
include("duct_stl.jl")
include("transport_input.jl")
include("transport.jl")
include("conjugate_input.jl")
include("conjugate.jl")
include("load_input.jl")
include("wall_load.jl")
export write_conjugate_field
export write_energy_field
export duct_sample, write_duct_field, read_duct_field
include("pipe_section.jl")
include("entry_pipe.jl")
include("round3d.jl")
include("cylinder3d.jl")
include("tubecad3d.jl")
include("profile_geometry.jl")
include("profile_mesh.jl")
include("profile_flow.jl")
include("shear3d.jl")
include("graetz.jl")
include("wall_section.jl")
include("wall_projection.jl")
include("wallcht3d.jl")
export solve_wallcht3d
export solve_shear3d
export solve_profile3d
export tube_geometry
export solve_round3d
export prepare_auto3d, solve_auto3d
end
