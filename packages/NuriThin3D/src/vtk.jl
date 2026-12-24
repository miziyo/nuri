# 해를 VTK legacy ASCII 형식으로 쓴다 (ParaView에서 열 수 있다).

"""
    write_thin_vtk(path, solution) -> path

막대 요소를 VTK_LINE (형식 3)으로 쓴다. 점 자료 `displacement` (m), `rotation` (rad). 칸 자료 `normal_force` (N), `von_mises` (Pa, 두 끝의 큰 값).
"""
function write_thin_vtk(path::AbstractString, solution::ThinSolution)
    (; model, mesh) = solution
    normal_force_n = zeros(length(mesh.beams))
    von_mises_pa = zeros(length(mesh.beams))
    for number in eachindex(mesh.beams)
        ends = beam_end_forces(solution, number)
        section = model.beams[mesh.beams[number].part].section
        normal_force_n[number] = (ends[1].normal_n + ends[2].normal_n) / 2
        von_mises_pa[number] = maximum(forces -> largest_section_stress(section, forces), ends)
    end
    mkpath(dirname(abspath(path)))
    open(path, "w") do io
        println(io, "# vtk DataFile Version 3.0\nNuri thin3d_static\nASCII\nDATASET UNSTRUCTURED_GRID")
        println(io, "POINTS $(length(mesh.coordinates_m)) double")
        foreach(point -> println(io, join(point, ' ')), mesh.coordinates_m)
        println(io, "CELLS $(length(mesh.beams)) $(3 * length(mesh.beams))")
        foreach(beam -> println(io, "2 $(beam.nodes[1] - 1) $(beam.nodes[2] - 1)"), mesh.beams)
        println(io, "CELL_TYPES $(length(mesh.beams))")
        foreach(_ -> println(io, "3"), mesh.beams)
        println(io, "POINT_DATA $(length(mesh.coordinates_m))")
        for (name, value_at) in (("displacement", node_displacement), ("rotation", node_rotation))
            println(io, "VECTORS $(name) double")
            foreach(node -> println(io, join(value_at(solution, node), ' ')), eachindex(mesh.coordinates_m))
        end
        println(io, "CELL_DATA $(length(mesh.beams))")
        for (name, values) in (("normal_force", normal_force_n), ("von_mises", von_mises_pa))
            println(io, "SCALARS $(name) double 1\nLOOKUP_TABLE default")
            foreach(value -> println(io, value), values)
        end
    end
    return path
end
