# 해를 VTK legacy ASCII 형식으로 쓴다 (ParaView에서 열 수 있다).

"""
    write_thin_vtk(path, solution; stresses=shell_node_stresses(solution)) -> path

막대 요소를 VTK_LINE (형식 3), 껍질 요소를 VTK_BIQUADRATIC_QUAD (형식 28)로 쓴다. 점 자료: `displacement` (m), `rotation` (rad).
칸 자료: `normal_force` (N, 막대), `von_mises` (Pa, 막대는 두 끝의 큰 값, 껍질은 층과 절점 가운데 큰 값).
"""
function write_thin_vtk(path::AbstractString, solution::ThinSolution; stresses::Vector{ShellNodeStress}=shell_node_stresses(solution))
    (; model, mesh) = solution
    normal_force_n = zeros(length(mesh.beams) + length(mesh.shells))
    von_mises_pa = zeros(length(normal_force_n))
    for number in eachindex(mesh.beams)
        ends = beam_end_forces(solution, number)
        section = model.beams[mesh.beams[number].part].section
        normal_force_n[number] = (ends[1].normal_n + ends[2].normal_n) / 2
        von_mises_pa[number] = maximum(forces -> largest_section_stress(section, forces), ends)
    end
    largest = Dict{Tuple{Int, Int}, Float64}()
    for result in stresses
        value_pa = maximum(pair -> maximum(tensor_von_mises, pair), result.layers)
        largest[(result.part, result.node)] = max(value_pa, get(largest, (result.part, result.node), 0.0))
    end
    for (number, shell) in enumerate(mesh.shells)
        von_mises_pa[length(mesh.beams) + number] = maximum(node -> largest[(shell.part, node)], shell.nodes)
    end
    cells = [[(3, beam.nodes) for beam in mesh.beams]; [(28, shell.nodes) for shell in mesh.shells]]
    mkpath(dirname(abspath(path)))
    open(path, "w") do io
        println(io, "# vtk DataFile Version 3.0\nNuri thin3d_static\nASCII\nDATASET UNSTRUCTURED_GRID")
        println(io, "POINTS $(length(mesh.coordinates_m)) double")
        foreach(point -> println(io, join(point, ' ')), mesh.coordinates_m)
        println(io, "CELLS $(length(cells)) $(sum(cell -> 1 + length(cell[2]), cells))")
        foreach(((_, nodes),) -> println(io, length(nodes), ' ', join(nodes .- 1, ' ')), cells)
        println(io, "CELL_TYPES $(length(cells))")
        foreach(((type, _),) -> println(io, type), cells)
        println(io, "POINT_DATA $(length(mesh.coordinates_m))")
        for (name, value_at) in (("displacement", node_displacement), ("rotation", node_rotation))
            println(io, "VECTORS $(name) double")
            foreach(node -> println(io, join(value_at(solution, node), ' ')), eachindex(mesh.coordinates_m))
        end
        println(io, "CELL_DATA $(length(cells))")
        for (name, values) in (("normal_force", normal_force_n), ("von_mises", von_mises_pa))
            println(io, "SCALARS $(name) double 1\nLOOKUP_TABLE default")
            foreach(value -> println(io, value), values)
        end
    end
    return path
end
