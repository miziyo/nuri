# 해를 VTK legacy ASCII 형식으로 쓴다 (ParaView에서 열 수 있다).
# 요소마다 8 꼭짓점 육면체로 쓰고, 꼭짓점 변위와 요소의 형상 안 부피 비율을 붙인다.

"""
    write_solid_vtk(path, solution) -> path

쓰이는 요소를 VTK_HEXAHEDRON (형식 12)으로 쓴다. 점 자료 `displacement` (m), 칸 자료 `volume_fraction`.
2차 요소의 가운데 절점은 쓰지 않는다 (보기용).
"""
function write_solid_vtk(path::AbstractString, solution::SolidSolution)
    mesh = solution.problem.mesh
    coordinates = node_coordinates(mesh)
    displacements = nodal_displacements(solution)
    # 요소 꼭짓점 (요소 안 번호 l = 0 또는 2)만 고른다. VTK 순서: 아래면 반시계, 윗면 반시계.
    corner_locals = ((0, 0, 0), (2, 0, 0), (2, 2, 0), (0, 2, 0), (0, 0, 2), (2, 0, 2), (2, 2, 2), (0, 2, 2))
    point_number = Dict{Int, Int}()
    point_nodes = Int[]
    cells = Vector{Vector{Int}}()
    for (position, element) in enumerate(mesh.active_elements)
        nodes = element_nodes(mesh, element)
        cell = Int[]
        for local_index in corner_locals
            a = 1 + local_index[1] + 3 * local_index[2] + 9 * local_index[3]
            node = nodes[a]
            if !haskey(point_number, node)
                push!(point_nodes, node)
                point_number[node] = length(point_nodes) - 1
            end
            push!(cell, point_number[node])
        end
        push!(cells, cell)
    end
    open(path, "w") do io
        println(io, "# vtk DataFile Version 3.0")
        println(io, "Nuri solid3d_static")
        println(io, "ASCII")
        println(io, "DATASET UNSTRUCTURED_GRID")
        println(io, "POINTS $(length(point_nodes)) double")
        for node in point_nodes
            println(io, coordinates[node, 1], " ", coordinates[node, 2], " ", coordinates[node, 3])
        end
        println(io, "CELLS $(length(cells)) $(9 * length(cells))")
        for cell in cells
            println(io, "8 ", join(cell, " "))
        end
        println(io, "CELL_TYPES $(length(cells))")
        for _ in cells
            println(io, 12)
        end
        println(io, "CELL_DATA $(length(cells))")
        println(io, "SCALARS volume_fraction double 1")
        println(io, "LOOKUP_TABLE default")
        for element in mesh.active_elements
            println(io, mesh.volume_fraction[element])
        end
        println(io, "POINT_DATA $(length(point_nodes))")
        println(io, "VECTORS displacement double")
        for node in point_nodes
            println(io, displacements[node, 1], " ", displacements[node, 2], " ", displacements[node, 3])
        end
    end
    return path
end
