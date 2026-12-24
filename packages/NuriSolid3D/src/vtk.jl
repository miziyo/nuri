# 해를 VTK legacy ASCII 형식으로 쓴다 (ParaView에서 열 수 있다).
# 요소마다 8 꼭짓점 육면체로 쓰고, 꼭짓점 변위와 요소의 형상 안 부피 비율을 붙인다.

"""
    write_solid_vtk(path, solution) -> path

쓰이는 요소를 VTK_HEXAHEDRON (형식 12)으로 쓴다. 점 자료 `displacement` (m), 칸 자료 `volume_fraction`.
2차 요소의 가운데 절점은 쓰지 않는다 (보기용).
"""
write_solid_vtk(path::AbstractString, solution::SolidSolution) =
    write_nodal_vectors(path, solution.problem.mesh, "Nuri solid3d_static", ["displacement" => visible_displacements(solution)])

"""
    write_solid_vtk(path, result::ModalResult) -> path

고유 진동 모드를 점 자료 `mode_1`, `mode_2`, …로 쓴다 (가장 큰 크기가 1). 조립품이면 부품마다 `이름_1.vtk`, `이름_2.vtk`, …를 쓴다.
도는 물체면 허수부를 `mode_1_imaginary`, …로 함께 쓴다. 움직임은 `mode_1` cos(ωt) − `mode_1_imaginary` sin(ωt)다.
"""
function write_solid_vtk(path::AbstractString, result::ModalResult)
    fields = ["mode_$(mode)" => result.modes[:, mode] for mode in axes(result.modes, 2)]
    if result.rotating !== nothing
        append!(fields, ["mode_$(mode)_imaginary" => result.rotating.quadrature_modes[:, mode] for mode in axes(result.modes, 2)])
    end
    return write_system_vectors(path, result.problem, "Nuri solid3d_modal", fields)
end

"""
    write_solid_vtk(path, result::HarmonicResult, frequency_hz) -> path

진동수 `frequency_hz`의 복소 변위 u를 점 자료 `displacement_real`, `displacement_imaginary` (m)로 쓴다.
시간에 따른 변위는 `displacement_real` cos(ωt) − `displacement_imaginary` sin(ωt)다.
"""
function write_solid_vtk(path::AbstractString, result::HarmonicResult, frequency_hz::Real)
    u = vibration_at(result, frequency_hz)
    return write_system_vectors(path, result.modal.problem, "Nuri solid3d_harmonic",
                                ["displacement_real" => real(u), "displacement_imaginary" => imag(u)])
end

write_system_vectors(path::AbstractString, problem::SolidProblem, title::AbstractString, fields) =
    write_nodal_vectors(path, problem.mesh, title, fields)

function write_system_vectors(path::AbstractString, assembly::SolidAssembly, title::AbstractString, fields)
    for (number, (problem, range)) in enumerate(zip(system_problems(assembly), part_dof_ranges(assembly)))
        write_nodal_vectors(part_path(path, number), problem.mesh, title, [name => values[range] for (name, values) in fields])
    end
    return path
end

# `fields`는 (이름 => 절점 자유도 벡터) 목록이다.
function write_nodal_vectors(path::AbstractString, mesh::SolidMesh, title::AbstractString, fields)
    coordinates = node_coordinates(mesh)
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
        println(io, title)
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
        for (name, values) in fields
            println(io, "VECTORS $(name) double")
            for node in point_nodes
                println(io, values[3 * node - 2], " ", values[3 * node - 1], " ", values[3 * node])
            end
        end
    end
    return path
end
