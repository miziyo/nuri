# 결과 파일: VTK legacy (구조 격자 점) — ParaView와 Nuri 뷰어에서 연다.

"""
    write_flow_vtk(path, simulation) -> path

칸 중심 값을 VTK STRUCTURED_POINTS (ASCII)로 쓴다: 속도 (면 값의 평균), 압력 p/ρ (m²/s²), 유체 비율 μ₀ (평균).
온도를 풀었으면 온도 (K)도 쓴다. 자유 수면 해석이면 압력은 Pa이고 액체 부피 비율 f도 쓴다.
"""
function write_flow_vtk(path::AbstractString, simulation)
    grid = simulation.grid
    open(path, "w") do io
        println(io, "# vtk DataFile Version 3.0")
        println(io, "NuriFlow3D result t=$(simulation.time)")
        println(io, "ASCII")
        println(io, "DATASET STRUCTURED_POINTS")
        println(io, "DIMENSIONS $(grid.dims[1]) $(grid.dims[2]) $(grid.dims[3])")
        center = cell_center(grid, CartesianIndex(2, 2, 2))
        println(io, "ORIGIN $(center[1]) $(center[2]) $(center[3])")
        println(io, "SPACING $(grid.h) $(grid.h) $(grid.h)")
        println(io, "POINT_DATA $(prod(grid.dims))")
        println(io, "VECTORS velocity double")
        for cell in interior_cells(grid)
            values = [0.5 * (simulation.u[cell, d] + simulation.u[cell + unit_offset(d), d]) for d in 1:3]
            println(io, values[1], " ", values[2], " ", values[3])
        end
        println(io, "SCALARS pressure double 1")
        println(io, "LOOKUP_TABLE default")
        for cell in interior_cells(grid)
            println(io, simulation.pressure[cell])
        end
        println(io, "SCALARS fluid_fraction double 1")
        println(io, "LOOKUP_TABLE default")
        for cell in interior_cells(grid)
            fraction = 0.0
            for d in 1:3
                fraction += 0.5 * (simulation.body.fluid_fraction[cell, d] + simulation.body.fluid_fraction[cell + unit_offset(d), d]) / 3
            end
            println(io, fraction)
        end
        write_extra_scalars(io, simulation)
    end
    return path
end

# 해석 종류마다 더 쓰는 칸 값. 기본은 없다.
write_extra_scalars(io, simulation) = nothing

# 상자 유동: 온도를 풀었으면 온도 (K).
function write_extra_scalars(io, simulation::FlowSimulation)
    if simulation.heat === nothing
        return nothing
    end
    println(io, "SCALARS temperature double 1")
    println(io, "LOOKUP_TABLE default")
    for cell in interior_cells(simulation.grid)
        println(io, simulation.heat.temperature[cell])
    end
    return nothing
end

# 자유 수면: 액체 부피 비율 f (수면은 f = 0.5 등위면).
function write_extra_scalars(io, simulation::FreeSurfaceSimulation)
    println(io, "SCALARS liquid_fraction double 1")
    println(io, "LOOKUP_TABLE default")
    for cell in interior_cells(simulation.grid)
        println(io, simulation.fraction[cell])
    end
    return nothing
end
