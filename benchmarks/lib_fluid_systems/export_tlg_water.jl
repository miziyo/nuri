# 혼합 열교환기 물 표를 같은 압력마다 온도가 증가하는 순서로 내보낸다.
using NuriNetwork
using Test
include("heat_exchanger_fixtures.jl")

function export_tlg_water(path)
    if ispath(path)
        throw(ArgumentError("이미 파일이 있습니다"))
    end
    water = air_free_water()
    temperatures = water.temperatures_K
    pressures = water.pressures_Pa
    @test length(temperatures) == 11
    @test length(pressures) == 12
    open(path, "w") do stream
        for pressure_index in eachindex(pressures)
            for i in eachindex(temperatures)
                at(table) = table[i, pressure_index]
                row = (temperatures[i], pressures[pressure_index], at(water.density_kg_m3),
                    at(water.bulk_modulus_Pa), at(water.expansion_1_K), at(water.internal_energy_J_kg),
                    at(water.specific_heat_J_kgK), at(water.kinematic_viscosity_m2_s), at(water.conductivity_W_mK))
                @test all(isfinite, row)
                println(stream, join(row, ','))
            end
        end
    end
end
@testset "TL-G 물성표" begin
    if length(ARGS) != 1
        throw(ArgumentError("물성표를 저장할 새 CSV 파일 이름이 필요하다"))
    end
    export_tlg_water(ARGS[1])
end
