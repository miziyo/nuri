# 작업 505l: SH Hydraulic Fluid 공개 물성 표를 5 K 간격 CSV로 쓴다 (Simscape 비교용).
# 실행: julia --project=. benchmarks/lib_fluid_systems/sh_fluid_table_505l.jl
# 결과: benchmarks/data/nuri_sh_fluid_properties_505l.csv. PC의
# benchmarks/matlab/simscape_lib_fluid_systems_sh_fluids_505l.m이 이 파일을 Simscape 표와 비교한다.
using NuriNetwork

function optional_fluid_properties(number, temperature)
    try
        return sh_fluid_properties(number; temperature_C=temperature)
    catch exception
        if exception isa ArgumentError
            return nothing
        end
        rethrow()
    end
end

function write_sh_fluid_table(path)
    open(path, "w") do io
        println(io, "index,fluid,temperature_degC,viscosity_m2_s,density_kg_m3,bulk_modulus_Pa")
        for number in 1:24
            name = sh_fluid_names()[number]
            for temperature in -60:5:250
                # 유체의 온도 범위 밖은 건너뛴다.
                properties = optional_fluid_properties(number, temperature)
                if properties === nothing
                    continue
                end
                println(io, number, ",", name, ",", temperature, ",", properties.kinematic_viscosity_m2_s, ",",
                    properties.density_kg_m3, ",", properties.bulk_modulus_Pa)
            end
        end
    end
    return path
end

write_sh_fluid_table(joinpath(@__DIR__, "..", "data", "nuri_sh_fluid_properties_505l.csv"))
