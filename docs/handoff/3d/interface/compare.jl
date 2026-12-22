# test_wall.jl과 타원 CLI의 상태 파일에서 세 격자의 출구 적분량과 상대 차이를 뽑는다.
using TOML, Test
function compare(folder)
    println("case,cells,layers,steps,reference_W_m,weak_W_m,raw_fluid_W_m,raw_solid_W_m,projected_fluid_W_m,projected_solid_W_m,raw_fluid_pct,raw_solid_pct,projected_fluid_pct,projected_solid_pct,balance_relative,contact_relative,projection_relative,fluid_improved,solid_improved")
    for tag in ("corner","rectangle","circle","ellipse","ambient","cooling","conductive","thick")
        data = TOML.parsefile(joinpath(folder,tag*".toml"))
        levels = data["levels"]
        @test length(levels)==3
        @test !data["local_certified"]
        for level in levels
            row = level["thermal"]
            # Robin에서는 외벽 적분값도 온도장에 의존하므로 정확해와 구분한다.
            reference = tag=="corner" ? 2.8 : row["outlet_external_W_m"]
            weak = row["outlet_interface_W_m"]
            power = [row[key*"_W_m"] for key in ("gradient_fluid","gradient_solid","projected_fluid","projected_solid")]
            errors = 100 .* (power./reference.-1)
            @test abs(weak/reference-1)<1e-8
            @test row["projection_relative"]<1e-10
            @test all(isfinite,power)
            # 재료나 격자에 따라 악화되는 경우도 표에 남긴다.
            fluid_improved = abs(errors[3])<abs(errors[1])
            solid_improved = abs(errors[4])<abs(errors[2])
            println(join((tag,level["cells"],row["layers"],row["steps"],reference,weak,power...,errors...,
                row["max_balance_relative"],row["max_contact_relative"],row["projection_relative"],fluid_improved,solid_improved),","))
        end
    end
end
compare(only(ARGS))
