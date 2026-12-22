# 직전 사례의 기존 진단 보존 여부와 격자별 벽 중심선의 변화폭을 함께 확인한다.
using TOML, Test
function case_summary(io,path,prior)
    data = TOML.parsefile(path)
    levels = [item["thermal"] for item in data["levels"]]
    reference = [item["outlet_external_W_m"] for item in levels]
    mid = [item["midwall_W_m"] for item in levels]
    old = [item["projected_solid_W_m"] for item in levels]
    estimate = data["gradient_extrapolation"]["solid"]
    before = diff(old)
    after = diff(mid)
    @test all(isfinite,mid)
    @test all(item["max_contact_relative"]<=1e-8 for item in levels)
    @test all(item["max_balance_relative"]<=1e-8 for item in levels)
    @test all(item["max_linear_relative"]<=1e-10 for item in levels)
    if !isnothing(prior)
        original = TOML.parsefile(joinpath(prior,basename(path)))
        for item in levels
            delete!(item,"midwall_W_m")
        end
        @test data==original
    end
    println(io,join((basename(path),last(reference),old...,before...,estimate["monotone_contracting"],
        estimate["estimate_W_m"],mid...,after...,100*(last(mid)/last(reference)-1)),","))
end

function summarize(cases,output,prior)
    open(output,"w") do io
        println(io,"case,exterior_fine_W_m,prior_1,prior_2,prior_3,prior_delta12,prior_delta23,prior_contracting,prior_extrapolated,mid_1,mid_2,mid_3,mid_delta12,mid_delta23,mid_fine_pct")
        for name in ("rectangle","circle","corner","ambient","conductive","cooling","thick")
            case_summary(io,joinpath(cases,name*".toml"),prior)
        end
    end
end
@testset "기존 7개 사례 점검" summarize(ARGS[1],ARGS[2],length(ARGS)==3 ? ARGS[3] : nothing)
