# Nuri 함수를 호출하지 않고 CLI 좌표와 온도만으로 출구 벽 중간 폐곡선을 재구성한다.
using TOML, Test, LinearAlgebra

function reconstruct(dir)
    rows = readlines(joinpath(dir,"thermal_nodes.csv"))[2:end]
    samples = [parse.(Float64,split(row,',')[2:4]) for row in rows]
    boundary = readlines(joinpath(dir,"outer.csv"))[2:end]
    edges = [parse.(Int,split(row,',')) for row in boundary]
    # 기본 최세 격자는 등간격 8층이다. 외곽의 네 층 안쪽에서 두 방향의 차분을 측정한다.
    stride = length(edges)
    power = 0.
    perimeter = 0.
    for (left,right) in edges
        perimeter += norm(samples[right][1:2]-samples[left][1:2])
        start = left-4stride
        stop = right-4stride
        tangent = samples[stop]-samples[start]
        inside = (samples[start-stride]+samples[stop-stride])/2
        outside = (samples[start+stride]+samples[stop+stride])/2
        across = outside-inside
        matrix = [tangent[1] tangent[2]; across[1] across[2]]
        gradient = matrix \ [tangent[3],across[3]]
        power += dot(gradient,[tangent[2],-tangent[1]])
    end
    return power,perimeter
end

function verify_export(dir)
    derivative,perimeter = reconstruct(dir)
    data = TOML.parsefile(joinpath(dir,"checks.toml"))
    rows = [level["thermal"] for level in data["levels"]]
    @test [row["layers"] for row in rows]==[2,4,8]
    k = data["input"]["wall"]["conductivity_W_mK"]
    reference = data["input"]["external"]["inward_W_m2"]*perimeter
    power = k*derivative
    current = last(rows)
    @test abs(power/current["midwall_W_m"]-1)<1e-9
    @test abs(current["outlet_external_W_m"]/reference-1)<1e-10
    @test abs(power-reference)<abs(current["projected_solid_W_m"]-reference)
    @test !data["local_certified"]
    println(data["source"]," reconstructed_W_m=",power," reference_W_m=",reference,
            " export_delta_W_m=",power-current["midwall_W_m"])
end
@testset "CLI 벽 중심선 독립 검산" begin
    @test length(ARGS)==3
    for dir in ARGS
        verify_export(dir)
    end
end
