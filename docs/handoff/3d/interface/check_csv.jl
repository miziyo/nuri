# L형 예제 전용 독립 검산. Nuri, 조립 행렬, 반력, 입력 열유속은 기울기 계산에 쓰지 않는다.
using Test, LinearAlgebra

function records(dir,name)
    return [split(line,',') for line in readlines(joinpath(dir,name))[2:end]]
end

function reconstruct(nodes,cells,edges,conductivity)
    triangles = [parse.(Int,row[1:3]) for row in cells]
    area = Float64[]
    load = zeros(length(nodes),2)
    lump = zeros(length(nodes))
    raw = Dict{Tuple{Int,Int},Float64}()
    for tri in triangles
        firstid,secondid,thirdid = tri
        dx,dy,delta = nodes[secondid].-nodes[firstid]
        ex,ey,change = nodes[thirdid].-nodes[firstid]
        twice = dx*ey-dy*ex
        @assert twice>0
        push!(area,twice/2)
        gx = (delta*ey-change*dy)/twice
        gy = (change*dx-delta*ex)/twice
        for (index,start) in pairs(tri)
            lump[start] += twice/6
            load[start,1] += gx*twice/6
            load[start,2] += gy*twice/6
            stop = tri[mod1(index+1,3)]
            tx,ty,_ = nodes[stop].-nodes[start]
            raw[(start,stop)] = conductivity*(ty*gx-tx*gy)/hypot(tx,ty)
        end
    end
    # 행합 대각 D의 전처리 행렬 D⁻¹M 고윳값은 [1/4,1]이다.
    # 각 요소의 행렬 곱을 직접 모아 완화계수 8/5인 Richardson 반복으로 푼다.
    field = zeros(size(load))
    residual = similar(load)
    relative = Inf
    for iteration in 1:100
        copyto!(residual,load)
        for (tri,measure) in zip(triangles,area), axis in 1:2
            total = field[tri[1],axis]+field[tri[2],axis]+field[tri[3],axis]
            for node in tri
                residual[node,axis] -= measure*(total+field[node,axis])/12
            end
        end
        relative = norm(residual)/norm(load)
        if relative<1e-13
            break
        end
        for node in eachindex(lump)
            if lump[node]>0
                for axis in 1:2
                    field[node,axis] += 1.6*residual[node,axis]/lump[node]
                end
            end
        end
    end
    @test relative<1e-12
    original = Float64[]
    projected = Float64[]
    lengths = Float64[]
    for (start,stop) in edges
        dx,dy,_ = nodes[stop].-nodes[start]
        distance = hypot(dx,dy)
        push!(lengths,distance)
        value = haskey(raw,(start,stop)) ? raw[(start,stop)] : -raw[(stop,start)]
        push!(original,value)
        gradient = (field[start,:]+field[stop,:])/2
        push!(projected,conductivity*(dy*gradient[1]-dx*gradient[2])/distance)
    end
    return (;original,projected,lengths,relative)
end

function check_export(dir)
    data = records(dir,"thermal_nodes.csv")
    @test parse.(Int,first.(data))==collect(eachindex(data))
    nodes = [parse.(Float64,row[2:4]) for row in data]
    raw = records(dir,"gradients.csv")
    recovered = records(dir,"projected_gradients.csv")
    @test [row[1:3] for row in raw]==[row[1:3] for row in recovered]
    edges = [(parse(Int,row[1]),parse(Int,row[2])) for row in raw]
    @test length(edges)==length(unique(edges))==252
    for (name,k,column) in (("elements.csv",0.3,4),("solid.csv",0.6,5))
        fit = reconstruct(nodes,records(dir,name),edges,k)
        @test sum(fit.lengths) ≈ .048
        @test fit.lengths ≈ [parse(Float64,row[3]) for row in raw]
        expected = [parse(Float64,row[column]) for row in recovered]
        direct = [parse(Float64,row[column]) for row in raw]
        @test maximum(abs.(direct.-fit.original))<1e-6
        @test maximum(abs.(expected.-fit.projected))<1e-6
        before = dot(fit.lengths,fit.original)
        after = dot(fit.lengths,fit.projected)
        @test abs(after-2.8)<abs(before-2.8)
        println(name," residual=",fit.relative," direct_W_m=",before," projected_W_m=",after,
                " max_export_delta_W_m2=",maximum(abs.(expected.-fit.projected)))
    end
    history = records(dir,"stations.csv")
    @test length(history)==96
    worst = 0.
    for row in history
        values = parse.(Float64,row)
        target = 2.8*values[1]
        worst = max(worst,maximum(abs.(values[7:10]./target.-1)),abs(.42*(values[2]-300)/target-1))
    end
    @test worst<1e-8
    println("stations=",length(history)," balance_relative=",worst)
end
@testset "L형 출구 CSV 독립 적분" check_export(only(ARGS))
