# 기존 검산의 급수 속도와 띠행렬 풀이를 그대로 사용한다.
include(joinpath(@__DIR__,"..","gradient","robin_reference.jl"))

# 기존 robin_reference에서 벽 셀 수와 외기 온도차만 일반화한 검산용 사본.
# 거리는 실제 입구에서 출구 방향으로 재므로 냉각 역류에도 속력은 양수다.
function signed_reference(n,steps,wall_k,depth,delta)
    nx = 6n+depth
    ny = 4n+depth
    count = nx*ny
    dx = 0.001/n
    ds = 0.16/steps
    node(i,j) = (i-1)*ny+j
    fluid(i,j) = i<=6n && j<=4n
    conductivity(i,j) = fluid(i,j) ? 0.3 : wall_k
    storage = zeros(count)
    boundary = zeros(count)
    band = zeros(ny+1,count)
    contact = Tuple{Int,Int,Float64}[]
    for i in 1:nx, j in 1:ny
        index = node(i,j)
        if fluid(i,j)
            speed = rectangular_velocity((i-0.5)*dx,(j-0.5)*dx)
            storage[index] = 4.2e6*speed*dx^2/ds
        end
        # 대류와 외벽 반 셀의 전도 저항은 직렬이다.
        boundary[index] = ((i==nx)+(j==ny))*dx/(1/150+dx/(2wall_k))
        band[1,index] += storage[index]+boundary[index]
        for (ii,jj) in ((i+1,j),(i,j+1))
            if ii>nx || jj>ny
                continue
            end
            other = node(ii,jj)
            coeff = 2/(1/conductivity(i,j)+1/conductivity(ii,jj))
            band[1,index] += coeff
            band[1,other] += coeff
            band[1+other-index,index] -= coeff
            if fluid(i,j)!=fluid(ii,jj)
                push!(contact,(index,other,coeff))
            end
        end
    end
    factor_band!(band)
    temp = zeros(count)
    worst = 0.
    outer = 0.
    transfer = 0.
    energy = 0.
    for step in 1:steps
        @. temp = storage*temp+delta*boundary
        solve_band!(temp,band)
        outer = 4*(delta*sum(boundary)-dot(boundary,temp))
        transfer = 4sum(coeff*(temp[wall]-temp[inner]) for (inner,wall,coeff) in contact)
        energy += outer*ds
        worst = max(worst,abs(transfer/outer-1),abs(4ds*dot(storage,temp)/energy-1))
    end
    @test worst<1e-8
    @test abs(4ds*sum(storage)/4.2e6/3.006884488328623e-7-1)<0.005
    return (;transfer,outer,worst,energy)
end

@testset "부호와 벽 두께를 분리한 유한체적 검산" begin
    open(only(ARGS),"w") do io
        println(io,"case,n,dx_mm,full_cells,steps,contact_W_m,external_W_m,heat_W,max_relative")
        for n in (4,8,16), steps in (24,48,96,192,384)
            base = robin_reference(n,steps,0.6)
            cold = signed_reference(n,steps,0.6,n,-10.)
            thick = signed_reference(n,steps,0.6,3n÷2,10.)
            @test cold.transfer ≈ -base.transfer
            @test cold.energy ≈ -base.energy
            for (tag,cells,result) in (("ambient",140n^2,base),("cooling",140n^2,cold),("thick",165n^2,thick))
                println(io,join((tag,n,1/n,cells,steps,result.transfer,result.outer,result.energy,result.worst),","))
            end
        end
    end
end
