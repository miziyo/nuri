# 직사각형 유로와 외기 대류의 독립 검산. 단면의 1/4만 풀고 대칭면은 단열한다.
# Nuri 조립, 유한요소 속도, 계면 반력을 불러오지 않는다.
include(joinpath(@__DIR__,"..","rect_reference.jl"))
using Test, Printf

# 대칭 양의 정부호 띠행렬의 하삼각 성분 band[1+i-j,j]를 L로 바꾼다.
function factor_band!(band)
    width = size(band,1)-1
    count = size(band,2)
    for col in 1:count
        span = min(width,count-col)
        band[1,col] = sqrt(band[1,col])
        for offset in 1:span
            band[1+offset,col] /= band[1,col]
        end
        for offset in 1:span
            scale = band[1+offset,col]
            for row in offset:span
                band[1+row-offset,col+offset] -= scale*band[1+row,col]
            end
        end
    end
end

function solve_band!(values,band)
    width = size(band,1)-1
    count = length(values)
    @inbounds for col in 1:count
        values[col] /= band[1,col]
        for offset in 1:min(width,count-col)
            values[col+offset] -= band[1+offset,col]*values[col]
        end
    end
    @inbounds for col in count:-1:1
        for offset in 1:min(width,count-col)
            values[col] -= band[1+offset,col]*values[col+offset]
        end
        values[col] /= band[1,col]
    end
end

# 내부 12×8 mm, 외부 14×10 mm, 길이 160 mm, Δp=0.16 Pa, T∞−Tin=10 K.
function robin_reference(n,steps,wall_k)
    nx = 7n
    ny = 5n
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
        @. temp = storage*temp+10*boundary
        solve_band!(temp,band)
        outer = 4*(10sum(boundary)-dot(boundary,temp))
        transfer = 4sum(coeff*(temp[wall]-temp[inner]) for (inner,wall,coeff) in contact)
        energy += outer*ds
        worst = max(worst,abs(transfer/outer-1),abs(4ds*dot(storage,temp)/energy-1))
    end
    @test worst<1e-8
    @test abs(4ds*sum(storage)/4.2e6/3.006884488328623e-7-1)<0.005
    return (;transfer,outer,worst,energy)
end

function reference_table(path)
    open(path,"w") do io
        println(io,"wall_k,n,full_cells,steps,contact_W_m,outer_W_m,energy_W,max_relative")
        for wall_k in (1.2,0.6), n in (2,4,8,16), steps in (48,96,192,384)
            result = robin_reference(n,steps,wall_k)
            println(io,join((wall_k,n,140n^2,steps,result.transfer,result.outer,result.energy,result.worst),","))
            println(wall_k," ",n," ",steps," ",result)
            flush(stdout)
            flush(io)
        end
    end
end
if abspath(PROGRAM_FILE)==@__FILE__
    @testset "독립 유한체적 열수지" reference_table(only(ARGS))
end
