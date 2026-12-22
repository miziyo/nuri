# 동일 절점 온도에서 벽 띠 사각형의 대각선만 바꿔 P1과 L² 투영의 민감도를 분리한다.
# 새 열 방정식을 풀지 않는다. 이 대조는 볼록 직사각형과 정다각형에만 쓴다.
function diagonals(strip)
    (;ring,nf,layers,wallcells) = strip
    count = length(ring)
    node(i,level) = level==0 ? ring[i] : nf+(level-1)*count+i
    flipped = NTuple{3,Int}[]
    for level in 1:layers, i in eachindex(ring)
        j = mod1(i+1,count)
        start = node(i,level-1)
        stop = node(j,level-1)
        left = node(i,level)
        right = node(j,level)
        first_triangle = wallcells[2*((level-1)*count+i)-1]
        if right in first_triangle
            push!(flipped,(start,left,stop),(left,right,stop))
        else
            push!(flipped,(start,left,right),(start,right,stop))
        end
    end
    return flipped
end

function contour(mesh,strip,level)
    count = length(strip.ring)
    if level==0
        return mesh.wall
    end
    node(i) = strip.nf+(level-1)*count+i
    return [(node(i),node(mod1(i+1,count))) for i in 1:count]
end

function projected_total(mesh,strip,temp,k,cells,level)
    edges = contour(mesh,strip,level)
    fit = Fields.wall_projected_gradient(strip.points,cells,temp,edges,k)
    lengths = [norm(strip.points[i].-strip.points[j]) for (i,j) in edges]
    @test fit.residual<=1e-10
    return dot(fit.flux,lengths)
end
