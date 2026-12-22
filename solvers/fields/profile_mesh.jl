# 단일 단순 다각형을 귀 자르기로 삼각분할하고 내각을 개선한다.
struct ProfileMesh
    points::Vector{ProfilePoint}
    cells::Vector{ProfileFace}
    wall::Vector{Tuple{Int,Int}}
end

function profile_ears(poly,area)
    ids = collect(eachindex(poly))
    cells = ProfileFace[]
    while length(ids)>3
        n = length(ids)
        choice = 0
        for k in 1:n
            i,j,l = ids[mod1(k-1,n)],ids[k],ids[mod1(k+1,n)]
            p,q,r = poly[i],poly[j],poly[l]
            if orient(p,q,r)<=1e-12area
                continue
            end
            inside(t) = min(orient(p,q,t),orient(q,r,t),orient(r,p,t))>=-1e-12area
            if !any(m->m ∉ (i,j,l) && inside(poly[m]),ids)
                push!(cells,(i,j,l))
                choice = k
                break
            end
        end
        if choice==0
            invalid("단면 삼각분할 실패. 중복점과 미세 형상을 확인하세요")
        end
        deleteat!(ids,choice)
    end
    push!(cells,Tuple(ids))
    return cells
end

# 내부 변 양쪽 마주보는 각의 합이 π보다 클 때만 대각선을 바꾼다.
function profile_flip!(points,cells)
    for pass in 1:128
        owners = Dict{Tuple{Int,Int},Tuple{Int,Int}}()
        used = falses(length(cells))
        for (m,tri) in pairs(cells)
            for (i,j) in profile_edges(tri)
                k = sum(tri)-i-j
                owners[(i,j)] = (m,k)
                other,l = get(owners,(j,i),(0,0))
                if other==0 || used[other]
                    continue
                end
                p,q,r,s = points[i],points[j],points[k],points[l]
                cot(t) = dot(p.-t,q.-t)/abs(orient(p,q,t))
                if cot(r)+cot(s)<-1e-8 && min(orient(r,s,q),orient(s,r,p))>0
                    cells[m] = (k,l,j)
                    cells[other] = (l,k,i)
                    used[m] = used[other] = true
                    break
                end
            end
        end
        if !any(used)
            return
        end
    end
    invalid("내부 대각선 개선 반복 한도 초과")
end

function profile_initial(g)
    points = copy(g.poly)
    cells = profile_ears(points,g.area)
    n = length(points)
    wall = [(i,mod1(i+1,n)) for i in 1:n]
    target = sqrt(g.area/64)
    while true
        profile_flip!(points,cells)
        best = target
        edge = (0,0)
        for t in cells, (i,j) in profile_edges(t)
            distance = norm(points[i].-points[j])
            if distance>best*(1+1e-7)
                best = distance
                edge = minmax(i,j)
            end
        end
        if edge==(0,0)
            break
        end
        if length(cells)>510
            invalid("초기 격자 512요소 예산 초과. 외곽 점 수와 세장비를 줄이세요")
        end
        a,b = edge
        push!(points,(points[a].+points[b])./2)
        mid = length(points)
        for index in eachindex(cells)
            t = cells[index]
            for (i,j) in profile_edges(t)
                if minmax(i,j)==edge
                    k = sum(t)-i-j
                    cells[index] = (i,mid,k)
                    push!(cells,(mid,j,k))
                    break
                end
            end
        end
        for (m,(i,j)) in pairs(wall)
            if minmax(i,j)==edge
                wall[m] = (i,mid)
                push!(wall,(mid,j))
                break
            end
        end
    end
    for (i,j,k) in cells
        p,q,r = points[i],points[j],points[k]
        if orient(p,q,r)<0.025max(norm(p.-q),norm(q.-r),norm(r.-p))^2
            invalid("지나치게 가는 요소입니다. 짧은 변과 예각을 정리하세요")
        end
    end
    return ProfileMesh(points,cells,wall)
end

function profile_refine(mesh::ProfileMesh)
    points = copy(mesh.points)
    cells = ProfileFace[]
    wall = Tuple{Int,Int}[]
    cache = Dict{Tuple{Int,Int},Int}()
    function mid(i,j)
        get!(cache,minmax(i,j)) do
            push!(points,(points[i].+points[j])./2)
            length(points)
        end
    end
    for (i,j,k) in mesh.cells
        a,b,c = mid(i,j),mid(j,k),mid(k,i)
        push!(cells,(i,a,c),(a,j,b),(b,k,c),(a,b,c))
    end
    for (i,j) in mesh.wall
        push!(wall,(i,mid(i,j)),(mid(i,j),j))
    end
    return ProfileMesh(points,cells,wall)
end
