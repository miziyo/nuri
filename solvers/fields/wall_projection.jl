# 각 물질의 요소별 상수 ∇T [K/m]를 그 물질에서만 연속인 P1 장으로 L² 투영한다.
# 공유 절점도 두 번 따로 풀어 전도율이 다른 물질 사이의 기울기 점프를 허용한다.
function wall_projected_gradient(points,cells,temp,edges,conductivity)
    # 해당 물질에 없는 절점은 방정식에서 제외한다.
    index = zeros(Int,length(points))
    count = 0
    for tri in cells, id in tri
        if index[id]==0
            count += 1
            index[id] = count
        end
    end
    rows = Int[]
    cols = Int[]
    entries = Float64[]
    rhs = zeros(count,2)
    for tri in cells
        area,basis = profile_gradient(points,tri)
        # 상수 온도 오프셋의 영향을 피하기 위해 온도차를 먼저 구한다.
        delta2 = temp[tri[2]]-temp[tri[1]]
        delta3 = temp[tri[3]]-temp[tri[1]]
        grad = delta2.*basis[2].+delta3.*basis[3]
        for node in tri
            row = index[node]
            # ∫ Nᵢ ∇T dA = A ∇T / 3,  ∫ Nᵢ Nⱼ dA = A (1+δᵢⱼ) / 12
            for axis in 1:2
                rhs[row,axis] += area*grad[axis]/3
            end
            for other in tri
                push!(rows,row)
                push!(cols,index[other])
                push!(entries,node==other ? area/6 : area/12)
            end
        end
    end
    mass = sparse(rows,cols,entries,count,count)
    pre = Heat.incomplete_cholesky(mass)
    projected = similar(rhs)
    residual = 0.
    for axis in 1:2
        load = rhs[:,axis]
        values,_ = Heat.solve_spd(mass,load;preconditioner=pre,tolerance=1e-12,max_iterations=100)
        projected[:,axis] = values
        if !iszero(norm(load))
            residual = max(residual,norm(mass*values-load)/norm(load))
        end
    end

    # 유체 외향 법선으로 통일한다. 양의 열유속 [W/m²]은 고체에서 유체로 향한다.
    # 직선 변 위 선형 기울기의 평균은 두 끝점 값의 산술평균이다.
    flux = zeros(length(edges))
    for (edge,(start,stop)) in pairs(edges)
        dx,dy = points[stop].-points[start]
        left = index[start]
        right = index[stop]
        gx = (projected[left,1]+projected[right,1])/2
        gy = (projected[left,2]+projected[right,2])/2
        flux[edge] = conductivity*(dy*gx-dx*gy)/hypot(dx,dy)
    end
    return (;flux,residual)
end

# 출구 둘레 적분의 1차 Richardson 외삽 [W/m].
# 단면과 축 간격을 함께 반감할 때 Q(h)=Q₀+c h+o(h)라 두고 선도항을 제거한다.
# 서로 다른 물질의 적분값이나 기준 열량률을 섞지 않는다.
function wall_gradient_sequence(coarse,medium,fine)
    first_change = medium-coarse
    last_change = fine-medium
    estimate = fine+last_change
    contracting = abs(last_change)<abs(first_change) && sign(first_change)==sign(last_change)
    consistent = sign(estimate)==sign(fine) && sign(fine)==sign(medium) && sign(medium)==sign(coarse)
    return Dict{String,Any}(
        "estimate_W_m"=>estimate,
        "first_change_W_m"=>first_change,
        "last_change_W_m"=>last_change,
        "monotone_contracting"=>contracting && consistent)
end

function wall_gradient_estimates(levels)
    fluid = [level["thermal"]["projected_fluid_W_m"] for level in levels]
    solid = [level["thermal"]["projected_solid_W_m"] for level in levels]
    return Dict("fluid"=>wall_gradient_sequence(fluid...),
                "solid"=>wall_gradient_sequence(solid...))
end

# 열원과 축 전도가 없는 고체에서 ∇·(k∇T)=0이다.
# 따라서 벽 중간을 한 바퀴 도는 폐곡선에서도 계면과 같은 총 열량률 [W/m]을 얻는다.
# 변마다 온도와 좌표의 중심차분만 사용한다. 국소 계면 열유속은 복원하지 않는다.
function wall_midline_power(strip,temp,conductivity)
    (;points,ring,nf,layers) = strip
    if layers<2 || isodd(layers)
        invalid("벽 중심선 적분에는 두 층 이상의 짝수 층이 필요합니다")
    end
    count = length(ring)
    middle = div(layers,2)
    node(i,level) = level==0 ? ring[i] : nf+(level-1)*count+i
    power = 0.
    for i in eachindex(ring)
        j = mod1(i+1,count)
        left = node(i,middle)
        right = node(j,middle)
        inner_left = node(i,middle-1)
        inner_right = node(j,middle-1)
        outer_left = node(i,middle+1)
        outer_right = node(j,middle+1)

        # 변을 따르는 벡터와 양 끝점에서 평균한 두께 방향 한 층의 벡터 [m].
        tangent = points[right].-points[left]
        left_step = points[outer_left].-points[inner_left]
        right_step = points[outer_right].-points[inner_right]
        step = (left_step.+right_step)./4
        along = temp[right]-temp[left]
        across = ((temp[outer_left]-temp[inner_left])+(temp[outer_right]-temp[inner_right]))/4

        # 두께 방향이 비스듬하면 접선 성분을 빼야 한다.
        # ∇T·t = along, ∇T·s = across에서 ∇T·(t_y,−t_x)를 구한다.
        jacobian = tangent[2]*step[1]-tangent[1]*step[2]
        if jacobian<=0
            invalid("벽 중심선의 두께 방향 또는 변 순서를 확인하세요")
        end
        power += conductivity*(dot(tangent,tangent)*across-dot(tangent,step)*along)/jacobian
    end
    return power
end
