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
