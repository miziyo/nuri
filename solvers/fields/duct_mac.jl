# 유체를 채우는 셀마다 여섯 면의 번호를 모은다. 닫힌 면의 법선 속도는 0번이다.
struct DuctTopology
    grid::Flow.StaggeredGrid
    cells::Array{Int,3}
    faces::Matrix{Int}
    ports::Vector{NTuple{3,Int}}
    count::Int
end

function duct_topology(config,ratio)
    base = config.base
    cells = mixed_cell_ids(base.mask,ratio)
    grid = Flow.StaggeredGrid(base.origin,base.h/ratio,size(cells))
    faces = zeros(Int,6,maximum(cells))
    ports = NTuple{3,Int}[]
    count = 0
    for cell in CartesianIndices(cells)
        id = cells[cell]
        if id==0
            continue
        end
        for axis in 1:3, side in (-1,1)
            slot = 2axis-(side<0)
            other = get(cells,cell+side*Flow.unit_offset(axis),0)
            if other>0
                if side>0
                    count += 1
                    faces[slot,id] = count
                    faces[slot-1,other] = count
                end
            else
                parent = CartesianIndex(cld.(Tuple(cell),ratio))
                patch = base.labels[(parent,side*axis)]
                role = config.roles[patch]
                if role!=3
                    count += 1
                    faces[slot,id] = count
                    push!(ports,(count,side,role))
                end
            end
        end
    end
    return DuctTopology(grid,cells,faces,ports,count)
end

# A는 속도 구배의 제곱 적분을 μΔ로 나눈 행렬이다.
# 속도 제어체적을 셀 안쪽 절반씩 나눠 재진입 모서리와 개방면의 면적을 맞춘다.
function duct_blocks(mesh)
    n = mesh.count
    diagonal = zeros(n)
    rows = Int[]
    cols = Int[]
    entries = Float64[]
    function link(i,j,weight)
        if i>0
            diagonal[i] += weight
        end
        if j>0
            diagonal[j] += weight
        end
        if i>0 && j>0
            push!(rows,i,j)
            push!(cols,j,i)
            push!(entries,-weight,-weight)
        end
    end
    faces = mesh.faces
    cells = mesh.cells
    count = maximum(cells)
    for cell in CartesianIndices(cells)
        id = cells[cell]
        if id==0
            continue
        end
        for axis in 1:3
            link(faces[2axis-1,id],faces[2axis,id],1.0)
            for cross_axis in 1:3
                if axis==cross_axis
                    continue
                end
                offset = Flow.unit_offset(cross_axis)
                next = get(cells,cell+offset,0)
                prev = get(cells,cell-offset,0)
                for slot in (2axis-1,2axis)
                    face = faces[slot,id]
                    if next>0
                        link(face,faces[slot,next],0.5)
                    else
                        # 벽과 입출구 접선 영속도까지의 거리는 반 칸이다.
                        link(face,0,1.0)
                    end
                    if prev==0
                        link(face,0,1.0)
                    end
                end
            end
        end
    end
    for i in 1:n
        push!(rows,i)
        push!(cols,i)
        push!(entries,diagonal[i])
    end
    viscous = sparse(rows,cols,entries,n,n)
    for cell in 1:count, slot in 1:6
        face = faces[slot,cell]
        if face>0
            push!(rows,face,n+cell)
            push!(cols,n+cell,face)
            sign = isodd(slot) ? 1.0 : -1.0
            push!(entries,sign,sign)
        end
    end
    saddle = sparse(rows,cols,entries,n+count,n+count)
    return (;viscous,saddle,factor=Heat.incomplete_cholesky(viscous))
end

# 대칭 부정정계 [A -Dᵀ; -D 0]. 압력 미지수는 pΔ/μ이고 모든 행의 단위는 m/s다.
# Paige–Saunders MINRES. IC(0) 속도 블록과 압력 질량 대각을 전처리로 쓴다.
function duct_minres(blocks,rhs,limit)
    n = size(blocks.viscous,1)
    M = blocks.saddle
    length_all = size(M,1)
    solution = zeros(length_all)
    residual = zeros(length_all)
    copyto!(residual,1,rhs,1,n)
    norm0 = norm(residual)
    if norm0==0
        return solution,0
    end
    previous = zeros(length_all)
    work = zeros(length_all)
    temp = zeros(n)
    result = similar(temp)
    function precondition!(target,input)
        copyto!(temp,1,input,1,n)
        Heat.apply_preconditioner!(result,blocks.factor,temp)
        copyto!(target,1,result,1,n)
        for i in n+1:length_all
            target[i] = input[i]
        end
    end
    z = similar(work)
    precondition!(z,residual)
    beta = sqrt(dot(residual,z))
    beta0 = beta
    oldbeta = 0.
    phi = beta
    cosine = -1.
    sine = 0.
    dbar = 0.
    epsilon = 0.
    w1 = zeros(length_all)
    w2 = zeros(length_all)
    direction = similar(w1)
    for iteration in 1:limit
        if !isfinite(beta) || beta<=0
            invalid("MINRES 수치 퇴화. 유로 연결과 경계를 확인하세요")
        end
        z ./= beta
        mul!(work,M,z)
        if iteration>1
            @. work -= (beta/oldbeta)*previous
        end
        alpha = dot(z,work)
        @. work -= (alpha/beta)*residual
        previous,residual,work = residual,work,previous
        precondition!(work,residual)
        oldbeta = beta
        beta = sqrt(max(dot(work,residual),0.))
        oldepsilon = epsilon
        delta = cosine*dbar+sine*alpha
        gbar = sine*dbar-cosine*alpha
        epsilon = sine*beta
        dbar = -cosine*beta
        gamma = hypot(gbar,beta)
        if gamma==0
            invalid("MINRES 특이계")
        end
        cosine = gbar/gamma
        sine = beta/gamma
        step = cosine*phi
        phi *= sine
        @. direction = (z-oldepsilon*w1-delta*w2)/gamma
        @. solution += step*direction
        w1,w2,direction = w2,direction,w1
        z,work = work,z
        if abs(phi)<=1e-12beta0
            mul!(work,M,solution)
            for i in 1:n
                work[i] -= rhs[i]
            end
            if norm(work)<=1e-9norm0
                return solution,iteration
            end
            invalid("MINRES 재계산 잔차 초과")
        end
    end
    invalid("MINRES 미수렴. 반복 한도 $limit, 전처리 상대 잔차 $(abs(phi)/beta0)")
end

# 대류항은 쌍별 반대칭 부분과 개방면의 운동 에너지 유출입으로 분리한다.
# i,j는 한 속도 성분의 두 면, flux는 그 사이 제어면을 통과하는 단위 면적당 체적 유량이다.
function transport_pair!(out,u,i,j,flux)
    if i>0 && j>0
        out[i] += flux*u[j]/2
        out[j] -= flux*u[i]/2
    end
end

function duct_transport(mesh,u)
    out = zeros(mesh.count)
    faces = mesh.faces
    cells = mesh.cells
    value(index) = index==0 ? 0.0 : u[index]
    for cell in CartesianIndices(cells)
        id = cells[cell]
        if id==0
            continue
        end
        for axis in 1:3
            lo = faces[2axis-1,id]
            hi = faces[2axis,id]
            transport_pair!(out,u,lo,hi,(value(lo)+value(hi))/2)
            for other_axis in 1:3
                if axis==other_axis
                    continue
                end
                next = get(cells,cell+Flow.unit_offset(other_axis),0)
                if next>0
                    flux = value(faces[2other_axis,id])/2
                    for slot in (2axis-1,2axis)
                        transport_pair!(out,u,faces[slot,id],faces[slot,next],flux)
                    end
                end
            end
        end
    end
    for (face,side,_) in mesh.ports
        out[face] += side*u[face]^2/2
    end
    return out
end

function port_flux(mesh,values,role)
    return mesh.grid.h^2*sum(side*values[face] for (face,side,port) in mesh.ports if port==role)
end

function duct_linear_response(mesh,config,blocks)
    dx = mesh.grid.h
    inlet = zeros(mesh.count)
    for (id,side,role) in mesh.ports
        if role==1
            inlet[id] = -side
        end
    end
    response,steps = duct_minres(blocks,inlet,config.limit)
    conductance = -port_flux(mesh,response,1)
    if !isfinite(conductance) || conductance<=0
        invalid("유로의 양의 전도도 또는 입출구 연결을 확인할 수 없습니다")
    end
    # 압력차면 압력 구동 크기를 유지하고 유량 조건이면 선형 응답으로 계수를 구한다.
    rate_control = config.drive=="flow_m3_s"
    scale = rate_control ? config.target/conductance : config.target*dx/config.mu
    x = scale.*response
    if config.inertia
        for outer in 1:config.outer
            if maximum(abs,view(x,1:mesh.count))*config.span/config.nu>1.
                invalid("관성 포함 저Re 범위 초과. 압력차 또는 유량을 낮추세요")
            end
            source = (-dx/config.nu).*duct_transport(mesh,x)
            correction,inner = duct_minres(blocks,source,config.limit)
            steps += inner
            if rate_control
                scale = (config.target+port_flux(mesh,correction,1))/conductance
            end
            next = scale.*response.+correction
            change = norm(next-x)/norm(next)
            x = next
            if change<=1e-10
                return (;x,scale,inlet,steps,outer,change)
            end
        end
        invalid("관성항 반복 미수렴. Picard 반복 상한 $(config.outer)")
    end
    return (;x,scale,inlet,steps,outer=0,change=0.)
end
