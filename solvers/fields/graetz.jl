# 일정 벽 열유속을 받는 정상 관로의 열 입구 문제. s는 실제 유입단부터의 거리다.
function graetz_input(table,f)
    allowed(table,("conductivity_W_mK","capacity_J_kgK","inlet_K","inward_W_m2"))
    k = positive(table,"conductivity_W_mK")
    cp = positive(table,"capacity_J_kgK")
    tin = positive(table,"inlet_K")
    flux = number(table,"inward_W_m2")
    if !(1e-6<=k<=1e4 && 1<=cp<=1e6 && 1<=tin<=5000 && 1e-6<=abs(flux)<=1e7)
        invalid("열전도율·비열·유입 절대온도·벽 열유속 범위를 확인하세요")
    end
    return (;k,cp,tin,flux)
end

function graetz_matrices(sol,g,f,h)
    mesh = sol.mesh
    count = length(mesh.points)
    mass = zeros(count)
    wall = zeros(count)
    rows,cols,vals = Int[],Int[],Float64[]
    for (id,t) in pairs(mesh.cells)
        area,grad = profile_gradient(mesh.points,t)
        for i in 1:3, j in 1:3
            push!(rows,t[i])
            push!(cols,t[j])
            push!(vals,area*h.k*dot(grad[i],grad[j]))
        end
        # ∫ρ cp |u| Nᵢ dA. 축을 실제 흐름과 맞추고 이차 유속을 그대로 적분한다.
        ids = sol.sys.elements[id]
        vel = map(i->sign(f.value)*sol.u[i],ids)
        for (a,b,weight) in Heat.TRIANGLE_RULE, m in 1:3
            l = ntuple(i->i==m ? a : b,3)
            speed = sum(vel[i]*l[i]*(2l[i]-1) for i in 1:3)
            speed += 4*(vel[4]*l[1]*l[2]+vel[5]*l[2]*l[3]+vel[6]*l[3]*l[1])
            for i in 1:3
                mass[t[i]] += f.rho*h.cp*area*weight*speed*l[i]
            end
        end
    end
    for (n,(i,j)) in pairs(mesh.wall)
        wall[i] += sol.lengths[n]/2
        wall[j] += sol.lengths[n]/2
    end
    rate = f.rho*h.cp*abs(sol.row["flow_m3_s"])
    if minimum(mass)<=0 || abs(sum(mass)/rate-1)>1e-9 || abs(sum(wall)/g.perimeter-1)>1e-9
        invalid("이류 열용량 또는 벽 길이 적분 실패")
    end
    return sparse(rows,cols,vals,count,count),mass,wall,rate
end

function graetz(sol,g,f,h,steps)
    pe = sol.row["Re"]*f.mu*h.cp/h.k
    if !(100<=pe<=1.e5)
        invalid("축 전도를 생략한 열 모델은 100 ≤ Pe ≤ 100000 범위입니다")
    end
    K,mass,wall,rate = graetz_matrices(sol,g,f,h)
    source = h.flux.*wall
    slope = h.flux*g.perimeter/rate
    if !(1.e-7<=abs(slope*g.L)<=1000.)
        invalid("열유속 또는 유량을 확인하세요. 혼합 온도 변화 범위 초과")
    end
    # 완전 열발달 별도 검산. 상수 자유도 하나를 고정한 뒤 혼합 평균을 0으로 이동한다.
    fixed = falses(length(wall))
    fixed[argmax(mass)] = true
    rhs = source.-slope.*mass
    shape,_,_,_ = duct_linear(K,rhs,fixed,1.,1e-10,500)
    shape .-= dot(shape,mass)/sum(mass)
    steady_error = norm(K*shape-rhs)/norm(rhs)
    delta = dot(shape,wall)/g.perimeter
    nu = h.flux*g.diameter/(h.k*delta)
    if !(nu>0 && isfinite(nu)) || steady_error>1.e-8
        invalid("완전 열발달 단면 잔차 또는 열전달계수 오류")
    end
    # 축방향 후진 오일러. 유입 온도를 빼고 풀어 온도 기준의 영향을 줄인다.
    step = g.L/steps
    advection = mass./step
    matrix = K+spdiagm(0=>advection)
    pre = Heat.incomplete_cholesky(matrix)
    temp = zeros(length(mass))
    history = NTuple{6,Float64}[]
    worst = worst_linear = 0.
    iterations = 0
    for i in 1:steps
        load = advection.*temp.+source
        temp,stats = Heat.solve_spd(matrix,load;preconditioner=pre,x0=temp,tolerance=1e-11,max_iterations=500)
        iterations += stats.iterations
        worst_linear = max(worst_linear,norm(matrix*temp-load)/norm(load))
        bulk = dot(mass,temp)/sum(mass)
        tw = dot(wall,temp)/g.perimeter
        supplied = h.flux*g.perimeter*(i*step)
        gain = bulk*rate
        worst = max(worst,abs(gain-supplied)/abs(supplied))
        local_nu = h.flux*g.diameter/(h.k*(tw-bulk))
        if !isfinite(local_nu) || local_nu<=0 || minimum(temp)+h.tin<=0
            invalid("열 입구 온도 또는 열전달계수 오류")
        end
        push!(history,(i*step,h.tin+bulk,h.tin+tw,local_nu,supplied,gain))
    end
    if worst>1e-8 || worst_linear>1e-10
        invalid("열수지 또는 열 선형계 미수렴. 열수지 상대오차 $worst")
    end
    _,bulk,tw,outnu,supply,gain = last(history)
    row = Dict{String,Any}("steps"=>steps,"Pe"=>pe,"inlet_K"=>h.tin,"bulk_out_K"=>bulk,
        "wall_mean_out_K"=>tw,"Nu_out"=>outnu,"Nu_developed"=>nu,"heat_input_W"=>supply,
        "enthalpy_change_W"=>gain,"max_balance_relative"=>worst,"developed_relative"=>steady_error,
        "max_linear_relative"=>worst_linear,"iterations"=>iterations,"mean_slope_K_m"=>slope)
    return (;row,history,outlet=temp.+h.tin,shape,mass,wall)
end

function graetz_stable(levels)
    for key in ("Nu_developed","Nu_out")
        vals = [r["thermal"][key] for r in levels]
        change = abs.(diff(vals))./last(vals)
        if change[2]>.02 || change[2]>max(change[1],1e-9)
            return false
        end
    end
    return true
end
