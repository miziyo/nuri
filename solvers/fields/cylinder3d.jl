# 축대칭 Q1 등방 선형 열탄성. z는 기점에서 종점으로 가는 기하학적 축이다.
function cylinder_material(d)
    allowed(d,("young_Pa","poisson","expansion_per_K","reference_K","reference_Pa",
        "external_Pa","support","ends","radial_hint","relative_goal"))
    E = positive(d,"young_Pa")
    nu = number(d,"poisson")
    -0.9<nu<=0.45 || invalid("Q1 요소 재료 범위는 -0.9 < ν ≤ 0.45입니다")
    mat = Solid.LinearElastic(E,nu)
    alpha = number(d,"expansion_per_K")
    T0 = positive(d,"reference_K")
    pref,pe = number(d,"reference_Pa"),number(d,"external_Pa")
    min(pref,pe)>=0 || invalid("기준압력과 외압은 절대압 Pa로 지정하세요")
    support,ends = get(d,"support",nothing),get(d,"ends",nothing)
    support in ("free","fixed_start","fixed_both","axial_ends") || invalid("지지 조건을 확인하세요")
    ends in ("open","capped") || invalid("끝단은 open 또는 capped입니다")
    hint = frame_direction(get(d,"radial_hint",nothing),"radial_hint")
    goal = haskey(d,"relative_goal") ? positive(d,"relative_goal") : 0.02
    goal<=0.05 || invalid("구조 상대 변화 기준은 0 초과 0.05 이하입니다")
    return (;mat,alpha,T0,pref,pe,support,ends,hint,goal)
end

function cylinder_basis(r0,dr,dz,x,y)
    # x,y ∈ [0,1]. 공학 전단 γrz를 사용한다.
    N = [(1-x)*(1-y),x*(1-y),x*y,(1-x)*y]
    Nr = [y-1,1-y,y,-y]/dr
    Nz = [x-1,-x,x,1-x]/dz
    r = r0+x*dr
    B = zeros(4,8)
    for a in 1:4
        b = 2a
        B[1,b-1] = Nr[a]
        # 고리 체적 가중 반경 평균 P(ur/r) = ur(r중점)/r중점.
        # 축방향으로는 원래 보간을 유지한다. 다른 변형률은 완전 적분한다.
        B[2,b-1] = (a<=2 ? 1-y : y)/(2r0+dr)
        B[3,b] = Nz[a]
        B[4,b-1] = Nz[a]
        B[4,b] = Nr[a]
    end
    return (;N,B,r)
end

cylinder_vm(s) = Solid.von_mises_stress([s[1] 0. s[4]; 0. s[2] 0.; s[4] 0. s[3]])

# temp는 유체로부터 받은 고체 환대 셀 온도, piwall은 축 셀별 내벽 절대압이다.
function cylinder_level(a,b,L,temp,piwall,m)
    nr,nz = size(temp)
    length(piwall)==nz && nz>=2 && nr>=2 || invalid("전달 격자 불일치")
    dr,dz = (b-a)/nr,L/nz
    q = piwall .- m.pref
    po = m.pe-m.pref
    # 완전발달 선형 압력을 각 축 셀의 중점에서 양 끝으로 복원한다.
    slope = (last(q)-first(q))/(nz-1)
    pt = [first(q)-slope/2,last(q)+slope/2]
    caps = m.ends=="capped" ? π.*(pt.*a^2 .- po*b^2) : zeros(2)
    if m.support=="free" && caps[1]!=caps[2]
        invalid("자유 관의 양 끝 축력이 평형이 아닙니다. 지지를 명시하거나 open을 선택하세요")
    end
    g = m.mat.shear_modulus_pa
    λ = m.mat.lame_lambda_pa
    D = [λ+2g λ λ 0.; λ λ+2g λ 0.; λ λ λ+2g 0.; 0. 0. 0. g]
    n = (nr+1)*(nz+1)
    node(i,j) = i+(nr+1)*(j-1)
    function dofs(i,j)
        k = 2node(i,j)
        t = k+2(nr+1)
        [k-1,k,k+1,k+2,t+1,t+2,t-1,t]
    end
    gauss = ((1-inv(sqrt(3.)))/2,(1+inv(sqrt(3.)))/2)
    gp = [[cylinder_basis(a+(i-1)*dr,dr,dz,x,y) for x in gauss for y in gauss] for i in 1:nr]
    center = [cylinder_basis(a+(i-1)*dr,dr,dz,.5,.5) for i in 1:nr]
    thermal(i,j) = (m.alpha*(temp[i,j]-m.T0)).*[1.,1.,1.,0.]
    Irow,Jcol,V = Int[],Int[],Float64[]
    mech,heat = zeros(2n),zeros(2n)
    for i in 1:nr
        ke,fe = zeros(8,8),zeros(8,4)
        for t in gp[i]
            wt = 2π*t.r*dr*dz/4
            fe .+= wt*(t.B'*D)
            ke .+= wt*(t.B'*D*t.B)
        end
        for j in 1:nz
            ids = dofs(i,j)
            for l in 1:8, k in 1:8
                push!(Irow,ids[k]); push!(Jcol,ids[l]); push!(V,ke[k,l])
            end
            heat[ids] .+= fe*thermal(i,j)
        end
    end
    K = sparse(Irow,Jcol,V,2n,2n)
    for j in 1:nz, y in gauss, (i,r,p) in ((1,a,q[j]+slope*(y-.5)),(nr+1,b,-po))
        for (k,h) in ((j,1-y),(j+1,y))
            mech[2node(i,k)-1] += π*r*dz*p*h
        end
    end
    for (j,Fz) in ((1,-caps[1]),(nz+1,caps[2])), i in 1:nr, x in gauss
        r = a+(i-1+x)*dr
        for (k,h) in ((i,1-x),(i+1,x))
            mech[2node(k,j)] += Fz*r*dr*h/(b^2-a^2)
        end
    end
    fixed = falses(2n)
    if m.support=="free"
        fixed[2] = true  # 오직 축 병진의 기준을 정한다.
    else
        for j in (m.support=="fixed_start" ? (1,) : (1,nz+1)), i in 1:nr+1
            k = 2node(i,j)
            fixed[k] = true
            if m.support!="axial_ends"
                fixed[k-1] = true
            end
        end
    end
    free = findall(!,fixed)
    fac = cholesky(Symmetric(K[free,free]))
    loads = hcat(mech,heat,mech+heat)
    U = zeros(2n,3)
    U[free,:] = fac\loads[free,:]
    u = U[:,3]
    reaction = K*u-loads[:,3]
    residual = norm(reaction[free],Inf)
    reaction[free] .= 0.
    stress = zeros(4,nr,nz)
    strain = similar(stress)
    vm = zeros(nr,nz)
    meanstress = zeros(4)
    elastic = hoop = thermalwork = peakstrain = stressadd = 0.
    for j in 1:nz, i in 1:nr
        ids = dofs(i,j)
        e0 = thermal(i,j)
        e = center[i].B*u[ids]
        s = D*(e-e0)
        stress[:,i,j] = s
        strain[:,i,j] = e
        vm[i,j] = cylinder_vm(s)
        stressadd = max(stressadd,norm(s-D*(center[i].B*U[ids,1])-D*(center[i].B*U[ids,2]-e0)))
        for t in gp[i]
            wt = 2π*t.r*dr*dz/4
            total = t.B*u[ids]
            el = total-e0
            σ = D*el
            elastic += wt*dot(el,σ)/2
            thermalwork += wt*dot(σ,e0)
            hoop += wt*σ[2]/center[i].r
            meanstress .+= wt*σ
            peakstrain = max(peakstrain,norm(total),norm(el),norm(e0))
        end
    end
    peakstrain<=0.02 || invalid("변형률이 소변형 적용 상한 0.02를 초과했습니다")
    meanstress ./= π*(b^2-a^2)*L
    axial = [sum(reaction[2node(i,j)] for i in 1:nr+1) for j in (1,nz+1)]
    ring = [sum(reaction[2node(i,j)-1] for i in 1:nr+1) for j in (1,nz+1)]
    axial_error = sum(axial)+caps[2]-caps[1]
    radial_load = 2π*L*(a*sum(q)/nz-b*po)
    radial_error = radial_load+sum(ring)-hoop
    force_scale = max(norm(mech,1),norm(heat,1),1e-10)
    work = dot(u,mech)
    energy_error = 2elastic+thermalwork-work
    scale = max(abs(work),abs(thermalwork),2elastic,abs(dot(u,heat)),1e-20)
    uadd = norm(u-U[:,1]-U[:,2])/max(norm(U),1e-30)
    all(isfinite,u) && max(abs(axial_error),abs(radial_error),residual)<=1e-7force_scale &&
        abs(energy_error)<=1e-7scale && uadd<=1e-7 || invalid("구조 평형·에너지 적분 또는 중첩 검사 미달")
    ur = reshape(u[1:2:end],nr+1,nz+1)
    uz = reshape(u[2:2:end],nr+1,nz+1)
    meanur = sum(ur[end,1:end-1]+ur[end,2:end])/(2nz)
    elong = sum(uz[:,end]-uz[:,1])/(nr+1)
    row = Dict{String,Any}("nr"=>nr,"nz"=>nz,"dofs"=>2n,"mean_outer_ur_m"=>meanur,"extension_m"=>elong,
        "mean_stress_Pa"=>meanstress,"sample_peak_vm_Pa"=>maximum(vm),"peak_certified"=>false,
        "max_strain_norm"=>peakstrain,"end_pressure_relative_Pa"=>pt,"external_relative_Pa"=>po,
        "end_load_N"=>[-caps[1],caps[2]],"support_axial_N"=>m.support=="free" ? zeros(2) : axial,
        "gauge_residual_N"=>m.support=="free" ? axial[1] : 0.,"support_radial_generalized_N"=>ring,
        "net_axial_N"=>axial_error,"radial_virtual_residual_N"=>radial_error,"free_residual_N"=>residual,
        "strain_energy_J"=>elastic,"thermal_stress_integral_J"=>thermalwork,"pressure_work_J"=>work,
        "energy_residual_J"=>energy_error,"energy_relative"=>abs(energy_error)/scale,
        "force_scale_N"=>force_scale,"superposition_relative"=>uadd,"stress_add_error_Pa"=>stressadd)
    return (;row,ur,uz,vm,stress,strain,temp,piwall,reaction,dr,dz,nr,nz)
end

function cylinder_coupling(sol,m)
    c = sol.c
    er = m.hint-c.axis*dot(c.axis,m.hint)
    norm(er)>1e-6 || invalid("radial_hint는 관축과 평행할 수 없습니다")
    er = normalize(er)
    isempty(sol.unmet) || return nothing
    levels = map(sol.levels) do level
        idx = c.dp>0 ? (1:level.nz) : (level.nz:-1:1)
        cylinder_level(c.R,c.B,c.L,level.T[level.nf+1:end,idx],level.p[idx],m)
    end
    rows = [l.row for l in levels]
    metrics = Dict{String,Any}[]
    unmet = String[]
    for (key,floor) in (("mean_outer_ur_m",1e-12),("extension_m",1e-12),("mean_stress_Pa",1.0),
                        ("strain_energy_J",1e-12),("support_axial_N",1e-6))
        v = [r[key] for r in rows]
        diff1,diff2 = norm(v[2]-v[1]),norm(v[3]-v[2])
        limit = max(floor,m.goal*norm(v[3]))
        ok = diff2<=limit && diff2<=max(diff1,floor)
        push!(metrics,Dict("quantity"=>key,"change"=>diff2,"previous"=>diff1,"limit"=>limit,"stable"=>ok))
        ok || push!(unmet,"$key 변화 $diff2, 한계 $limit, 이전 $diff1")
    end
    checks = Dict{String,Any}("state"=>isempty(unmet) ? "observables_stable" : "refinement_required",
        "peak_certified"=>false,"levels"=>rows,"metrics"=>metrics,"unmet"=>unmet,
        "axis"=>c.axis,"reference_radius_direction"=>er,"circumferential_direction"=>cross(c.axis,er),
        "stress_order"=>"rr, hoop, zz, rz","end_order"=>"start, end","origin_m"=>c.origin)
    return (;checks,levels,m,er,unmet)
end
