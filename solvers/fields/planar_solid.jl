# 3차원 Q2 형상, 잘린 요소 구적, 하중 및 구속 조립을 쓴다. 두께 방향 절점은 같은 면 내
# 변위로 묶고, 면 밖 변형률은 평면응력에서 국소적으로 소거하며 평면변형률에서는 0으로 둔다.
struct PlaneSolidResult
    domain::PlaneDomain
    model::Symbol
    problem::Solid.SolidProblem
    inplane_values_m::Vector{Float64}
    max_displacement_m::Float64
    relative_residual::Float64
    reaction_N::NTuple{2,Float64}
    external_N::NTuple{2,Float64}
    probes::Vector{Pair{String,NamedTuple}}
    decisions::NuriCore.DecisionLog
end

function inplane_vector(entry, key, scale=1.0)
    x, y = pair_values(required(entry,key),key)
    return (x*scale,y*scale,0.0)
end

function plane_supports(params,mesh,shape)
    supports = Solid.FixedSupport[]
    fixed = get(params,"fixed",Any[])
    if isempty(fixed)
        throw(ArgumentError("평면 구조 해석에 지지 조건이 필요합니다."))
    end
    specified = Set{Tuple{String,Int}}()
    for entry in fixed
        check_keys(entry,("face","components","displacement"),"fixed")
        name = required(entry,"face")
        wall_axis(name)
        face = Solid.face_quadrature(mesh,Solid.bounding_face(shape,name))
        components = Int[]
        for axis in get(entry,"components",["x","y"])
            if axis != "x" && axis != "y"
                throw(ArgumentError("평면 구조에서는 x, y 변위만 지정할 수 있습니다."))
            end
            index = axis == "x" ? 1 : 2
            if (name,index) in specified
                throw(ArgumentError("같은 변위 성분을 두 번 구속했습니다."))
            end
            push!(components,index)
            push!(specified,(name,index))
        end
        displacement = haskey(entry,"displacement") ? inplane_vector(entry,"displacement") : (0.,0.,0.)
        push!(supports,Solid.FixedSupport(face,components,displacement))
    end
    # 3차원 문제의 강체 운동 검사에서만 쓴다. 아래 사상에 z 변위 열이 없으므로 벌칙 항에서 사라진다.
    bottom = Solid.face_quadrature(mesh,Solid.bounding_face(shape,"z_min"))
    push!(supports,Solid.FixedSupport(bottom,[3],(0.,0.,0.)))
    return supports
end

function plane_loads(params,mesh,shape,domain)
    loads = Solid.SurfaceLoad[]
    for entry in get(params,"load",Any[])
        check_keys(entry,("face","force","traction","pressure"),"load")
        name = required(entry,"face")
        wall_axis(name)
        face = Solid.face_quadrature(mesh,Solid.bounding_face(shape,name))
        if count(key -> haskey(entry,key),("force","traction","pressure")) != 1
            throw(ArgumentError("면 하중은 force, traction, pressure 중 한 종류를 지정합니다."))
        end
        if haskey(entry,"force")
            # 실제 합력을 계산 두께에 맞춰 환산한다. 압력과 표면력은 단위 면적당 값이므로 그대로 쓴다.
            force = inplane_vector(entry,"force",domain.span_m/domain.thickness_m)
            push!(loads,Solid.surface_load_from_force(face,force))
        elseif haskey(entry,"traction")
            push!(loads,Solid.SurfaceLoad(face,inplane_vector(entry,"traction")))
        else
            pressure = finite_number(entry["pressure"],"pressure")
            push!(loads,Solid.surface_load_from_pressure(face,pressure))
        end
    end
    return loads
end

# u₃ = P u₂. 열은 같은 x, y를 가진 세 Q2 절점에 한 번씩 연결된다. z 변위 행은 0이다.
function inplane_map(mesh)
    coordinates = Solid.node_coordinates(mesh)
    layers = Dict{Tuple{Int,Int},Int}()
    rows = Int[]
    columns = Int[]
    node_ids = zeros(Int,mesh.node_count)
    for node in 1:mesh.node_count
        key = ntuple(i -> round(Int,2*(coordinates[node,i]-mesh.origin[i])/mesh.element_size_m),2)
        id = get!(layers,key,length(layers)+1)
        node_ids[node] = id
        for axis in 1:2
            push!(rows,3*(node-1)+axis)
            push!(columns,2*(id-1)+axis)
        end
    end
    mapping = sparse(rows,columns,ones(length(rows)),3*mesh.node_count,2*length(layers))
    return mapping,node_ids
end

# εzz=0이면 λ 그대로, σzz=0이면 εzz=−λ(εxx+εyy)/(λ+2μ)를 소거해 λ₂=2μλ/(λ+2μ)이다.
function planar_lame(material, model)
    lambda = material.lame_lambda_pa
    shear = material.shear_modulus_pa
    if model == :plane_stress
        return 2 * shear * lambda / (lambda + 2*shear)
    end
    return lambda
end

function plane_element_matrix!(stiffness,rule,lambda,shear)
    fill!(stiffness,0.0)
    slopes = zeros(9,2)
    for point in eachindex(rule.weights_m3)
        gradients = rule.shape_gradients[point]
        weight = rule.weights_m3[point]
        for axis in 1:2
            for node in 1:9
                slopes[node,axis] = gradients[node,axis] + gradients[node+9,axis] + gradients[node+18,axis]
            end
        end
        for trial in 1:9
            for test in 1:9
                product = slopes[trial,1]*slopes[test,1] + slopes[trial,2]*slopes[test,2]
                for j in 1:2
                    for i in 1:2
                        value = lambda * slopes[test,i] * slopes[trial,j] + shear * slopes[test,j] * slopes[trial,i]
                        if i == j
                            value += shear * product
                        end
                        stiffness[2*(test-1)+i,2*(trial-1)+j] += weight * value
                    end
                end
            end
        end
    end
    return stiffness
end

function plane_stiffness(problem, model, mapping, node_ids)
    mesh = problem.mesh
    rows = Int[]
    columns = Int[]
    values = Float64[]
    lambda = planar_lame(problem.material,model)
    shear = problem.material.shear_modulus_pa
    matrix = zeros(18,18)
    dofs = zeros(Int,18)
    for (position,element) in enumerate(mesh.active_elements)
        plane_element_matrix!(matrix,problem.rules[position],lambda,shear)
        nodes = Solid.element_nodes(mesh,element)
        for node in 1:9
            id = node_ids[nodes[node]]
            dofs[2*node-1] = 2*id-1
            dofs[2*node] = 2*id
        end
        for trial in 1:18
            for test in 1:18
                push!(rows,dofs[test])
                push!(columns,dofs[trial])
                push!(values,matrix[test,trial])
            end
        end
    end
    unknowns = size(mapping,2)
    return sparse(rows,columns,values,unknowns,unknowns)
end

"""
    solve_solid_plane(params)

정적 평면응력 또는 평면변형률 선형 탄성 ∇⋅σ + ρg = 0을 Q2 요소로 푼다.
힘 단위는 N, 압력·응력은 Pa, 변위는 m다. 모델 선택에는 면 밖 구속 상태가 필요하다.
"""
function solve_solid_plane(params)
    check_keys(params,("case","domain","geometry","material","mesh","fixed","load","body","analysis","probe"),"solid2d")
    log = NuriCore.DecisionLog()
    domain = plane_domain(params,log,:solid)
    analysis = required(params,"analysis")
    check_keys(analysis, ("model","penalty_factor"),"analysis")
    model_name = required(analysis,"model")
    if model_name ∉ ("plane_stress","plane_strain")
        throw(ArgumentError("analysis.model에 plane_stress 또는 plane_strain을 지정합니다."))
    end
    model = Symbol(model_name)
    push!(log,NuriCore.SettingDecision("analysis.model",model_name,:user,
        model == :plane_stress ? "면 밖 응력 σzz=0을 적용합니다." : "면 밖 변형률 εzz=0을 적용합니다."))
    shape = solid_profile(domain,get(get(params,"geometry",Dict()),"shapes",Any[]))
    material = required(params,"material")
    check_keys(material,("youngs_modulus","poisson_ratio","density"),"material")
    elastic = Solid.LinearElastic(positive_number(required(material,"youngs_modulus"),"youngs_modulus"),
        finite_number(required(material,"poisson_ratio"),"poisson_ratio");
        density_kg_m3=finite_number(get(material,"density",0.0),"density"))
    mesh = Solid.solid_mesh(shape,domain.h_m)
    supports = plane_supports(params,mesh,shape)
    loads = plane_loads(params,mesh,shape,domain)
    body = get(params,"body",Dict())
    check_keys(body,("gravity",),"body")
    gravity = haskey(body,"gravity") ? inplane_vector(body,"gravity") : (0.,0.,0.)
    penalty_factor = positive_number(get(analysis,"penalty_factor",1e4),"penalty_factor")
    problem = Solid.SolidProblem(mesh,elastic;supports=supports,loads=loads,gravity_m_s2=gravity,penalty_factor=penalty_factor)
    mapping, node_ids = inplane_map(mesh)
    stiffness = plane_stiffness(problem,model,mapping,node_ids)
    ratio = domain.thickness_m/domain.span_m
    penalty = mapping' * problem.penalty_stiffness * mapping
    support_force = mapping' * problem.penalty_force
    external = mapping' * problem.external_force
    system = stiffness + penalty
    rhs = support_force + external
    factor = Solid.factorize_stiffness(Solid.SkylineLDLT(),system)
    if Solid.negative_pivot_count(factor) > 0
        throw(ErrorException("평면 강성 행렬이 양의 정부호가 아닙니다."))
    end
    displacement = Solid.solve_factored(factor,rhs)
    reaction = support_force - penalty * displacement
    residual = norm(system*displacement-rhs)/max(norm(rhs),eps(Float64))
    if !all(isfinite,displacement) || !isfinite(residual)
        throw(ErrorException("평면 구조 풀이가 유한한 해를 얻지 못했습니다."))
    end
    applied_N = ntuple(i -> ratio * sum(view(external,i:2:length(external))),2)
    reaction_N = ntuple(i -> ratio * sum(view(reaction,i:2:length(reaction))),2)
    peak = maximum(hypot(displacement[i],displacement[i+1]) for i in 1:2:length(displacement))
    result = PlaneSolidResult(domain,model,problem,mapping*displacement,peak,residual,reaction_N,applied_N,
                              Pair{String,NamedTuple}[],log)
    for probe in get(params,"probe",Any[])
        check_keys(probe,("name","point"),"probe")
        state = structural_point(result,required(probe,"point"))
        push!(result.probes,String(required(probe,"name"))=>state)
    end
    return result
end

"""
    structural_point(result, xy)

표본점의 면 내 변위 (m), 3×3 변형률·응력 (Pa), von Mises 등가 응력 (Pa)을 계산한다.
평면응력은 σzz를 0으로 소거하고 평면변형률은 εzz가 0일 때의 σzz를 포함한다.
"""
function structural_point(result::PlaneSolidResult,xy)
    problem = result.problem
    point = interior_point(result.domain,problem.mesh.shape,xy)
    field = Solid.field_at(Solid.FieldLocator(problem),result.inplane_values_m,point;step_m=result.domain.h_m*1e-9)
    if field === nothing
        throw(ArgumentError("변위 표본을 담는 활성 요소를 찾을 수 없습니다."))
    end
    displacement,gradient = field
    strain = zeros(3,3)
    for i in 1:2
        for j in 1:2
            strain[i,j] = (gradient[i,j]+gradient[j,i])/2
        end
    end
    if result.model == :plane_stress
        lambda = problem.material.lame_lambda_pa
        shear = problem.material.shear_modulus_pa
        strain[3,3] = -lambda * (strain[1,1]+strain[2,2])/(lambda+2*shear)
    end
    stress = Solid.second_piola_stress(problem.material,strain)
    return (displacement_m=(displacement[1],displacement[2]),strain=strain,stress_Pa=stress,
            von_mises_Pa=Solid.von_mises_stress(stress))
end
