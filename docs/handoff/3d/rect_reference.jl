# 직사각형의 완전 열발달 검산. FEM 격자나 속도장을 사용하지 않는다.
using LinearAlgebra, SparseArrays
function rectangular_velocity(x,y)
    a,b=.006,.004
    series=0.
    for n in 1:2:199
        v=n*pi/(2b)
        ratio=exp(v*(abs(x)-a))*(1+exp(-2v*abs(x)))/(1+exp(-2v*a))
        series+=(-1)^((n-1)÷2)*(1-ratio)*cos(v*y)/n^3
    end
    return 1000*16b^2/pi^3*series
end
function rectangle_reference(n)
    # 12 × 8 mm 유체, 14 × 10 mm 외곽, 0.16 Pa / 160 mm.
    nx,ny=14n,10n
    dx=.001/n
    id(i,j)=i+nx*(j-1)
    fluid(i,j)=n<i<=nx-n && n<j<=ny-n
    conductivity(i,j)=fluid(i,j) ? .3 : .6
    N=nx*ny
    outer=zeros(N)
    mass=zeros(N)
    contact=Tuple{Int,Int}[]
    rows,cols,vals=Int[],Int[],Float64[]
    for j in 1:ny,i in 1:nx
        c=id(i,j)
        if fluid(i,j)
            mass[c]=1000*4200*dx^2*rectangular_velocity((i-.5)*dx-.007,(j-.5)*dx-.005)
        end
        outer[c]=dx*((i==1 || i==nx)+(j==1 || j==ny))
        for (x,y) in ((i+1,j),(i,j+1))
            if x>nx || y>ny
                continue
            end
            b=id(x,y)
            coeff=2/(1/conductivity(i,j)+1/conductivity(x,y))
            append!(rows,(c,c,b,b))
            append!(cols,(c,b,c,b))
            append!(vals,(coeff,-coeff,-coeff,coeff))
            if fluid(i,j)!=fluid(x,y)
                push!(contact,fluid(i,j) ? (c,b) : (b,c))
            end
        end
    end
    A=sparse(rows,cols,vals,N,N)
    power=50sum(outer)
    source=50outer-mass*(power/sum(mass))
    fixed=falses(N)
    fixed[argmax(mass)]=true
    temp,_,_,_=F.duct_linear(A,source,fixed,1.,1e-10,500)
    temp.-=dot(temp,mass)/sum(mass)
    Ti=sum((.3temp[a]+.6temp[b])/.9 for (a,b) in contact)/length(contact)
    To=dot(outer,temp)/sum(outer)+50dx/(2*.6)
    transfer=sum((temp[b]-temp[a])*2/(1/.3+1/.6) for (a,b) in contact)
    return (;n,N,Nu=power*.0096/(.040*.3Ti),R=(To-Ti)/power,error=abs(transfer/power-1),Q=sum(mass)/4.2e6)
end
