function fit_lib_fluid_systems_hydraulic_fluid_h(output_file)
% 505c 공개 물성 함수의 관측값으로 1~99 °C 범위의 체비쇼프 다항식을 맞춘다.
% 생성 파일을 Julia에서만 읽는다. MATLAB 설치 폴더의 파일을 읽거나 복사하지 않는다.
if nargin < 1
    output_file = 'hydraulic_fluid_fit.jl';
end
props = sh_stockfluidproperties;
f = fopen(output_file,'w','n','UTF-8');
assert(f >= 0);
closer = onCleanup(@() fclose(f));
fprintf(f,'# 505c 1~99 °C 로그 동점도, 밀도, 체적 탄성 계수의 체비쇼프 계수.\n');
fprintf(f,'# fit_lib_fluid_systems_hydraulic_fluid_h.m에서 R2026a 물성 표본에 맞췄다.\n');
fprintf(f,'const HYDRAULIC_FLUID_COEFFICIENTS = (\n');
n = 48;
theta = pi*((1:n)-0.5)/n;
orders = [20 3 16];
peak = zeros(1,3);
for key = fieldnames(props)'
    name = key{1};
    fluid = props.(name);
    y = zeros(n,3);
    for k = 1:n
        [nu,rho,bulk] = fluid.prop(50+49*cos(theta(k)));
        y(k,:) = [log(nu),rho,bulk];
    end
    coeff = (2/n) * cos((0:n-1)'*theta)*y;
    coeff(1,:) = coeff(1,:)/2;
    fprintf(f,'    %s=(\n',name);
    for j = 1:3
        fprintf(f,'        (');
        for i = 1:orders(j)
            if i > 1 && mod(i-1,4) == 0
                fprintf(f,',\n            ');
            elseif i > 1
                fprintf(f,', ');
            end
            fprintf(f,'%.16e',coeff(i,j));
        end
        fprintf(f,'),\n');
        coeff(orders(j)+1:end,j) = 0;
    end
    fprintf(f,'    ),\n');
    for t = 1:0.25:99
        [nu,rho,bulk] = fluid.prop(t);
        fit = cos(acos((t-50)/49)*(0:n-1))*coeff;
        fit(1) = exp(fit(1));
        peak = max(peak,abs(fit./[nu rho bulk]-1));
    end
end
fprintf(f,')\n');
fprintf('fluids %d, samples %d, peak nu %.6g rho %.6g bulk %.6g\n', ...
    numel(fieldnames(props)),numel(fieldnames(props))*393,peak);
assert(all(peak < 1e-11));
end
