% 진동하는 강성 문제 BEAM을 MATLAB ode15s의 NDF와 BDF로 풀어 비교 기준을 만든다.
% 출처: Test Set for IVP Solvers release 2.4, src/problems/beam.f, report/beam.pdf.
% 결과는 benchmarks/data/ode15s_beam.csv에 쓴다.
%
% 탄성 보의 각도 theta(1..40)와 각속도 theta'(41..80)를 적분한다. 감쇠가 없어 고유값이 허수축 근처에 있다.
% scd는 문서의 규약대로 앞의 40개 성분(각도)의 상대 오차다.
%   scd   = -log10( max_{i<=40} |y_i - yref_i| / |yref_i| )
%   mescd = -log10( max_{i<=40} |y_i - yref_i| / (atol/rtol + |yref_i|) )
% 허용 오차 격자는 문서의 작업량-정밀도 그림과 같다: rtol = 10^-(4+m/4), m = 0..16, atol = rtol.
% 시간은 timeit의 중앙값 [s]이다. 출력 1개를 명시해 그래프 창이 열리지 않게 한다.

script_folder = fileparts(mfilename('fullpath'));
output_file = fullfile(script_folder, '..', 'data', 'ode15s_beam.csv');
file_id = fopen(output_file, 'w');
fprintf(file_id, 'problem,size,variant,rtol,atol,scd,mescd,nsteps,nfailed,nfevals,npds,ndecomps,nsolves,time_s\n');

neqn = 80;
y0 = zeros(neqn, 1);
yref = beam_reference();
for variant = ["ndf", "bdf"]
    for m = 0:16
        rtol = 10^(-(4 + m / 4));
        atol = rtol;
        options = odeset('RelTol', rtol, 'AbsTol', atol, 'BDF', char(ifelse(variant == "bdf", "on", "off")));
        solution = ode15s(@beam_rhs, [0, 5], y0, options);
        y_end = solution.y(:, end);
        error_abs = abs(y_end(1:40) - yref(1:40));
        scd = -log10(max(error_abs ./ abs(yref(1:40))));
        mescd = -log10(max(error_abs ./ (atol / rtol + abs(yref(1:40)))));
        elapsed_s = timeit(@() ode15s(@beam_rhs, [0, 5], y0, options), 1);
        s = solution.stats;
        fprintf(file_id, 'beam,80,%s,%.6e,%.6e,%.4f,%.4f,%d,%d,%d,%d,%d,%d,%.6e\n', ...
            variant, rtol, atol, scd, mescd, s.nsteps, s.nfailed, s.nfevals, s.npds, s.ndecomps, s.nsolves, elapsed_s);
    end
end
fclose(file_id);

info_file = fullfile(script_folder, '..', 'data', 'ode15s_beam_info.txt');
info_id = fopen(info_file, 'w');
fprintf(info_id, 'MATLAB version: %s\n', version);
fprintf(info_id, 'Computer: %s\n', computer);
fprintf(info_id, 'Date: %s\n', char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm')));
fprintf(info_id, 'Timing: timeit median, one output requested; numerical dense Jacobian\n');
fclose(info_id);
fprintf('MATLAB %s, wrote %s\n', version, output_file);

function value = ifelse(condition, when_true, when_false)
    if condition
        value = when_true;
    else
        value = when_false;
    end
end

function df = beam_rhs(t, th)
    % src/problems/beam.f의 feval을 그대로 옮긴 것이다.
    n = 40;
    nsq = n * n;
    nquatr = nsq * nsq;
    sth = zeros(n, 1);
    cth = zeros(n, 1);
    for i = 2:n
        thdiff = th(i) - th(i - 1);
        sth(i) = sin(thdiff);
        cth(i) = cos(thdiff);
    end
    v = zeros(n, 1);
    if t > 3.14159265358979324
        v(1) = (-3 * th(1) + th(2)) * nquatr;
        for i = 2:n-1
            v(i) = (th(i - 1) - 2 * th(i) + th(i + 1)) * nquatr;
        end
        v(n) = (th(n - 1) - th(n)) * nquatr;
    else
        fabs_value = 1.5 * sin(t) * sin(t);
        fx = -fabs_value;
        fy = fabs_value;
        v(1) = (-3 * th(1) + th(2)) * nquatr + nsq * (fy * cos(th(1)) - fx * sin(th(1)));
        for i = 2:n-1
            v(i) = (th(i - 1) - 2 * th(i) + th(i + 1)) * nquatr + nsq * (fy * cos(th(i)) - fx * sin(th(i)));
        end
        v(n) = (th(n - 1) - th(n)) * nquatr + nsq * (fy * cos(th(n)) - fx * sin(th(n)));
    end
    w = zeros(n, 1);
    w(1) = sth(2) * v(2);
    for i = 2:n-1
        w(i) = -sth(i) * v(i - 1) + sth(i + 1) * v(i + 1);
    end
    w(n) = -sth(n) * v(n - 1);
    for i = 1:n
        w(i) = w(i) + th(n + i) * th(n + i);
    end
    alpha = zeros(n, 1);
    beta = zeros(n, 1);
    alpha(1) = 1;
    for i = 2:n
        alpha(i) = 2;
        beta(i - 1) = -cth(i);
    end
    alpha(n) = 3;
    for i = n-1:-1:1
        q = beta(i) / alpha(i + 1);
        w(i) = w(i) - w(i + 1) * q;
        alpha(i) = alpha(i) - beta(i) * q;
    end
    w(1) = w(1) / alpha(1);
    for i = 2:n
        w(i) = (w(i) - beta(i - 1) * w(i - 1)) / alpha(i);
    end
    u = zeros(n, 1);
    u(1) = v(1) - cth(2) * v(2) + sth(2) * w(2);
    for i = 2:n-1
        u(i) = 2 * v(i) - cth(i) * v(i - 1) - cth(i + 1) * v(i + 1) - sth(i) * w(i - 1) + sth(i + 1) * w(i + 1);
    end
    u(n) = 3 * v(n) - cth(n) * v(n - 1) - sth(n) * w(n - 1);
    df = [th(n + 1:2 * n); u];
end

function yref = beam_reference()
    % src/problems/beam.f의 solut (RADAU, rtol = atol = h0 = 1.1e-18).
    yref = [ ...
        -0.5792366591285007e-002; -0.1695298550721735e-001; -0.2769103312973094e-001; -0.3800815655879158e-001; ...
        -0.4790616859743763e-001; -0.5738710435274594e-001; -0.6645327313454617e-001; -0.7510730581979037e-001; ...
        -0.8335219765414992e-001; -0.9119134654647947e-001; -0.9862858700132091e-001; -0.1056682200378002e+000; ...
        -0.1123150395409595e+000; -0.1185743552727245e+000; -0.1244520128755561e+000; -0.1299544113264161e+000; ...
        -0.1350885180610398e+000; -0.1398618819194422e+000; -0.1442826441015242e+000; -0.1483595472463012e+000; ...
        -0.1521019429001447e+000; -0.1555197978061129e+000; -0.1586236993420229e+000; -0.1614248603702127e+000; ...
        -0.1639351238193223e+000; -0.1661669673440852e+000; -0.1681335081778558e+000; -0.1698485080602243e+000; ...
        -0.1713263782440888e+000; -0.1725821847462537e+000; -0.1736316537975654e+000; -0.1744911773840049e+000; ...
        -0.1751778187863392e+000; -0.1757093178712902e+000; -0.1761040960228576e+000; -0.1763812607175549e+000; ...
        -0.1765606097564671e+000; -0.1766626352260565e+000; -0.1767085270807460e+000; -0.1767201761075488e+000; ...
         0.3747362681329794e-001;  0.1099117880217593e+000;  0.1798360474312799e+000;  0.2472427305442391e+000; ...
         0.3121293820596567e+000;  0.3744947377019500e+000;  0.4343386073492798e+000;  0.4916620354601748e+000; ...
         0.5464677854586807e+000;  0.5987609702624270e+000;  0.6485493611110740e+000;  0.6958435169132503e+000; ...
         0.7406572668520808e+000;  0.7830081747813241e+000;  0.8229176659201515e+000;  0.8604110305190560e+000; ...
         0.8955175502377805e+000;  0.9282708263127953e+000;  0.9587089334522034e+000;  0.9868747821728363e+000; ...
         0.1012816579961883e+001;  0.1036587736679858e+001;  0.1058246826481355e+001;  0.1077857811433353e+001; ...
         0.1095490222005369e+001;  0.1111219164294898e+001;  0.1125125269286501e+001;  0.1137294526609229e+001; ...
         0.1147818025153607e+001;  0.1156792132004482e+001;  0.1164318845130183e+001;  0.1170505992596124e+001; ...
         0.1175467424299550e+001;  0.1179323003228859e+001;  0.1182198586299667e+001;  0.1184226111223146e+001; ...
         0.1185543909805575e+001;  0.1186297084203716e+001;  0.1186637618908127e+001;  0.1186724615113034e+001];
end
