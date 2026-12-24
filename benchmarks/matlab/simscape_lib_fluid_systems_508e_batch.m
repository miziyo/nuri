function simscape_lib_fluid_systems_508e_batch(base, rows, csvfile)
% simscape_lib_fluid_systems_508e_batch  행마다 simscape_lib_fluid_systems_508e_probe를 돌리고 열 이름이 있는 CSV로 쓴다.
% base: simscape_lib_fluid_systems_508e_probe 입력 구조체의 공통 값. rows: 셀 배열 {tag, params, m, T, RH, stop, nuri_ma, e2p, over}.
% e2p: 2P 저장조 상태 {쪽1, 쪽2}, 쪽마다 {방식, 값} (2P가 아닌 쪽은 빈 값). in_e2p1, in_e2p2 열에 "방식 값"으로 적는다.
% sig 행이 있으면 in_sig1, in_sig2, ... 열에 PS 입력값을 적는다.
% params 열에는 "이름 값"을 공백으로 이어 쓴다. dp_side1_MPa = A1.p - B1.p, dp_side2_MPa = A2.p - B2.p.
logf = fopen([csvfile '.log'], 'w');
out = {};
for k = 1:size(rows, 1)
    c = base;
    c.params = rows{k, 2};
    c.m = rows{k, 3};
    c.T = rows{k, 4};
    c.RH = rows{k, 5};
    c.stop = rows{k, 6};
    if size(rows, 2) >= 8 && ~isempty(rows{k, 8})
        c.e2p = rows{k, 8};
    end
    if size(rows, 2) >= 9 && ~isempty(rows{k, 9})
        over = rows{k, 9};
        fo = fieldnames(over);
        for j = 1:numel(fo)
            c.(fo{j}) = over.(fo{j});
        end
    end
    if size(rows, 2) >= 7 && ~isempty(rows{k, 7})
        c.nuri_ma = rows{k, 7};
    end
    t0 = tic;
    try
        R = simscape_lib_fluid_systems_508e_probe(c);
        S = struct();
        S.row = k;
        S.tag = rows{k, 1};
        S.params = strjoin(c.params, ' ');
        S.ma_table = ternary(c.nuri_ma, 'nuri', 'simscape_default');
        S.in_m1 = c.m(1); S.in_m2 = c.m(2);
        S.in_pin1_MPa = c.p(1); S.in_pin2_MPa = c.p(2);
        S.in_dp1_MPa = c.dp(1); S.in_dp2_MPa = c.dp(2);
        S.in_T1_K = c.T(1); S.in_T2_K = c.T(2);
        S.in_RH1 = c.RH(1); S.in_RH2 = c.RH(2);
        if isfield(c, 'e2p')
            for j = 1:2
                e = c.e2p{j};
                if isempty(e)
                    S.(sprintf('in_e2p%d', j)) = '';
                else
                    S.(sprintf('in_e2p%d', j)) = sprintf('%s %.17g', e{1}, e{2});
                end
            end
        end
        fn = fieldnames(R);
        for j = 1:numel(fn)
            S.(fn{j}) = R.(fn{j});
        end
        if isfield(R, 'A1__p_MPa')
            S.dp_side1_MPa = R.A1__p_MPa - R.B1__p_MPa;
        end
        if isfield(R, 'A2__p_MPa')
            S.dp_side2_MPa = R.A2__p_MPa - R.B2__p_MPa;
        end
        out{end+1} = S; %#ok<AGROW>
        fr = fieldnames(R);
        ip = find(startsWith(fr, 'PS_') & ~endsWith(fr, '_drift_last10pct'), 1);
        fprintf(logf, 'row %d %s ok %.1f s %s %s=%.9g drift=%.3g\n', k, rows{k, 1}, toc(t0), R.stop_event, fr{ip}, R.(fr{ip}), R.([fr{ip} '_drift_last10pct']));
    catch e
        msg = e.message;
        for j = 1:numel(e.cause), msg = [msg ' | ' e.cause{j}.message]; end %#ok<AGROW>
        fprintf(logf, 'row %d %s FAILED %.1f s: %s\n', k, rows{k, 1}, toc(t0), msg(1:min(400, end)));
    end
end
fclose(logf);
% 열 합집합으로 표를 만든다 (행마다 잎 이름이 다를 수 있다).
names = {};
for k = 1:numel(out)
    names = union(names, fieldnames(out{k}), 'stable');
end
fid = fopen(csvfile, 'w');
fprintf(fid, '%s\n', strjoin(names, ','));
for k = 1:numel(out)
    cells = cell(1, numel(names));
    for j = 1:numel(names)
        if isfield(out{k}, names{j})
            v = out{k}.(names{j});
            if isnumeric(v) || islogical(v)
                cells{j} = num2str(double(v), 17);
            else
                cells{j} = char(v);
            end
        else
            cells{j} = '';
        end
    end
    fprintf(fid, '%s\n', strjoin(cells, ','));
end
fclose(fid);
end

function r = ternary(c, a, b)
if c
    r = a;
else
    r = b;
end
end
