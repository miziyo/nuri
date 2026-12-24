function R = simscape_lib_fluid_systems_508e_probe(c)
% simscape_lib_fluid_systems_508e_probe  508e 2상 열교환기 정상 상태 탐침.
% 508d 탐침을 본떴다. 쪽 매질은 'TL', 'MA', '2P', 'G' 중 하나다.
% 쪽마다: 입구 저장조 -> 유량원 (m) -> 블록 A ... B -> 출구 저장조 (p_in - dp).
% m < 0 이면 두 저장조 압력을 바꿔 B가 입구가 된다. 저장조와 유량원 면적은 100 m^2. 2P와 G 유량원은 일 없음 (power_spec none).
% 2P 저장조: 압력 지정, 에너지는 c.e2p{side} = {방식, 값}. 방식은 'Enthalpy' (kJ/kg), 'Quality' (1),
%   'Subcooling' (K), 'Superheating' (K), 'Temperature' (K, 단상만). 두 저장조가 같은 상태를 쓴다.
% G 저장조: 압력과 온도 지정 (Gas Properties 블록 없음 = Simscape 기본 공기, Nuri 공기와 같다).
% TL은 Nuri 물 표 (HXI_TLSET), MA는 Nuri 습공기 표 (HX8C_MASET, c.nuri_ma), 2P는 Nuri R-134a 표 (HX8E_2PSET).
% 유체 포트: 기본은 쪽 1 = L1 (A1), L2 (B1); 쪽 2 = R1 (A2), R2 (B2). c.portA, c.portB로 바꿀 수 있다
%   (Condenser Evaporator (2P-MA)는 A1 L1, B1 L3, A2 R1, B2 R3).
% 유체에 쓰지 않은 포트는 모두 PS 출력으로 보고 기록한다 (열 이름 PS_L3, PS_R2, ...와 마지막 10 % 구간의 변화, 평균, 최솟값, 최댓값).
% 2P 쪽은 A, B 포트 바깥에 유량 센서 (2P)를 두어 질량과 에너지 흐름을 기록한다 (portA1__..., portB2__...).
% 에너지 흐름 / 질량 유량이 포트를 지나는 엔탈피다 (포트 절점의 u는 저장조 쪽 상태라서 블록이 내보내는 엔탈피가 아니다).
% c 필드: blk, med, params, m, T, p, dp, RH, e2p, stop, nuri_ma, portA, portB, tol, area2p (2P 저장조·유량원 면적 [m^2]).
mdl = 'sl508e_m';
if ~isfield(c, 'portA') || isempty(c.portA)
    c.portA = {'L1', 'R1'};
end
if ~isfield(c, 'portB') || isempty(c.portB)
    c.portB = {'L2', 'R2'};
end
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl);
load_system(mdl);
add_block('nesl_utility/Solver Configuration', [mdl '/S']);
add_block(['SimscapeFluids_lib/Heat Exchangers/' c.blk], [mdl '/X'], c.params{:});
for side = 1:2
    s = num2str(side);
    m = c.m(side);
    pin = c.p(side);
    pout = c.p(side) - c.dp(side);
    if m >= 0
        pa = pin;
        pb = pout;
    else
        pa = pout;
        pb = pin;
    end
    med = c.med{side};
    tp = {'reservoir_temperature', num2str(c.T(side), 17), 'reservoir_temperature_unit', 'K'};
    pp = {'reservoir_pressure_unit', 'MPa'};
    if strcmp(med, 'TL')
        res = 'fl_lib/Thermal Liquid/Elements/Reservoir (TL)';
        frs = findlib('fl_lib/Thermal Liquid/Sources', 'Flow Rate Source');
        rp = [{'pressure_spec', 'foundation.enum.pressure_spec.specified', 'area', '100'}, tp];
        fa = {'area', '100'};
    elseif strcmp(med, 'MA')
        res = 'fl_lib/Moist Air/Elements/Reservoir (MA)';
        frs = findlib('fl_lib/Moist Air/Sources', 'Flow Rate Source');
        rp = [{'pressure_spec', 'foundation.enum.pressure_spec.specified', 'temperature_spec', 'foundation.enum.temperature_spec.specified', ...
            'humidity_spec', 'foundation.enum.HumiditySpec.RelativeHumidity', 'reservoir_RH', num2str(c.RH(side), 17), 'area_A', '100'}, tp];
        fa = {'area_A', '100', 'area_B', '100'};
    elseif strcmp(med, 'G')
        res = 'fl_lib/Gas/Elements/Reservoir (G)';
        frs = findlib('fl_lib/Gas/Sources', 'Flow Rate Source');
        rp = [{'pressure_spec', 'foundation.enum.pressure_spec.specified', 'area_A', '100'}, tp];
        fa = {'area_A', '100', 'area_B', '100', 'power_spec', 'foundation.enum.power_spec.none'};
    else
        res = 'fl_lib/Two-Phase Fluid/Elements/Reservoir (2P)';
        frs = findlib('fl_lib/Two-Phase Fluid/Sources', 'Flow Rate Source');
        e = c.e2p{side};
        % 2P 저장조와 유량원의 포트 면적: 기본 100 m^2, c.area2p가 있으면 그 값 [m^2].
        area2p = '100';
        if isfield(c, 'area2p') && ~isempty(c.area2p)
            area2p = num2str(c.area2p, 17);
        end
        rp = {'pressure_spec', 'foundation.enum.ReservoirPressureSpec2P.Specified', 'pressure_atmospheric', 'false', 'area_A', area2p, ...
            'energy_spec', ['foundation.enum.ReservoirEnergySpec2P.' e{1}]};
        switch e{1}
            case 'Enthalpy'
                rp = [rp, {'reservoir_enthalpy', num2str(e{2}, 17), 'reservoir_enthalpy_unit', 'kJ/kg'}];
            case 'Quality'
                rp = [rp, {'reservoir_quality', num2str(e{2}, 17)}];
            case 'Subcooling'
                rp = [rp, {'reservoir_subcooling', num2str(e{2}, 17), 'reservoir_subcooling_unit', 'K'}];
            case 'Superheating'
                rp = [rp, {'reservoir_superheating', num2str(e{2}, 17), 'reservoir_superheating_unit', 'K'}];
            case 'Temperature'
                rp = [rp, {'reservoir_temperature', num2str(e{2}, 17), 'reservoir_temperature_unit', 'K'}];
        end
        fa = {'area_A', area2p, 'area_B', area2p, 'power_spec', 'foundation.enum.power_spec.none'};
    end
    add_block(res, [mdl '/RA' s], rp{:}, 'reservoir_pressure', num2str(pa, 17), pp{:});
    add_block(res, [mdl '/RB' s], rp{:}, 'reservoir_pressure', num2str(pb, 17), pp{:});
    add_block(frs, [mdl '/F' s], 'source_type', 'foundation.enum.constant_controlled.constant', 'mass_flow', num2str(m, 17), 'mass_flow_unit', 'kg/s', fa{:});
    pconn(mdl, ['RA' s], 'L1', ['F' s], 'L1');
    if strcmp(med, '2P')
        % A 포트 앞에도 유량 센서 (2P)를 둔다 (열 이름 portA<쪽>__...).
        add_block(sprintf('fl_lib/Two-Phase Fluid/Sensors/Flow Rate Sensor\n(2P)'), [mdl '/SA' s]);
        pconn(mdl, ['F' s], 'R1', ['SA' s], 'L1');
        sensor_to(mdl, ['SA' s], 'X', c.portA{side});
    else
        pconn(mdl, ['F' s], 'R1', 'X', c.portA{side});
    end
    if strcmp(med, '2P')
        % 2P 쪽의 B 포트와 출구 저장조 사이에 유량 센서 (질량, 에너지 흐름)를 둔다. 포트 B의 절점 값은 저장조 상태라서
        % 블록이 내보내는 엔탈피는 센서의 에너지 흐름 / 질량 유량으로만 얻는다 (열 이름 portB<쪽>__...).
        add_block(sprintf('fl_lib/Two-Phase Fluid/Sensors/Flow Rate Sensor\n(2P)'), [mdl '/SB' s]);
        pconn(mdl, 'X', c.portB{side}, ['SB' s], 'L1');
        sensor_to(mdl, ['SB' s], ['RB' s], 'L1');
    else
        pconn(mdl, 'X', c.portB{side}, ['RB' s], 'L1');
    end
    if strcmp(med, 'TL')
        add_block('fl_lib/Thermal Liquid/Utilities/Thermal Liquid Settings (TL)', [mdl '/P' s], 'air_fraction', '0');
        tlset = evalin('base', 'HXI_TLSET');
        set_param([mdl '/P' s], tlset{:});
        pconn(mdl, ['P' s], 'R1', ['RA' s], 'L1');
    elseif strcmp(med, 'MA') && c.nuri_ma
        add_block(sprintf('fl_lib/Moist Air/Utilities/Moist Air Properties\n(MA)'), [mdl '/P' s]);
        maset = evalin('base', 'HX8C_MASET');
        set_param([mdl '/P' s], maset{:});
        pconn(mdl, ['P' s], 'R1', ['RA' s], 'L1');
    elseif strcmp(med, '2P')
        add_block('fl_lib/Two-Phase Fluid/Utilities/Two-Phase Fluid Properties (2P)', [mdl '/P' s]);
        twop = evalin('base', 'HX8E_2PSET');
        set_param([mdl '/P' s], twop{:});
        pconn(mdl, ['P' s], 'R1', ['RA' s], 'L1');
    end
end
pconn(mdl, 'RA1', 'L1', 'S', 'R1');
% 유체에 쓰지 않은 포트는 PS 출력이다.
ph = get_param([mdl '/X'], 'PortHandles');
used = [c.portA, c.portB];
outs = {};
for side = 'LR'
    if side == 'L'
        hs = ph.LConn;
    else
        hs = ph.RConn;
    end
    for k = 1:numel(hs)
        name = sprintf('%s%d', side, k);
        if ~ismember(name, used)
            outs{end+1} = name; %#ok<AGROW>
        end
    end
end
for k = 1:numel(outs)
    add_block('nesl_utility/PS-Simulink Converter', [mdl '/C' num2str(k)]);
    add_block('simulink/Sinks/To Workspace', [mdl '/W' num2str(k)], 'VariableName', sprintf('Y%d', k), 'SaveFormat', 'Array');
    pconn(mdl, 'X', outs{k}, ['C' num2str(k)], 'L1');
    add_line(mdl, sprintf('C%d/1', k), sprintf('W%d/1', k));
end
add_block('simulink/Sources/Clock', [mdl '/CK']);
add_block('simulink/Sinks/To Workspace', [mdl '/WT'], 'VariableName', 'TT', 'SaveFormat', 'Array');
add_line(mdl, 'CK/1', 'WT/1');
% 선택: c.tol = [RelTol AbsTol] (기본 1e-9, 1e-10).
tol = [1e-9 1e-10];
if isfield(c, 'tol') && ~isempty(c.tol)
    tol = c.tol;
end
set_param(mdl, 'StopTime', num2str(c.stop), 'SimscapeLogType', 'all', 'Solver', 'ode15s', 'RelTol', num2str(tol(1)), 'AbsTol', num2str(tol(2)));
out = sim(mdl, 'ReturnWorkspaceOutputs', 'on', 'TimeOut', 900);
R = struct();
R.stop_event = char(string(out.SimulationMetadata.ExecutionInfo.StopEvent));
R.stop_time = c.stop;
t = out.TT;
i9 = find(t >= 0.9 * c.stop, 1);
for k = 1:numel(outs)
    y = out.(sprintf('Y%d', k));
    R.(['PS_' outs{k}]) = y(end);
    R.(['PS_' outs{k} '_drift_last10pct']) = y(end) - y(i9);
    % 진동하는 행을 위해 마지막 10 % 구간의 시간 평균, 최솟값, 최댓값도 적는다 (사다리꼴 적분).
    window = i9:numel(t);
    R.(['PS_' outs{k} '_mean_last10pct']) = trapz(t(window), y(window)) / (t(end) - t(i9));
    R.(['PS_' outs{k} '_min_last10pct']) = min(y(window));
    R.(['PS_' outs{k} '_max_last10pct']) = max(y(window));
end
R = leaves(out.simlog.X, '', R);
for side = 1:2
    for end_name = {'A', 'B'}
        name = ['S' end_name{1} num2str(side)];
        if any(strcmp(out.simlog.childIds, name))
            R = leaves(out.simlog.(name), sprintf('port%s%d.', end_name{1}, side), R);
        end
    end
end
close_system(mdl, 0);
end

function R = leaves(nd, prefix, R)
ids = nd.childIds;
for i = 1:numel(ids)
    c = nd.(ids{i});
    name = [prefix ids{i}];
    if isempty(c.childIds)
        v = c.series.values;
        R.(matlab.lang.makeValidName([strrep(name, '.', '__') '_' c.series.unit])) = v(end);
    else
        R = leaves(c, [name '.'], R);
    end
end
end

function sensor_to(mdl, sensor, b, pb)
% 유량 센서 (2P)의 오른쪽 유체 포트를 찾아 b의 포트 pb에 잇는다 (오른쪽 포트 셋 가운데 둘은 PS 출력이다).
for k = 1:3
    try
        pconn(mdl, sensor, sprintf('R%d', k), b, pb);
        return
    catch
    end
end
error('유량 센서 (2P)의 유체 포트를 찾지 못했다.');
end

function p = findlib(folder, key)
b = find_system(folder, 'SearchDepth', 1, 'RegExp', 'on', 'Name', key);
p = b{1};
end

function pconn(mdl, a, pa, b, pb)
% 두 블록의 물리 포트를 잇는다. pa, pb는 'L1', 'R2' 같은 포트 이름이다.
ha = port_handle([mdl '/' a], pa);
hb = port_handle([mdl '/' b], pb);
add_line(mdl, ha, hb, 'autorouting', 'off');
end

function h = port_handle(blk, p)
ph = get_param(blk, 'PortHandles');
k = str2double(p(2:end));
if p(1) == 'L'
    h = ph.LConn(k);
else
    h = ph.RConn(k);
end
end
