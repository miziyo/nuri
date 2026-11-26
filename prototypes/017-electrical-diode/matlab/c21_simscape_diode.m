function out = c21_simscape_diode(diode_kind, reltol, varargin)
% 시제품 017: ARGESIM C21 다이오드 RLC 회로를 Simscape로 만들고 푼다.
% 회로: AC 원천(u0 = -sin(2 pi f t), f = 150 kHz) - R1 = 1 kOhm - L = 25.3 uH - 마디 A.
%       마디 A - R2 = 20 Ohm - C = 100 nF - 접지.  마디 A - 다이오드(양극) - 접지(음극).
% diode_kind: 'pwl' (구간 선형, 이름-값 인자 Ron, Goff, Vf) 또는 'exp' (지수, Is = 1e-8 A, U_T = 26 mV).
% 반환: out.t, out.i (인덕터 전류 [A]), out.uC (커패시터 전압 [V]), out.elapsed_s (sim 호출 전체),
%       out.execution_s (순수 실행 시간, ExecutionElapsedWallTime), out.diode (블록 설정)
p = inputParser;
addParameter(p, 'Ron', 1e-6);
addParameter(p, 'Goff', 1e-12);
addParameter(p, 'Vf', 0);
addParameter(p, 'solver', 'daessc');
parse(p, varargin{:});
o = p.Results;

model = 'c21_diode_ss';
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('ee_lib');
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
add_block('fl_lib/Electrical/Electrical Elements/Electrical Reference', [model '/Ground']);
% sin(x + 180 deg) = -sin(x)
add_block('fl_lib/Electrical/Electrical Sources/AC Voltage Source', [model '/u0'], 'amp', '1', 'shift', '180', 'frequency', '0.15e6');
add_block('fl_lib/Electrical/Electrical Elements/Resistor', [model '/R1'], 'R', '1e3');
add_block('fl_lib/Electrical/Electrical Elements/Inductor', [model '/L'], 'l', '25.3e-6', 'r', '0', ...
    'i_L_specify', 'on', 'i_L_priority', 'High', 'i_L', '0');
add_block('fl_lib/Electrical/Electrical Elements/Resistor', [model '/R2'], 'R', '20');
add_block('fl_lib/Electrical/Electrical Elements/Capacitor', [model '/C'], 'c', '100e-9', 'r', '0', ...
    'vc_specify', 'on', 'vc_priority', 'High', 'vc', '0');
diode_path = ['ee_lib/Semiconductors &' newline 'Converters/Diode'];
add_block(diode_path, [model '/D']);
if strcmp(diode_kind, 'pwl')
    set_param([model '/D'], 'ModelType', 'ee.enum.diode.modelType.pwl', 'Vf', num2str(o.Vf, 17), ...
        'Ron', num2str(o.Ron, 17), 'Goff', num2str(o.Goff, 17));
else
    % V_T = k T / q, 측정 온도 25 degC에서 25.693 mV. U_T = 26 mV가 되도록 방출 계수 N을 정한다.
    vt = 1.380649e-23 * 298.15 / 1.602176634e-19;
    set_param([model '/D'], 'ModelType', 'ee.enum.diode.modelType.exponential', ...
        'prmExp', 'ee.enum.diode.expParam.useIsN', 'IS', '1e-8', 'ec', num2str(26e-3 / vt, 17), 'RS', '0');
end
h = @(name) get_param([model '/' name], 'PortHandles');
add_line(model, h('u0').LConn(1), h('R1').LConn(1));
add_line(model, h('R1').RConn(1), h('L').LConn(1));
add_line(model, h('L').RConn(1), h('R2').LConn(1));
add_line(model, h('R2').RConn(1), h('C').LConn(1));
add_line(model, h('C').RConn(1), h('Ground').LConn(1));
add_line(model, h('u0').RConn(1), h('Ground').LConn(1));
add_line(model, h('L').RConn(1), h('D').LConn(1));
add_line(model, h('D').RConn(1), h('Ground').LConn(1));
add_line(model, h('Solver').RConn(1), h('Ground').LConn(1));

set_param(model, 'StopTime', '500e-6', 'Solver', o.solver, 'RelTol', num2str(reltol), ...
    'AbsTol', num2str(reltol * 1e-3), 'MaxStep', '1e-6', 'SimscapeLogType', 'all', ...
    'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', 'linspace(0, 500e-6, 5001)');
tic;
sim_out = sim(model);
out.elapsed_s = toc;
out.execution_s = sim_out.SimulationMetadata.TimingInfo.ExecutionElapsedWallTime;
log = sim_out.simlog;
out.t = log.L.i_L.series.time;
out.i = log.L.i_L.series.values;
out.uC = log.C.vc.series.values;
out.diode = get_param([model '/D'], 'ModelType');
close_system(model, 0);
end
