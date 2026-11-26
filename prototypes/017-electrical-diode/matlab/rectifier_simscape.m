function out = rectifier_simscape(reltol)
% 시제품 017: 반파 정류기를 Simscape로 푼다 (network_probe.jl의 (E)와 같은 회로).
% 회로: AC 원천 5 sin(2 pi 50 t) V - 지수 다이오드(IS 1e-12 A, 방출 계수 N 1.8, 25 degC) - 출력 마디.
%       출력 마디 - 1 kOhm - 접지, 출력 마디 - 10 uF - 접지. 40 ms.
% 반환: out.t, out.uC (커패시터 전압 [V]), out.execution_s (순수 실행 시간)
model = 'rectifier_ss';
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('ee_lib');
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
add_block('fl_lib/Electrical/Electrical Elements/Electrical Reference', [model '/Ground']);
add_block('fl_lib/Electrical/Electrical Sources/AC Voltage Source', [model '/V'], 'amp', '5', 'shift', '0', 'frequency', '50');
diode_path = ['ee_lib/Semiconductors &' newline 'Converters/Diode'];
add_block(diode_path, [model '/D']);
set_param([model '/D'], 'ModelType', 'ee.enum.diode.modelType.exponential', ...
    'prmExp', 'ee.enum.diode.expParam.useIsN', 'IS', '1e-12', 'ec', '1.8', 'RS', '0');
add_block('fl_lib/Electrical/Electrical Elements/Resistor', [model '/R'], 'R', '1e3');
add_block('fl_lib/Electrical/Electrical Elements/Capacitor', [model '/C'], 'c', '10e-6', 'r', '0', ...
    'vc_specify', 'on', 'vc_priority', 'High', 'vc', '0');
h = @(name) get_param([model '/' name], 'PortHandles');
add_line(model, h('V').LConn(1), h('D').LConn(1));
add_line(model, h('D').RConn(1), h('R').LConn(1));
add_line(model, h('D').RConn(1), h('C').LConn(1));
add_line(model, h('R').RConn(1), h('Ground').LConn(1));
add_line(model, h('C').RConn(1), h('Ground').LConn(1));
add_line(model, h('V').RConn(1), h('Ground').LConn(1));
add_line(model, h('Solver').RConn(1), h('Ground').LConn(1));
set_param(model, 'StopTime', '40e-3', 'Solver', 'daessc', 'RelTol', num2str(reltol), ...
    'AbsTol', num2str(reltol * 1e-3), 'MaxStep', '1e-4', 'SimscapeLogType', 'all', ...
    'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', 'linspace(0, 40e-3, 4001)');
sim_out = sim(model);
out.execution_s = sim_out.SimulationMetadata.TimingInfo.ExecutionElapsedWallTime;
out.t = sim_out.simlog.C.vc.series.time;
out.uC = sim_out.simlog.C.vc.series.values;
close_system(model, 0);
end
