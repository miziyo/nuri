function probe_dog()
model = 'probe_dog_ports';
if bdIsLoaded(model), close_system(model, 0); end
new_system(model);
load_system('sdl_lib');
blocks = {'sdl_lib/Clutches/Dog Clutch'};
for k = 1:numel(blocks)
    name = ['/D' num2str(k)];
    add_block(blocks{k}, [model name]);
    pc = get_param([model name], 'PortConnectivity');
    fprintf('%s\n', blocks{k});
    for j = 1:numel(pc), fprintf('  %s at [%g %g]\n', pc(j).Type, pc(j).Position(1), pc(j).Position(2)); end
    dp = get_param([model name], 'DialogParameters'); f = fieldnames(dp);
    for j = 1:numel(f)
        if ~endsWith(f{j}, '_conf'), fprintf('  %s = %s\n', f{j}, get_param([model name], f{j})); end
    end
end
close_system(model, 0);
end
