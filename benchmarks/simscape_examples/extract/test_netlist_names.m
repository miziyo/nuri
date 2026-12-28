function test_netlist_names()
% 공백과 줄바꿈을 정리할 때 이름이 겹쳐도 신호를 섞지 않는다.
folder = tempname;
mkdir(folder);
remove = onCleanup(@() rmdir(folder, 's')); %#ok<NASGU>
[~, model] = fileparts(tempname);
model = matlab.lang.makeValidName(model);
new_system(model);
close_model = onCleanup(@() close_system(model, 0)); %#ok<NASGU>
labels = {' ', '  ', 'a   b', ['a' newline 'b'], 'a  b', 'unique'};
for i = 1:numel(labels)
    source = [model '/' labels{i}];
    target = sprintf('%s/out%d', model, i);
    add_block('built-in/Constant', source, 'Value', num2str(i));
    add_block('built-in/Terminator', target);
    output = get_param(source, 'PortHandles');
    input = get_param(target, 'PortHandles');
    add_line(model, output.Outport, input.Inport);
end
% 별칭 후보는 원래 있는 블록의 이름과도 달라야 한다.
for i = 1:12
    add_block('built-in/Ground', sprintf('%s/__nuri_%d', model, i));
end
[~, ~, ~, aliases] = netlist_example(model, folder);
path = fullfile(folder, [model '.netlist.txt']);
text = fileread(path, 'Encoding', 'UTF-8');
names = regexp(text, '(?m)^### ([^\r\n]+)', 'tokens');
assert(numel(names) == 2 * numel(labels) + 12);
assert(numel(unique([names{:}])) == numel(names));
assert(contains(text, ['### ' model '/unique' newline]));
assert(contains(text, ['### ' model '/__nuri_1' newline]));
for i = 1:numel(labels)
    pattern = sprintf('(?m)^([^\\r\\n]+):1 -> %s/out%d:1$', model, i);
    source = regexp(text, pattern, 'tokens', 'once');
    assert(~isempty(source));
    original = [model '/' labels{i}];
    if strcmp(labels{i}, 'unique')
        assert(~isKey(aliases, original));
        assert(strcmp(source{1}, original));
    else
        assert(strcmp(source{1}, aliases(original)));
    end
    header = ['### ' source{1} newline];
    body = extractAfter(text, header);
    body = extractBefore([body newline '### '], [newline '### ']);
    assert(contains(body, sprintf('  Value: %d', i)));
end
netlist_example(model, folder);
assert(strcmp(text, fileread(path, 'Encoding', 'UTF-8')));
end
