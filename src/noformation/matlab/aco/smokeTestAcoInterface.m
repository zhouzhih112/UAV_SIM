function smokeTestAcoInterface()
%SMOKETESTACOINTERFACE 不运行 ACO，只验证 8 机坐标转换和 JSON 导出。
cfg = aco_default_config();
cfg.publish_tcp = false;
cfg.export_excel = false;
cfg.export_json = true;
cfg.output_dir = tempname;

grid_starts = [6,6;6,7;6,5;5,7;5,6;5,5;4,6;4,7];
expected_world = [0,0;0,125;0,-125;-125,125;-125,0;-125,-125;-250,0;-250,125];
test_paths = cell(1, 8);
for i = 1:8
    test_paths{i} = [grid_starts(i,:), 1];
end

result = exportAndPublishAcoPaths(test_paths, cfg);
for i = 1:8
    actual = result.paths(i).waypoints(1,1:2);
    assert(isequal(actual, expected_world(i,:)), ...
        'UAV %d coordinate conversion mismatch.', i - 1);
end
assert(exist(result.json_file, 'file') == 2, 'JSON file was not created.');
decoded = jsondecode(fileread(result.json_file));
assert(numel(decoded.paths) == 8, 'JSON must contain eight UAV paths.');

fprintf('ACO interface smoke test passed for UAV0-UAV7.\n');
end
