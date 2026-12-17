classdef TestFixsLibrary < matlab.unittest.TestCase
    % The FIXS library as built: tidy diagrams, a typed dialog, and the test vehicle's response.
    % Run: matlab -batch "addpath('CommonLib/matlab'); runtests('tests/Matlab')"

    methods (TestClassSetup)
        function loadLibrary(tc)
            root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
            tc.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, 'CommonLib', 'matlab')));
            load_system('FIXS');
            tc.addTeardown(@() close_system('FIXS', 0));
        end
    end

    methods (Test)
        function everyLineIsOrthogonalAndConnected(tc)
            lines = find_system('FIXS', 'FindAll', 'on', 'LookUnderMasks', 'all', ...
                'MatchFilter', @Simulink.match.allVariants, 'Type', 'line');
            tc.assertNotEmpty(lines);
            for h = lines'
                p = get_param(h, 'Points');
                d = diff(p, 1, 1);
                where = sprintf('line in %s', get_param(h, 'Parent'));
                tc.verifyTrue(all(d(:, 1) == 0 | d(:, 2) == 0), ['diagonal segment: ' where]);
                tc.verifyTrue(all(sum(abs(d), 2) >= 5), ['kink of a few pixels (ports not level): ' where]);
                tc.verifyNotEqual(get_param(h, 'SrcBlockHandle'), -1, ['no source: ' where]);
                tc.verifyTrue(all(get_param(h, 'DstBlockHandle') ~= -1), ['no destination: ' where]);
            end
        end

        function noBlocksOverlap(tc)
            systems = find_system('FIXS', 'LookUnderMasks', 'all', 'MatchFilter', @Simulink.match.allVariants, ...
                'BlockType', 'SubSystem');
            for s = systems'
                if ~strcmp(get_param(s{1}, 'LinkStatus'), 'none') && ~strcmp(get_param(s{1}, 'LinkStatus'), 'inactive')
                    continue;   % dSPACE library blocks: not ours to lay out
                end
                b = find_system(s{1}, 'SearchDepth', 1, 'LookUnderMasks', 'all', ...
                    'MatchFilter', @Simulink.match.allVariants);
                b = b(~strcmp(b, s{1}));
                r = cell2mat(get_param(b, 'Position'));
                for i = 1:numel(b)
                    for j = i + 1:numel(b)
                        hit = r(i, 1) < r(j, 3) && r(j, 1) < r(i, 3) && r(i, 2) < r(j, 4) && r(j, 2) < r(i, 4);
                        tc.verifyFalse(hit, sprintf('%s overlaps %s', b{i}, b{j}));
                    end
                end
            end
        end

        function dialogSaysWhatToEnter(tc)
            m = Simulink.Mask.get('FIXS/FIXS');
            tabs = m.getDialogControl('Tabs');
            tc.verifyEqual(arrayfun(@(c) c.Prompt, tabs.DialogControls, 'UniformOutput', false), ...
                {'Connection', 'Vehicles', 'Speed'});
            for p = m.Parameters
                if strcmp(p.Type, 'edit')
                    tc.verifyMatches(p.Prompt, '\[(text|number|whole number|4 whole numbers)', ...
                        ['no type hint: ' p.Name]);
                    tc.verifyNotEmpty(m.getDialogControl(p.Name).Tooltip, ['no tooltip: ' p.Name]);
                end
            end
            tc.verifyEmpty(m.getParameter('EgoSpeedSource'));
            tc.verifyEmpty(m.getParameter('EgoIdOverride'));
            for old = {'SpeedCommandMode', 'LookAheadTime', 'SmoothWindow', 'SpeedUpperBound'}
                tc.verifyEmpty(m.getParameter(old{1}), ['old speed setting still there: ' old{1}]);
            end
            tc.verifyEqual(m.getParameter('LeadTime').Value, '0');
        end

        function oldDialogIsReportedAsAStaleLibrary(tc)
            % An old library's dialog (here, without EgoOrder) must say so, not show ???.
            tc.verifyError(@() fixs.internal.maskInit('FIXS/FIXS', struct('ConfigFile', 'c.yaml', ...
                'EgoIdOverride', '')), 'FIXS:staleLibrary');
        end

        function badValuesAreRejected(tc)
            mdl = tc.scratchModel();
            add_block('FIXS/FIXS', [mdl '/FIXS']);
            tc.verifyError(@() set_param([mdl '/FIXS'], 'SampleTime', '-0.01'), ?MException);
            tc.verifyError(@() set_param([mdl '/FIXS'], 'StepSize', '[0.1 0.2]'), ?MException);
            tc.verifyError(@() set_param([mdl '/FIXS'], 'SampleTime', '0.03'), ?MException);   % does not divide 0.1
            tc.verifyError(@() set_param([mdl '/FIXS'], 'Color', '[255 0 0]'), ?MException);
            set_param([mdl '/FIXS'], 'SampleTime', '0.01');
            tc.verifyEqual(get_param([mdl '/FIXS'], 'SampleTime'), '0.01');
        end

        function egoOrderComesFromTheConfigAndIsGuarded(tc)
            dir = tempname;
            mkdir(dir);
            tc.addTeardown(@() rmdir(dir, 's'));
            writeConfig(fullfile(dir, 'c.yaml'), 'b, a');
            mdl = tc.scratchModel();
            save_system(mdl, fullfile(dir, [mdl '.slx']));
            blk = [mdl '/FIXS'];
            add_block('FIXS/FIXS', blk);
            set_param(blk, 'ConfigFile', 'c.yaml');
            tc.verifyEqual(get_param(blk, 'EgoOrder'), 'b, a');
            for k = 1:2   % one element per ego
                add_block('simulink/Sources/Constant', sprintf('%s/in%d', mdl, k), 'Value', 'zeros(2,1)');
                add_line(mdl, sprintf('in%d/1', k), sprintf('FIXS/%d', k));
            end
            set_param(mdl, 'SimulationCommand', 'update');

            writeConfig(fullfile(dir, 'c.yaml'), 'a, b');
            try
                set_param(mdl, 'SimulationCommand', 'update');
                tc.verifyFail('a reordered config must stop the model');
            catch e   % Simulink wraps the mask's own error
                tc.verifyEqual(e.cause{1}.identifier, 'FIXS:egoOrder');
            end
            fixs.internal.maskInit(blk, 'updateEgoOrder');   % the dialog's button
            delete(findall(0, 'Type', 'figure', 'Name', 'FIXS ego order'));
            tc.verifyEqual(get_param(blk, 'EgoOrder'), 'a, b');
            set_param(mdl, 'SimulationCommand', 'update');
        end

        function testVehicleLagReaches63PercentAtTheTimeConstant(tc)
            mdl = tc.scratchModel();
            set_param(mdl, 'SolverType', 'Fixed-step', 'FixedStep', '0.01', 'StopTime', '2');
            add_block('FIXS/FIXS Test Vehicle', [mdl '/tv'], 'TimeConstant', '0.5', 'SampleTime', '0.01');
            add_block('simulink/Sources/Constant', [mdl '/cmd'], 'Value', '10');
            add_block('simulink/Sources/Constant', [mdl '/acc'], 'Value', '0');
            add_block('simulink/Sinks/To Workspace', [mdl '/v'], 'VariableName', 'v', 'SaveFormat', 'Timeseries');
            add_block('simulink/Sinks/To Workspace', [mdl '/a'], 'VariableName', 'a', 'SaveFormat', 'Timeseries');
            add_line(mdl, 'cmd/1', 'tv/1'); add_line(mdl, 'acc/1', 'tv/2');
            add_line(mdl, 'tv/1', 'v/1'); add_line(mdl, 'tv/2', 'a/1');
            out = sim(mdl, 'ReturnWorkspaceOutputs', 'on');
            k = find(abs(out.v.Time - 0.5) < 1e-9, 1);
            tc.verifyEqual(out.v.Data(k), 10 * (1 - exp(-1)), 'RelTol', 0.03);
            tc.verifyEqual(out.a.Data(k), (10 - out.v.Data(k)) / 0.5, 'AbsTol', 1e-9);

            set_param([mdl '/tv'], 'Response', 'Ideal: speed equals the command');
            set_param([mdl '/acc'], 'Value', '1.5');
            out = sim(mdl, 'ReturnWorkspaceOutputs', 'on');
            tc.verifyEqual([out.v.Data(end) out.a.Data(end)], [10 1.5]);
        end

        function testVehicleWithFeedForwardTracksARampWithoutLag(tc)
            % speedCmd = 2 t with accelCmd = 2: the lag alone would trail by 2 x 0.5 = 1 m/s
            mdl = tc.scratchModel();
            set_param(mdl, 'SolverType', 'Fixed-step', 'FixedStep', '0.01', 'StopTime', '3');
            add_block('FIXS/FIXS Test Vehicle', [mdl '/tv'], 'TimeConstant', '0.5', 'SampleTime', '0.01');
            add_block('simulink/Sources/Ramp', [mdl '/cmd'], 'Slope', '2');
            add_block('simulink/Sources/Constant', [mdl '/acc'], 'Value', '2');
            add_block('simulink/Sinks/To Workspace', [mdl '/v'], 'VariableName', 'v', 'SaveFormat', 'Timeseries');
            add_block('simulink/Sinks/To Workspace', [mdl '/a'], 'VariableName', 'a', 'SaveFormat', 'Timeseries');
            add_line(mdl, 'cmd/1', 'tv/1'); add_line(mdl, 'acc/1', 'tv/2');
            add_line(mdl, 'tv/1', 'v/1'); add_line(mdl, 'tv/2', 'a/1');
            out = sim(mdl, 'ReturnWorkspaceOutputs', 'on');
            tc.verifyEqual(out.v.Data(end), 2 * out.v.Time(end), 'AbsTol', 0.05);
            tc.verifyEqual(out.a.Data(end), 2, 'AbsTol', 0.05);
        end
    end

    methods (Access = private)
        function mdl = scratchModel(tc)
            mdl = sprintf('fixs_lib_test_%d', randi(1e6));
            new_system(mdl);
            tc.addTeardown(@() close_system(mdl, 0));
        end
    end
end

function writeConfig(file, ids)
% Two egos by id, radius 0.
text = {'SimulationSetup:', '  VehicleMessageField: [id, speed, speedDesired]', 'XilSetup:', ...
    '  EnableXil: true', '  VehicleSubscription:', '  - type: ego', ...
    ['    attribute: {id: [' ids '], radius: [0, 0]}'], '    ip: [127.0.0.1]', '    port: [1]'};
fid = fopen(file, 'w');
fprintf(fid, '%s\n', text{:});
fclose(fid);
end
