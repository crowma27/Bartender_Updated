%   main_program.m
%   Main program for the control of manipulators
%   Author: Luís Louro, luislouro@algoritmi.uminho.pt
%           Estela Bicho, estela.bicho@dei.uminho.pt
%   Copyright (C) 2026
%   2026/09/16
%--------------------------------------------------------------------------
% Before running this script, open the scenario in CoppeliaSim, e.g
% Do not run simulation!
%--------------------------------------------------------------------------

function main_program()
    colors = {'blue', 'green', 'red'}; % Ordem de recolha e de atribuicao aos apoios.
    targetSource = 'faixa'; % 'faixa': modelo da maquina | 'camera': discos roxos na imagem.
    robot_name = '/px100';

    cfg = getConfig();
    addProjectPaths();

    [sim_interface, error_sim] = simulator_interface();
    if error_sim == 1
        return;
    end

    cleanup = onCleanup(@()myCleanupFun(sim_interface));

    [robot_arm, error_man] = arm_interface(sim_interface, robot_name);
    if error_man == 1
        return;
    end

    sim_interface.start_simulation();
   
    sim_interface.step_simulation();

    [Links, MinPositionJoint, MaxPositionJoint] = robot_arm.get_RobotCharacteristics();
    robot = struct('arm', robot_arm, 'sim', sim_interface, 'links', Links, ...
        'minQ', MinPositionJoint, 'maxQ', MaxPositionJoint);

    %posicao inicial
    if robot_arm.set_joints(zeros(1, 4)) == 1
        return;
    end
    %abre a garra
    robot_arm.open_hand();
    %avanca a simulacao para dar tempo de abrir a garra
    for k = 1:cfg.stepsGripper
        sim_interface.step_simulation();
    end

    % A mesma imagem inicial serve para localizar os copos e os apoios.
    scene = runVisionCupsPX100(sim_interface, cfg.cupHeight, cfg.graspHeight);
    switch targetSource
        case 'faixa'
            % Calcula os alvos a partir da faixa azul e das medidas da maquina.
            scene.machine = detectMachinePX100(scene.image, sim_interface);
            targets = scene.machine.discos;
            fprintf('Alvos da maquina pela faixa azul [m], na base do PX100:\n');
            disp(array2table([scene.machine.torneiras, targets], ...
                'VariableNames', {'BotaoX','BotaoY','BotaoZ','DiscoX','DiscoY','DiscoZ'}));
        case 'camera'
            % Projeta os discos no seu plano para obter XY e fixa o Z dos alvos.
            targets = detectPurpleTargetsPX100(scene.image, cfg.supportTopZ);
            targets(:,3) = 0.036; % Altura dos alvos em metros.
        otherwise
            error('targetSource deve ser ''faixa'' ou ''camera''.');
    end
    detectedColors = {scene.cups.color};
    cupIndex = zeros(size(colors));
    for k = 1:numel(colors)
        match = find(strcmp(detectedColors, colors{k}));
        if numel(match) ~= 1
            error('Esperava um copo %s na imagem. Encontrei %d.', colors{k}, numel(match));
        end
        cupIndex(k) = match;
    end

    for k = 1:numel(colors)
        cup = scene.cups(cupIndex(k));
        fprintf('Copo %s: pega XYZ [%.3f %.3f %.3f] m -> apoio %d em XYZ [%.3f %.3f %.3f] m.\n', ...
            colors{k}, cup.graspTargetBase, k, targets(k,:));
        pickRedCupPX100(robot, cfg, cup, targets(k,:));
    end
end

function myCleanupFun(sim_interface)
    disp('stop simulation')
    sim_interface.terminate();
end

function addProjectPaths()
    root = fileparts(mfilename('fullpath'));
    addpath(root, fullfile(root, 'vision'), fullfile(root, 'kinematics'));
end
