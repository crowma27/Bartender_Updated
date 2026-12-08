function pickRedCupPX100(robot, cfg, cup, support)
% A mesma sequencia serve para qualquer cor. Os pontos estao na base do PX100.
    home = robot.arm.get_joints();
    grasp = cup.graspTargetBase;
    direction = atan2(grasp(2), grasp(1));
    grasp = grasp + cfg.graspLateralOffset * [-sin(direction), cos(direction), 0];
    clearance = [0 0 cfg.approachClearance];

    % Calcula as trajetorias antes de fechar a garra. Cada linha e um alvo XYZ.
    pickPath = linearPath(grasp + clearance, grasp, cfg.descentSegments);
    direction = atan2(grasp(2), grasp(1));
    advance = cfg.graspAdvance * [cos(direction), sin(direction), 0];
    descent = pickPath - advance; % desce atras do centro, com a garra aberta
    entry = linearPath(descent(end,:), grasp, 4);
    drop = support + [0 0 cfg.graspHeight];
    % Mantem o fundo pelo menos 1 mm acima do disco durante a entrada.
    bottomZ = max(cfg.dropCupBottomZ, support(3) + 0.001);
    release = [support(1:2), bottomZ + cfg.graspHeight];
    inFront = [-cfg.dropApproachRecess 0 0]; % A frente da maquina fica no sentido -X.
    dropPath = linearPath(drop + clearance + inFront, release + inFront, cfg.descentSegments);
    dropEntry = linearPath(dropPath(end,:), release, cfg.approachSegments);
    % Recua pelo eixo da garra aberta para os dedos nao varrerem o copo.
    releaseWaist = atan2(release(2), release(1));
    retreatEnd = release - cfg.dropApproachRecess * [cos(releaseWaist), sin(releaseWaist), 0];
    riseEnd = [retreatEnd(1:2), dropPath(1,3)];
    retreat = linearPath(release, retreatEnd, cfg.approachSegments);
    rise = linearPath(retreatEnd, riseEnd, cfg.descentSegments);
    transfer = linearPath(pickPath(1,:), dropPath(1,:), cfg.approachSegments);
    if min(hypot(transfer(:,1), transfer(:,2))) <= cfg.wristToFingerCenter + cfg.graspRecess
        % Contorna a base quando a reta passa demasiado perto do eixo de rotacao.
        ends = transfer([1 end],:);
        polarEnds = [hypot(ends(:,1), ends(:,2)), atan2(ends(:,2), ends(:,1)), ends(:,3)];
        route = linearPath(polarEnds(1,:), polarEnds(2,:), cfg.approachSegments);
        transfer(2:end-1,1:2) = route(2:end-1,1) .* ...
            [cos(route(2:end-1,2)), sin(route(2:end-1,2))];
    end

    % Escolhe um unico recuo para toda a viagem antes de mover o braco.
    offsets = unique([cfg.graspRecess:-0.001:0, 0], 'stable');
    for offset = offsets
        cfg.wristToGraspPoint = cfg.wristToFingerCenter + offset - cfg.graspAdvance; % distancia ao ponto de pega ao longo da garra
        try
            descentQ = solveJointPath(robot, cfg, descent);
            entryQ = solveJointPath(robot, cfg, entry);
            pickQ = solveJointPath(robot, cfg, pickPath);
            dropQ = solveJointPath(robot, cfg, dropPath);
            dropEntryQ = solveJointPath(robot, cfg, dropEntry);
            transferQ = solveJointPath(robot, cfg, transfer);
            retreatQ = solveJointPath(robot, cfg, retreat);
            riseQ = solveJointPath(robot, cfg, rise);
            break
        catch err
            if ~strcmp(err.identifier,'PX100:JointLimit') || offset == 0
                rethrow(err);
            end
        end
    end

    precise = cfg;
    precise.positionTolerance = min(cfg.positionTolerance, 0.0005);
    dropCfg = cfg;
    dropCfg.positionTolerance = cfg.dropPositionTolerance;
    state = 'APROXIMAR';
    while true
        fprintf('%s | %s\n', cup.color, state);
        switch state
            case 'APROXIMAR'
                moveJointsLinear(robot, home, descentQ(1,:), ...
                    cfg.approachSegments, cfg.stepsPerApproachPoint);
                waitUntilReached(robot, cfg, descent(1,:), state);
                state = 'DESCER';
            case 'DESCER'
                followPath(robot, cfg, descentQ(2:end,:), descent(2:end,:), state);
                state = 'AVANCAR';
            case 'AVANCAR'
                followPath(robot, precise, entryQ(2:end,:), entry(2:end,:), state);
                state = 'AGARRAR';
            case 'AGARRAR'
                robot.arm.close_hand(cfg.minGripForce, cfg.closeSpeed);
                stepSim(robot.sim, cfg.stepsGripper);
                robot.arm.hold_hand(cfg.holdCompression);
                stepSim(robot.sim, cfg.stepsGripper);
                state = 'LEVANTAR';
            case 'LEVANTAR'
                followPath(robot, cfg, pickQ(end-1:-1:1,:), pickPath(end-1:-1:1,:), state);
                state = 'TRANSPORTAR';
            case 'TRANSPORTAR'
                followPath(robot, cfg, transferQ(2:end,:), transfer(2:end,:), state);
                state = 'POUSAR';
            case 'POUSAR'
                followPath(robot, dropCfg, dropQ(2:end,:), dropPath(2:end,:), state);
                state = 'AVANCAR_ALVO';
            case 'AVANCAR_ALVO'
                followPath(robot, dropCfg, dropEntryQ(2:end,:), dropEntry(2:end,:), state);
                state = 'LARGAR';
            case 'LARGAR'
                robot.arm.open_hand(cfg.releaseSpeed);
                stepSim(robot.sim, cfg.stepsGripper);
                state = 'RECUAR';
            case 'RECUAR'
                followPath(robot, dropCfg, retreatQ(2:end,:), retreat(2:end,:), state);
                state = 'SUBIR';
            case 'SUBIR'
                followPath(robot, cfg, riseQ(2:end,:), rise(2:end,:), state);
                state = 'VOLTAR';
            case 'VOLTAR'
                moveJointsLinear(robot, robot.arm.get_joints(), home, ...
                    cfg.approachSegments, cfg.stepsPerApproachPoint);
                return
        end
    end
end

%recebe o ponto inicial, final e o numero de segmentos e retorna uma matriz com os pontos intermediarios
function path = linearPath(p0, pf, segments)
    t = linspace(0, 1, segments+1)'; % fracao percorrida entre os dois alvos
    path = p0 + t .* (pf - p0);       % uma linha XYZ por ponto
end

%recebe a matriz de pontos do centro dos dedos e retorna a matriz de angulos das juntas correspondentes
function jointPath = solveJointPath(robot, cfg, fingerPath)
    n = size(fingerPath, 1);
    jointPath = zeros(n, 4);

    for i = 1:n
        finger = fingerPath(i,:);% :significam todas as colunas da linha i
        waist  = atan2(finger(2), finger(1));% obtem a direcao horizontal do alvo em relacao a base do braco
        % Alinhar um ponto mais perto das pontas recua a palma ao longo da garra.
        wrist = finger - cfg.wristToGraspPoint * toolDirection(waist, cfg.toolPitch);

        % calcula os angulos das juntas para o ponto do pulso, se falhar a sequencia para antes
        [jointPath(i,:), ikInfo] = inverseKinematicsPX100(wrist,robot.links, robot.minQ, robot.maxQ, cfg.toolPitch, [], cfg.elbow);

        % Se a direta reconstruir um pulso demasiado afastado do alvo, lança um erro com o número do ponto
        if ikInfo.positionError > cfg.maxIkError
            error('IK falhou no ponto %d da trajetoria.', i);
        end
    end
end

%recebe a direcao do pulso em relacao a base do braco e o angulo de pitch da garra e retorna um vetor unitario com a direcao do pulso
function d = toolDirection(waist, pitch)
    d = [cos(pitch)*cos(waist), cos(pitch)*sin(waist), -sin(pitch)];
end

%recebe a configuracao do braco e retorna a posicao do centro dos dedos em relacao a base do braco
function p = fingerCenterFK(robot, cfg)
    q = robot.arm.get_joints();
    LA = hypot(robot.links(2), robot.links(3));
    LB = robot.links(4);
    LC = cfg.wristToGraspPoint; % verifica o mesmo ponto de pega usado na inversa
    H = 0.0931; % Mesma altura de ombro usada pela cinemática do pulso.
    beta = atan2(robot.links(3), robot.links(2));

    %
    angA = pi/2 - (q(2) + beta);
    angB = -(q(2) + q(3));
    angC = -sum(q(2:4));

    r = LA*cos(angA) + LB*cos(angB) + LC*cos(angC);
    z = H + LA*sin(angA) + LB*sin(angB) + LC*sin(angC);
    p = [r*cos(q(1)), r*sin(q(1)), z];%devolve a posicao do centro dos dedos em relacao a base do braco
end

%recebe o braco, a configuracao inicial e final das juntas, o numero de segmentos e o numero de passos por ponto e move o braco linearmente no espaco das juntas
function moveJointsLinear(robot, qStart, qEnd, segments, stepsPerPoint)
    t = linspace(0, 1, segments+1)';% gera um vetor de 0 a 1 com o numero de segmentos+1 elementos
    for i = 2:numel(t)% começa em 2 para nao repetir a posicao inicial
        setJoints(robot, qStart + t(i)*(qEnd - qStart));% faz a interpolacao linear entre qStart e qEnd
        stepSim(robot.sim, stepsPerPoint);% espera o numero de passos por ponto
    end
end

% Para cada paragem, o código manda o braço mover-se e espera que os dedos cheguem suficientemente perto antes de passar à seguinte.
function followPath(robot, cfg, jointPath, fingerPath, label)
    for i = 1:size(jointPath, 1)
        setJoints(robot, jointPath(i,:));%
        stepSim(robot.sim, cfg.stepsPerDescentPoint);
        waitUntilReached(robot, cfg, fingerPath(i,:), sprintf('%s (%d)', label, i));
    end
end

function waitUntilReached(robot, cfg, target, label)
    for k = 1:cfg.maxWaitSteps
        err = norm(fingerCenterFK(robot, cfg) - target);% calcula a distancia entre a posicao atual do centro dos dedos e o alvo
        if err <= cfg.positionTolerance % se o erro for menor que a tolerancia
            return
        end
        robot.sim.step_simulation();
    end
    %interrompe se esgotar o limite de tentativas
    error('Timeout em %s (erro %.3f mm, tolerancia %.3f mm).', ...
        label, err*1000, cfg.positionTolerance*1000);
end

% recebe o braco e a configuracao das juntas e seta as juntas do braco, se falhar lança um erro
function setJoints(robot, q)
    if robot.arm.set_joints(q) ~= 0
        error('Configuracao articular rejeitada.');
    end
end

function stepSim(sim, steps)
    for k = 1:steps
        sim.step_simulation();
    end
end
