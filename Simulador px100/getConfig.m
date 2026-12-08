function cfg = getConfig()
    cfg.cupHeight             = 0.070;      % m
    cfg.graspHeight           = 0.060;      % m do fundo do copo ao ponto de pega
    cfg.supportTopZ           = 0.004;      % m, altura assumida da face superior do disco
    cfg.wristToFingerCenter   = 0.100;      % m
    cfg.graspRecess           = 0.008;      % m de recuo da palma, a afinar na cena
    cfg.graspAdvance          = 0.014;      % m de avanco horizontal antes do fecho
    cfg.graspLateralOffset    = 0.000;      % m, positivo para a esquerda de quem olha da base para o copo
    cfg.toolPitch             = deg2rad(0); % angulo negativo levanta as pontas dos dedos
    cfg.elbow                 = 'up';
    cfg.approachClearance     = 0.080;
    cfg.dropApproachRecess    = 0.070;      % m, distancia ao disco em -X para descer e subir a frente da maquina
    cfg.dropCupBottomZ        = 0.035;      % m, altura pretendida do fundo do copo na base do robo
    cfg.minGripForce          = 5;          % limite minimo de fecho em N por dedo na simulacao
    cfg.holdCompression       = 0.006;      % m adicionais pedidos a cada dedo ao segurar
    cfg.closeSpeed            = 0.015;      % m/s por dedo, aproxima o contacto suavemente
    cfg.releaseSpeed          = 0.015;      % m/s por dedo ao largar o copo

    cfg.descentSegments       = 36;
    cfg.approachSegments      = 30;

    cfg.positionTolerance     = 0.003;      % m
    cfg.dropPositionTolerance = 0.001;      % m, erro admissivel junto ao disco
    cfg.maxIkError            = 1e-5;       % m
    cfg.maxWaitSteps          = 500;

    cfg.stepsPerApproachPoint = 2;
    cfg.stepsPerDescentPoint  = 4;
    cfg.stepsGripper          = 60;
end
