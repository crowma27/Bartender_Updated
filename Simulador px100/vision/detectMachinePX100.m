function machine = detectMachinePX100(image, simInterface)
% Usa a imagem ja capturada e devolve os alvos da maquina na base do PX100.
    stripe = detectBlueStripePX100(image);
    if isempty(stripe)
        error('PX100:BlueStripeMissing', 'Faixa azul nao detetada na imagem inicial.');
    end

    client = simInterface.get_connection();
    sim = client.require('sim');
    marker = sim.getObject('/base/marcador', struct('noError', true));
    if marker < 0
        error('PX100:MarkerMissing', 'A cena nao tem o marcador /base/marcador.');
    end

    % A cena fornece a altura do plano. Os cantos XY saem da imagem.
    base = sim.getObject('/px100');
    markerPose = sim.getObjectMatrix(marker, base);
    if iscell(markerPose), markerPose = cell2mat(markerPose); end
    if abs(markerPose(11) - 1) > 1e-4
        error('PX100:MarkerTilt', 'O plano do marcador tem de estar horizontal.');
    end
    topZ = sim.getObjectFloatParam(marker, sim.objfloatparam_objbbox_max_z);
    if iscell(topZ), topZ = cell2mat(topZ); end
    markerZ = markerPose(12) + markerPose(11) * topZ;
    corners = calibrationPX100('projectplane', stripe.lowerCorners, markerZ, false);
    machine = calcularCoordenadasMaquina(corners(1,:), corners(2,:));

    % Mantem a ordem da esquerda para a direita usada na detecao direta.
    diskPixels = calibrationPX100('basepixels', machine.discos);
    [~, order] = sort(diskPixels(:,1));
    machine.discos = machine.discos(order,:);
    machine.torneiras = machine.torneiras(order,:);
end
