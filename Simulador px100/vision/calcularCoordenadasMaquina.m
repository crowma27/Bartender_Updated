function maquina = calcularCoordenadasMaquina(canto1,canto2,opts)
% Calcula torneiras e discos a partir dos dois cantos da aresta azul.
% Nesta cena a aresta segue o eixo Y: os tres alvos partilham X/Z e
% diferem apenas em Y. As coordenadas devolvidas estao na base /px100.

    if nargin < 3 || isempty(opts), opts = struct(); end
    larguraOrig = getOpt(opts,'larguraMarcadorOrig',0.365);
    espessura = getOpt(opts,'espessuraMarcador',0.020);
    aresta = getOpt(opts,'arestaCantos','frente');
    offsetCentroY = getOpt(opts,'offsetCentroY',0.001);
    espacamentoY = getOpt(opts,'espacamentoY',0.125);
    offsetTorneira = getOpt(opts,'offsetTorneira',0.015);
    offsetDisco = getOpt(opts,'offsetDisco',0.040);
    quedaZTorneira = getOpt(opts,'quedaZTorneira',0.251);
    quedaZDisco = getOpt(opts,'quedaZDisco',0.340);

    canto1 = double(canto1(:)');
    canto2 = double(canto2(:)');
    if numel(canto1) ~= 3 || numel(canto2) ~= 3 || ...
            any(~isfinite(canto1)) || any(~isfinite(canto2))
        error('Cada canto do marcador tem de ser XYZ finito, em metros.');
    end
    if larguraOrig <= 0 || espacamentoY <= 0
        error('A largura do marcador e o espacamento Y devem ser positivos.');
    end

    % Ordena os extremos: canto1 fica do lado de Y maior.
    if canto1(2) < canto2(2)
        temp = canto1;
        canto1 = canto2;
        canto2 = temp;
    end

    comprimentoY = abs(canto2(2)-canto1(2));
    if comprimentoY < 1e-6
        error('Os cantos azuis nao definem uma aresta ao longo de Y.');
    end
    escala = comprimentoY/larguraOrig;

    % Os cantos pertencem a uma das arestas longas do marcador.
    % Nesta montagem, a direcao para as torneiras/discos e -X.
    xAresta = mean([canto1(1),canto2(1)]);
    extraAresta = 0;
    if strcmpi(aresta,'tras')
        extraAresta = espessura;
    elseif ~strcmpi(aresta,'frente')
        error('arestaCantos deve ser ''frente'' ou ''tras''.');
    end

    % Centro Y das torneiras: 1 mm para +Y face ao centro do marcador.
    yCentro = mean([canto1(2),canto2(2)]) + offsetCentroY*escala;
    deslocamentosY = escala*[+espacamentoY,0,-espacamentoY];
    yAlvos = yCentro + deslocamentosY;
    zPlanoMarcador = mean([canto1(3),canto2(3)]);

    xTorneira = xAresta-(extraAresta+offsetTorneira*escala);
    xDisco = xAresta-(extraAresta+offsetDisco*escala);
    zTorneira = zPlanoMarcador-quedaZTorneira;
    zDisco = zPlanoMarcador-quedaZDisco;

    maquina.canto1 = canto1;
    maquina.canto2 = canto2;
    maquina.comprimentoMarcadorY = comprimentoY;
    maquina.escala = escala;
    maquina.planoMarcadorZ = zPlanoMarcador;
    maquina.torneiras = [repmat(xTorneira,3,1),yAlvos(:),repmat(zTorneira,3,1)];
    maquina.discos = [repmat(xDisco,3,1),yAlvos(:),repmat(zDisco,3,1)];

end

function value = getOpt(opts,name,defaultValue)
    if isfield(opts,name) && ~isempty(opts.(name))
        value = opts.(name);
    else
        value = defaultValue;
    end
end
