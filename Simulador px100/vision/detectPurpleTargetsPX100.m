function targets = detectPurpleTargetsPX100(image, topZ)
% Cada mancha lilas compacta corresponde a um disco visto de cima.
    hsv = rgb2hsv(image);
    mask = hsv(:,:,1) >= 0.75 & hsv(:,:,1) <= 0.90 & ...
           hsv(:,:,2) > 0.40 & hsv(:,:,3) > 0.20;
    regions = regionprops(mask,'Area','Centroid','MajorAxisLength', ...
        'MinorAxisLength','Solidity');
    minArea = max(10, numel(mask)*0.00015);
    keep = [regions.Area] >= minArea & [regions.Solidity] >= 0.80 & ...
        [regions.MinorAxisLength] >= 0.45*[regions.MajorAxisLength];
    regions = regions(keep);

    figure('Name','Apoios detetados pela camera');
    imshow(image); hold on;
    if ~isempty(regions)
        % A primeira coluna do centroide e a posicao horizontal na imagem.
        pixels = sortrows(vertcat(regions.Centroid),1);
        for k = 1:size(pixels,1)
            plot(pixels(k,1), pixels(k,2), 'y+');
            text(pixels(k,1)+5, pixels(k,2), num2str(k),'Color','y');
        end
    end
    hold off; drawnow;
    if numel(regions) ~= 3
        error('Esperava tres discos lilas na imagem. Encontrei %d.',numel(regions));
    end
    targets = calibrationPX100('projectplane', pixels, topZ, false);
end
