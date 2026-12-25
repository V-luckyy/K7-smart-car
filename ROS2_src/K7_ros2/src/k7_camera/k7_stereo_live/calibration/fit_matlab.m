function fit_matlab(requestPath)
% R2023b Computer Vision Toolbox. Called by calibration.py.
tic;
cfg = jsondecode(fileread(requestPath));
left = cellstr(string(cfg.left(:)));
right = cellstr(string(cfg.right(:)));
ids = double(cfg.ids(:));
[uv, board, detected] = detectCheckerboardPoints(left, right);
detected = logical(detected(:));
assert(numel(detected)==numel(ids), 'Unexpected checkerboard detection flags');
assert(isequal(sort(double(board(:).')),sort(double(cfg.pattern(:).')+1)), ...
    'Detected MATLAB square counts differ from the confirmed inner corner counts + 1');
assert(size(uv,3)==nnz(detected), 'Unexpected stereo corner array length');
assert(nnz(detected)>=cfg.min_train, 'Too few pairs survived MATLAB detection');
assert(all(isfinite(uv(:))), 'Nonfinite corner coordinates');
world = generateCheckerboardPoints(board, cfg.square_mm);
[p, used, estimationErrors] = estimateCameraParameters(uv, world, ...
    'ImageSize', fliplr(cfg.size(:).'), 'WorldUnits', 'mm', ...
    'EstimateSkew', false, 'EstimateTangentialDistortion', true, ...
    'NumRadialDistortionCoefficients', cfg.radial);
used = logical(used(:));
assert(nnz(used)>=cfg.min_train, 'Too few pairs used by MATLAB optimizer');
detectedIDs = ids(detected);
usedIDs = detectedIDs(used);
l = p.CameraParameters1;
r = p.CameraParameters2;
output = struct('K_l',l.IntrinsicMatrix.', 'K_r',r.IntrinsicMatrix.', ...
    'D_l', distortion(l), 'D_r',distortion(r), 'R',p.RotationOfCamera2.', ...
    'T',p.TranslationOfCamera2(:)/1000, 'image_size',cfg.size, ...
    'used_ids',usedIDs,'detected_ids',detectedIDs,'matlab_version',version, ...
    'radial',cfg.radial,'mean_reprojection_px',p.MeanReprojectionError);
output.K_l(1:2,3) = output.K_l(1:2,3)-1;
output.K_r(1:2,3) = output.K_r(1:2,3)-1;
output.per_pair = [usedIDs, pairRms(l,usedIDs), pairRms(r,usedIDs)];
save(fullfile(cfg.output,'stereo_calibration.mat'), 'p','estimationErrors', ...
    'usedIDs','detectedIDs','board','world','cfg','-v7.3');
fid = fopen(fullfile(cfg.output,'matlab_raw.json'),'w','n','UTF-8');
assert(fid~=-1,'Cannot create export');
cleanup = onCleanup(@() fclose(fid)); %#ok<NASGU>
output.matlab_elapsed_s = toc;
fprintf(fid,'%s\n',jsonencode(output,PrettyPrint=true));
end

function d = distortion(camera)
k = zeros(1,3);
k(1:numel(camera.RadialDistortion)) = camera.RadialDistortion;
d = [k(1:2), camera.TangentialDistortion, k(3)];
end

function rms = pairRms(camera, ids)
e = camera.ReprojectionErrors;
assert(size(e,3)==numel(ids), 'Reprojection error count differs from used pair count');
rms = reshape(sqrt(mean(sum(e.^2,2),1)),[],1);
end