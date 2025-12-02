function [Model] = B56_ModelFrq(Model,Calc)
% B56_ModelFrq  Calculates model natural frequencies and (optionally) modes.
%
% Usage:
%   Model = B56_ModelFrq(Model, Calc)
%
% Required fields in Model:
%   Model.Mesh.Kg, Model.Mesh.Mg   - global stiffness and mass matrices
%   Model.BC.num_DOF_fixed         - number of fixed DOFs (fallback)
%   OR Model.BC.DOF_fixed          - explicit list of fixed DOF indices (preferred)
%
% Required fields in Calc:
%   Calc.Options.calc_model_frq    - 1 = compute frequencies
%   Calc.Options.calc_model_modes  - 1 = compute modes too
%
% Output:
%   Model.Modal.w   - circular frequencies [rad/s] (for free DOFs)
%   Model.Modal.f   - natural frequencies [Hz] (for free DOFs)
%   Model.Modal.modes - mode shapes as columns, full size (zeros at fixed DOFs)

% --- Input checks
if ~isfield(Model,'Mesh') || ~isfield(Model.Mesh,'Kg') || ~isfield(Model.Mesh,'Mg')
    error('Model.Mesh.Kg and Model.Mesh.Mg must be provided in Model.');
end

Kg = Model.Mesh.Kg;
Mg = Model.Mesh.Mg;
nDOF = size(Kg,1);
if size(Mg,1) ~= nDOF || size(Mg,2) ~= nDOF
    error('Model.Mesh.Kg and Model.Mesh.Mg must be square matrices of same size.');
end

% Determine fixed DOFs (prefer explicit list)
if isfield(Model,'BC') && isfield(Model.BC,'DOF_fixed') && ~isempty(Model.BC.DOF_fixed)
    fixed_dofs = Model.BC.DOF_fixed(:).';
elseif isfield(Model,'BC') && isfield(Model.BC,'num_DOF_fixed') && Model.BC.num_DOF_fixed > 0
    fixed_dofs = 1:Model.BC.num_DOF_fixed;
else
    fixed_dofs = []; % no fixed DOFs
end
all_dofs = 1:nDOF;
free_dofs = setdiff(all_dofs, fixed_dofs);

% Quick exit if nothing requested
if ~isfield(Calc,'Options') || ~isfield(Calc.Options,'calc_model_frq') || Calc.Options.calc_model_frq ~= 1
    return
end

% Reduced matrices
Kff = full(Kg(free_dofs, free_dofs));
Mff = full(Mg(free_dofs, free_dofs));

% small negative tolerance for numerical noise
tol_neg = 1e-12;

% Frequencies only
if Calc.Options.calc_model_frq == 1 && (~isfield(Calc.Options,'calc_model_modes') || Calc.Options.calc_model_modes == 0)
    disp('Calculating model frequencies ...');
    lambda = eig(Kff, Mff);
    lambda(lambda < 0 & lambda > -tol_neg) = 0;
    w_free = sqrt(lambda);
    f_free = w_free / (2*pi);
    Model.Modal.w = w_free;
    Model.Modal.f = f_free;
    Model.Modal.modes = zeros(nDOF,0);

% Frequencies and modes
elseif Calc.Options.calc_model_frq == 1 && isfield(Calc.Options,'calc_model_modes') && Calc.Options.calc_model_modes == 1
    disp('Calculating model modes and frequencies ...');
    [Vf, Lambda_mat] = eig(Kff, Mff);
    [lambda_sorted, idx_sort] = sort(diag(Lambda_mat));
    Vf = Vf(:, idx_sort);
    lambda_sorted(lambda_sorted < 0 & lambda_sorted > -tol_neg) = 0;

    % Mass-normalize
    mass_factors = diag(Vf' * Mff * Vf);
    zero_factors = mass_factors <= 0;
    if any(zero_factors)
        warning('Some eigenvectors have zero/negative normalization factor. Check Mff and eigenvectors.');
        mass_factors(zero_factors) = 1;
    end
    Vf = Vf ./ sqrt(mass_factors.');

    % Expand modes to full DOFs
    modes_full = zeros(nDOF, size(Vf,2));
    modes_full(free_dofs, :) = Vf;

    Model.Modal.modes = modes_full;
    Model.Modal.w = sqrt(lambda_sorted);
    Model.Modal.f = Model.Modal.w / (2*pi);

else
    % Unhandled option combination
    return
end

end
