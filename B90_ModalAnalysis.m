function [freqs, modes] = B90_ModalAnalysis(Model, ~, Calc, use_eigs, nev)
% B90_ModalAnalysis   Compute modal frequencies and mode shapes of the Model
%                     (quiet eigs with automatic fallback to eig)
%
% INPUT:
%   Model.Mesh.Kg, Model.Mesh.Mg   - stiffness and mass matrices
%   Model.BC.DOF_fixed or Model.BC.num_DOF_fixed - fixed DOFs
%   use_eigs - true = use eigs, false = use eig (default = false)
%   nev - number of modes requested (if [] or <=0, returns all from eig)
%
% OUTPUT:
%   freqs - natural frequencies in Hz
%   modes - mode shapes (full size, columns)

Kg = Model.Mesh.Kg;
Mg = Model.Mesh.Mg;
nDOF = size(Kg,1);

% Fixed/free DOFs
if isfield(Model.BC,'DOF_fixed') && ~isempty(Model.BC.DOF_fixed)
    fixed_dofs = Model.BC.DOF_fixed(:).';
elseif isfield(Model.BC,'num_DOF_fixed') && Model.BC.num_DOF_fixed > 0
    fixed_dofs = 1:Model.BC.num_DOF_fixed;
else
    fixed_dofs = [];
end
free_dofs = setdiff(1:nDOF, fixed_dofs);

Kff = full(Kg(free_dofs,free_dofs));
Mff = full(Mg(free_dofs,free_dofs));

if nargin < 4 || isempty(use_eigs), use_eigs = false; end
if nargin < 5 || isempty(nev), nev = 0; end
tol = 1e-8;

freqs = [];
modes = zeros(nDOF,0);

if isempty(free_dofs)
    warning('No free DOFs found.');
    return
end

% ---------- Solve eigenproblem ----------
lambda = [];
Vf = [];

if use_eigs && nev > 0
    try
        % Capture eigs output (warnings, messages) silently
        warnTxt = evalc('[Vtemp,Dtemp] = eigs(Kff, Mff, nev, ''SM'');');
        Vf = Vtemp;
        lambda = diag(Dtemp);

        % If eigs produced NaNs, fallback
        if isempty(lambda) || any(isnan(lambda))
            [Vf,lambda] = fallback_eig(Kff,Mff,nev);
        end
    catch
        % If eigs crashed, fallback
        [Vf,lambda] = fallback_eig(Kff,Mff,nev);
    end
else
    [Vf,lambda] = fallback_eig(Kff,Mff,nev);
end

% ---------- Clean up ----------
lambda(lambda < 0 & lambda > -1e-12) = 0; % numerical noise
valid = lambda > tol;
lambda = lambda(valid);
Vf = Vf(:,valid);

% Mass-normalize
mass_factors = diag(Vf' * Mff * Vf);
Vf = Vf ./ sqrt(mass_factors.');

% Expand back to full DOFs
modes_full = zeros(nDOF, size(Vf,2));
modes_full(free_dofs,:) = Vf;

% Output
freqs = sqrt(lambda)/(2*pi);
modes = modes_full;

end

% ---- Helper: full eig fallback ----
function [V,lambda] = fallback_eig(Kff,Mff,nev)
    [Vall,Dall] = eig(Kff,Mff);
    [lambda_all,idx] = sort(diag(Dall));
    Vall = Vall(:,idx);
    if nev > 0 && nev <= length(lambda_all)
        V = Vall(:,1:nev);
        lambda = lambda_all(1:nev);
    else
        V = Vall;
        lambda = lambda_all;
    end
end
