function [Beam] = B09_BeamFrq(Beam,Calc)
% B09_BeamFrq  Calculates beam natural frequencies and (optionally) modes.
%
% USAGE:
%   Beam = B09_BeamFrq(Beam, Calc)
%
% INPUT (required fields):
%   Beam.Mesh.Kg, Beam.Mesh.Mg  - global stiffness and mass matrices
%   Beam.BC.num_DOF_fixed       - number of fixed DOFs (fallback)
%   OR Beam.BC.DOF_fixed        - explicit list of fixed DOF indices (preferred)
%   Beam.Prop.L                 - beam length (used for plotting)
%
%   Calc.Options.calc_beam_frq  - 1 = compute frequencies
%   Calc.Options.calc_beam_modes- 1 = compute modes too
%   Calc.Plot.P1_Beam_frq       - 1 = plot frequencies
%   Calc.Plot.P2_Beam_modes     - number of modes to plot (0 = none)
%
% OUTPUT:
%   Beam.Modal.w   - circular frequencies [rad/s] (for free DOFs)
%   Beam.Modal.f   - natural frequencies [Hz] (for free DOFs)
%   Beam.Modal.modes - mode shapes as columns, full size (zeros at fixed DOFs)
%
% Note: This function assumes KG and MG are square and of same size.

% --- Validate inputs ---
if ~isfield(Beam,'Mesh') || ~isfield(Beam.Mesh,'Kg') || ~isfield(Beam.Mesh,'Mg')
    error('Beam.Mesh.Kg and Beam.Mesh.Mg must be provided.');
end

Kg = Beam.Mesh.Kg;
Mg = Beam.Mesh.Mg;
nDOF = size(Kg,1);

% Determine fixed DOFs: prefer explicit list, else fallback to first N DOFs
if isfield(Beam,'BC') && isfield(Beam.BC,'DOF_fixed') && ~isempty(Beam.BC.DOF_fixed)
    fixed_dofs = Beam.BC.DOF_fixed(:).';
elseif isfield(Beam,'BC') && isfield(Beam.BC,'num_DOF_fixed') && Beam.BC.num_DOF_fixed > 0
    fixed_dofs = 1:Beam.BC.num_DOF_fixed;
else
    fixed_dofs = []; % no fixed DOFs
end
all_dofs = 1:nDOF;
free_dofs = setdiff(all_dofs, fixed_dofs);

% If no calculation requested, return early
if ~isfield(Calc,'Options') || ~isfield(Calc.Options,'calc_beam_frq') || Calc.Options.calc_beam_frq ~= 1
    return
end

% Build reduced matrices for free DOFs
Kff = full(Kg(free_dofs, free_dofs));
Mff = full(Mg(free_dofs, free_dofs));

% Numerical tolerance for small negative eigenvalues due to rounding
tol_neg = 1e-12;

% Branch: frequencies only
if Calc.Options.calc_beam_frq == 1 && (~isfield(Calc.Options,'calc_beam_modes') || Calc.Options.calc_beam_modes == 0)

    lambda = eig(Kff, Mff);
    % clamp very small negative values to zero
    lambda(lambda < 0 & lambda > -tol_neg) = 0;
    w_free = sqrt(lambda);
    f_free = w_free / (2*pi);

    Beam.Modal.w = w_free;
    Beam.Modal.f = f_free;
    % If modes not requested, create empty modes array
    Beam.Modal.modes = zeros(nDOF,0);

% Branch: frequencies and modes
elseif Calc.Options.calc_beam_frq == 1 && isfield(Calc.Options,'calc_beam_modes') && Calc.Options.calc_beam_modes == 1

    [Vf, Lambda_mat] = eig(Kff, Mff);
    [lambda_sorted, idx_sort] = sort(diag(Lambda_mat));
    Vf = Vf(:, idx_sort);
    % clamp tiny negative numbers
    lambda_sorted(lambda_sorted < 0 & lambda_sorted > -tol_neg) = 0;

    % Mass-normalize eigenvectors: Vf' * Mff * Vf = I
    mass_factors = diag(Vf' * Mff * Vf);
    % avoid division by zero
    zero_factors = mass_factors <= 0;
    if any(zero_factors)
        warning('Some eigenvectors have zero/negative mass normalization factor; check Mff and Vf.');
        mass_factors(zero_factors) = 1;
    end
    Vf = Vf ./ sqrt(mass_factors.');

    % Expand normalized modes to full DOF vector (zeros at fixed DOFs)
    modes_full = zeros(nDOF, size(Vf,2));
    modes_full(free_dofs, :) = Vf;

    Beam.Modal.modes = modes_full;
    Beam.Modal.w = sqrt(lambda_sorted);
    Beam.Modal.f = Beam.Modal.w / (2*pi);

else
    % no recognized option combination — do nothing
    return
end

% ------------------------------ Plotting ---------------------------------
if isfield(Calc,'Plot') && isfield(Calc.Plot,'P1_Beam_frq') && Calc.Plot.P1_Beam_frq == 1
    figure; plot((1:length(Beam.Modal.f)),Beam.Modal.f,'.'); axis tight;
    xlabel('Mode number'); ylabel('Frequency (Hz)');
    if ~isempty(Beam.Modal.f)
        title(['Beam Only (1st frq: ',num2str(round(Beam.Modal.f(1),2)),' Hz; Last frq: ',num2str(round(Beam.Modal.f(end),2)),' Hz)']);
    else
        title('Beam Only (no frequencies computed)');
    end
    pause(0.25);
end

% Plotting Mode shapes if available and requested
if isfield(Calc,'Plot') && isfield(Calc.Plot,'P2_Beam_modes') && Calc.Plot.P2_Beam_modes >= 1 && ~isempty(Beam.Modal.modes)
    nplot = Calc.Plot.P2_Beam_modes;
    if nplot > 0
        num_rows = ceil(nplot/2);
        figure;
        for k = 1:nplot
            % spatial DOF indexing in this code assumed to be vertical DOFs at odd indices (1:2:end)
            % adapt if your DOF ordering is different
            vertical_indices = 1:2:nDOF;
            if isempty(vertical_indices)
                vertical_indices = 1:nDOF;
            end
            % normalization
            aux2 = max(abs(Beam.Modal.modes(vertical_indices,k)));
            if aux2 == 0
                aux2 = 1;
            end
            subplot(num_rows,2,k)
            Xdata = Beam.Mesh.Nodes.acum;
            if length(Xdata) ~= length(vertical_indices)
                % If userdata has different nodes arrangement, fall back to plotting DOF index
                Xdata = (1:length(vertical_indices));
            end
            plot(Xdata,Beam.Modal.modes(vertical_indices,k)/aux2);
            xlim([0, Beam.Prop.L]);
            title(['Mode ',num2str(k),' (',num2str(round(Beam.Modal.f(k),3)),' Hz)']);
        end
        pause(0.25);
    end
end

end % function
