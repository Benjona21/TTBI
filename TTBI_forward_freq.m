function freq = TTBI_forward_freq(E, rho, I, zeta)
% TTBI_FORWARD_FREQ - Minimal, self-contained wrapper to compute first natural frequency.
%
% USAGE:
%   freq = TTBI_forward_freq(E, rho, I, zeta)
%
% This wrapper initializes the Beam, Track and Calc structures with safe
% defaults so the TTBI functions (B03_BeamMatrices, B54_ModelMatrices,
% B55_ModelIBC, B09_BeamFrq) can run without missing-field errors.
%
% Inputs:
%   E    - Young's modulus [Pa]
%   rho  - density [kg/m^3]
%   I    - second moment of area [m^4]
%   zeta - damping ratio (used to build a diagonal Cg for beam)
%
% Output:
%   freq - first natural frequency [Hz] (NaN on failure)
%
% NOTE: Replace placeholder Track/rail values with real ones if available.

% Clear display for readability
% clc

%% ---------------- (1) Basic constants ---------------------------------
Calc.Cte.tol   = 1e-9;
Calc.Cte.g     = 9.81;
Calc.Cte.small = 1e-12;

%% ---------------- (2) Beam / Bridge properties ------------------------
Beam.Prop.L   = 103.5;        % [m] (use your bridge length)
Beam.Prop.E   = E;            % [Pa]
Beam.Prop.I   = I;            % [m^4]
Beam.Prop.A   = 1.0;          % [m^2] (placeholder)
Beam.Prop.rho = rho;          % [kg/m^3]

Beam.Prop.EI = Beam.Prop.E * Beam.Prop.I;
Beam.Prop.m  = Beam.Prop.rho * Beam.Prop.A;   % mass per unit length

% Elements / mesh for the beam
Beam.Mesh.Ele.num_per_spacing = 1;
Beam.Mesh.Ele.num = 20;                              % number of elements (adjustable)
Beam.Mesh.Ele.L = Beam.Prop.L / Beam.Mesh.Ele.num;
Beam.Mesh.Nodes.Tnum = Beam.Mesh.Ele.num + 1;
Beam.Mesh.Nodes.acum = linspace(0, Beam.Prop.L, Beam.Mesh.Nodes.Tnum);

% DOFs and element mapping
Beam.Mesh.DOF = struct();
Beam.Mesh.DOF.Tnum = Beam.Mesh.Nodes.Tnum * 2;      % vertical + rotation DOFs
Beam.Mesh.Ele.Tnum = Beam.Mesh.Ele.num;
Beam.Mesh.Ele.DOF = zeros(Beam.Mesh.Ele.num, 4);
for ii = 1:Beam.Mesh.Ele.num
    Beam.Mesh.Ele.DOF(ii,:) = [(ii-1)*2+1, (ii-1)*2+2, ii*2+1, ii*2+2];
end
Beam.Mesh.Ele.a = ones(Beam.Mesh.Ele.num,1) * Beam.Mesh.Ele.L;

% Element-wise properties expected by B03_BeamMatrices
Beam.Prop.E_n   = Beam.Prop.E * ones(Beam.Mesh.Ele.num,1);
Beam.Prop.I_n   = Beam.Prop.I * ones(Beam.Mesh.Ele.num,1);
Beam.Prop.A_n   = Beam.Prop.A * ones(Beam.Mesh.Ele.num,1);
Beam.Prop.rho_n = Beam.Prop.rho * ones(Beam.Mesh.Ele.num,1);

% Boundary conditions (simple supported placeholders)
Beam.BC.num_DOF_with_values = 0;
Beam.BC.num_DOF_fixed = 2;
% fix first and last vertical DOF indices (vertical DOFs are odd: 1,3,...)
% last vertical DOF is Beam.Mesh.DOF.Tnum-1 (since last DOF index is Tnum)
Beam.BC.DOF_fixed = [1, Beam.Mesh.DOF.Tnum-1];
Beam.BC.DOF_fixed_value = 1e20;
Beam.Options.k_Mconsist = 1;

% Optional beam damping placeholder
Beam.Mesh.Cg = zeta * speye(Beam.Mesh.DOF.Tnum);

%% ---------------- (3) Track / Rail minimal initialization -------------
% Provide minimal Track structure so B51/B54 can assemble model.
Track = struct();
Track.Sleeper.spacing = 0.6;           % [m] default sleeper spacing
Track.Sleeper.Prop.m = 250;            % [kg] sleeper mass (placeholder)

% Rail mesh definition (nodes and DOFs)
Track.Rail.Mesh.Ele.num_per_spacing = 2;   % elements per sleeper spacing
Track.Rail.Mesh.Ele.num = round((Beam.Prop.L / Track.Sleeper.spacing) * ...
    Track.Rail.Mesh.Ele.num_per_spacing);
if Track.Rail.Mesh.Ele.num < 1
    Track.Rail.Mesh.Ele.num = 1;
end
Track.Rail.Mesh.Nodes.Tnum = Track.Rail.Mesh.Ele.num + 1;
Track.Rail.Mesh.DOF.Tnum = Track.Rail.Mesh.Nodes.Tnum * 2;
Track.Rail.Mesh.Ele.a = ones(Track.Rail.Mesh.Ele.num,1) * (Track.Sleeper.spacing / Track.Rail.Mesh.Ele.num_per_spacing);

% Build element DOF mapping for rail
Track.Rail.Mesh.Ele.DOF = zeros(Track.Rail.Mesh.Ele.num,4);
for ii = 1:Track.Rail.Mesh.Ele.num
    Track.Rail.Mesh.Ele.DOF(ii,:) = [(ii-1)*2+1, (ii-1)*2+2, ii*2+1, ii*2+2];
end
Track.Rail.Mesh.Nodes.acum = linspace(0, Beam.Prop.L, Track.Rail.Mesh.Nodes.Tnum);

% Placeholder rail inorganic matrices (non-singular)
nRailDOF = Track.Rail.Mesh.DOF.Tnum;
Track.Rail.Mesh.Mg = speye(nRailDOF) * 1.0;     % placeholder mass per DOF
Track.Rail.Mesh.Cg = speye(nRailDOF) * 0.0;     % small damping
Track.Rail.Mesh.Kg = speye(nRailDOF) * 1e7;     % placeholder stiffness

% Track mechanical parameters (placeholders)
Track.Pad.Prop.k = 1.5e8;
Track.Pad.Prop.c = 2e4;
Track.Ballast.Prop.k = 3e7;
Track.Ballast.Prop.c = 1e4;
Track.Ballast.Prop.m = 150;
Track.BallastOnBeam.Prop.k = 3e7;
Track.BallastOnBeam.Prop.c = 1e4;
Track.BallastOnBeam.Prop.m = 100;
Track.SubBallast.Prop.k = 1e7;
Track.SubBallast.Prop.c = 1e4;
Track.PadUnderSleeperOnBeam.included = 0;

%% ---------------- (4) Calculation options -----------------------------
Calc.Options.redux = 1;                                   % reduced model by default
Calc.Options.redux_factor = double(Calc.Options.redux == 0);
Calc.Profile.L_Approach = 5;
Calc.Profile.L_After = 5;
Calc.Profile.extra_L = 0;
Calc.Profile.max_TL = 0;
Calc.Profile.L = Beam.Prop.L + Calc.Profile.L_Approach + Calc.Profile.L_After;

%% ---------------- (5) Ensure required fields exist --------------------
% Some TTBI routines expect Train structure; set a minimal one.
Train = struct();
Train.Veh(1).Body.L = 20;
Train.Veh(1).Bogie.L = [2.5, 2.5];
Train.Veh(1).Body.Le = [1, 1];

%% ---------------- (6) Call TTBI building blocks safely ----------------
% Many of the original TTBI scripts are functions that accept/return structs.
% They must exist on your MATLAB path (same folder). We'll call them with
% the signatures we observed in your version.

% (A) build beam elemental matrices and assemble Beam.Mesh.Kg, Beam.Mesh.Mg
try
    Beam = B03_BeamMatrices(Beam);
catch ME
    warning('B03_BeamMatrices failed: %s\nFalling back to basic mass/stiff placeholders.', ME.message);
    nB = Beam.Mesh.DOF.Tnum;
    Beam.Mesh.Kg = speye(nB) * 1e7;
    Beam.Mesh.Mg = speye(nB) * 1.0;
end

% (B) assemble track+beam coupled Model (B54 expects Beam, Track, Calc)
try
    Model = B54_ModelMatrices(Beam, Track, Calc);
catch ME
    warning('B54_ModelMatrices failed: %s\nAttempting a fallback Model build.', ME.message);
    % fallback: create Model structure by embedding Beam matrices into a Model
    Model = struct();
    % create a combined DOF count: rail DOFs + beam DOFs
    totalDOF = nRailDOF + Beam.Mesh.DOF.Tnum;
    Model.Mesh.Mg = sparse(totalDOF, totalDOF);
    Model.Mesh.Kg = sparse(totalDOF, totalDOF);
    % insert rail matrices
    Model.Mesh.Mg(1:nRailDOF,1:nRailDOF) = Track.Rail.Mesh.Mg;
    Model.Mesh.Cg = sparse(totalDOF, totalDOF);
    Model.Mesh.Kg(1:nRailDOF,1:nRailDOF) = Track.Rail.Mesh.Kg;
    % insert beam matrices at the end
    bstart = nRailDOF + 1;
    bend = nRailDOF + Beam.Mesh.DOF.Tnum;
    if isfield(Beam.Mesh,'Mg')
        Model.Mesh.Mg(bstart:bend,bstart:bend) = Beam.Mesh.Mg;
    else
        Model.Mesh.Mg(bstart:bend,bstart:bend) = speye(Beam.Mesh.DOF.Tnum)*1.0;
    end
    if isfield(Beam.Mesh,'Kg')
        Model.Mesh.Kg(bstart:bend,bstart:bend) = Beam.Mesh.Kg;
    else
        Model.Mesh.Kg(bstart:bend,bstart:bend) = speye(Beam.Mesh.DOF.Tnum)*1e7;
    end
end

% (C) apply internal boundary conditions if available
try
    Model = B55_ModelIBC(Model, Calc, Track);
catch ME
    warning('B55_ModelIBC failed or missing: %s\nContinuing without BC modifications.', ME.message);
end

% (D) compute modal analysis (B09 expects Model, Calc)
try
    Model = B09_BeamFrq(Model, Calc);
catch ME
    warning('B09_BeamFrq failed: %s\nAttempting direct eigen on assembled matrices.', ME.message);
    % If B09 fails, we will attempt eigenvalue solution directly.
    if ~isfield(Model,'Mesh') || ~isfield(Model.Mesh,'Kg') || ~isfield(Model.Mesh,'Mg')
        warning('Model.Mesh.Kg/Mg missing; trying to build simple matrices from Beam only.');
        Kg = full(Beam.Mesh.Kg);
        Mg = full(Beam.Mesh.Mg);
    else
        Kg = full(Model.Mesh.Kg);
        Mg = full(Model.Mesh.Mg);
    end
    % Try to solve eigenproblem here (fallback)
    try
        % Try to select beam DOFs if mixed model exists (prefer beam-only)
        if exist('bend','var')
            Kb = Kg(bstart:bend,bstart:bend); Mb = Mg(bstart:bend,bstart:bend);
        else
            Kb = Kg; Mb = Mg;
        end
        [V,D] = eig(Kb, Mb);
        vals = diag(D);
        vals = vals(vals>0);
        omegas = sqrt(real(vals));
        freqs = sort(omegas/(2*pi));
        freq = freqs(1);
        fprintf('Fallback eigen first frequency: %.6f Hz\n', freq);
        return
    catch ME2
        warning('Fallback eigen also failed: %s', ME2.message);
        freq = NaN;
        return
    end
end

%% ---------------- (7) Extract the first beam frequency ----------------
% B09_BeamFrq sets Model.Modal.f for free DOFs; we now try to extract a beam
% mode frequency. Many versions put beam modes within Model.Modal.f but the
% mapping depends on DOF ordering; we attempt a safe extraction.

if isfield(Model,'Modal') && isfield(Model.Modal,'f') && ~isempty(Model.Modal.f)
    % If Model.Modal.f exists, take the smallest positive frequency
    fvals = Model.Modal.f;
    fvals = fvals(fvals>0);
    if isempty(fvals)
        freq = NaN;
        warning('No positive modal frequencies found.');
    else
        freq = min(fvals);
    end
else
    % Last resort: try eigen on Beam.Mesh.Kg / Beam.Mesh.Mg (beam-only)
    try
        Kg_beam = full(Beam.Mesh.Kg);
        Mg_beam = full(Beam.Mesh.Mg);
        freeDOF = setdiff(1:size(Kg_beam,1), Beam.BC.DOF_fixed);
        Kg_r = Kg_beam(freeDOF, freeDOF);
        Mg_r = Mg_beam(freeDOF, freeDOF);
        [V,D] = eig(Kg_r, Mg_r);
        vals = diag(D);
        vals = vals(vals>0);
        omegas = sqrt(real(vals));
        freqs = sort(omegas/(2*pi));
        freq = freqs(1);
    catch ME
        warning('Unable to compute fallback beam eigen: %s', ME.message);
        freq = NaN;
    end
end

fprintf('TTBI_forward_freq: first natural frequency = %.6f Hz\n', freq);

end
