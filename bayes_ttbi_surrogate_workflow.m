% bayes_ttbi_surrogate_workflow.m
% Surrogate-based UQLab inversion for [E, I, rho, damping.per] using TTBI workflow
% - Assumes A00_Run is in the same folder and that A00_Run writes freqs_bridge to base
% - Creates temporary wrapper files: uq_TTBI_forward_multi.m and uq_TTBI_surrogate.m
% - Edit the prior moments below to reflect your true prior knowledge

clearvars; close all; rng(100,'twister');

%% --- Basic checks ---
if exist('A00_Run.m','file') ~= 2
    error('A00_Run.m not found in current folder or path. Place script in folder and retry.');
end

% ensure UQLab is available
uqlab

%% ---------- User-editable priors (edit these to reflect realistic prior belief) ----------
% NOTE: All moments are [mean, std] in the units used by TTBI:
% E, I, rho, damping.per
% Replace these default numbers with your preferred priors if needed.

% Young's modulus (Pa) - default used earlier
E_mom = [30, 4.5]*1e9;          % mean 30e9, std 4.5e9

% Second moment of area I (m^4) - example default (EDIT if you know the range)
I_mom = [1e-4, 2e-5];           % mean 1e-4 m^4, std 2e-5 m^4

% Density rho (kg/m^3) - typical steel ~7850, but user must adjust if different material
rho_mom = [7850, 200];          % mean 7850 kg/m^3, std 200

% Damping ratio (fraction) - small numbers like 0.01 - 0.05 typical; adjust as needed
damp_mom = [0.02, 0.01];        % mean 0.02 (2%), std 0.01

%% ---------- Targets and measurement noise ----------
target_mode1 = 0.174;
target_mode2 = 0.864;
myData.Name = 'Mode frequencies (target)';
myData.y = [target_mode1; target_mode2];

% measurement stds for the two modes (edit if you have different estimates)
sigma_vec = [0.005; 0.01];
myData.Sigma = diag(sigma_vec.^2);   % 2x2 covariance matrix

%% ---------- Create multi-parameter prior/input in UQLab ----------
PriorOpts.Marginals(1).Name = 'E';
PriorOpts.Marginals(1).Type = 'Lognormal';
PriorOpts.Marginals(1).Moments = E_mom;

PriorOpts.Marginals(2).Name = 'I';
PriorOpts.Marginals(2).Type = 'Lognormal';
PriorOpts.Marginals(2).Moments = I_mom;

PriorOpts.Marginals(3).Name = 'rho';
PriorOpts.Marginals(3).Type = 'Lognormal';
PriorOpts.Marginals(3).Moments = rho_mom;

PriorOpts.Marginals(4).Name = 'damping';
PriorOpts.Marginals(4).Type = 'Lognormal';
PriorOpts.Marginals(4).Moments = damp_mom;

myPriorDist = uq_createInput(PriorOpts);

%% ---------- Create a temporary forward wrapper for multi-parameter runs ----------
fwName = 'uq_TTBI_forward_multi.m';
fid = fopen(fwName,'w');

fprintf(fid, 'function Y = uq_TTBI_forward_multi(X)\n');
fprintf(fid, '%% Auto-generated wrapper: X is 1x4 or Nx4 [E, I, rho, damping]\n');

fprintf(fid, '%% Vectorized handling: loop if multiple rows\n');
fprintf(fid, 'if size(X,1) > 1\n');
fprintf(fid, '    n = size(X,1); Y = zeros(n,2);\n');
fprintf(fid, '    for ii = 1:n\n');
fprintf(fid, '        Y(ii,:) = uq_TTBI_forward_multi(X(ii,:));\n');
fprintf(fid, '    end\n');
fprintf(fid, '    return;\n');
fprintf(fid, 'end\n\n');

fprintf(fid, '%% Single evaluation\n');
fprintf(fid, 'Y = [NaN, NaN];\n');
fprintf(fid, 'if numel(X) < 4, error(''Input must be [E I rho damping]''); end\n');
fprintf(fid, 'E = X(1); I = X(2); rho = X(3); damp = X(4);\n');

fprintf(fid, '%% Load/update Beam struct in base workspace\n');
fprintf(fid, 'if evalin(''base'', ''exist(''Beam'', ''var'')'')\n');
fprintf(fid, '    B = evalin(''base'', ''Beam'');\n');
fprintf(fid, '    if ~isfield(B, ''Prop''), B.Prop = struct(); end\n');
fprintf(fid, 'else\n');
fprintf(fid, '    B = struct(); B.Prop = struct();\n');
fprintf(fid, 'end\n');

fprintf(fid, '%% Assign parameters\n');
fprintf(fid, 'B.Prop.E = E;\n');
fprintf(fid, 'B.Prop.I = I;\n');
fprintf(fid, 'B.Prop.rho = rho;\n');

fprintf(fid, 'if ~isfield(B, ''Damping''), B.Damping = struct(); end\n');
fprintf(fid, 'B.Damping.per = damp;\n');

fprintf(fid, 'assignin(''base'', ''Beam'', B);\n');

fprintf(fid, '%% Clear everything except Beam in base\n');
fprintf(fid, 'evalin(''base'', ''clearvars -except Beam'');\n');

fprintf(fid, '%% Run TTBI\n');
fprintf(fid, 'runPath = which(''A00_Run'');\n');
fprintf(fid, 'if ~isempty(runPath), run(runPath); else, run(''A00_Run''); end\n');

fprintf(fid, '%% Extract freqs_bridge\n');
fprintf(fid, 'if evalin(''base'', ''exist(''freqs_bridge'', ''var'')'')\n');
fprintf(fid, '    f = evalin(''base'', ''freqs_bridge'');\n');
fprintf(fid, '    if isnumeric(f) && numel(f) >= 2 && all(isfinite(f(1:2)))\n');
fprintf(fid, '        Y = [f(1), f(2)]; return;\n');
fprintf(fid, '    end\n');
fprintf(fid, 'end\n');

fprintf(fid, '%% Fallback: Model.Freqs\n');
fprintf(fid, 'if evalin(''base'', ''exist(''Model'', ''var'')'')\n');
fprintf(fid, '    try f2 = evalin(''base'', ''Model.Freqs'');\n');
fprintf(fid, '        if isnumeric(f2) && numel(f2) >= 2, Y = [f2(1), f2(2)]; return; end\n');
fprintf(fid, '    end\n');
fprintf(fid, 'end\n');

fprintf(fid, '%% Final fallback: Sol.Model.Freqs\n');
fprintf(fid, 'if evalin(''base'', ''exist(''Sol'', ''var'')'')\n');
fprintf(fid, '    try f3 = evalin(''base'', ''Sol.Model.Freqs'');\n');
fprintf(fid, '        if isnumeric(f3) && numel(f3) >= 2, Y = [f3(1), f3(2)]; return; end\n');
fprintf(fid, '    end\n');
fprintf(fid, 'end\n');

fprintf(fid, 'error(''uq_TTBI_forward_multi:NoFreqs'', ''Could not find modal frequencies'');\n');
fprintf(fid, 'end\n');
fclose(fid);


%% ---------- Create UQLab model object for the TRUE forward wrapper ----------
ModelOpts.mFile = 'uq_TTBI_forward_multi';
ModelOpts.isVectorized = false;   % wrapper handles single-sample or loops itself
trueModel = uq_createModel(ModelOpts);

%% ---------- DOE: training runs for surrogate ----------
Ntrain = 80;   % adjust (50-200 recommended depending on runtime)
fprintf('Generating %d training samples from prior and running true TTBI for each sample...\n', Ntrain);

% Latin-Hypercube sampling in prior space
Xtrain = uq_getSample(myPriorDist, Ntrain, 'LHS');   % N x 4
Ytrain = zeros(Ntrain,2);

tic;
for i = 1:Ntrain
    Xi = Xtrain(i,:);
    try
        Yi = uq_evalModel(trueModel, Xi);   % expects 1x2 output
        if ~isnumeric(Yi) || numel(Yi) < 2 || any(~isfinite(Yi))
            error('Bad forward output at sample %d', i);
        end
        Ytrain(i,:) = Yi(:).';
    catch ME
        warning('Forward eval failed at sample %d: %s', i, ME.message);
        Ytrain(i,:) = [NaN, NaN];
    end
    if mod(i,10)==0
        fprintf('  completed %d/%d (elapsed %.1f s)\n', i, Ntrain, toc);
    end
end
fprintf('DOE completed (elapsed %.1f s)\n', toc);

% Remove any failed rows (try to re-evaluate once before removing)
bad = any(isnan(Ytrain),2);
if any(bad)
    fprintf('Re-evaluating %d failed samples once more...\n', sum(bad));
    idxBad = find(bad);
    for k = idxBad.'
        try
            Yi = uq_evalModel(trueModel, Xtrain(k,:));
            if isnumeric(Yi) && numel(Yi)>=2 && all(isfinite(Yi))
                Ytrain(k,:) = Yi(:).';
                bad(k) = false;
            end
        catch
        end
    end
    % remove remaining bad rows
    rem = any(isnan(Ytrain),2);
    if any(rem)
        Xtrain(rem,:) = [];
        Ytrain(rem,:) = [];
        fprintf('Removed %d irrecoverable training samples. %d remain.\n', sum(rem), size(Xtrain,1));
    end
end

%% ---------- Build two Kriging metamodels (one per output) ----------
MetaOpts.Type = 'Metamodel';
MetaOpts.MetaType = 'Kriging';
MetaOpts.Input = myPriorDist;
MetaOpts.ExpDesign.X = Xtrain;
MetaOpts.ExpDesign.Y = Ytrain(:,1);   % mode1
meta1 = uq_createModel(MetaOpts);

MetaOpts.ExpDesign.Y = Ytrain(:,2);   % mode2
meta2 = uq_createModel(MetaOpts);

%% ---------- Create surrogate wrapper that calls the two meta models ----------
% Build a robust m-file that UQLab can call: uq_TTBI_surrogate.m
surName = 'uq_TTBI_surrogate.m';
fid = fopen(surName,'w');
fprintf(fid, 'function Y = uq_TTBI_surrogate(X)\n');
fprintf(fid, '%% Surrogate wrapper: returns N x 2 matrix for N x 4 input X\n');
fprintf(fid, 'n = size(X,1); Y = zeros(n,2);\n');
fprintf(fid, 'for ii = 1:n\n');
fprintf(fid, '  xrow = X(ii,:);\n');
fprintf(fid, '  y1 = uq_evalModel(''%s'', xrow);\n', meta1.Name);
fprintf(fid, '  y2 = uq_evalModel(''%s'', xrow);\n', meta2.Name);
fprintf(fid, '  Y(ii,:) = [y1, y2];\n');
fprintf(fid, 'end\n');
fclose(fid);

% Create UQLab model object for surrogate
SurModelOpts.mFile = 'uq_TTBI_surrogate';
SurModelOpts.isVectorized = false;
surrogateModel = uq_createModel(SurModelOpts);

%% ---------- Bayesian inversion using SURROGATE ----------
BayesOpts.Type = 'Inversion';
BayesOpts.Data = myData;
BayesOpts.Model = surrogateModel;   % use surrogate for fast MCMC
BayesOpts.Prior = myPriorDist;

% MCMC settings: surrogate is cheap so we can run larger chains; start moderate
BayesOpts.Solver.Type = 'MCMC';
BayesOpts.Solver.MCMC.Steps = 4000;
BayesOpts.Solver.MCMC.BurnIn = 1000;
BayesOpts.Solver.MCMC.NChains = 2;
BayesOpts.Solver.MCMC.Proposal.Cov = 0.05 * eye(4);   % small covariance (4x4)

fprintf('Running Bayesian inversion on surrogate (fast)...\n');
surBayes = uq_createAnalysis(BayesOpts);

% display / print results
uq_print(surBayes);
uq_display(surBayes);

%% ---------- Extract posterior mean for all 4 parameters ----------
R = surBayes.Results;
postMean = NaN(1,4);

% Preferred extraction: Posterior.Marginals
try
    if isfield(R,'Posterior') && isfield(R.Posterior,'Marginals')
        pm = R.Posterior.Marginals;
        for k=1:numel(pm)
            nm = pm(k).Name;
            switch lower(nm)
                case 'e', postMean(1) = pm(k).Moments(1);
                case 'i', postMean(2) = pm(k).Moments(1);
                case 'rho', postMean(3) = pm(k).Moments(1);
                case 'damping', postMean(4) = pm(k).Moments(1);
                otherwise
                    % sometimes name may include full string; try startsWith
                    if startsWith(lower(nm),'e'), postMean(1)=pm(k).Moments(1); end
                    if startsWith(lower(nm),'i'), postMean(2)=pm(k).Moments(1); end
                    if startsWith(lower(nm),'rho'), postMean(3)=pm(k).Moments(1); end
                    if startsWith(lower(nm),'damp'), postMean(4)=pm(k).Moments(1); end
            end
        end
    end
end

% fallback: compute from samples if any missing
if any(isnan(postMean))
    try
        if isfield(R,'PostProc')
            flds = fieldnames(R.PostProc);
            for i=1:numel(flds)
                fld = R.PostProc.(flds{i});
                if isstruct(fld) && isfield(fld,'Samples')
                    S = fld.Samples;
                    % columns correspond to parameters in same order as Prior
                    if size(S,2) >= 4
                        for j=1:4
                            if isnan(postMean(j)), postMean(j) = mean(S(:,j)); end
                        end
                    end
                    break;
                end
            end
        end
    catch
    end
end

if any(isnan(postMean))
    warning('Could not extract all posterior means automatically. Inspect surBayes.Results in workspace.');
end

fprintf('Posterior mean (surrogate inversion):\n E = %.6e Pa\n I = %.6e\n rho = %.3f kg/m^3\n damping.per = %.6f\n',...
    postMean(1), postMean(2), postMean(3), postMean(4));

%% ---------- Validate posterior by running TRUE TTBI once at posterior mean ----------
if ~any(isnan(postMean))
    fprintf('Evaluating TRUE TTBI at posterior mean to validate surrogate result...\n');
    % assign to Beam
    if evalin('base','exist(''Beam'',''var'')')
        B = evalin('base','Beam'); if ~isfield(B,'Prop'), B.Prop = struct(); end
    else
        B = struct(); B.Prop = struct();
    end
    B.Prop.E = postMean(1);
    B.Prop.I = postMean(2);
    B.Prop.rho = postMean(3);
    if ~isfield(B,'Damping'), B.Damping = struct(); end
    B.Damping.per = postMean(4);
    assignin('base','Beam',B);
    % run the full TTBI
    runPath = which('A00_Run'); if ~isempty(runPath), run(runPath); else run('A00_Run'); end

    % extract freqs_bridge
    try
        freqs_post = evalin('base','freqs_bridge');
    catch
        try freqs_post = evalin('base','Model.Freqs'); catch; freqs_post = []; end
    end
    if ~isempty(freqs_post) && numel(freqs_post) >= 2
        fprintf('TRUE TTBI at posterior mean -> mode1 = %.6f Hz, mode2 = %.6f Hz\n', freqs_post(1), freqs_post(2));
    else
        warning('Could not find freqs_bridge or Model.Freqs after final run.');
    end

    % Print final Beam values
    Bf = evalin('base','Beam');
    fprintf('Final Beam values in workspace:\n Beam.Prop.E = %.6e\n Beam.Prop.I = %.6e\n Beam.Prop.rho = %.3f\n Beam.Damping.per = %.6f\n',...
        Bf.Prop.E, Bf.Prop.I, Bf.Prop.rho, Bf.Damping.per);
else
    warning('Posterior mean contains NaNs; skipping final true TTBI validation.');
end

%% ---------- Plots ----------
% DOE scatter: mode1/mode2 vs E (color-coded)
figure;
subplot(2,1,1);
scatter(Xtrain(:,1), Ytrain(:,1), 50, 'filled'); xlabel('E (Pa)'); ylabel('Mode1 (Hz)'); title('DOE: Mode1 vs E');
subplot(2,1,2);
scatter(Xtrain(:,1), Ytrain(:,2), 50, 'filled'); xlabel('E (Pa)'); ylabel('Mode2 (Hz)'); title('DOE: Mode2 vs E');

% Posterior samples (trace + histogram) if available
% attempt to find samples in surBayes.Results
samples = [];
try
    if isfield(surBayes.Results,'PostProc')
        flds = fieldnames(surBayes.Results.PostProc);
        for i=1:numel(flds)
            fld = surBayes.Results.PostProc.(flds{i});
            if isstruct(fld) && isfield(fld,'Samples')
                samples = fld.Samples; break;
            end
        end
    end
end
if ~isempty(samples)
    figure;
    % 4 traces
    for j=1:4
        subplot(4,2,2*(j-1)+1);
        plot(samples(:,j)); ylabel(sprintf('param %d',j)); if j==1, title('MCMC traces'); end
        subplot(4,2,2*(j-1)+2);
        histogram(samples(:,j), 40); xlabel('value');
    end
end

% Compare target vs final predicted (if freqs_post exists)
if exist('freqs_post','var') && ~isempty(freqs_post)
    figure;
    plot([1 2], myData.y, 'ko-', 'MarkerFaceColor','k'); hold on;
    plot([1 2], freqs_post(1:2), 'bs--', 'LineWidth',1.5);
    legend('Target','True @ Posterior Mean');
    xticks([1 2]); xlabel('mode'); ylabel('frequency (Hz)');
    title('Target vs True @ Posterior Mean');
end

fprintf('Surrogate-based inversion workflow complete.\n');
