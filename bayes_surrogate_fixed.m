function bayes_surrogate_fixed(quickTest)
% bayes_surrogate_fixed(quickTest)
% Function wrapper for TTBI + UQLab surrogate inversion.
% quickTest = true  -> Ntrain = 5, small MCMC (fast, for testing)
% quickTest = false -> Ntrain = 60, larger MCMC (for real runs)

if nargin < 1
    quickTest = true;
end

%% Setup
clearvars -except quickTest  % safe: clear base, but keep input flag local in function
rng(100,'twister');

% ensure forward wrapper exists
if exist('uq_TTBI_forward_multi','file') ~= 2
    error('Missing forward wrapper uq_TTBI_forward_multi.m in path.');
end
uqlab;

%% Priors
E_mom   = [30, 4.5]*1e9;    % Pa (mean, std)
I_mom   = [1e-4, 2e-5];     % m^4 (mean, std)
rho_mom = [7850, 200];      % kg/m^3 (mean, std)
damp_mom= [0.02, 0.01];     % damping ratio (mean, std)

PriorOpts.Marginals(1).Name    = 'E';
PriorOpts.Marginals(1).Type    = 'Lognormal';
PriorOpts.Marginals(1).Moments = E_mom;

PriorOpts.Marginals(2).Name    = 'I';
PriorOpts.Marginals(2).Type    = 'Lognormal';
PriorOpts.Marginals(2).Moments = I_mom;

PriorOpts.Marginals(3).Name    = 'rho';
PriorOpts.Marginals(3).Type    = 'Lognormal';
PriorOpts.Marginals(3).Moments = rho_mom;

PriorOpts.Marginals(4).Name    = 'damping';
PriorOpts.Marginals(4).Type    = 'Lognormal';
PriorOpts.Marginals(4).Moments = damp_mom;

myPriorDist = uq_createInput(PriorOpts);

%% Targets
target_mode1 = 0.174;
target_mode2 = 0.864;
myData.Name = 'Mode frequencies (target)';
myData.y    = [target_mode1; target_mode2];
sigma_vec = [0.005; 0.01];
myData.Sigma = diag(sigma_vec.^2);

%% True forward model (wrapper)
ModelOpts.mFile = 'uq_TTBI_forward_multi';
ModelOpts.isVectorized = false;
trueModel = uq_createModel(ModelOpts);

%% DOE size & MCMC settings
if quickTest
    Ntrain_req = 5;
    mcmcSteps = 200; burnIn = 50; nChains = 1;
else
    Ntrain_req = 60;   % change as needed
    mcmcSteps = 2000; burnIn = 500; nChains = 2;
end
fprintf('quickTest=%d, Ntrain_req=%d\n', double(quickTest), Ntrain_req);

%% Generate DOE samples safely
Xtrain = uq_getSample(myPriorDist, Ntrain_req, 'LHS');  % N x 4

% Defensive shape check
[nRows, nCols] = size(Xtrain);
fprintf('DEBUG: Xtrain raw size = %d x %d\n', nRows, nCols);
if nCols == 1 && nRows == 4
    Xtrain = Xtrain.';
    [nRows, nCols] = size(Xtrain);
    fprintf('DEBUG: transposed Xtrain to %d x %d\n', nRows, nCols);
end
if nCols ~= 4, error('Xtrain must have 4 columns (parameters).'); end
if nRows < 1, error('No training samples produced.'); end
disp('First few Xtrain rows:'); disp(Xtrain(1:min(5,end),:));

%% DOE: evaluate forward (function-local loop indices)
nSamples = size(Xtrain,1);
Ytrain = nan(nSamples,2);

fprintf('Running %d training TTBI runs...\n', nSamples);
t0 = tic;
for kk = 1:nSamples
    iCurr = kk;              % local scalar protected from base clears
    Xi = Xtrain(iCurr,:);
    try
        Yi = uq_evalModel(trueModel, Xi);   % expects 1x2
        if ~isnumeric(Yi) || numel(Yi) < 2 || any(~isfinite(Yi))
            error('Bad forward output at sample %d', iCurr);
        end
        Ytrain(iCurr,:) = Yi(:).';
    catch ME
        warning('Train eval failed at %d: %s', iCurr, ME.message);
        Ytrain(iCurr,:) = [NaN, NaN];
    end
    if mod(iCurr,10) == 0 || iCurr==nSamples
        fprintf('  completed %d/%d (elapsed %.1f s)\n', iCurr, nSamples, toc(t0));
    end
end
fprintf('DOE completed (elapsed %.1f s)\n', toc(t0));

% Re-evaluate failed samples once
bad = any(isnan(Ytrain),2);
if any(bad)
    fprintf('Re-evaluating %d failed samples once...\n', sum(bad));
    idxBad = find(bad);
    for jj = 1:numel(idxBad)
        kk2 = idxBad(jj);
        try
            Yi = uq_evalModel(trueModel, Xtrain(kk2,:));
            if isnumeric(Yi) && numel(Yi) >= 2 && all(isfinite(Yi))
                Ytrain(kk2,:) = Yi(:).';
            else
                warning('Re-eval returned invalid data for sample %d', kk2);
            end
        catch ME2
            warning('Re-eval failed for sample %d: %s', kk2, ME2.message);
        end
    end
    rem = any(isnan(Ytrain),2);
    if any(rem)
        fprintf('Removing %d irrecoverable samples.\n', sum(rem));
        Xtrain(rem,:) = [];
        Ytrain(rem,:) = [];
    end
end

% ensure enough points
minPointsRequired = 4;
if size(Xtrain,1) < minPointsRequired
    error('Not enough valid training samples (%d).', size(Xtrain,1));
end
fprintf('Using %d training samples to build metamodels.\n', size(Xtrain,1));

% ---------- DIAGNOSTIC 1: check DOE and outputs ----------
fprintf('\n--- DIAGNOSTIC: DOE / forward outputs ---\n');
fprintf('Xtrain size = %d x %d\n', size(Xtrain,1), size(Xtrain,2));
uniqX = unique(Xtrain,'rows');
fprintf('Unique Xtrain rows = %d\n', size(uniqX,1));
disp('First few Xtrain rows:'); disp(Xtrain(1:min(10,end),:));

fprintf('Ytrain size = %d x %d\n', size(Ytrain,1), size(Ytrain,2));
for i=1:size(Ytrain,1)
    fprintf('  sample %2d: %g, %g\n', i, Ytrain(i,1), Ytrain(i,2));
end
yvec = Ytrain(:);
fprintf('Ytrain stats: min=%g max=%g mean=%g std=%g\n', min(yvec), max(yvec), mean(yvec), std(yvec));
if all(abs(yvec - yvec(1)) < eps*1e3)
    warning('DIAG: All Ytrain entries are (numerically) identical.');
end
fprintf('--- end diagnostic ---\n\n');

%% STEP A: direct sensitivity test (manual forward calls while varying E)
fprintf('\n--- STEP A: direct sensitivity test ---\n');
I_mean = 1e-4;
rho_mean = 7850;
damp_mean = 0.02;
Evals = [1e9, 1e10, 5e10, 1e11];

for k=1:numel(Evals)
    x_test = [Evals(k), I_mean, rho_mean, damp_mean];
    try
        y_q = uq_evalModel(trueModel, x_test);   % UQLab call
        fprintf('uq_evalModel: E=%g -> y = [%g, %g]\n', Evals(k), y_q(1), y_q(2));
    catch MEa
        fprintf('uq_evalModel failed for E=%g : %s\n', Evals(k), MEa.message);
    end
    try
        y_d = uq_TTBI_forward_multi(x_test);    % try direct call signature
        fprintf('Direct call sig1: E=%g -> y = [%g, %g]\n', Evals(k), y_d(1), y_d(2));
    catch
        try
            y_d2 = uq_TTBI_forward_multi(x_test, Model, Calc);
            fprintf('Direct call sig2: E=%g -> y = [%g, %g]\n', Evals(k), y_d2(1), y_d2(2));
        catch MEx
            fprintf('Direct calls unavailable or failed for E=%g\n', Evals(k));
        end
    end
end
fprintf('--- end STEP A ---\n\n');

%% Build Kriging metamodels (use unique names to avoid recursion)
MetaOpts.Type = 'Metamodel';
MetaOpts.MetaType = 'Kriging';
MetaOpts.Input = myPriorDist;

% create unique names using tempname -> make valid identifier
meta1Name = matlab.lang.makeValidName(['meta1_' tempname]);
meta2Name = matlab.lang.makeValidName(['meta2_' tempname]);

% Meta1
MetaOpts.ExpDesign.X = Xtrain;
MetaOpts.ExpDesign.Y = Ytrain(:,1);
MetaOpts.Name = meta1Name;
meta1 = uq_createModel(MetaOpts);

% Meta2
MetaOpts.ExpDesign.Y = Ytrain(:,2);
MetaOpts.Name = meta2Name;
meta2 = uq_createModel(MetaOpts);

% Quick sanity eval of metamodels (non-fatal)
try
    testx = Xtrain(1,:);
    y1test = uq_evalModel(meta1, testx);
    y2test = uq_evalModel(meta2, testx);
    fprintf('Sanity: meta1/meta2 evaluate -> [%g, %g]\n', y1test(1), y2test(1));
catch MEcheck
    warning('Sanity eval of meta1/meta2 failed: %s', MEcheck.message);
end

%% Create surrogate wrapper file that calls the named metamodels
surFile = fullfile(pwd,'uq_TTBI_surrogate.m');
fid = fopen(surFile,'w');
if fid < 0, error('Could not create surrogate file.'); end

% write a safe surrogate that calls the uniquely named metamodels by name
fprintf(fid, 'function Y = uq_TTBI_surrogate(X)\n');
fprintf(fid, '%% Surrogate: calls two kriging metamodels by name (auto-generated)\n');
fprintf(fid, 'if isempty(X), Y = []; return; end\n');
fprintf(fid, 'n = size(X,1); Y = zeros(n,2);\n');
fprintf(fid, 'for ii = 1:n\n');
fprintf(fid, '  xrow = X(ii,:);\n');
fprintf(fid, '  y1 = uq_evalModel(''%s'', xrow);\n', meta1.Name);
fprintf(fid, '  y2 = uq_evalModel(''%s'', xrow);\n', meta2.Name);
fprintf(fid, '  Y(ii,:) = [y1(:).'','' y2(:).''];\n');
fprintf(fid, 'end\nend\n');
fclose(fid);

SurModelOpts.mFile = 'uq_TTBI_surrogate';
SurModelOpts.isVectorized = false;
SurModelOpts.Name = matlab.lang.makeValidName(['surrogate_' tempname]);
surrogateModel = uq_createModel(SurModelOpts);
fprintf('Created surrogate model: %s (calls %s and %s)\n', SurModelOpts.Name, meta1.Name, meta2.Name);

%% Inversion using surrogate
BayesOpts.Type  = 'Inversion';
BayesOpts.Data  = myData;
BayesOpts.Model = surrogateModel;
BayesOpts.Prior = myPriorDist;

% Minimal MCMC settings (let UQLab build the proposal itself if used)
BayesOpts.Solver.Type            = 'MCMC';
BayesOpts.Solver.MCMC.Sampler    = 'MH';    % Metropolis–Hastings
BayesOpts.Solver.MCMC.NChains    = 1;

if quickTest
    BayesOpts.Solver.MCMC.Steps  = 200;     % small for debugging
    BayesOpts.Solver.MCMC.BurnIn = 50;
else
    BayesOpts.Solver.MCMC.Steps  = 2000;    % adjust later as needed
    BayesOpts.Solver.MCMC.BurnIn = 500;
end

% Avoid parallel complexity for now
BayesOpts.Solver.MCMC.UseParallel = false;

fprintf('Running Bayesian inversion on surrogate (fast)...\n');
% check prior
nParams = length(BayesOpts.Prior.Marginals);
fprintf('Number of prior marginals: %d\n', nParams);

% --- BY DEFAULT: use fallback MH to avoid UQLab recursion/OOM while debugging
% Set to false if you want to attempt uq_createAnalysis again.
useFallbackMH = true;

surBayes = [];
if ~useFallbackMH
    try
        surBayes = uq_createAnalysis(BayesOpts);
        uq_print(surBayes);
        uq_display(surBayes);
    catch MEu
        try
            rep = MEu.getReport('extended','hyperlinks','off');
        catch
            rep = MEu.message;
        end
        fprintf('UQLab uq_createAnalysis FAILED: %s\n', MEu.message);
        fidr = fopen('uq_createAnalysis_ERROR.txt','w');
        if fidr>0
            fprintf(fidr, '%s\n', rep);
            fclose(fidr);
        end
        try
            save('uq_createAnalysis_ERROR_workspace.mat','BayesOpts','surrogateModel','myPriorDist','myData','-v7.3');
        catch
            warning('Could not save workspace snapshot.');
        end
        useFallbackMH = true;
    end
else
    fprintf('Skipping uq_createAnalysis (useFallbackMH=true). Will run lightweight MH on surrogate.\n');
end

% If UQLab inversion failed or skipped, run a simple MH sampler on the surrogate directly
postMean = nan(1,4);
if useFallbackMH
    fprintf('Running fallback Metropolis-Hastings on surrogate (bypass UQLab inversion)...\n');
    if quickTest
        nsamp = 3000;
    else
        nsamp = 12000;
    end
    burn = round(0.2 * nsamp);
    thin = 1;
    D = numel(myPriorDist.Marginals);

    % -------------------------
    % Build prior mean initial point (robust to numeric-or-cell Moments)
    % -------------------------
    x0 = zeros(1,D);
    for ii=1:D
        m = myPriorDist.Marginals(ii);
        if isfield(m,'Moments') && ~isempty(m.Moments)
            if iscell(m.Moments)
                x0(ii) = m.Moments{1};
            else
                x0(ii) = m.Moments(1);
            end
        elseif isfield(m,'Parameters') && ~isempty(m.Parameters)
            x0(ii) = m.Parameters(1);
        else
            x0(ii) = 0;
        end
    end

    % -------------------------
    % Build prior variable estimates robustly (handles numeric or cell Moments)
    % -------------------------
    prop_scale = 0.02;
    priorVars = ones(D,1);
    for ii=1:D
        m = myPriorDist.Marginals(ii);
        if isfield(m,'Moments') && ~isempty(m.Moments) && numel(m.Moments) >= 2
            if iscell(m.Moments)
                priorVars(ii) = abs(m.Moments{2});
            else
                priorVars(ii) = abs(m.Moments(2));
            end
        elseif isfield(m,'Parameters') && numel(m.Parameters) >= 2 && strcmpi(m.Type,'normal')
            priorVars(ii) = (m.Parameters(2))^2;
        else
            priorVars(ii) = 1;
        end
    end

    propCov = diag(max(priorVars,eps) * prop_scale);
    L = chol(propCov,'lower');

    % Precompute likelihood pieces
    Sigma = myData.Sigma;
    Sinv = pinv(Sigma);
    y_obs = myData.y(:);

    % Helper: log prior via internal routine (no uq_evalPdf)
    logprior = @(xrow) logprior_helper(xrow, myPriorDist);

    % Initialize
    cur_x = x0;
    lp_cur = logprior(cur_x);
    ll_cur = loglikelihood_surrogate(surrogateModel, cur_x, y_obs, Sinv);
    logpost_cur = lp_cur + ll_cur;

    nkeep = floor((nsamp - burn)/thin);
    samples = nan(nkeep, D);
    accepted = 0;
    kkeep = 0;

    rng(42,'twister');
    for it = 1:nsamp
        z = L * randn(D,1);
        prop = (cur_x(:) + z)';
        lp_prop = logprior(prop);
        if ~isfinite(lp_prop)
            % reject
        else
            ll_prop = loglikelihood_surrogate(surrogateModel, prop, y_obs, Sinv);
            logpost_prop = lp_prop + ll_prop;
            if ~isfinite(logpost_prop)
                % reject
            else
                a = exp(min(0, logpost_prop - logpost_cur));
                if rand < a
                    cur_x = prop;
                    lp_cur = lp_prop;
                    ll_cur = ll_prop;
                    logpost_cur = logpost_prop;
                    accepted = accepted + 1;
                end
            end
        end
        if it > burn && mod(it-burn, thin) == 0
            kkeep = kkeep + 1;
            samples(kkeep,:) = cur_x;
        end
    end

    accRate = accepted / nsamp;
    fprintf('Fallback MH done. Acceptance rate = %.3f. Kept %d samples.\n', accRate, kkeep);

    % Compute posterior mean from samples (if any)
    if kkeep > 0
        postMean = mean(samples,1);
    else
        warning('Fallback MH produced no samples; posterior mean remains NaN.');
    end

else
    % Extract posterior mean from surBayes.Results if UQLab succeeded
    try
        R = surBayes.Results;
        if isfield(R,'Posterior') && isfield(R.Posterior,'Marginals')
            pm = R.Posterior.Marginals;
            for kk=1:numel(pm)
                name = lower(pm(kk).Name);
                % Moments might be cell or numeric
                mom1 = tryGetMoment(pm(kk),1);
                if startsWith(name,'e'), postMean(1) = mom1; end
                if startsWith(name,'i'), postMean(2) = mom1; end
                if startsWith(name,'rho'), postMean(3) = mom1; end
                if startsWith(name,'damp'), postMean(4) = mom1; end
            end
        end
    catch
        try
            R = surBayes.Results;
            flds = fieldnames(R.PostProc);
            for i = 1:numel(flds)
                fld = R.PostProc.(flds{i});
                if isstruct(fld) && isfield(fld,'Samples')
                    S = fld.Samples;
                    if size(S,2) >= 4
                        for j=1:4
                            if isnan(postMean(j)), postMean(j) = mean(S(:,j)); end
                        end
                    end
                    break;
                end
            end
        catch
            warning('Could not extract posterior mean from UQLab results.');
        end
    end
end

fprintf('\nPosterior mean (surrogate / fallback):\n E = %.6e Pa\n I = %.6e\n rho = %.3f\n damping = %.6f\n',...
    postMean(1), postMean(2), postMean(3), postMean(4));

%% Validate on true model (one run)
if any(isnan(postMean))
    warning('Could not determine posterior mean; skipping true-model validation.');
else
    try
        Ytrue = uq_evalModel(trueModel, postMean);
        fprintf('True TTBI at surrogate posterior mean -> mode1 = %.6f, mode2 = %.6f\n', Ytrue(1), Ytrue(2));
    catch ME3
        warning('True TTBI validation failed: %s', ME3.message);
    end
end

%% Plots (simple)
figure;
subplot(2,1,1); scatter(Xtrain(:,1), Ytrain(:,1), 'filled'); xlabel('E (Pa)'); ylabel('Mode1 (Hz)'); title('DOE: Mode1 vs E');
subplot(2,1,2); scatter(Xtrain(:,1), Ytrain(:,2), 'filled'); xlabel('E (Pa)'); ylabel('Mode2 (Hz)'); title('DOE: Mode2 vs E');

fprintf('bayes_surrogate_fixed completed.\n');
end

%% ---------------------------------------------------------------------
%% Local helper: log-likelihood using surrogate model (keeps main function tidy)
%% ---------------------------------------------------------------------
function ll = loglikelihood_surrogate(surrogateModel, xrow, y_obs, Sinv)
    % returns scalar log-likelihood (up to normalization constant)
    try
        y_pred = uq_evalModel(surrogateModel, xrow(:)');
        if ~isnumeric(y_pred) || numel(y_pred) < numel(y_obs)
            ll = -Inf;
            return;
        end
        diffv = y_pred(:) - y_obs;
        ll = -0.5 * (diffv' * Sinv * diffv);
    catch
        ll = -Inf;
    end
end

%% ---------------------------------------------------------------------
%% Local helper: safe extraction of first moment (handles numeric or cell)
%% ---------------------------------------------------------------------
function m1 = tryGetMoment(marginal, idx)
    m1 = NaN;
    if nargin < 2, idx = 1; end
    if isfield(marginal,'Moments') && ~isempty(marginal.Moments) && numel(marginal.Moments) >= idx
        if iscell(marginal.Moments)
            mval = marginal.Moments{idx};
        else
            mval = marginal.Moments(idx);
        end
        if isnumeric(mval)
            m1 = mval;
        end
    end
    % fallback: try Parameters[1]
    if isnan(m1) && isfield(marginal,'Parameters') && ~isempty(marginal.Parameters)
        m1 = marginal.Parameters(1);
    end
end

%% ---------------------------------------------------------------------
%% Local helper: robust log-prior evaluation (no uq_evalPdf dependency)
%% ---------------------------------------------------------------------
function lp = logprior_helper(xrow, priorDist)
    lp = 0;
    D = numel(priorDist.Marginals);
    if numel(xrow) ~= D
        lp = -Inf; return;
    end
    for ii = 1:D
        m = priorDist.Marginals(ii);
        x = xrow(ii);
        mType = lower(m.Type);
        try
            % obtain moments in numeric form (mean, std) if present
            if isfield(m,'Moments') && ~isempty(m.Moments)
                if iscell(m.Moments)
                    mom = m.Moments;
                else
                    mom = num2cell(m.Moments);
                end
            else
                mom = {};
            end
        catch
            mom = {};
        end

        switch mType
            case 'lognormal'
                % assume Moments = [mean, std] of the lognormal (not log-space)
                if numel(mom) >= 2
                    mmean = mom{1};
                    mstd  = mom{2};
                    % protect
                    if ~(isnumeric(mmean) && isnumeric(mstd) && mmean>0 && mstd>=0)
                        lp = -Inf; return;
                    end
                    % convert to log-space parameters
                    sigma_ln = sqrt(log(1 + (mstd^2)/(mmean^2)));
                    mu_ln = log(mmean) - 0.5 * sigma_ln^2;
                    if x <= 0
                        lp = -Inf; return;
                    end
                    % manual logpdf of lognormal
                    logpdf = -log(x) - 0.5*log(2*pi*sigma_ln^2) - (log(x)-mu_ln).^2./(2*sigma_ln^2);
                    lp = lp + logpdf;
                else
                    % fallback: if Parameters given use them (rare)
                    if isfield(m,'Parameters') && numel(m.Parameters) >= 2
                        % assume Parameters = [mu_log, sigma_log]
                        mu_ln = m.Parameters(1);
                        sigma_ln = m.Parameters(2);
                        if x <= 0, lp = -Inf; return; end
                        logpdf = -log(x) - 0.5*log(2*pi*sigma_ln^2) - (log(x)-mu_ln).^2./(2*sigma_ln^2);
                        lp = lp + logpdf;
                    else
                        % weak fallback (flat-ish)
                        lp = lp + 0;
                    end
                end

            case {'normal','gaussian'}
                % use Moments or Parameters
                if numel(mom) >= 2
                    mu = mom{1}; sigma = mom{2};
                elseif isfield(m,'Parameters') && numel(m.Parameters) >= 2
                    mu = m.Parameters(1); sigma = m.Parameters(2);
                else
                    mu = 0; sigma = 1;
                end
                if sigma <= 0, lp = -Inf; return; end
                logpdf = -0.5*log(2*pi*sigma^2) - 0.5*((x-mu).^2)./(sigma^2);
                lp = lp + logpdf;

            case 'uniform'
                if isfield(m,'Parameters') && numel(m.Parameters)>=2
                    a = m.Parameters(1); b = m.Parameters(2);
                    if x < a || x > b
                        lp = -Inf; return;
                    end
                    lp = lp + (-log(b - a));
                else
                    lp = lp + 0;
                end

            otherwise
                % unsupported marginal type: attempt to use Moments (weak)
                if numel(mom) >= 2 && isnumeric(mom{2}) && mom{2} > 0
                    mu = mom{1}; sigma = mom{2};
                    logpdf = -0.5*log(2*pi*sigma^2) - 0.5*((x-mu).^2)./(sigma^2);
                    lp = lp + logpdf;
                else
                    % no info: assume weak flat prior (add zero)
                    lp = lp + 0;
                end
        end
    end
end
