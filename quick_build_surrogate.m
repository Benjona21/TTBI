%% Quick inversion on surrogate + one true-model validation
% Requires surrogateModel, myPriorDist, myData in workspace

if ~exist('surrogateModel','var') || ~exist('myPriorDist','var') || ~exist('myData','var')
    error('Missing surrogateModel, myPriorDist or myData in workspace. Run quick_build_surrogate first.');
end

% --- Inversion options (safe, quick MH) ---
BayesOpts = struct();
BayesOpts.Type = 'Inversion';
BayesOpts.Data = myData;
BayesOpts.Model = surrogateModel;
BayesOpts.Prior = myPriorDist;

BayesOpts.Solver.Type = 'MCMC';
BayesOpts.Solver.MCMC.Steps = 1000;      % increase if you want better sampling
BayesOpts.Solver.MCMC.BurnIn = 200;
BayesOpts.Solver.MCMC.NChains = 1;
BayesOpts.Solver.MCMC.Sampler = 'MH';    % robust with single chain
BayesOpts.Solver.MCMC.Proposal.Cov = 0.02 * eye(4); % tune scale if acceptance too low/high
BayesOpts.Solver.MCMC.UseParallel = false;
BayesOpts.Solver.MCMC.Display = 'text';

fprintf('Starting surrogate inversion (MH, %d steps)...\n', BayesOpts.Solver.MCMC.Steps);
tic;
surBayes = uq_createAnalysis(BayesOpts);
fprintf('Inversion finished in %.1f s\n', toc);

% --- Extract samples (robust) ---
Samples = [];
if isfield(surBayes.Results,'PostProc')
    flds = fieldnames(surBayes.Results.PostProc);
    for ii = 1:numel(flds)
        fld = surBayes.Results.PostProc.(flds{ii});
        if isstruct(fld) && isfield(fld,'Samples')
            Samples = fld.Samples;
            break;
        end
    end
end
if isempty(Samples)
    error('Could not find posterior samples in surrogate inversion results.');
end

% Remove burn-in
burn = BayesOpts.Solver.MCMC.BurnIn;
if size(Samples,1) <= burn
    warning('Number of samples <= burn-in; skipping burn removal.');
    Suse = Samples;
else
    Suse = Samples(burn+1:end,:);
end

paramNames = {'E','I','rho','damping'};
postMean = mean(Suse,1);

fprintf('\nPosterior mean (surrogate):\n E = %.6e Pa\n I = %.6e\n rho = %.3f\n damping = %.6f\n', ...
    postMean(1), postMean(2), postMean(3), postMean(4));

% --- Validate on TRUE model once at posterior mean ---
fprintf('Running true forward at posterior mean (1 expensive call)...\n');
try
    Ytrue = uq_evalModel(@(x) uq_evalModel(surrogateModel.model, x), postMean); 
    % The above is a placeholder: we must call true wrapper uq_TTBI_forward_multi
    % So call the true wrapper directly:
    Ytrue = uq_TTBI_forward_multi(postMean); % this will call A00_Run once
    fprintf('True TTBI -> mode1 = %.6f, mode2 = %.6f\n', Ytrue(1), Ytrue(2));
catch ME
    warning('True-model validation failed: %s', ME.message);
end

% --- Plots: traces and histograms ---
figure('Name','Posterior traces & histograms','NumberTitle','off','Units','normalized','Position',[0.05 0.05 0.9 0.85]);
npar = size(Suse,2);
for p = 1:npar
    subplot(npar,2,2*(p-1)+1);
    plot(Suse(:,p)); title([paramNames{p} ' trace']); ylabel(paramNames{p});
    subplot(npar,2,2*(p-1)+2);
    histogram(Suse(:,p),40); title([paramNames{p} ' histogram']);
end

% --- Save results ---
save('bayes_quick_results.mat','surBayes','Samples','Suse','postMean','Ytrue','-v7.3');
fprintf('Saved results to bayes_quick_results.mat\n');
