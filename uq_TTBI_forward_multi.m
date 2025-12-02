function Y = uq_TTBI_forward_multi(X)
% uq_TTBI_forward_multi - forward wrapper for TTBI (safe, init-once)
% Input X = [E, I, rho, damping]
% This wrapper initializes the project once, then for each call overrides Beam
% and runs only the dynamic calculation + modal analysis to obtain frequencies.

% Vectorized support
if size(X,1) > 1
    Y = zeros(size(X,1),2);
    for ii = 1:size(X,1)
        Y(ii,:) = uq_TTBI_forward_multi(X(ii,:));
    end
    return;
end

% Validate input
if ~isnumeric(X) || numel(X) ~= 4
    error('uq_TTBI_forward_multi:BadInput', 'Input X must be a numeric 1x4 vector: [E, I, rho, damping]');
end

% Unpack sample
E_val    = X(1);
I_val    = X(2);
rho_val  = X(3);
damp_val = X(4);

% Default return if error
Y = [NaN, NaN];

try
    % --------------------------
    % 1) Run initialization ONCE in base workspace
    % --------------------------
    initialized = false;
    try
        initialized = evalin('base','exist(''TTBI_initialized'',''var'') && TTBI_initialized;');
    catch
        initialized = false;
    end

    if ~initialized
        fprintf('Initializing TTBI project in base workspace (this runs once)...\n');
        % Run A01..A04 in base (use script names as in your A00_Run)
        if exist('A01_Train.m','file')==2
            evalin('base','A01_Train;');
        end
        if exist('A02_Track.m','file')==2
            evalin('base','A02_Track;');
        end
        if exist('A03_Bridge.m','file')==2
            evalin('base','A03_Bridge;');
        end
        if exist('A04_Options.m','file')==2
            evalin('base','A04_Options;');
        end
        % Set flag
        evalin('base','TTBI_initialized = true;');
    end

    % --------------------------
    % 2) Override Beam in base workspace for this sample
    % --------------------------
    % Fetch existing Beam if present, else create
    try
        hasBeam = evalin('base','exist(''Beam'',''var'')');
    catch
        hasBeam = 0;
    end
    if hasBeam
        B = evalin('base','Beam');
        if ~isstruct(B), B = struct(); end
    else
        B = struct();
    end
    if ~isfield(B,'Prop'),    B.Prop = struct(); end
    if ~isfield(B,'Damping'), B.Damping = struct(); end

    % Assign sample values (adjust damping conversion if needed)
    B.Prop.E   = E_val;
    B.Prop.I   = I_val;
    B.Prop.rho = rho_val;
    % If your solver expects damping in percent (e.g. 2.7) convert:
    % B.Damping.per = damp_val * 100;
    B.Damping.per = damp_val; % keep as-is; change above line if you need *100

    % Write to base
    assignin('base','Beam',B);

    % --------------------------
    % 3) Run calculations for this sample
    % --------------------------
    % Set skip-flag so interactive plots don't block
    assignin('base','SKIP_INTERACTIVE_PAUSES', true);

    % Run dynamic calculations (B00_Calculations)
    if exist('B00_Calculations.m','file')==2
        evalin('base','try B00_Calculations; catch MEtmp, warning(''B00_Calculations failed: %s'', MEtmp.message); end;');
    else
        warning('B00_Calculations.m not found on path.');
    end

    % Optionally run default plots (these should honour SKIP_INTERACTIVE_PAUSES)
    if exist('C03_TTB_2D_Plots.m','file')==2
        evalin('base','try C03_TTB_2D_Plots; catch MEtmp, warning(''C03_TTB_2D_Plots failed: %s'', MEtmp.message); end;');
    end

    % Static analysis (optional)
    if exist('B64_Coupled_InitialStatic.m','file')==2
        evalin('base','try Sol_static = B64_Coupled_InitialStatic(Train.Veh, Model, Calc, Track); catch MEtmp, warning(''B64_Coupled_InitialStatic failed: %s'', MEtmp.message); end;');
        % Make sure field exists as some scripts expect it
        evalin('base','try Sol_static.Model.Nodal.StaticU = Sol_static.Model.Nodal.U0; catch, end;');
    end

    % Modal analysis to compute freqs_bridge
    if exist('B90_ModalAnalysis.m','file')==2
        evalin('base','try [freqs_bridge, modes_bridge] = B90_ModalAnalysis(Model, [], Calc, false, 10); catch MEtmp, warning(''B90_ModalAnalysis failed: %s'', MEtmp.message); end;');
    else
        warning('B90_ModalAnalysis.m not found on path.');
    end

    % --------------------------
    % 4) Retrieve frequencies and return
    % --------------------------
    if evalin('base','exist(''freqs_bridge'',''var'')')
        fb = evalin('base','freqs_bridge;');
        if isnumeric(fb) && numel(fb) >= 2
            Y = fb(1:2).';
        else
            warning('freqs_bridge exists but is invalid; returning NaNs.');
            Y = [NaN, NaN];
        end
    else
        warning('freqs_bridge not produced; returning NaNs.');
        Y = [NaN, NaN];
    end

    % Clear skip-flag
    try; evalin('base','clear SKIP_INTERACTIVE_PAUSES;'); end

catch ME
    % Ensure skip flag removed and surface error
    try; evalin('base','clear SKIP_INTERACTIVE_PAUSES;'); end
    warning('uq_TTBI_forward_multi encountered an error: %s', ME.message);
    % leave Y as NaNs so DOE can continue
end

end
