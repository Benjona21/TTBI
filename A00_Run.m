% Main script to run TTB-2D model

clear; clc;

% --------------------------- Definitions ---------------------------------

% ---- Train ----
A01_Train;

% ---- Track ----
A02_Track;

% ---- Bridge ----
A03_Bridge;

% ---- Options ----
A04_Options;



% --------------------------- Dynamic Calculations ------------------------

% Run full dynamic simulation (script assigns Sol to workspace)
B00_Calculations;
min(Beam.Mesh.Ele.L)
max(Beam.Mesh.Ele.L)
mean(Beam.Mesh.Ele.L)

% -------------------- Results processing and plotting --------------------

% Example plots (uncomment if needed)
% C01_ModelDeformationPlot(Calc,Model,Sol,Train);
% C02_TimeHistoryPlot(Model,Sol,Beam,Calc);

% Default plots
C03_TTB_2D_Plots;

% --------------------------- Static Analysis -----------------------------

% Run static analysis separately (keep in separate structure)
Sol_static = B64_Coupled_InitialStatic(Train.Veh, Model, Calc, Track);

% Save StaticU for plotting
Sol_static.Model.Nodal.StaticU = Sol_static.Model.Nodal.U0;

% Plot static bridge deflection
PlotBridgeDeflection(Sol_static, Model);

%------------------------Mode Analysis-------------------------------------

% Get bridge-only modes
[freqs_bridge, modes_bridge] = B90_ModalAnalysis(Model, [], Calc, false, 10);

% if Coup is not defined or not needed, use []
try
    Coup; % check existence
catch
    Coup = []; % define placeholder
end
[freqs_coupled, modes_coupled] = B90_ModalAnalysis(Model, Coup, Calc, true, 10);



% ---- End of script ----
