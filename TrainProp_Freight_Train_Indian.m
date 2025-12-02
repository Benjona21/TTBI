
% These vehicle properties are taken from:
% 2022_VSD_Calibration and validation of a freight wagon dynamic model in operating   
%  conditions based on limited experimental data
%   Mobility, 30:3-4, 295-313, DOI: 10.1080/00423119808969454

% Note: The vehicle model presented in the source document is in 3D. Therefore,
%   some of the properties have to be multiplied by 2 to reduce the model to 2D

Train.Veh(veh_num).Body.m  = 41100;       % Main body mass [kg]
Train.Veh(veh_num).Body.I  = 673000;      % Main body mass moment of inertia [kg*m^2]
Train.Veh(veh_num).Body.L  = 10;          % Main body length [m] (from bogie to bogie)
Train.Veh(veh_num).Body.Le = [1,1]*(2+2); % Additional distance [m], front and back

Train.Veh(veh_num).Bogie.num = 2;         
Train.Veh(veh_num).Bogie.m   = [1,1]*205;     % Bogie masses [kg]
Train.Veh(veh_num).Bogie.I   = [1,1]*312;     % Bogie inertia [kg*m^2]
Train.Veh(veh_num).Bogie.L   = [1,1]*1.28*2;  % Bogie wheelbase length [m]

Train.Veh(veh_num).Wheels.num = 4;
Train.Veh(veh_num).Wheels.m   = [1,1,1,1]*1247;  % Wheel masses [kg]

% ================== Suspension (System Parameters from Table 1) ==================

% --- Primary suspension ---
Train.Veh(veh_num).Susp.Prim.k = [1,1,1,1]*4.5e6;   % Primary lateral stiffness [N/m]
Train.Veh(veh_num).Susp.Prim.c = [1,1,1,1]*3600;    % Primary lateral damping [Ns/m]

% --- Secondary suspension ---
Train.Veh(veh_num).Susp.Sec.k_lat  = [1,1]*2.345e6;   % Secondary lateral stiffness [N/m]
Train.Veh(veh_num).Susp.Sec.k_tors = [1,1]*2.3275e6;  % Secondary torsion stiffness [N/m]
Train.Veh(veh_num).Susp.Sec.k_vert = [1,1]*4.655e5;   % Secondary vertical stiffness [N/m]

Train.Veh(veh_num).Susp.Sec.c_lat  = [1,1]*1.75e4;    % Secondary lateral damping [Ns/m]
Train.Veh(veh_num).Susp.Sec.c_tors = [1,1]*5.0e5;     % Secondary torsional damping [Ns/m]

Train.Veh(veh_num).Susp.Prim.k = [1,1,1,1]*1860e3*2;      % Primary suspension stiffness [N/m]
Train.Veh(veh_num).Susp.Prim.c = [1,1,1,1]*16.7e3*2;         % Primary suspension viscous damping [Ns/m]
Train.Veh(veh_num).Susp.Sec.k = [1,1]*10e12*2;            % Secondary suspension stiffness [N/m]
Train.Veh(veh_num).Susp.Sec.c = [1,1]*0*2;             % Secondary suspension viscous damping [Ns/m]


% ---- End of script ----