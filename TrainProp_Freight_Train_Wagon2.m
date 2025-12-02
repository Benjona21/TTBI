% These vehicle properties are taken from:
% 2022_VSD_Calibration and validation of a freight wagon dynamic model in operating   
%  conditions based on limited experimental data
%   Mobility, 30:3-4, 295-313, DOI: 10.1080/00423119808969454

% Note: The vehicle model presented in the source document is in 3D. Therefore,
%   some of the properties have to be multiplied by 2 to reduce the model to 2D


Train.Veh(veh_num).Body.m  = 26500;       % Main body mass [kg]
Train.Veh(veh_num).Body.I  = 673000;      % Main body mass moment of inertia [kg*m^2]
Train.Veh(veh_num).Body.L  = 13.7;          % Main body length [m] (from bogie to bogie)
Train.Veh(veh_num).Body.Le = [1,1]*(0.85+0.85); % Additional distance [m], front and back
Train.Veh(veh_num).Bogie.num = 2;         
Train.Veh(veh_num).Bogie.m   = [1,1]*205;     % Bogie masses [kg]
Train.Veh(veh_num).Bogie.I   = [1,1]*312;     % Bogie inertia [kg*m^2]
Train.Veh(veh_num).Bogie.L   = [1,1]*1.13*2;  % Bogie wheelbase length [m]
Train.Veh(veh_num).Wheels.num = 4;
Train.Veh(veh_num).Wheels.m   = [1,1,1,1]*600;  % Wheel masses [kg]
Train.Veh(veh_num).Susp.Prim.k = [1,1,1,1]*1077e3*2;      % Primary suspension stiffness [N/m]
Train.Veh(veh_num).Susp.Prim.c = [1,1,1,1]*82e3*2;         % Primary suspension viscous damping [Ns/m]
Train.Veh(veh_num).Susp.Sec.k = [1,1]*1695e3*2;            % Secondary suspension stiffness [N/m]
Train.Veh(veh_num).Susp.Sec.c = [1,1]*118e3*2;             % Secondary suspension viscous damping [Ns/m]

% ---- End of script ----