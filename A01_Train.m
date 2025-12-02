% Definitions for Train
% Not a function.
% Defines the content of the variable Train.

% *************************************************************************
% *** Script part of TTB-2D tool for Matlab environment.                ***
% *** Licensed under the GNU General Public License v3.0                ***
% *** Author: Daniel Cantero (daniel.cantero@ntnu.no)                   ***
% *** For help, modifications, and collaboration contact the author.    ***
% *************************************************************************



% -------------------------------------------------------------------------
% TRAIN SPEED SETTINGS
% -------------------------------------------------------------------------

use_random_speed = false;   % << set true for random, false for fixed

if use_random_speed
    % --- random speed (uniform within ±20% of mean) ---
    mean_speed_kmh = 135.1;    % mean speed
    variation = 0.20;          % ±20%
    random_speed_kmh = mean_speed_kmh * (1 - variation + 2*variation*rand);
    Train.vel = random_speed_kmh / 3.6;  % [m/s]
    fprintf('Chosen train speed = %.1f km/h (%.3f m/s)\n', random_speed_kmh, Train.vel);
else
    % --- fixed speed ---
    fixed_speed_kmh = 100;     % << set your fixed train speed here
    Train.vel = fixed_speed_kmh / 3.6;   % [m/s]
    fprintf('Chosen train speed = %.1f km/h (%.3f m/s)\n', fixed_speed_kmh, Train.vel);
end

% Copy velocity also into first vehicle struct
Train.Veh(1).vel = Train.vel;


% -------------------------------------------------------------------------
% TRAIN VEHICLE DEFINITIONS
% -------------------------------------------------------------------------

% File loading path
Train.Load.path = '';
freightTrainRun = false;  % Initialize the flag

% Definition of successive vehicles
veh_num = 1; 
run([Train.Load.path, 'TrainProp_Freight_Train_Indian_Loco']);  % Locomotive

veh_num = 2; 
freightTrainRun = true;  
run([Train.Load.path, 'TrainProp_Freight_Train_Trolley']);      % Trolley

veh_num = 3; 
run([Train.Load.path, 'TrainProp_Freight_Train_Wagon2']);       % Wagon2

veh_num = 4; run([Train.Load.path,'TrainProp_Freight_Train_Wagon3']);
veh_num = 5; run([Train.Load.path,'TrainProp_Freight_Train_Wagon4']);
veh_num = 6; run([Train.Load.path,'TrainProp_Freight_Train_Wagon5']);
veh_num = 7; run([Train.Load.path,'TrainProp_Freight_Train_Wagon6']);


% -------------------------------------------------------------------------
% OPTIONAL: Alternative predefined trainsets
% -------------------------------------------------------------------------

% Additional vehicle/wagon properties included in TTB-2D are:

% % AVE S103 ICE3 configuration with 8 coaches
% veh_num = 1; run([Train.Load.path,'TrainProp_AVE_S103_ICE3_Velaro_E_C1']);
% veh_num = 2; run([Train.Load.path,'TrainProp_AVE_S103_ICE3_Velaro_E_C2367']);
% veh_num = 3; run([Train.Load.path,'TrainProp_AVE_S103_ICE3_Velaro_E_C2367']);
% veh_num = 4; run([Train.Load.path,'TrainProp_AVE_S103_ICE3_Velaro_E_C45']);
% veh_num = 5; run([Train.Load.path,'TrainProp_AVE_S103_ICE3_Velaro_E_C45']);
% veh_num = 6; run([Train.Load.path,'TrainProp_AVE_S103_ICE3_Velaro_E_C2367']);
% veh_num = 7; run([Train.Load.path,'TrainProp_AVE_S103_ICE3_Velaro_E_C2367']);
% veh_num = 8; run([Train.Load.path,'TrainProp_AVE_S103_ICE3_Velaro_E_C8']);

% % Eurostar configuration
% veh_num = 1; run([Train.Load.path,'TrainProp_Eurostar_Locomotive']);
% veh_num = 2; run([Train.Load.path,'TrainProp_Eurostar_EC1']);
% veh_num = 3; run([Train.Load.path,'TrainProp_Eurostar_EC2_EC8']);
% veh_num = 4; run([Train.Load.path,'TrainProp_Eurostar_EC2_EC8']);
% veh_num = 5; run([Train.Load.path,'TrainProp_Eurostar_EC2_EC8']);
% veh_num = 6; run([Train.Load.path,'TrainProp_Eurostar_EC2_EC8']);
% veh_num = 7; run([Train.Load.path,'TrainProp_Eurostar_EC2_EC8']);
% veh_num = 8; run([Train.Load.path,'TrainProp_Eurostar_EC2_EC8']);
% veh_num = 9; run([Train.Load.path,'TrainProp_Eurostar_EC2_EC8']);
% veh_num = 10; run([Train.Load.path,'TrainProp_Eurostar_EC9']);
% veh_num = 11; run([Train.Load.path,'TrainProp_Eurostar_Locomotive']);

% % Chinese Star (Example: Locomotive + 3 wagons)
% veh_num = 1; run([Train.Load.path,'TrainProp_ChineseStarPowerCar']);
% veh_num = 2; run([Train.Load.path,'TrainProp_DoubleDeckPassengerCoach']);
% veh_num = 3; run([Train.Load.path,'TrainProp_DoubleDeckPassengerCoach']);
% veh_num = 4; run([Train.Load.path,'TrainProp_DoubleDeckPassengerCoach']);

% % Pioneer M vehicle
% veh_num = 1; run([Train.Load.path,'TrainProp_Pioneer_M_vehicle']);

% % Pioneer R vehicle
% veh_num = 1; run([Train.Load.path,'TrainProp_Pioneer_R_vehicle']);

% % Shinkansen S300
% veh_num = 1; run([Train.Load.path,'TrainProp_ShinkansenS300']);


clear veh_num

% ---- End of script ----
