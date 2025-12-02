function [Calc] = B25_WheelProfiles(Calc,Veh)

% Calculates the profile under each wheel
%
% *************************************************************************
% *** Script part of TTB-2D tool for Matlab environment.                ***
% *** Licensed under the GNU General Public License v3.0                ***
% *************************************************************************
disp('>>> ENTERED B25_WheelProfiles <<<');

% ======= BEGIN: profile unit check & diagnostics =======
if isfield(Calc,'Profile') && isfield(Calc.Profile,'h') && isfield(Calc.Profile,'x')
    max_h = max(abs(Calc.Profile.h));
    max_x = max(abs(Calc.Profile.x));
    fprintf('DEBUG: profile max_h = %g, max_x = %g\n', max_h, max_x);
    % Heuristic: if vertical coords > 10 then probably mm (rail/wheel heights rarely >10 m)
    if max_h > 10 || max_x > 10000
        warning('Calc.Profile appears to be in mm - converting to meters (÷1000).');
        Calc.Profile.h = Calc.Profile.h / 1000;
        Calc.Profile.x = Calc.Profile.x / 1000;
        fprintf('Converted Calc.Profile units mm->m. New max_h = %g, max_x = %g\n', ...
            max(abs(Calc.Profile.h)), max(abs(Calc.Profile.x)));
    end
    fprintf('Profile check: min x = %g, max x = %g, min h = %g, max h = %g\n', ...
        min(Calc.Profile.x), max(Calc.Profile.x), min(Calc.Profile.h), max(Calc.Profile.h));
else
    warning('Calc.Profile missing fields for unit check.');
end
% ======= END: profile unit check & diagnostics =======

for veh_num = 1:Veh(1).Tnum
    
    % Initialize variables
    Calc.Veh(veh_num).x_path = zeros(Veh(veh_num).Wheels.num, Calc.Solver.num_t);
    Calc.Veh(veh_num).h_path = Calc.Veh(veh_num).x_path;

    % Profile for each wheel
    interp_method = 'pchip';    % Piecewise cubic interpolation
    for wheel = 1:Veh(veh_num).Wheels.num
        if isempty(Veh(veh_num).Ax_dist)
            ax_dist_val = 0;
        else
            ax_idx = min(wheel, numel(Veh(veh_num).Ax_dist));
            ax_dist_val = Veh(veh_num).Ax_dist(ax_idx);
        end

        Calc.Veh(veh_num).x_path(wheel,:) = ...
            Calc.Position.x(Calc.Time.t_0_ind:Calc.Time.t_end_ind) ...
            - ax_dist_val - Veh(veh_num).First_wheel_dist;

        Calc.Veh(veh_num).h_path(wheel,:) = ...
            interp1(Calc.Profile.x, Calc.Profile.h, ...
            Calc.Veh(veh_num).x_path(wheel,:), interp_method);
    end

    % Remove NaNs
    Calc.Veh(veh_num).h_path(Calc.Veh(veh_num).x_path < Calc.Profile.x(1)) = Calc.Profile.h(1);
    Calc.Veh(veh_num).h_path(Calc.Veh(veh_num).x_path > Calc.Profile.x(end)) = Calc.Profile.h(end);

    % 1st derivative in time 
    Calc.Veh(veh_num).hd_path = diff(Calc.Veh(veh_num).h_path, 1, 2) / Calc.Solver.dt;
    Calc.Veh(veh_num).hd_path = [Calc.Veh(veh_num).hd_path(:,1), Calc.Veh(veh_num).hd_path];

    % 2nd derivative in time
    Calc.Veh(veh_num).hdd_path = diff(Calc.Veh(veh_num).hd_path, 1, 2) / Calc.Solver.dt;
    Calc.Veh(veh_num).hdd_path = [Calc.Veh(veh_num).hdd_path(:,1), Calc.Veh(veh_num).hdd_path];

    % First point of profile for each wheel at level zero
    Calc.Veh(veh_num).h_path = Calc.Veh(veh_num).h_path - ...
        Calc.Veh(veh_num).h_path(:,1) * ones(1, size(Calc.Veh(veh_num).h_path, 2));

end

end
