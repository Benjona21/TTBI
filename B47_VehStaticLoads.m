function [Veh] = B47_VehStaticLoads(Veh,Calc)

% Calculates the static loads of the vehicles using their system matrices 
%
% *************************************************************************
% *** Script part of TTB-2D tool for Matlab environment.                ***
% *************************************************************************

disp('================ ENTERED B47_VehStaticLoads ================');

% ======= BEGIN: mass auto-scaler =======
for v = 1:Veh(1).Tnum
    fprintf('DEBUG before conversion: Veh %d Body mass=%g, Bogie mass=%g, Wheel masses=%s\n', ...
        v, Veh(v).Body.m, Veh(v).Bogie.m, mat2str(Veh(v).Wheels.m));
    if Veh(v).Body.m > 0 && Veh(v).Body.m < 2000
        Veh(v).Body.m   = Veh(v).Body.m   * 1000;
        Veh(v).Bogie.m  = Veh(v).Bogie.m  * 1000;
        Veh(v).Wheels.m = Veh(v).Wheels.m * 1000;
        fprintf('Auto-converted Vehicle %d masses from tonnes->kg (×1000).\n', v);
    end
    fprintf('DEBUG after conversion: Veh %d Body mass=%g, Bogie mass=%g, Wheel masses=%s\n', ...
        v, Veh(v).Body.m, Veh(v).Bogie.m, mat2str(Veh(v).Wheels.m));
end
% ======= END: mass auto-scaler =======

for veh_num = 1:Veh(1).Tnum

    % --- External forces (Mass * gravity)
    g = Calc.Cte.grav;
    M = Veh(veh_num).SysM.M;
    nDOF = size(M,1);

    dof_vert = Veh(veh_num).DOF.vert;
    if isscalar(dof_vert)
        grav_acc = dof_vert * g * ones(nDOF,1);
    else
        grav_acc = dof_vert(:) * g;
        if numel(grav_acc) ~= nDOF
            warning('Veh(%d).DOF.vert size mismatch — applying gravity to all DOFs.', veh_num);
            grav_acc = g * ones(nDOF,1);
        end
    end
    Fext = M * grav_acc;

    Veh(veh_num).U0 = Veh(veh_num).SysM.K \ Fext;
    wheel_disp = Veh(veh_num).Wheels.N2w * Veh(veh_num).U0;

    k_vals       = Veh(veh_num).Susp.Prim.k(:).';
    wheel_disp   = wheel_disp(:).';
    wheel_masses = Veh(veh_num).Wheels.m(:).';

    spring_forces = k_vals .* wheel_disp;
    wheel_forces  = wheel_masses .* g;

    Veh(veh_num).sta_loads = spring_forces + wheel_forces;

    total_static = sum(Veh(veh_num).sta_loads);
    total_weight = sum([Veh(veh_num).Body.m, Veh(veh_num).Bogie.m, Veh(veh_num).Wheels.m]) * g;
    diff_val     = total_static - total_weight;

    fprintf('\n--- Vehicle %d diagnostics ---\n', veh_num);
    fprintf('  spring_forces sum: %g\n', sum(spring_forces));
    fprintf('  wheel_forces sum:  %g\n', sum(wheel_forces));
    fprintf('  total sta_loads:   %g\n', total_static);
    fprintf('  total_weight:      %g\n', total_weight);
    fprintf('  difference:        %g\n', diff_val);

    if abs(diff_val) > Calc.Cte.tol
        rel_error = 100 * diff_val / total_weight;
        warning(['Vehicle ', num2str(veh_num), ...
                 ': static weight mismatch = ', num2str(rel_error,'%.2f'), ' %']);
    end

end

% ======= Global train weight check =======
train_weight = 0;
for v = 1:Veh(1).Tnum
    veh_weight = sum([Veh(v).Body.m, Veh(v).Bogie.m, Veh(v).Wheels.m]) * Calc.Cte.grav;
    fprintf('Vehicle %d weight = %.3e N\n', v, veh_weight);
    train_weight = train_weight + veh_weight;
end
fprintf('Total train weight (manual sum) = %.3e N\n', train_weight);

sum_static = 0;
for v = 1:Veh(1).Tnum
    sum_static = sum_static + sum(Veh(v).sta_loads);
end
fprintf('Static analysis Sum of loads    = %.3e N\n', sum_static);

end
