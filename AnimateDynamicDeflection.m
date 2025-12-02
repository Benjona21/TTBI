function AnimateDynamicDeflection(Sol, Model)
% ============================================================
% Animates the dynamic bridge deflection over time
% ============================================================

% --- Extract beam vertical DOFs
beam_dofs = Model.Mesh.DOF.beam_vert;         
x_nodes   = Model.Mesh.XLoc.beam_vert;        

% --- Get deflection time history
if isfield(Sol,'Beam') && isfield(Sol.Beam,'U')
    % Standard location
    defl_dyn  = Sol.Beam.U.xt(beam_dofs,:);  
    t = Sol.Beam.U.t;   % time vector
elseif isfield(Sol,'Model') && isfield(Sol.Model,'Nodal')
    % Fallback: check nodal U
    defl_dyn  = Sol.Model.Nodal.U(beam_dofs,:);  
    if isfield(Sol.Model.Nodal,'t')
        t = Sol.Model.Nodal.t;
    else
        t = 1:size(defl_dyn,2);  % fallback indices
    end
else
    error('No dynamic deflection data found in Sol.');
end

% --- Convert to mm
defl_dyn_mm = defl_dyn * 1000;

% --- Find maximum deflection for y-axis scaling
max_abs_defl = max(abs(defl_dyn_mm(:)));

% --- Create figure
figure; 
h_plot = plot(x_nodes, defl_dyn_mm(:,1), 'b-', 'LineWidth', 2);
grid on;
xlabel('Bridge length [m]');
ylabel('Deflection [mm]');
title('Dynamic Bridge Deflection Animation');
ylim([-1.2*max_abs_defl, 0.2*max_abs_defl]);  % downward deflection negative

% --- Animation loop
for k = 1:10:length(t)   % skip frames for speed
    set(h_plot, 'YData', defl_dyn_mm(:,k));
    title(sprintf('Dynamic Bridge Deflection (t = %.2f s)', t(k)));
    drawnow;
end

end
