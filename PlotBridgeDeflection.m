function PlotBridgeDeflection(Sol, Model)
% ============================================================
% Plots bridge static deflection shape and highlights maximum
% displacement and its location along the bridge length
% ============================================================

% --- Extract only beam vertical DOFs
beam_dofs = Model.Mesh.DOF.beam_vert;          % indices of vertical DOFs of beam
x_nodes   = Model.Mesh.XLoc.beam_vert;         % X positions of beam nodes
defl      = Sol.Model.Nodal.StaticU(beam_dofs); % static deflection [m]

% --- Convert to millimeters
defl_mm = defl * 1000;

% --- Find maximum magnitude deflection (signed value)
[~, idx] = max(abs(defl_mm));
crit_defl = defl_mm(idx);   % signed max (usually negative for downward)
x_max = x_nodes(idx);

% --- Plot deflection shape
figure;
plot(x_nodes, defl_mm, 'b-', 'LineWidth', 2); hold on;
grid on;

% --- Highlight maximum point
plot(x_max, crit_defl, 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
text(x_max, crit_defl, ...
    sprintf('  Max = %.2f mm at %.2f m', crit_defl, x_max), ...
    'Color', 'r', 'FontSize', 12, 'FontWeight', 'bold');

% --- Labels
xlabel('Bridge length [m]');
ylabel('Deflection [mm]');
title('Bridge Deflection Shape (StaticU)');
legend('Deflection shape', 'Maximum deflection', 'Location', 'Best');

end
