function plot_wheel_layout(figDir)
%PLOT_WHEEL_LAYOUT Generate the wheel-direction convention figure.

if nargin < 1 || isempty(figDir)
    figDir = fullfile(pwd, 'paper', 'figures');
end
if ~exist(figDir, 'dir')
    mkdir(figDir);
end

theta = deg2rad([0, 120, 240]);
roll = [0, -sqrt(3)/2,  sqrt(3)/2;
        1, -0.5,       -0.5];

f = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 420 420]);
hold on; axis equal off;

bodyRadius = 1.0;
wheelRadius = 0.18;
ang = linspace(0, 2*pi, 160);
plot(bodyRadius*cos(ang), bodyRadius*sin(ang), 'k-', 'LineWidth', 1.2);
plot(0, 0, 'ko', 'MarkerFaceColor', 'k', 'MarkerSize', 4);

quiver(0, 0, 0.62, 0, 0, 'k', 'LineWidth', 1.2, 'MaxHeadSize', 0.55);
quiver(0, 0, 0, 0.62, 0, 'k', 'LineWidth', 1.2, 'MaxHeadSize', 0.55);
text(0.70, -0.05, '$x_b$', 'Interpreter', 'latex', 'FontSize', 14);
text(0.05, 0.72, '$y_b$', 'Interpreter', 'latex', 'FontSize', 14);
text(-0.12, -0.16, 'COM', 'Interpreter', 'latex', 'FontSize', 11);

for i = 1:3
    pos = bodyRadius * [cos(theta(i)); sin(theta(i))];
    normal = pos / norm(pos);
    tangent = roll(:,i);
    center = pos + 0.12 * normal;
    corners = [center + wheelRadius*tangent + 0.06*normal, ...
               center - wheelRadius*tangent + 0.06*normal, ...
               center - wheelRadius*tangent - 0.06*normal, ...
               center + wheelRadius*tangent - 0.06*normal];
    patch(corners(1,:), corners(2,:), [0.88 0.88 0.88], ...
        'EdgeColor', [0.25 0.25 0.25], 'LineWidth', 0.8);
    quiver(pos(1)-0.26*tangent(1), pos(2)-0.26*tangent(2), ...
        0.52*tangent(1), 0.52*tangent(2), 0, ...
        'Color', [0.0 0.34 0.70], 'LineWidth', 1.8, 'MaxHeadSize', 0.8);
    text(pos(1)+0.24*normal(1), pos(2)+0.24*normal(2), sprintf('$w_%d$', i), ...
        'Interpreter', 'latex', 'FontSize', 13, 'HorizontalAlignment', 'center');
end

xlim([-1.45 1.45]);
ylim([-1.45 1.45]);
export_figure(f, fullfile(figDir, 'wheel_layout.pdf'));
export_figure(f, fullfile(figDir, 'wheel_layout.png'));
close(f);
end

function export_figure(fig, filename)
try
    exportgraphics(fig, filename, 'ContentType', 'vector');
catch
    saveas(fig, filename);
end
end
