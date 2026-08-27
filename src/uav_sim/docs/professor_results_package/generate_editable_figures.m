function generate_editable_figures()
% Generate editable MATLAB FIG, EPS and PDF files from uav_plot_data.mat.
% Run this function from the directory containing both files.

data = load('uav_plot_data.mat');
names = {'UAV1','UAV2','UAV3','UAV4'};
colors = [0.0000 0.4470 0.7410;
          0.8500 0.3250 0.0980;
          0.4940 0.1840 0.5560;
          0.0000 0.6196 0.4510];

fig = figure('Color','w','Position',[80 40 1250 1050]);
tl = tiledlayout(fig,5,1,'TileSpacing','compact','Padding','compact');
ax(1) = nexttile(tl); plot_reference_actual(ax(1),data.time,data.reference_V,data.actual_V,names,colors); ylabel(ax(1),'V (m/s)');
ax(2) = nexttile(tl); plot_reference_actual(ax(2),data.time,data.reference_chi,data.actual_chi,names,colors); ylabel(ax(2),'\chi (rad)');
ax(3) = nexttile(tl); plot_reference_actual(ax(3),data.time,data.reference_h,data.actual_h,names,colors); ylabel(ax(3),'h (m)');
ax(4) = nexttile(tl); plot_errors(ax(4),data.time,data.tracking_error,names,colors); ylabel(ax(4),'tracking error (m)'); ylim(ax(4),[0 20]);
ax(5) = nexttile(tl); plot_errors(ax(5),data.time,data.formation_error,names,colors); ylabel(ax(5),'formation error (m)'); ylim(ax(5),[0 20]); xlabel(ax(5),'Experiment time (s)');
legend(ax(1),'Location','northeast','NumColumns',4,'FontSize',7);
legend(ax(4),names,'Location','northeast','NumColumns',4,'FontSize',8);
legend(ax(5),names,'Location','northeast','NumColumns',4,'FontSize',8);
linkaxes(ax,'x'); xlim(ax,[8 90]);
title(tl,{'Four-VTOL Closed-Loop Response under DoS and Actuator Faults', ...
          'dashed: Excel reference; solid: PX4/Gazebo actual'});
save_outputs(fig,'combined_5panel_matlab');

make_reference_figure(data.time,data.reference_V,data.actual_V,names,colors,'V (m/s)','Speed Magnitude','speed_V_matlab');
make_reference_figure(data.time,data.reference_chi,data.actual_chi,names,colors,'\chi (rad)','Course Angle','course_chi_matlab');
make_reference_figure(data.time,data.reference_h,data.actual_h,names,colors,'h (m)','Altitude','altitude_h_matlab');
make_error_figure(data.time,data.tracking_error,names,colors,'tracking error (m)','Three-Dimensional Tracking Error','tracking_error_matlab');
make_error_figure(data.time,data.formation_error,names,colors,'formation error (m)','Formation Error','formation_error_matlab');
end

function plot_reference_actual(ax,time,reference,actual,names,colors)
hold(ax,'on'); shade_events(ax);
for i = 1:4
    plot(ax,time,reference(:,i),'--','Color',colors(i,:),'LineWidth',1.0,'DisplayName',[names{i} ' reference']);
    plot(ax,time,actual(:,i),'-','Color',colors(i,:),'LineWidth',1.15,'DisplayName',[names{i} ' actual']);
end
grid(ax,'on'); box(ax,'on'); xlim(ax,[8 90]);
end

function plot_errors(ax,time,values,names,colors)
hold(ax,'on'); shade_events(ax);
for i = 1:4
    plot(ax,time,values(:,i),'-','Color',colors(i,:),'LineWidth',1.1,'DisplayName',names{i});
end
grid(ax,'on'); box(ax,'on'); xlim(ax,[8 90]); ylim(ax,'auto');
end

function shade_events(ax)
dos = [10 17;15 22;20 28;35 42;40 48;50 57;65 71];
faults = [30 90;45 90;55 90];
yl = [-1e6 1e6];
for i = 1:size(dos,1)
    patch(ax,[dos(i,1) dos(i,2) dos(i,2) dos(i,1)], ...
        [yl(1) yl(1) yl(2) yl(2)],[1.00 0.96 0.86], ...
        'EdgeColor','none','HandleVisibility','off');
end
faultColors = [0.99 0.91 0.91;0.98 0.86 0.86;0.97 0.80 0.80];
for i = 1:size(faults,1)
    patch(ax,[faults(i,1) faults(i,2) faults(i,2) faults(i,1)], ...
        [yl(1) yl(1) yl(2) yl(2)],faultColors(i,:), ...
        'EdgeColor','none','HandleVisibility','off');
end
end

function make_reference_figure(time,reference,actual,names,colors,ytext,titleText,fileBase)
fig = figure('Color','w','Position',[100 100 1050 440]);
ax = axes(fig); plot_reference_actual(ax,time,reference,actual,names,colors);
xlabel(ax,'Experiment time (s)'); ylabel(ax,ytext); title(ax,titleText);
legend(ax,'Location','best','NumColumns',4,'FontSize',8);
save_outputs(fig,fileBase);
end

function make_error_figure(time,values,names,colors,ytext,titleText,fileBase)
fig = figure('Color','w','Position',[100 100 1050 440]);
ax = axes(fig); plot_errors(ax,time,values,names,colors);
xlabel(ax,'Experiment time (s)'); ylabel(ax,ytext); title(ax,titleText);
legend(ax,names,'Location','best','NumColumns',4,'FontSize',8);
save_outputs(fig,fileBase);
end

function save_outputs(fig,fileBase)
set(fig,'Renderer','painters');
savefig(fig,[fileBase '.fig']);
print(fig,[fileBase '.eps'],'-depsc','-painters');
print(fig,[fileBase '.pdf'],'-dpdf','-painters','-bestfit');
end
