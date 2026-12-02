function plot_exp01(out,id,p,ref,fit,alpha,pure,la,lf,combined,Fx,Fy,ca,peakAlpha)
condition=sprintf('MathWorks %s | MF52 | Fz=%.0f N',p.model_name,p.Fz);
domain=sprintf('Vx=%.2f m/s | gamma=0 rad | IP input=%.0f | fitted domain +/-%.3f deg', ...
    p.Vx,p.pressure_pa,rad2deg(p.alpha_max));
f=figure('Visible','off','Color','w','Position',[50 50 1100 780]);
c=onCleanup(@() close(f));
tiledlayout(2,1,'TileSpacing','compact');
nexttile; plot(rad2deg(alpha),ref.Fy,'Color',[0.45 0.45 0.45],'LineWidth',1.3); hold on;
plot(rad2deg(alpha),pure,'b','LineWidth',1.8);
plot(rad2deg(la),lf,'--','Color',[0.9 0.35 0.05],'LineWidth',1.8);
plot(rad2deg(peakAlpha),pacejka_lateral(peakAlpha,p),'ro','MarkerFaceColor','r');
xline(rad2deg(p.alpha_max),':');xline(-rad2deg(p.alpha_max),':');
grid on; xlabel('Project slip angle alpha [deg]'); ylabel('Lateral force Fy [N]');
lgd=legend('Official raw MF52','Simplified Pacejka','Origin-tangent linear (local)', ...
    sprintf('Peak %.1f N at %.3f deg',p.D,rad2deg(peakAlpha)),'FontSize',10);
set(lgd,'Units','normalized','Position',[0.55,0.56,0.32,0.14]);
title({'Experiment 1A - Pure lateral characteristics',condition,domain});
xlim(rad2deg([-p.alpha_max,p.alpha_max]));
nexttile; plot(rad2deg(alpha),pure-ref.Fy,'LineWidth',1.5);grid on;
xlabel('Project slip angle alpha [deg]');ylabel('Simplified - official Fy [N]');
title(sprintf('Raw-reference RMSE %.3f N | max error %.3f N | run %s', ...
    fit.rmse_n,fit.max_abs_error_n,id),'Interpreter','none','FontSize',10);
drawnow; % Complete legend/text layout before headless PNG export.
exportgraphics(f,fullfile(out,'figures','exp01a_pure_lateral.png'),'Resolution',150);
clear c
f=figure('Visible','off','Color','w','Position',[50 50 1100 650]);c=onCleanup(@() close(f));
plot(rad2deg(alpha),combined,'LineWidth',1.5);grid on;
xlabel('Project slip angle alpha [deg]');ylabel('Lateral force Fy [N]');
lgd=legend(compose('Fx/(mu Fz) = %.2g',p.utilization),'FontSize',10);
set(lgd,'Units','normalized','Position',[0.62,0.14,0.28,0.24]);
title({'Experiment 1B - Simplified friction-circle lateral reduction',condition,domain, ...
    ['run ' id]},'Interpreter','none');
xlim(rad2deg([-p.alpha_max,p.alpha_max]));
drawnow; % Complete legend/text layout before headless PNG export.
exportgraphics(f,fullfile(out,'figures','exp01b_combined_slip.png'),'Resolution',150);
clear c
f=figure('Visible','off','Color','w','Position',[50 50 1000 780]);c=onCleanup(@() close(f));
theta=linspace(0,2*pi,1001);q=p.mu*p.Fz;
plot(q*cos(theta),q*sin(theta),'k--','LineWidth',1.4);hold on;
scatter(Fx(:),Fy(:),5,rad2deg(ca(:)),'filled');
axis equal;grid on;xlabel('Longitudinal force Fx [N]');ylabel('Lateral force Fy [N]');
cb=colorbar;cb.Label.String='Project slip angle alpha [deg]';
circleLabel=sprintf('Dashed circle: mu Fz = %.3f N | colored dots: valid force samples',q);
title({'Experiment 1C - Force envelope verification',condition,domain,circleLabel, ...
    ['run ' id]},'Interpreter','none');
drawnow; % Complete legend/text layout before headless PNG export.
exportgraphics(f,fullfile(out,'figures','exp01c_friction_circle.png'),'Resolution',150);
end
