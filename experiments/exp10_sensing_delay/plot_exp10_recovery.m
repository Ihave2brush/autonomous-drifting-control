function plot_exp10_recovery(run_dir)
% Show all 320 groups. Cell labels are successes, color is success fraction.
g = jsondecode(fileread(fullfile(run_dir,'exp10_summary.json')));
meta = jsondecode(fileread(fullfile(run_dir,'metadata.json')));
ctrl = string(meta.config.controllers);
cases = string(meta.config.cases);
case_labels = ["4B: +3 m offset","B1: spin-aggravating impulse","B2: drift-knockout impulse","6A: friction scale 0.85"];
assert(numel(g)==320 && numel(cases)==4 && numel(ctrl)==4);
fig = figure('Visible','off','Color','w','Position',[20 20 1500 1040]);
cleanup = onCleanup(@() close(fig));
tl = tiledlayout(fig,4,4,'TileSpacing','compact','Padding','compact');
title(tl,'Exp 10 | Terminal recovery across all 320 conditions','FontSize',19);
subtitle(tl,'Cells show recovered runs. Denominator: 1 at 0x noise, 10 at 1x, 10x and 40x. Color shows fraction recovered.','FontSize',12);
colors = parula(256);
colormap(fig,colors);
for i = 1:4
    for j = 1:4
        ax = nexttile(tl);
        successes = nan(5,4);
        fractions = nan(5,4);
        for entry = reshape(g,1,[])
            if ~strcmp(entry.case_id,cases(i)) || ~strcmp(entry.controller,ctrl(j)), continue; end
            rr = 1;
            if entry.delay_steps>0, rr=2*entry.delay_steps+entry.compensate; end
            cc = find([0 1 10 40]==entry.noise_mult,1);
            successes(rr,cc) = entry.n_recovered;
            fractions(rr,cc) = entry.recovery_rate;
        end
        assert(all(isfinite(fractions),'all'));
        imagesc(ax,fractions,[0 1]);
        ax.XTick=1:4; ax.XTickLabel={'0x','1x','10x','40x'};
        ax.YTick=1:5; ax.FontSize=10; ax.TickLength=[0 0];
        if j==1
            ax.YTickLabel={'0 ms','20 ms off','20 ms on','40 ms off','40 ms on'};
        else
            ax.YTickLabel=[];
        end
        title(ax,ctrl(j)+" | "+case_labels(i),'FontSize',10,'Interpreter','none');
        for rr=1:5
            for cc=1:4
                rgb = colors(1+round(255*fractions(rr,cc)),:);
                ink='k';
                if dot(rgb,[0.2126 0.7152 0.0722])<0.5, ink='w'; end
                text(ax,cc,rr,num2str(successes(rr,cc)),'Color',ink, ...
                    'HorizontalAlignment','center','FontSize',11,'FontWeight','bold');
            end
        end
    end
end
xlabel(tl,'Noise multiplier   |   Off / on refers to nominal-model delay compensation');
bar = colorbar(ax);
bar.Layout.Tile='east';
bar.Label.String='Fraction recovered';
exportgraphics(fig,fullfile(run_dir,'recovery_matrix.png'),'Resolution',145);
end
