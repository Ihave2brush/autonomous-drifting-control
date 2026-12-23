function audit_exp10_nmpc_warnings(quick_dir)
% Replay the archived NMPC quick matrix. Cross-check only warned decisions.
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
addpath(fullfile(root,'eval'),fullfile(root,'models'),fullfile(root,'controllers'), ...
    fullfile(root,'controllers','generated'));
readcfg = @(name) jsondecode(fileread(fullfile(root,'config',name)));
cfg = readcfg('exp10_sensing_delay.json');
eqs = readcfg('equilibrium_spec.json');
eq = eqs.nominal.drift;
proto = readcfg('test_protocol.json');
params = load_vehicle_params(fullfile(root,'config','vehicle_params.json'));
Ts = proto.simulation.Ts_ctrl;
noise = cfg.noise_reference_1x;
sigma = [noise.std_vx_m_s;noise.std_vy_m_s;noise.std_r_rad_s;noise.std_e_r_m;noise.std_e_chi_rad];
rows = readtable(fullfile(quick_dir,'exp10_runs.csv'),'TextType','string');
rows = rows(rows.controller=="NMPC",:);
assert(height(rows)==24,'Expected all 24 NMPC quick runs.');
out = fullfile(fileparts(quick_dir),['nmpc_warning_audit_' char(java.util.UUID.randomUUID())]);
mkdir(out);
fprintf('Audit directory: %s\n',out);
writelines(string(quick_dir),fullfile(out,'quick_source.txt'));
[base,initial] = nmpc_controller(struct());
[alternative,~] = nmpc_controller(struct('qp_opts',struct('solver_backend','mathworks_toolbox')));
records = struct([]);
events = struct([]);
for k = 1:height(rows)
    row = rows(k,:);
    x0 = eq.x5_star(:);
    opts = struct('T_sim',proto.simulation.T_sim,'R_star',eq.R_m,'u_init',eq.u_star(:), ...
        'warmup_calls',2);
    tref = 0;
    if row.case_id=="4B_outer_p3m"
        c = proto.experiments.exp04b_radial_recovery.cases;
        c = c(strcmp({c.id},row.case_id));
        beta = eq.beta_rad + deg2rad(c.d_beta0_deg);
        x0 = [eq.V_m_s*cos(beta);eq.V_m_s*sin(beta);eq.r_star+c.d_r0_rad_s;c.e_r0_m;deg2rad(c.d_echi0_deg)];
    else
        assert(row.case_id=="B1_spin_aggravate");
        b = proto.experiments.exp05b_midrun_impulse;
        c = b.cases(strcmp({b.cases.id},row.case_id));
        tref = b.t_impulse_s;
        opts.impulse = struct('t_s',tref,'d_beta_rad',c.d_beta_rad,'d_r_rad_s',c.d_r_rad_s);
    end
    wrap = struct('noise_std',row.noise_mult*sigma,'noise_seed',row.seed,'delay_steps',row.delay_steps, ...
        'compensate',logical(row.compensate),'u_init',eq.u_star(:),'Ts',Ts,'R_star',eq.R_m, ...
        'params',params,'max_steps',round(opts.T_sim/Ts)+50);
    replace = false;
    warned_times = [];
    first = numel(events)+1;
    [s,m] = replay();
    r = table2struct(row(:,{'case_id','noise_mult','delay_ms','compensate','seed'}));
    r.warned_steps = numel(warned_times);
    rs = m.recovery_and_survival;
    r.survived = rs.survived;
    r.recovered = rs.recovered;
    r.T_rec_s = rs.T_rec_s;
    r.termination = rs.termination_reason;
    r.end_s = s.t(end);
    r.last_hold_s = rs.final_in_band_duration_s;
    r.control_finite = all(isfinite([s.delta_applied_rad(:);s.Fx_r_applied_N(:)]));
    r.original_match = rs.survived==row.survived && rs.recovered==row.recovered && ...
        same_csv(rs.T_rec_s,row.T_rec_s) && strcmp(rs.termination_reason,row.termination_reason) && ...
        same_csv(m.path_tracking.e_r_rmse_m,row.ss_e_r_rmse_m) && ...
        same_csv(m.control_effort_and_smoothness.delta_rate_rms_deg_s,row.delta_rate_rms_deg_s) && ...
        same_csv(m.control_effort_and_smoothness.Fx_r_rate_rms_N_s,row.Fx_rate_rms_N_s);
    assert(r.original_match,'Replay failed to reproduce quick run %d',k);
    r.crosschecked = ~isempty(warned_times);
    r.alt_recovered = NaN; r.alt_survived = NaN; r.alt_end_s = NaN; r.alt_T_rec_s = NaN;
    r.alt_termination = ""; r.alt_last_hold_s = NaN;
    r.max_traj_delta_deg = NaN; r.max_traj_Fx_N = NaN; r.max_traj_er_m = NaN;
    if r.crosschecked
        replace = true;
        [s2,m2] = replay();
        rs2 = m2.recovery_and_survival;
        r.alt_recovered = double(rs2.recovered); r.alt_survived = double(rs2.survived);
        r.alt_end_s = s2.t(end); r.alt_T_rec_s = rs2.T_rec_s;
        r.alt_termination = string(rs2.termination_reason); r.alt_last_hold_s = rs2.final_in_band_duration_s;
        [~,i,j] = intersect(s.t,s2.t);
        r.max_traj_delta_deg = max(abs(rad2deg(s.delta_applied_rad(i)-s2.delta_applied_rad(j))));
        r.max_traj_Fx_N = max(abs(s.Fx_r_applied_N(i)-s2.Fx_r_applied_N(j)));
        r.max_traj_er_m = max(abs(s.e_r(i)-s2.e_r(j)));
        for z=first:numel(events)
            release = events(z).t_s + row.delay_steps*Ts;
            [dist,i] = min(abs(s.t-release));
            assert(dist<Ts/4,'Missing release time.');
            events(z).applied_delta_deg = rad2deg(s.delta_applied_rad(i));
            events(z).applied_Fx_N = s.Fx_r_applied_N(i);
        end
        writetable(struct2table(events),fullfile(out,'warning_steps.csv'));
    end
    if isempty(records), records = r; else, records(end+1) = r; end %#ok<AGROW>
    writetable(struct2table(records),fullfile(out,'audit_runs.csv'));
    fprintf('%d/24 %s x%d d%d c%d seed%d: %d warned steps\n',k,row.case_id,row.noise_mult,row.delay_steps,row.compensate,row.seed,r.warned_steps);
end

    function [sim,metrics] = replay()
        [fn,st] = wrap_sensing_delay(@monitor,initial,wrap);
        sim = run_closed_loop_sim(x0,fn,st,params,opts);
        metrics = evaluate_run(sim,eq,params,proto,struct('t_ref_s',tref));
    end

    function [u,next,info] = monitor(x,prev,t,state)
        step = round(t/Ts) - double(wrap.compensate)*wrap.delay_steps;
        if replace && ismember(step,warned_times)
            [u,next,info] = alternative(x,prev,t,state);
            return
        end
        msg = evalc('[u,next,info] = base(x,prev,t,state);');
        msg = erase(regexprep(msg,'<[^>]*>',''),char(8));
        rc = regexp(msg,'RCOND\s*=\s*(\d+(?:\.\d+)?[eE][+-]?\d+)','tokens');
        if isempty(rc) || replace, return; end
        warned_times(end+1) = step;
        [uq,~,iq] = alternative(x,prev,t,state);
        assert(strcmp(iq.qp_solver_backend,'mathworks_toolbox') && all(isfinite(uq)));
        e = table2struct(row(:,{'case_id','noise_mult','delay_ms','compensate','seed'}));
        e.t_s = step*Ts; e.warnings = numel(rc);
        e.min_rcond = min(cellfun(@(v) str2double(v{1}),rc));
        e.status = info.status; e.strict = info.qp_strict_converged;
        e.retry = info.sqp_retry_used; e.fallback = info.fallback_used;
        e.kept_prior = info.sqp_kept_prior_iter; e.feasible_maxiter = info.qp_feasible_maxiter;
        e.constraint_viol = info.qp_constraint_viol; e.alt_status = iq.status;
        e.alt_constraint_viol = iq.qp_constraint_viol;
        e.cmd_delta_deg = rad2deg(u(1)); e.cmd_Fx_N = u(2);
        e.alt_minus_cmd_deg = rad2deg(uq(1)-u(1)); e.alt_minus_cmd_N = uq(2)-u(2);
        e.applied_delta_deg = NaN; e.applied_Fx_N = NaN;
        if isempty(events), events = e; else, events(end+1) = e; end
        fid = fopen(fullfile(out,'warning_stacks.txt'),'a');
        fprintf(fid,'%s noise=%g delay=%g comp=%g seed=%d t=%.3f\n%s\n', ...
            row.case_id,row.noise_mult,row.delay_ms,row.compensate,row.seed,e.t_s,msg);
        fclose(fid);
    end
end

function yes = same_csv(a,b)
yes = isequaln(str2double(sprintf('%.6g',a)),b);
end
