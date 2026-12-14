function [sim, audit] = exp10_audited_nmpc(base, alternate, initial, opts, x0, params, sim_opts, out_dir, tag, ref, proto, eval_opts)
% Keep production dynamics on the base backend. Replay only warned runs.
events = struct([]);
warn_steps = [];
replace = false;
calls = 0;
sim = replay();
audit = struct('warning_steps',numel(warn_steps),'warning_count',0, ...
    'alt_survived',NaN,'alt_recovered',NaN,'alt_T_rec_s',NaN, ...
    'alt_end_s',NaN,'alt_termination','not_applicable', ...
    'alt_max_delta_deg',NaN,'alt_max_Fx_N',NaN,'alt_max_er_m',NaN);
if isempty(events), return; end
audit.warning_count = sum([events.count]);
replace = true;
other = replay();
met = evaluate_run(other,ref,params,proto,eval_opts);
rs = met.recovery_and_survival;
audit.alt_survived = double(rs.survived);
audit.alt_recovered = double(rs.recovered);
audit.alt_T_rec_s = rs.T_rec_s;
audit.alt_termination = char(rs.termination_reason);
audit.alt_end_s = other.t(end);
[~,a,b] = intersect(sim.t,other.t);
audit.alt_max_delta_deg = max(abs(rad2deg(sim.delta_applied_rad(a)-other.delta_applied_rad(b))));
audit.alt_max_Fx_N = max(abs(sim.Fx_r_applied_N(a)-other.Fx_r_applied_N(b)));
audit.alt_max_er_m = max(abs(sim.e_r(a)-other.e_r(b)));
writetable(struct2table(events),fullfile(out_dir,[tag '_warnings.csv']));

    function trajectory = replay()
        calls = 0;
        [wrapped,st] = wrap_sensing_delay(@inspect,initial,opts);
        trajectory = run_closed_loop_sim(x0,wrapped,st,params,sim_opts);
    end

    function [u,st,info] = inspect(x,prev,t,prior)
        calls = calls+1;
        step = round(t/opts.Ts)-opts.delay_steps*double(opts.compensate);
        if replace && calls>sim_opts.warmup_calls && ismember(step,warn_steps)
            [u,st,info] = alternate(x,prev,t,prior);
            return
        end
        msg = evalc('[u,st,info] = base(x,prev,t,prior);');
        if replace || calls<=sim_opts.warmup_calls || isempty(strtrim(msg)), return; end
        msg = erase(regexprep(msg,'<[^>]*>',''),char(8));
        rc = regexp(msg,'RCOND\s*=\s*(\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)','tokens');
        if isempty(rc) && ~contains(lower(msg),'singular')
            fprintf('%s at %.3f s: %s\n',tag,step*opts.Ts,msg);
            return
        end
        [uq,~,iq] = alternate(x,prev,t,prior);
        e = struct('t_s',step*opts.Ts,'release_s',(step+opts.delay_steps)*opts.Ts, ...
            'count',max(1,numel(rc)),'min_rcond',NaN,'status',info.status, ...
            'retry',info.sqp_retry_used,'fallback',info.fallback_used, ...
            'kept_prior',info.sqp_kept_prior_iter,'maxiter',info.qp_feasible_maxiter, ...
            'violation',info.qp_constraint_viol,'alt_status',iq.status, ...
            'alt_violation',iq.qp_constraint_viol,'cmd_delta_deg',rad2deg(u(1)), ...
            'cmd_Fx_N',u(2),'alt_minus_cmd_deg',rad2deg(uq(1)-u(1)), ...
            'alt_minus_cmd_N',uq(2)-u(2));
        if ~isempty(rc), e.min_rcond = min(cellfun(@(v) str2double(v{1}),rc)); end
        if isempty(events), events=e; else, events(end+1)=e; end
        warn_steps(end+1)=step;
    end
end
