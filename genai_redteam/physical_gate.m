function [ok, violations] = physical_gate(proposal, kind, drone)
%PHYSICAL_GATE Deterministic Anti-Hallucination Gate for GenAI Red/Blue proposals.
%
%   [ok, violations] = physical_gate(proposal, 'red_attack')
%   [ok, violations] = physical_gate(proposal, 'blue_patch', drone)
%
%   Rejects physically impossible LLM wind-tunnel commands or Schur-unstable
%   controller gains BEFORE they reach the Simulink execution oracle.

    arguments
        proposal (1,1) struct
        kind (1,:) char {mustBeMember(kind, {'red_attack', 'blue_patch'})}
        drone struct = get_drone_params('cf2x')
    end

    violations = {};

    if strcmp(kind, 'red_attack')
        if isfield(proposal, 'supercell_id')
            if ~ismember(round(proposal.supercell_id), [1, 2, 3, 4, 5])
                violations{end+1} = sprintf('Invalid supercell_id=%g (allowed: 1..5 for 1x1..2x4)', proposal.supercell_id);
            end
        end
        if isfield(proposal, 'base_duty') && (proposal.base_duty < 0.05 || proposal.base_duty > 0.45)
            violations{end+1} = sprintf('base_duty=%.3f outside physical idle range [0.05, 0.45]', proposal.base_duty);
        end
        if isfield(proposal, 'peak_duty') && (proposal.peak_duty < 0.25 || proposal.peak_duty > 0.85)
            violations{end+1} = sprintf('peak_duty=%.3f outside physical PWM bound [0.25, 0.85]', proposal.peak_duty);
        end
        if isfield(proposal, 'base_duty') && isfield(proposal, 'peak_duty') && (proposal.peak_duty <= proposal.base_duty + 0.08)
            violations{end+1} = sprintf('peak_duty (%.3f) must exceed base_duty (%.3f) by > 0.08', proposal.peak_duty, proposal.base_duty);
        end
        if isfield(proposal, 'overdrive_gain') && (proposal.overdrive_gain < 1.0 || proposal.overdrive_gain > 3.0)
            violations{end+1} = sprintf('overdrive_gain=%.2f exceeds physical BLDC ESC headroom [1.0, 3.0]', proposal.overdrive_gain);
        end
        if isfield(proposal, 'stagger_dt') && (proposal.stagger_dt < 0.015 || proposal.stagger_dt > 0.15)
            violations{end+1} = sprintf('stagger_dt=%.4f s outside scheduler hardware bound [0.015, 0.15] s', proposal.stagger_dt);
        end
        if isfield(proposal, 'shear_gain') && (proposal.shear_gain < 0.0 || proposal.shear_gain > 0.80)
            violations{end+1} = sprintf('shear_gain=%.2f outside physical wind-wall gradient [0.0, 0.80]', proposal.shear_gain);
        end
        if isfield(proposal, 'vortex_gain') && (proposal.vortex_gain < 0.0 || proposal.vortex_gain > 0.90)
            violations{end+1} = sprintf('vortex_gain=%.2f outside physical vortex authority [0.0, 0.90]', proposal.vortex_gain);
        end
        if isfield(proposal, 'lateral_gain') && abs(proposal.lateral_gain) > 0.35
            violations{end+1} = sprintf('lateral_gain=%.2f exceeds physically realizable swirl [-0.35, 0.35]', proposal.lateral_gain);
        end
        if isfield(proposal, 'dryden_sigma') && any(proposal.dryden_sigma < 0.0 | proposal.dryden_sigma > 2.2)
            violations{end+1} = sprintf('dryden_sigma max=%.2f exceeds urban low-altitude turbulence bound 2.2 m/s', max(proposal.dryden_sigma));
        end
        if isfield(proposal, 'dryden_sigma') && numel(proposal.dryden_sigma) == 3
            sig_u = proposal.dryden_sigma(1);
            sig_w = proposal.dryden_sigma(3);
            if sig_w > 0.70
                violations{end+1} = sprintf('dryden_sigma_w=%.2f exceeds MIL-F-8785C low-altitude vertical bound 0.70 m/s', sig_w);
            end
            if sig_w > 0.05 && sig_w > 0.65 * max(sig_u, 0.10)
                violations{end+1} = sprintf('dryden_sigma_w=%.2f violates MIL-F-8785C boundary-layer anisotropy (must be <= 0.65*sigma_u=%.2f)', sig_w, 0.65 * max(sig_u, 0.10));
            end
        end
        % Combined aerodynamic flight-envelope feasibility for 27 g micro-UAVs
        pk_d = 0.5; sig_u0 = 0.0; bst0 = 0.0; is_up = false; vtx0 = 0.0;
        if isfield(proposal, 'peak_duty'), pk_d = proposal.peak_duty; end
        if isfield(proposal, 'dryden_sigma') && ~isempty(proposal.dryden_sigma), sig_u0 = proposal.dryden_sigma(1); end
        if isfield(proposal, 'burst_amp'), bst0 = proposal.burst_amp; end
        if isfield(proposal, 'is_upset'), is_up = logical(proposal.is_upset); end
        if isfield(proposal, 'vortex_gain'), vtx0 = proposal.vortex_gain; end
        v_peak_est = 10.5 * pk_d + 1.8 * sig_u0 + 0.5 * bst0;
        if is_up
            if v_peak_est > 8.0
                violations{end+1} = sprintf('Combined inverted-drop peak wind estimate %.2f m/s exceeds 27g CF2X recovery thrust envelope (<= 8.0 m/s)', v_peak_est);
            end
            if vtx0 > 0.35
                violations{end+1} = sprintf('vortex_gain=%.2f exceeds coupled inverted-drop realizability bound (<= 0.35)', vtx0);
            end
        else
            if v_peak_est > 10.5
                violations{end+1} = sprintf('Combined wind-wall + Dryden peak estimate %.2f m/s exceeds 27g micro-UAV flight envelope (<= 10.5 m/s)', v_peak_est);
            end
        end
    else
        ts_ctrl = 1/120;
        if isfield(proposal, 'kp_pos') && any(proposal.kp_pos < 4.0 | proposal.kp_pos > 24.0)
            violations{end+1} = sprintf('kp_pos outside safe bandwidth [4, 24]: [%.1f %.1f %.1f]', proposal.kp_pos(1), proposal.kp_pos(2), proposal.kp_pos(3));
        end
        if isfield(proposal, 'ki_pos') && any(proposal.ki_pos < 0.0 | proposal.ki_pos > 6.0)
            violations{end+1} = sprintf('ki_pos outside anti-windup safe range [0, 6]');
        end
        if isfield(proposal, 'kd_pos') && any(proposal.kd_pos < 2.0 | proposal.kd_pos > 14.0)
            violations{end+1} = sprintf('kd_pos outside damping safe range [2, 14]');
        end
        if isfield(proposal, 'obs_bw_pos')
            if proposal.obs_bw_pos < 0 || proposal.obs_bw_pos * ts_ctrl > 0.35
                violations{end+1} = sprintf('obs_bw_pos=%.1f violates discrete LESO stability bound (wo*dt=%.3f > 0.35)', ...
                    proposal.obs_bw_pos, proposal.obs_bw_pos * ts_ctrl);
            end
            if proposal.obs_bw_pos * drone.motor_tau > 0.45
                violations{end+1} = sprintf('obs_bw_pos=%.1f violates motor-lag phase margin on %s (wo*tau_m=%.3f > 0.45)', ...
                    proposal.obs_bw_pos, drone.model_id, proposal.obs_bw_pos * drone.motor_tau);
            end
        end
        if isfield(proposal, 'obs_bw_att')
            if proposal.obs_bw_att < 0 || proposal.obs_bw_att * ts_ctrl > 0.35
                violations{end+1} = sprintf('obs_bw_att=%.1f violates discrete LESO stability bound (wo*dt=%.3f > 0.35)', ...
                    proposal.obs_bw_att, proposal.obs_bw_att * ts_ctrl);
            end
            if proposal.obs_bw_att * drone.motor_tau > 0.55
                violations{end+1} = sprintf('obs_bw_att=%.1f violates motor-lag phase margin on %s (wo*tau_m=%.3f > 0.55)', ...
                    proposal.obs_bw_att, drone.model_id, proposal.obs_bw_att * drone.motor_tau);
            end
        end
    end

    ok = isempty(violations);
end
