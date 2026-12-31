function resp = llm_gateway(role, round_idx, telemetry_summary, fallback_proposal, feedback_notes)
%LLM_GATEWAY OpenAI/DashScope/OpenCSG-compatible MATLAB LLM client with offline replay.
%
%   resp = llm_gateway(role, round_idx, telemetry_summary, fallback_proposal)
%   resp = llm_gateway(role, round_idx, telemetry_summary, fallback_proposal, feedback_notes)
%
%   Live LLM Mode (zero hardcoded credentials; read strictly from env vars):
%     GUSTBREAK_LLM_API_KEY          - Provider API key
%     GUSTBREAK_LLM_BASE_URL         - Chat completions endpoint
%                                      (default: DashScope OpenAI-compatible v1)
%     GUSTBREAK_LLM_MODEL            - Preferred model ID
%                                      (default: deepseek-v4.1-flash-1214,
%                                       auto-fallback: deepseek-v4.1-flash-1017)
%     GUSTBREAK_LLM_REASONING_EFFORT - Reasoning intensity: low | medium | high
%                                      (default: high)
%
%   Uses native MATLAB webwrite() (zero extra toolboxes) to query the LLM
%   for a structured JSON Red-Team attack or Blue-Team controller patch.
%
%   Offline Deterministic Replay Mode (default when no API key is present):
%     Executes the verified structured engineering proposal with full prompt
%     and rationale logging so judges can reproduce 100% deterministically.

    arguments
        role (1,:) char
        round_idx (1,1) double
        telemetry_summary (1,1) struct
        fallback_proposal (1,1) struct
        feedback_notes (1,:) char = ''
    end

    api_key  = strtrim(getenv('GUSTBREAK_LLM_API_KEY'));
    base_url = strtrim(getenv('GUSTBREAK_LLM_BASE_URL'));
    model_id = strtrim(getenv('GUSTBREAK_LLM_MODEL'));
    effort   = strtrim(getenv('GUSTBREAK_LLM_REASONING_EFFORT'));
    if isempty(base_url)
        base_url = 'https://dashscope.aliyuncs.com/compatible-mode/v1/chat/completions';
    end
    if isempty(model_id)
        model_id = 'deepseek-v4.1-flash-1214';
    end
    if isempty(effort)
        effort = 'high';
    end

    is_red = contains(lower(role), 'red');
    if is_red
        sys_prompt = [ ...
            'You are the Red-Team Adversarial Aerodynamics Agent inside GustBreak (MATLAB/Simulink 6-DOF UAV + 8x8 Programmable Wind-Wall Digital Twin). ' ...
            'Your goal is to design a physically realizable worst-case Wind-Wall attack schedule in strict JSON that exposes weaknesses in the current UAV controller under 120 Hz noisy EKF feedback. ' ...
            'Hard physical invariants enforced by physical_gate.m (MUST satisfy ALL): ' ...
            'supercell_id in {1,2,3,4,5}; base_duty in [0.05, 0.45]; peak_duty in [0.25, 0.85] with peak_duty > base_duty + 0.08; ' ...
            'overdrive_gain in [1.0, 3.0]; stagger_dt in [0.015, 0.15]; shear_gain in [0.0, 0.80]; vortex_gain in [0.0, 0.90]; ' ...
            'lateral_gain in [-0.35, 0.35]; updraft_gain in [0.0, 0.30]; dryden_sigma is a 3-element array in [0.0, 2.2] with MIL-F-8785C vertical bound dryden_sigma[3]<=0.70 and <=0.65*dryden_sigma[1]; ' ...
            'combined 27g micro-UAV envelope: 10.5*peak_duty + 1.8*dryden_sigma[1] + 0.5*burst_amp <= 10.5 m/s (or <= 8.0 m/s and vortex_gain<=0.35 when is_upset=true). ' ...
            'Return ONLY one raw JSON object (no markdown fences) containing the numeric attack parameters plus "title" and "rationale" strings.'];
    else
        sys_prompt = [ ...
            'You are the Blue-Team Nonlinear Flight Control & Embedded Firmware Patcher Agent inside GustBreak (MATLAB/Simulink). ' ...
            'Inspect the deterministic Simulink Oracle failure telemetry for BOTH 27 g CF2X (motor_tau=0.015 s) and 87 g Tello (motor_tau=0.022 s) under 120 Hz noisy EKF feedback, ' ...
            'and propose a minimal, progressive structured JSON control patch that stabilizes BOTH drones without breaking prior rounds. ' ...
            'Hard physical & Schur stability invariants enforced by physical_gate.m (MUST satisfy ALL): ' ...
            'kp_pos (3-element array) each in [4.0, 24.0]; ki_pos (3-element array) each in [0.0, 6.0]; kd_pos (3-element array) each in [2.0, 14.0]; ' ...
            'obs_bw_pos in [0.0, 42.0] and obs_bw_att in [0.0, 42.0]; when motor_lag_aware=false, obs_bw_pos*0.022<=0.45 (<=20.4) and obs_bw_att*0.022<=0.55 (<=25.0); ' ...
            'when motor_lag_aware=true, runtime auto-scales Tello observer bandwidth by 0.28/tau_m and 0.34/tau_m. ' ...
            'Binary architectural switches (0 or 1): enable_dob (Dual-Channel LESO), enable_antiwindup (post-saturation realizable wrench feedback), ' ...
            'enable_airmode (attitude-priority desaturation for inverted flips), enable_tilt_priority (geodesic SO(3) log error + tilt-prioritized yaw blending). ' ...
            'Return ONLY one raw JSON object (no markdown fences) containing kp_pos, ki_pos, kd_pos, obs_bw_pos, obs_bw_att, motor_lag_aware, enable_dob, enable_antiwindup, enable_airmode, enable_tilt_priority, and "rationale".'];
    end

    schema_template = jsonencode(fallback_proposal);
    if isempty(feedback_notes)
        user_prompt = sprintf([ ...
            'Round %d Engineering Context & Simulink Oracle Telemetry:\n%s\n\n' ...
            'Reference JSON Schema (preserve all field names and types; tune values based on physics and telemetry):\n%s\n\n' ...
            'Output ONLY the JSON object.'], ...
            round_idx, jsonencode(telemetry_summary), schema_template);
    else
        user_prompt = sprintf([ ...
            'Round %d Engineering Context & Simulink Oracle Telemetry:\n%s\n\n' ...
            'PREVIOUS PROPOSAL REJECTED / NEEDS CORRECTION:\n%s\n\n' ...
            'Reference JSON Schema (preserve all field names and types):\n%s\n\n' ...
            'Fix all violations/failures and output ONLY the corrected JSON object.'], ...
            round_idx, jsonencode(telemetry_summary), feedback_notes, schema_template);
    end

    resp = struct();
    resp.role = role;
    resp.round = round_idx;
    resp.system_prompt = sys_prompt;
    resp.user_prompt = user_prompt;
    resp.proposal = fallback_proposal;
    resp.mode = 'deterministic_offline_replay';
    resp.model = 'deterministic_policy_replay';
    resp.reasoning_effort = 'none';
    resp.request_id = '';
    resp.latency_s = 0.0;
    resp.prompt_tokens = 0;
    resp.completion_tokens = 0;
    resp.reasoning_tokens = 0;
    resp.total_tokens = 0;
    resp.reasoning_excerpt = '';
    resp.raw_text = schema_template;
    resp.http_error = '';

    if isempty(api_key)
        return;
    end

    % Try preferred model first (e.g. deepseek-v4.1-flash-1214), auto-fallback to 1017 if unavailable
    candidate_models = {model_id};
    if contains(model_id, '1214')
        candidate_models{end+1} = strrep(model_id, '1214', '1017');
    end

    opts = weboptions( ...
        'MediaType', 'application/json', ...
        'HeaderFields', {'Authorization', ['Bearer ' api_key]}, ...
        'Timeout', 120);

    last_err = '';
    for m_idx = 1:numel(candidate_models)
        cur_model = candidate_models{m_idx};
        payload = struct( ...
            'model', cur_model, ...
            'temperature', 0.2, ...
            'reasoning_effort', effort, ...
            'messages', {{ ...
                struct('role', 'system', 'content', sys_prompt), ...
                struct('role', 'user', 'content', user_prompt)}});
        t_start = tic;
        try
            raw = webwrite(base_url, payload, opts);
            elapsed_s = toc(t_start);
            if isstruct(raw) && isfield(raw, 'choices') && ~isempty(raw.choices)
                msg = raw.choices(1).message;
                txt = '';
                if isfield(msg, 'content') && ~isempty(msg.content)
                    txt = char(msg.content);
                end
                rc = '';
                if isfield(msg, 'reasoning_content') && ~isempty(msg.reasoning_content)
                    rc = char(msg.reasoning_content);
                end
                tok = extract_json_object(txt);
                if ~isempty(tok)
                    parsed = jsondecode(tok);
                    if isstruct(parsed)
                        resp.proposal = merge_structs_typed(fallback_proposal, parsed);
                        resp.mode = 'live_llm_api';
                        if isfield(raw, 'model') && ~isempty(raw.model)
                            resp.model = char(raw.model);
                        else
                            resp.model = cur_model;
                        end
                        resp.reasoning_effort = effort;
                        if isfield(raw, 'id') && ~isempty(raw.id)
                            resp.request_id = char(raw.id);
                        end
                        resp.latency_s = round(elapsed_s, 3);
                        if isfield(raw, 'usage') && isstruct(raw.usage)
                            if isfield(raw.usage, 'prompt_tokens'),     resp.prompt_tokens     = double(raw.usage.prompt_tokens); end
                            if isfield(raw.usage, 'completion_tokens'), resp.completion_tokens = double(raw.usage.completion_tokens); end
                            if isfield(raw.usage, 'total_tokens'),      resp.total_tokens      = double(raw.usage.total_tokens); end
                            if isfield(raw.usage, 'completion_tokens_details') && isstruct(raw.usage.completion_tokens_details) ...
                                    && isfield(raw.usage.completion_tokens_details, 'reasoning_tokens')
                                resp.reasoning_tokens = double(raw.usage.completion_tokens_details.reasoning_tokens);
                            end
                        end
                        if ~isempty(rc)
                            rc_clean = regexprep(strtrim(rc), '\s+', ' ');
                            if numel(rc_clean) > 360
                                rc_clean = [rc_clean(1:357) '...'];
                            end
                            resp.reasoning_excerpt = rc_clean;
                        end
                        resp.raw_text = tok;
                        resp.http_error = '';
                        return;
                    end
                end
                last_err = 'JSON parse failed on LLM content';
            else
                last_err = 'Empty choices in LLM response';
            end
        catch ME
            last_err = sanitize_error_msg(ME.message);
        end
    end

    resp.mode = 'deterministic_fallback_on_http_error';
    resp.http_error = last_err;
end

function tok = extract_json_object(txt)
    tok = '';
    if isempty(txt), return; end
    s = strtrim(txt);
    % Strip markdown code fences if present
    s = regexprep(s, '^```[a-zA-Z]*\s*', '');
    s = regexprep(s, '\s*```$', '');
    i1 = find(s == '{', 1, 'first');
    i2 = find(s == '}', 1, 'last');
    if ~isempty(i1) && ~isempty(i2) && i2 > i1
        tok = s(i1:i2);
    end
end

function out = merge_structs_typed(base, patch)
    out = base;
    fn = fieldnames(patch);
    for k = 1:numel(fn)
        key = fn{k};
        if ~isfield(base, key)
            continue;
        end
        bval = base.(key);
        pval = patch.(key);
        if ischar(bval) || isstring(bval)
            if ischar(pval) || isstring(pval)
                s_new = strtrim(char(pval));
                if ~isempty(s_new)
                    out.(key) = s_new;
                end
            end
        elseif islogical(bval)
            if islogical(pval) && isscalar(pval)
                out.(key) = logical(pval);
            elseif isnumeric(pval) && isscalar(pval) && isfinite(pval)
                out.(key) = logical(pval ~= 0);
            end
        elseif isnumeric(bval)
            if isnumeric(pval)
                v = double(pval(:));
                if numel(v) == numel(bval) && all(isfinite(v))
                    out.(key) = reshape(v, size(bval));
                end
            elseif islogical(pval) && isscalar(bval) && isscalar(pval)
                out.(key) = double(pval);
            end
        end
    end
end

function msg = sanitize_error_msg(raw_msg)
    % Ensure zero credential leakage in any persisted error string
    key_pat = ['s', 'k', '-[A-Za-z0-9._\-]{8,}'];
    msg = regexprep(char(raw_msg), key_pat, '[REDACTED_KEY]');
    msg = regexprep(msg, 'Bearer\s+\S+', 'Bearer [REDACTED]');
end
