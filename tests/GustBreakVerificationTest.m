classdef GustBreakVerificationTest < matlab.unittest.TestCase
%GUSTBREAKVERIFICATIONTEST 20-test automated Simulink, Wind-Wall, ES-EKF, C11 SIL, Monte Carlo & GenAI suite.
%
%   Run via: tests/run_verification.m  or  runtests('tests')

    properties (Constant)
        Seed = 42
    end

    methods (TestClassSetup)
        function setupPathsAndModel(tc)
            repo_root = fileparts(fileparts(mfilename('fullpath')));
            addpath(fullfile(repo_root, 'src'));
            addpath(fullfile(repo_root, 'scripts'));
            addpath(fullfile(repo_root, 'genai_redteam'));
            model_path = fullfile(repo_root, 'models', 'gustbreak_windwall_sil.slx');
            if ~isfile(model_path)
                build_simulink_model(false);
            end
            load_system(model_path);
            tc.addTeardown(@() close_system('gustbreak_windwall_sil', 0));
        end
    end

    methods (Test)
        function test01_MotorAllocationAndHoverEquilibrium(tc)
            for name = {'cf2x', 'tello'}
                d = get_drone_params(name{1});
                tc.verifyLessThan(norm(d.alloc_matrix * d.alloc_inv - eye(4), 'fro'), 1e-12);
                w_h = d.alloc_matrix * repmat(d.hover_rpm^2, 4, 1);
                tc.verifyEqual(w_h(1), d.weight, 'RelTol', 1e-10);
                tc.verifyLessThan(norm(w_h(2:4)), 1e-14);
            end
        end

        function test02_HamiltonQuaternionSO3Consistency(tc)
            q_roll = euler_xyz_to_quat([deg2rad(12); 0; 0]);
            R = quat_to_rotm(q_roll);
            tc.verifyEqual(R' * R, eye(3), 'AbsTol', 1e-12);
            tc.verifyEqual(det(R), 1.0, 'AbsTol', 1e-12);
            tc.verifyLessThan(R(2, 3), -0.20);
        end

        function test03_ZeroToolboxSchurCARESolver(tc)
            for name = {'cf2x', 'tello'}
                d = get_drone_params(name{1});
                ctrl = build_controller_params(d);
                tc.verifyLessThan(ctrl.lqi.care_residual, 1e-10);
                tc.verifyTrue(all(eig(ctrl.lqi.P) > 0));
            end
        end

        function test04_DrydenDtInvariantStationaryRMS(tc)
            sigma = [1.8; 1.4; 0.7];
            dts = [1/120, 1/240, 1/480];
            rms_v = zeros(3, 1);
            for k = 1:3
                dry = compute_dryden_tustin_coeffs(sigma, 2.0, 2.5, dts(k), 10.0, 99);
                imp = zeros(round(250.0 / dts(k)), 1); imp(1) = 1.0;
                h = filter(dry.num(1,:), dry.den(1,:), imp);
                rms_v(k) = sqrt(sum(h.^2) / dts(k));
            end
            tc.verifyLessThan(max(abs(rms_v - sigma(1)) / sigma(1)), 0.005);
        end

        function test05_WindWallTemporalStaggeringSpeedupAndUniformity(tc)
            [~, m] = run_single_sim('cf2x', 2, 3, tc.Seed);
            tc.verifyGreaterThan(m.wall_speedup_x, 2.2);
            tc.verifyLessThan(m.wall_mean_cv_pct, 6.0);
            tc.verifyFalse(m.flipped);
        end

        function test06_SimulinkQuaternionNormIntegrity(tc)
            [~, m] = run_single_sim('cf2x', 6, 3, tc.Seed, struct('use_ekf', 1));
            q_norms = vecnorm(m.quat, 2, 2);
            tc.verifyLessThan(max(abs(q_norms - 1.0)), 1e-3);
        end

        function test07_W2StaggeredFastFrontDominatesPIDAndLQI(tc)
            [~, m_pid] = run_single_sim('cf2x', 2, 1, tc.Seed);
            [~, m_lqi] = run_single_sim('cf2x', 2, 2, tc.Seed);
            [~, m_geo] = run_single_sim('cf2x', 2, 3, tc.Seed);
            tc.verifyFalse(m_geo.flipped);
            tc.verifyLessThan(m_geo.rmse_cm, 4.0);
            tc.verifyLessThan(m_geo.rmse_cm, 0.4 * m_lqi.rmse_cm);
            tc.verifyLessThan(m_geo.rmse_cm, 0.1 * m_pid.rmse_cm);
            tc.verifyGreaterThan(m_geo.force_corr_x, 0.95);
        end

        function test08_W3StaggeredPulseActiveBrakingRejection(tc)
            [~, m_geo] = run_single_sim('cf2x', 3, 3, tc.Seed);
            tc.verifyFalse(m_geo.flipped);
            tc.verifyLessThan(m_geo.rmse_cm, 4.5);
            tc.verifyGreaterThan(m_geo.wall_speedup_x, 2.0);
        end

        function test09_W4AnnularShearVortexDonutSurvival(tc)
            [~, m_pid] = run_single_sim('cf2x', 4, 1, tc.Seed);
            [~, m_geo] = run_single_sim('cf2x', 4, 3, tc.Seed);
            tc.verifyFalse(m_geo.flipped);
            tc.verifyLessThan(m_geo.rmse_cm, 4.5);
            tc.verifyLessThan(m_geo.rmse_cm, 0.1 * m_pid.rmse_cm);
        end

        function test10_W5CompositeWindWallDrydenUpdraft(tc)
            [~, m_geo] = run_single_sim('cf2x', 5, 3, tc.Seed, struct('use_ekf', 1));
            tc.verifyFalse(m_geo.flipped);
            tc.verifyLessThan(m_geo.rmse_cm, 4.0);
            tc.verifyGreaterThan(m_geo.force_corr_x, 0.92);
        end

        function test11_W6InvertedGimbalLockRecoveryUnderEKF(tc)
            [~, m_lqi] = run_single_sim('cf2x', 6, 2, tc.Seed);
            [~, m_geo] = run_single_sim('cf2x', 6, 3, tc.Seed, struct('use_ekf', 1));
            tc.verifyTrue(m_lqi.flipped);
            tc.verifyFalse(m_geo.flipped);
            tc.verifyGreaterThan(m_geo.min_z_m, 0.45);
            tc.verifyLessThan(m_geo.upright_time_s, 1.0);
            tc.verifyLessThan(m_geo.rmse_cm, 5.0);
        end

        function test12_EKFEstimationAccuracyUnderMEMSAndUWBNoise(tc)
            [~, m_ekf] = run_single_sim('cf2x', 2, 3, tc.Seed, struct('use_ekf', 1));
            tc.verifyLessThan(m_ekf.ekf_pos_rmse_cm, 2.0);
            tc.verifyLessThan(m_ekf.ekf_att_rmse_deg, 1.0);
            tc.verifyLessThan(m_ekf.rmse_cm, 4.0);
        end

        function test13_W7AgileFigure8VortexCorridorUnderEKF(tc)
            [~, m_lqi] = run_single_sim('cf2x', 7, 2, tc.Seed);
            [~, m_geo] = run_single_sim('cf2x', 7, 3, tc.Seed, struct('use_ekf', 1));
            tc.verifyFalse(m_geo.flipped);
            tc.verifyLessThan(m_geo.rmse_cm, 4.5);
            tc.verifyLessThan(m_geo.rmse_cm, 0.4 * m_lqi.rmse_cm);
        end

        function test14_Tello87gZeroRetuningCrossPlatformUpset(tc)
            [~, m_tl_pid] = run_single_sim('tello', 6, 1, tc.Seed);
            [~, m_tl_geo] = run_single_sim('tello', 6, 3, tc.Seed, struct('use_ekf', 1));
            [~, m_tl_c11] = run_single_sim('tello', 6, 4, tc.Seed, struct('use_ekf', 1));
            tc.verifyTrue(m_tl_pid.flipped);
            tc.verifyFalse(m_tl_geo.flipped);
            tc.verifyFalse(m_tl_c11.flipped);
            tc.verifyGreaterThan(m_tl_geo.min_z_m, 0.35);
            tc.verifyLessThan(m_tl_c11.rmse_cm, 5.0);
        end

        function test15_CompiledISOC11FirmwareSILBitParityAndWCET(tc)
            sil = run_c_sil_verification(tc.Seed, false);
            for k = 1:numel(sil.records)
                r = sil.records{k};
                tc.verifyFalse(r.sim_flipped);
                tc.verifyLessThan(r.max_rpm_err, 0.20);
                tc.verifyLessThan(r.rms_rpm_err, 0.02);
                tc.verifyLessThan(r.max_fhat_err_mN, 0.002);
                tc.verifyLessThan(r.p99_tick_us, 1.0);
            end
        end

        function test16_PhysicalAntiHallucinationGateRejectsInvalidDrafts(tc)
            bad_red = struct('supercell_id', 9, 'base_duty', 0.2, 'peak_duty', 1.4, 'overdrive_gain', 7.5);
            [ok_r, v_r] = physical_gate(bad_red, 'red_attack');
            tc.verifyFalse(ok_r);
            tc.verifyGreaterThanOrEqual(numel(v_r), 3);

            bad_blue = struct('kp_pos', [35;35;35], 'obs_bw_pos', 55.0, 'obs_bw_att', 68.0);
            [ok_b, v_b] = physical_gate(bad_blue, 'blue_patch', get_drone_params('tello'));
            tc.verifyFalse(ok_b);
            tc.verifyGreaterThanOrEqual(numel(v_b), 3);
        end

        function test17_ESEKFCovarianceConsistencyAndThreeSigmaBounds(tc)
            [~, m] = run_single_sim('cf2x', 6, 3, tc.Seed, struct('use_ekf', 1));
            tc.verifyFalse(m.flipped);
            tc.verifyLessThan(m.ekf_pos_rmse_cm, 1.5);
            tc.verifyLessThan(m.ekf_att_rmse_deg, 0.6);
            tc.verifyGreaterThan(m.ekf_pos_3sig_cov_pct, 95.0);
            tc.verifyGreaterThan(m.ekf_att_3sig_cov_pct, 95.0);
            tc.verifyLessThan(m.ekf_gbias_final_err, 0.015);
        end

        function test18_ESEKFMahalanobisOutlierRejection(tc)
            [~, m_on]  = run_single_sim('cf2x', 2, 3, tc.Seed, struct('use_ekf', 1, 'uwb_outlier_amp', 0.50, 'chi2_gate_pos', 16.266));
            [~, m_off] = run_single_sim('cf2x', 2, 3, tc.Seed, struct('use_ekf', 1, 'uwb_outlier_amp', 0.50, 'chi2_gate_pos', 1e9));
            pk_on  = 100.0 * max(vecnorm(m_on.pos_fb  - m_on.pos,  2, 2));
            pk_off = 100.0 * max(vecnorm(m_off.pos_fb - m_off.pos, 2, 2));
            tc.verifyGreaterThanOrEqual(m_on.ekf_outliers_rejected, 30);
            tc.verifyLessThan(pk_on, 0.25 * pk_off);
            tc.verifyLessThan(m_on.rmse_cm, 3.0);
        end

        function test19_PlantUncertainty15PctMassInertiaSurvival(tc)
            ov_heavy = struct('use_ekf', 1, 'mass_scale', 1.15, 'inertia_scale', 1.15, 'motor_tau_scale', 1.20);
            ov_light = struct('use_ekf', 1, 'mass_scale', 0.85, 'inertia_scale', 0.85, 'motor_tau_scale', 0.80);
            [~, m_h] = run_single_sim('cf2x',  6, 3, tc.Seed + 11, ov_heavy);
            [~, m_l] = run_single_sim('tello', 6, 3, tc.Seed + 22, ov_light);
            tc.verifyFalse(m_h.flipped);
            tc.verifyFalse(m_l.flipped);
            tc.verifyGreaterThan(m_h.min_z_m, 0.30);
            tc.verifyGreaterThan(m_l.min_z_m, 0.30);
            tc.verifyLessThan(m_h.rmse_cm, 5.0);
            tc.verifyLessThan(m_l.rmse_cm, 5.0);
        end

        function test20_C11SILStaticRAMBudgetAndTiltPriorityFlag(tc)
            sil = run_c_sil_verification(tc.Seed, false);
            r = sil.records{1};
            tc.verifyGreaterThan(r.state_bytes, 0);
            tc.verifyLessThan(r.state_bytes + r.params_bytes, 1024);
            % Confirm C11 Mode 4 honors enable_tilt_priority=0 ablation flag cleanly
            [~, m_no_tp] = run_single_sim('cf2x', 6, 4, tc.Seed, struct('use_ekf', 1, 'enable_tilt_priority', 0, 'enable_airmode', 0));
            tc.verifyTrue(m_no_tp.flipped || m_no_tp.min_z_m < 0.55);
        end
    end
end
