%% =====================================================================
%  EEE3430 / 2026 Spring / Project 1
%  Problem 3 : Robustness Challenge   (30 trial 평균)
%
%  Problem 2 의 알고리즘이 미리 알 수 없는 두 가지 외란 환경에서도 잘
%  동작하는지 세 알고리즘을 비교해 검증하는 코드.
%   Test A : SNR estimation error — gamma_hat = gamma + e,  e ~ N(0, sigma_e^2)
%   Test B : rapidly varying SNR — rho 를 작게 하여 채널이 빨리 변하게 함
% =====================================================================
clear; close all; clc;
rng(2026);

%% 0) Problem 2 결과 불러오기
if ~exist('adaptive_config.mat','file')
    error('먼저 Problem2_AdaptiveMod.m 을 실행하세요.');
end
load('adaptive_config.mat');     % th_up12, th_dn12, ..., alpha, dwell_min, L

%% 1) 공통 채널 파라미터
N_packets    = 5000;
gamma_bar_dB = 10;
n_trials     = 30;

algs = {'Naive','Hysteresis','Hyst+EMA+Dwell'};
nA = numel(algs);

%% 2) Test A : SNR estimation error
%  채널은 느린 편(rho=0.9) 으로 고정하고, 추정 SNR 에 표준편차 sigma_e 의
%  Gaussian 잡음을 더한다. sigma_e 를 0~5 dB 로 키우며 세 알고리즘을 비교한다.
rho_A    = 0.9;
sw_A     = 1.5;
sigma_e_list = 0 : 0.5 : 5;

tput_A = zeros(nA, length(sigma_e_list));
sw_A_n = zeros(nA, length(sigma_e_list));
per_A  = zeros(nA, length(sigma_e_list));

fprintf('Test A (SNR 추정 오차) 시작...\n');
for k = 1:length(sigma_e_list)
    se = sigma_e_list(k);
    Tt = zeros(nA, n_trials);
    St = zeros(nA, n_trials);
    Pt = zeros(nA, n_trials);
    for tr = 1:n_trials
        gamma_true = ar1_snr(N_packets, gamma_bar_dB, rho_A, sw_A);
        gamma_est  = gamma_true + se*randn(1, N_packets);   % 추정 오차 주입
        for a = 1:nA
            [Tt(a,tr), Pt(a,tr), St(a,tr)] = run_one(...
                gamma_true, gamma_est, a, alpha, dwell_min, L, ...
                th_up12, th_dn12, th_up23, th_dn23);
        end
    end
    tput_A(:,k) = mean(Tt, 2);
    sw_A_n(:,k) = mean(St, 2);
    per_A(:,k)  = mean(Pt, 2);
    fprintf('  sigma_e=%.1f dB 완료\n', se);
end

%% 3) Test B : rapidly varying SNR
%  추정은 완벽(gamma_est = gamma_true) 하다고 두고, rho 만 0.99 -> 0.1 로
%  줄여 채널이 점점 빨리 변하게 한다. (sw 는 1.5 로 고정)
rho_list = [0.99 0.95 0.9 0.7 0.5 0.3 0.1];
sw_B = 1.5;

tput_B = zeros(nA, length(rho_list));
sw_B_n = zeros(nA, length(rho_list));
per_B  = zeros(nA, length(rho_list));

fprintf('Test B (채널 변동률) 시작...\n');
for k = 1:length(rho_list)
    r = rho_list(k);
    Tt = zeros(nA, n_trials);
    St = zeros(nA, n_trials);
    Pt = zeros(nA, n_trials);
    for tr = 1:n_trials
        gamma_true = ar1_snr(N_packets, gamma_bar_dB, r, sw_B);
        gamma_est  = gamma_true;       % 추정은 완벽
        for a = 1:nA
            [Tt(a,tr), Pt(a,tr), St(a,tr)] = run_one(...
                gamma_true, gamma_est, a, alpha, dwell_min, L, ...
                th_up12, th_dn12, th_up23, th_dn23);
        end
    end
    tput_B(:,k) = mean(Tt, 2);
    sw_B_n(:,k) = mean(St, 2);
    per_B(:,k)  = mean(Pt, 2);
    fprintf('  rho=%.2f 완료\n', r);
end

%% 4) 결과 출력
fprintf('\n==== TEST A : SNR 추정오차 (%d trial 평균) ====\n', n_trials);
fprintf('%-22s | ', 'sigma_e [dB]'); fprintf('%6.1f ', sigma_e_list); fprintf('\n');
for a = 1:nA
    fprintf('%-22s | ', ['Tput  ' algs{a}]);
    fprintf('%6.3f ', tput_A(a,:)); fprintf('\n');
end
for a = 1:nA
    fprintf('%-22s | ', ['#Sw   ' algs{a}]);
    fprintf('%6.0f ', sw_A_n(a,:)); fprintf('\n');
end

fprintf('\n==== TEST B : 채널 변동률 (%d trial 평균) ====\n', n_trials);
fprintf('%-22s | ', 'rho'); fprintf('%6.2f ', rho_list); fprintf('\n');
for a = 1:nA
    fprintf('%-22s | ', ['Tput  ' algs{a}]);
    fprintf('%6.3f ', tput_B(a,:)); fprintf('\n');
end
for a = 1:nA
    fprintf('%-22s | ', ['#Sw   ' algs{a}]);
    fprintf('%6.0f ', sw_B_n(a,:)); fprintf('\n');
end

%% 5) 그래프
% Test A : sigma_e 에 따른 throughput / switching
figure('Name','TestA','Position',[80 80 900 400]);
subplot(1,2,1);
plot(sigma_e_list, tput_A(1,:),'b-o', sigma_e_list, tput_A(2,:),'g-s', ...
     sigma_e_list, tput_A(3,:),'r-^','LineWidth',1.5);
grid on; xlabel('\sigma_e [dB]'); ylabel('Avg Throughput [bits/sym]');
title('Test A : 추정오차에 따른 처리량'); legend(algs,'Location','SouthWest');

subplot(1,2,2);
plot(sigma_e_list, sw_A_n(1,:),'b-o', sigma_e_list, sw_A_n(2,:),'g-s', ...
     sigma_e_list, sw_A_n(3,:),'r-^','LineWidth',1.5);
grid on; xlabel('\sigma_e [dB]'); ylabel('# Switches');
title('Test A : 추정오차에 따른 스위칭 횟수'); legend(algs);

% Test B : rho 에 따른 throughput / switching (x축 뒤집어 빠른 채널이 오른쪽)
figure('Name','TestB','Position',[100 100 900 400]);
subplot(1,2,1);
plot(rho_list, tput_B(1,:),'b-o', rho_list, tput_B(2,:),'g-s', ...
     rho_list, tput_B(3,:),'r-^','LineWidth',1.5);
set(gca,'XDir','reverse');
grid on; xlabel('\rho (작을수록 빠른 채널)'); ylabel('Avg Throughput [bits/sym]');
title('Test B : 채널 변동률에 따른 처리량'); legend(algs,'Location','SouthWest');

subplot(1,2,2);
plot(rho_list, sw_B_n(1,:),'b-o', rho_list, sw_B_n(2,:),'g-s', ...
     rho_list, sw_B_n(3,:),'r-^','LineWidth',1.5);
set(gca,'XDir','reverse');
grid on; xlabel('\rho'); ylabel('# Switches');
title('Test B : 채널 변동률에 따른 스위칭 횟수'); legend(algs);

% =====================================================================
%  보조 함수
% =====================================================================

% AR(1) SNR 시계열을 생성하고 [0,20] dB 로 clipping 해서 반환하는 함수.
function s = ar1_snr(N, m, rho, sw)
    s = zeros(1,N);  s(1) = m;
    for t = 2:N
        s(t) = m + rho*(s(t-1)-m) + sw*randn;
    end
    s = min(max(s,0), 20);
end

% 한 알고리즘(alg = 1 Naive / 2 Hysteresis / 3 제안) 을 하나의 SNR trace 에
% 끝까지 돌려 throughput, PER, switching 횟수를 반환하는 함수. 판단은 추정 SNR
% (gamma_est) 로 하고, 실제 전송 성공 여부는 참 SNR (gamma_true) 로 계산한다.
function [Tavg, perAvg, nSw] = run_one(gamma_true, gamma_est, alg, ...
                                       alpha, dwell_min, L, u12,d12,u23,d23)
    N = length(gamma_true);
    cur = 4;  snr_s = gamma_est(1);  dwell = 0;  nSw = 0;
    sb = 0;  ss = 0;  ok = false(1,N);
    for t = 1:N
        % 제안(A3) 만 EMA smoothing 적용
        if alg == 3
            snr_s = alpha*gamma_est(t) + (1-alpha)*snr_s;
            snr_use = snr_s;
        else
            snr_use = gamma_est(t);
        end
        % 목표 변조 결정
        if alg == 1
            tgt = pick_best(snr_use, L);
        else
            tgt = hyst(cur, snr_use, u12,d12,u23,d23);
        end
        % 제안(A3) 만 최소 체류 시간 적용
        if alg == 3 && tgt ~= cur && dwell < dwell_min
            tgt = cur;
        end
        if tgt ~= cur
            nSw = nSw + 1; cur = tgt; dwell = 0;
        else
            dwell = dwell + 1;
        end
        % 참 SNR 에서 전송 성공 여부 판정 후 throughput 누적
        R = log2(cur);
        g = 10^(gamma_true(t)/10);
        ber = (2/R)*qfunc(sqrt(2*R*g)*sin(pi/cur));
        per = 1 - (1-ber)^L;
        ok(t) = (rand >= per);
        sb = sb + L*ok(t);
        ss = ss + L/R;
    end
    Tavg = sb/ss;
    perAvg = 1 - mean(ok);
end

% 주어진 SNR 에서 이론 throughput 이 최대인 변조를 고르는 함수 (Naive 용).
function m = pick_best(snr_dB, L)
    mods = [4 8 16]; Rs=[2 3 4];
    g = 10^(snr_dB/10);  T = zeros(1,3);
    for k = 1:3
        ber = (2/Rs(k))*qfunc(sqrt(2*Rs(k)*g)*sin(pi/mods(k)));
        per = 1 - (1-ber)^L;
        T(k) = Rs(k) * (1 - per);
    end
    [~,i] = max(T);  m = mods(i);
end

% hysteresis 규칙으로 다음 변조를 결정하는 함수 (Hysteresis / 제안 용).
function tgt = hyst(cur, snr, u12, d12, u23, d23)
    tgt = cur;
    switch cur
        case 4
            if snr >= u12, tgt = 8;  end
            if snr >= u23, tgt = 16; end
        case 8
            if snr <  d12, tgt = 4;  end
            if snr >= u23, tgt = 16; end
        case 16
            if snr <  d23, tgt = 8;  end
            if snr <  d12, tgt = 4;  end
    end
end
