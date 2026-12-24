%% =====================================================================
%  EEE3430 / 2026 Spring / Project 1
%  Problem 2 : Adaptive Modulation Design  (30 trial 평균)
%
%  시변 SNR (AR(1)) 채널에서 매 패킷마다 QPSK/8PSK/16PSK 중 하나를 고르는
%  적응 변조 알고리즘을 설계하고, 안정화 요소가 없는 Naive 와 비교하는 코드.
%
%  설계 핵심
%    1) 임계값 = Problem 1 에서 구한 throughput 교차점
%    2) hysteresis : up/down 임계값을 +- delta 만큼 분리
%    3) EMA smoothing : SNR 추정값의 잡음 감쇄
%    4) minimum dwell time : 짧은 SNR 변동에 대한 무리한 switching 방지
% =====================================================================
clear; close all; clc;
rng(2026);

%% 0) Problem 1 결과 가져오기
if ~exist('baseline_results.mat','file')
    error('먼저 Problem1_Baseline.m 을 실행하세요.');
end
load('baseline_results.mat');     % gamma_c12, gamma_c23, ...
L = 100;

%% 1) AR(1) SNR 모델 파라미터
%  gamma_t = gamma_bar + rho*(gamma_{t-1}-gamma_bar) + w_t,  w_t ~ N(0, sw^2)
N_packets    = 5000;
gamma_bar_dB = 10;
rho          = 0.9;
sw_dB        = 1.5;
n_trials     = 30;        % 평균을 위한 시뮬레이션 반복 횟수

%% 2) 임계값 설정 (Problem 1 의 throughput 교차점 +- delta)
%  교차점을 중심으로 up/down 을 delta 만큼 벌려 hysteresis margin 을 만든다.
if isnan(gamma_c12), gamma_c12 = 8.55;  end
if isnan(gamma_c23), gamma_c23 = 13.25; end

delta_dB = 1.0;
th_up12  = gamma_c12 + delta_dB;
th_dn12  = gamma_c12 - delta_dB;
th_up23  = gamma_c23 + delta_dB;
th_dn23  = gamma_c23 - delta_dB;

fprintf('[ 임계값 (dB) ]\n');
fprintf('  QPSK -> 8PSK   up=%.2f  dn=%.2f\n', th_up12, th_dn12);
fprintf('  8PSK -> 16PSK  up=%.2f  dn=%.2f\n', th_up23, th_dn23);

%% 3) 알고리즘 파라미터
alpha     = 0.30;       % EMA 계수
dwell_min = 5;          % 최소 체류 패킷 수

algs = {'Naive','Hysteresis','Hyst+EMA+Dwell'};
nA = numel(algs);

%% 4) 30 trial 평균 시뮬레이션
%  trial 마다 AR(1) SNR trace 를 새로 만들고, 세 알고리즘 (Naive / Hysteresis /
%  제안) 을 같은 trace 에 돌려 throughput, BER, PER, switching 횟수를 모은다.
fprintf('\n30 trial 시뮬레이션 시작...\n');
T_acc   = zeros(nA, n_trials);
BER_acc = zeros(nA, n_trials);
PER_acc = zeros(nA, n_trials);
Sw_acc  = zeros(nA, n_trials);

gamma_first    = zeros(1, N_packets);    % 첫 trial 시계열 (그림용)
mod_used_first = zeros(nA, N_packets);

for trial = 1:n_trials
    % AR(1) SNR 시계열 생성 후 [0,20] dB 로 clipping
    gamma_dB = zeros(1, N_packets);
    gamma_dB(1) = gamma_bar_dB;
    for t = 2:N_packets
        gamma_dB(t) = gamma_bar_dB + rho*(gamma_dB(t-1)-gamma_bar_dB) + sw_dB*randn;
    end
    gamma_dB = min(max(gamma_dB, 0), 20);
    if trial == 1, gamma_first = gamma_dB; end

    for a = 1:nA
        cur   = 4;             % QPSK 로 시작 (보수적)
        snr_s = gamma_dB(1);
        dwell = 0;
        n_sw  = 0;
        sum_bits = 0;  sum_syms = 0;
        sum_err  = 0;  total_bits_tx = 0;  ok_cnt = 0;
        mod_seq = zeros(1, N_packets);

        for t = 1:N_packets
            snr_est = gamma_dB(t);   % 깨끗한 환경 : perfect SNR 추정

            % 제안(A3) 만 EMA 로 SNR 을 smoothing 해서 판단에 사용
            if a == 3
                snr_s = alpha*snr_est + (1-alpha)*snr_s;
                snr_use = snr_s;
            else
                snr_use = snr_est;
            end

            % 목표 변조 결정 : Naive 는 throughput 최대 변조, 나머지는 hysteresis
            if a == 1
                tgt = pick_best_mod(snr_use, L);
            else
                tgt = hyst_decide(cur, snr_use, ...
                                  th_up12, th_dn12, th_up23, th_dn23);
            end

            % 제안(A3) 만 최소 체류 시간 적용 : dwell 이 안 찼으면 전환 보류
            if a == 3 && tgt ~= cur && dwell < dwell_min
                tgt = cur;
            end

            % switching 적용 및 dwell 카운트
            if tgt ~= cur
                n_sw = n_sw + 1;
                cur = tgt;  dwell = 0;
            else
                dwell = dwell + 1;
            end
            mod_seq(t) = cur;

            % 결정된 변조로 패킷 1 개를 실제 SNR 에서 전송하고 성공 여부 판정
            % (throughput 은 성공 비트 / 소모 심볼, BER/PER 은 별도 누적)
            R = log2(cur);
            EbN0_lin = 10^(gamma_dB(t)/10);
            ber = (2/R) * qfunc( sqrt(2*R*EbN0_lin)*sin(pi/cur) );
            per = 1 - (1-ber)^L;
            ok  = (rand >= per);
            ok_cnt = ok_cnt + ok;
            sum_bits = sum_bits + L*ok;
            sum_syms = sum_syms + L/R;
            total_bits_tx = total_bits_tx + L;
            sum_err = sum_err + sum( rand(1, L) < ber );
        end

        T_acc(a, trial)   = sum_bits / sum_syms;
        BER_acc(a, trial) = sum_err / total_bits_tx;
        PER_acc(a, trial) = 1 - ok_cnt/N_packets;
        Sw_acc(a, trial)  = n_sw;
        if trial == 1, mod_used_first(a, :) = mod_seq; end
    end
    if mod(trial, 5) == 0, fprintf('  trial %d/%d 완료\n', trial, n_trials); end
end

%% 5) 평균 / 표준편차 결과 출력
avg_T   = mean(T_acc,   2);   std_T   = std(T_acc,   0, 2);
avg_BER = mean(BER_acc, 2);
avg_PER = mean(PER_acc, 2);
avg_Sw  = mean(Sw_acc,  2);

fprintf('\n==== Problem 2 결과 (30 trial 평균) ====\n');
fprintf('%-22s | %12s | %10s | %8s | %10s\n', ...
        'Algorithm','Avg Tput','Avg BER','PER','Avg #Sw');
for a = 1:nA
    fprintf('%-22s | %6.3f ± %.3f | %10.2e | %8.3f | %10.1f\n', ...
            algs{a}, avg_T(a), std_T(a), avg_BER(a), avg_PER(a), avg_Sw(a));
end

%% 6) 그래프 : 첫 trial 의 SNR trace 와 각 알고리즘이 고른 변조
figure('Name','SNR & Mod selection','Position',[80 80 900 600]);
T_show = min(500, N_packets);
subplot(2,1,1);
plot(1:T_show, gamma_first(1:T_show), 'k-'); hold on;
yline(gamma_c12,'b--','4<->8 cross');
yline(gamma_c23,'r--','8<->16 cross');
ylabel('\gamma_t [dB]'); grid on;
title(sprintf('AR(1) SNR (trial #1, \\rho=%.2f, \\sigma_\\omega=%.1f)',rho,sw_dB));

subplot(2,1,2);
plot(1:T_show, mod_used_first(1,1:T_show), 'b:'); hold on;
plot(1:T_show, mod_used_first(2,1:T_show), 'g--');
plot(1:T_show, mod_used_first(3,1:T_show), 'r-', 'LineWidth',1.5);
yticks([4 8 16]); ylim([2 18]); grid on;
xlabel('Packet t'); ylabel('Selected M');
legend(algs,'Location','SouthEast');
title('각 알고리즘이 선택한 변조 (trial #1, 첫 500 패킷)');

%% 7) hysteresis margin 민감도 (제안 알고리즘 A3 기준)
%  delta 를 0~3 dB 로 바꿔가며 throughput 과 switching 횟수가 어떻게 변하는지
%  보고, delta=1 dB 가 둘 사이의 적절한 균형점인지 확인한다.
delta_sweep = 0:0.25:3;
sweep_T  = zeros(size(delta_sweep));
sweep_SW = zeros(size(delta_sweep));
n_sweep_trials = 10;       % 빠르게 확인하기 위해 trial 수를 줄임

for k = 1:length(delta_sweep)
    d = delta_sweep(k);
    Ts = zeros(1, n_sweep_trials);  Ws = zeros(1, n_sweep_trials);
    for tr = 1:n_sweep_trials
        g_tr = zeros(1, N_packets);  g_tr(1) = gamma_bar_dB;
        for t = 2:N_packets
            g_tr(t) = gamma_bar_dB + rho*(g_tr(t-1)-gamma_bar_dB) + sw_dB*randn;
        end
        g_tr = min(max(g_tr,0),20);
        [Ts(tr), Ws(tr)] = run_quick(g_tr, ...
            gamma_c12+d, gamma_c12-d, gamma_c23+d, gamma_c23-d, ...
            alpha, dwell_min, L);
    end
    sweep_T(k)  = mean(Ts);
    sweep_SW(k) = mean(Ws);
end

figure('Name','delta sweep','Position',[100 100 700 480]);
yyaxis left;  plot(delta_sweep, sweep_T,'b-o','LineWidth',1.5);
ylabel('Avg throughput [bits/sym]');
yyaxis right; plot(delta_sweep, sweep_SW,'r-s','LineWidth',1.5);
ylabel('# switches');
xlabel('히스테리시스 마진 \Delta [dB]');
title('마진 \Delta 에 따른 처리량 vs 스위칭 횟수 (A3, 10 trial 평균)');
grid on;

%% 8) Problem 3 에서 쓸 설정 저장
save('adaptive_config.mat', ...
     'gamma_c12','gamma_c23','delta_dB', ...
     'th_up12','th_dn12','th_up23','th_dn23', ...
     'alpha','dwell_min','L','n_trials');
fprintf('\nadaptive_config.mat 저장 완료\n');

% =====================================================================
%  보조 함수
% =====================================================================

% 주어진 SNR 에서 이론 throughput T = R(1-PER) 이 가장 큰 변조를 고르는 함수.
% Naive 알고리즘이 매 패킷 호출한다.
function m = pick_best_mod(snr_dB, L)
    mods = [4 8 16];  Rs = [2 3 4];
    g = 10^(snr_dB/10);
    T = zeros(1,3);
    for k = 1:3
        ber = (2/Rs(k)) * qfunc( sqrt(2*Rs(k)*g)*sin(pi/mods(k)) );
        per = 1 - (1-ber)^L;
        T(k) = Rs(k) * (1 - per);
    end
    [~,i] = max(T);
    m = mods(i);
end

% 현재 변조 cur 와 SNR 을 보고 hysteresis 규칙으로 다음 변조를 결정하는 함수.
% up/down 임계값을 분리해 두어 임계점 근처에서의 ping-pong 을 막는다. SNR 이
% 두 임계값을 한 번에 넘으면 중간 단계를 건너뛰는 direct jump 도 허용한다.
function tgt = hyst_decide(cur, snr, u12, d12, u23, d23)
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

% delta sweep 전용 — 제안 알고리즘(Hyst+EMA+Dwell) 을 한 trace 에 빠르게 돌려
% throughput 과 switching 횟수만 반환하는 함수.
function [T_avg, n_switch] = run_quick(gamma_dB, u12, d12, u23, d23, alpha, dwell_min, L)
    cur = 4;  snr_s = gamma_dB(1);  dwell = 0;  n_switch = 0;
    sb = 0;  ss = 0;
    for t = 1:length(gamma_dB)
        snr_s = alpha*gamma_dB(t) + (1-alpha)*snr_s;
        tgt = hyst_decide(cur, snr_s, u12,d12,u23,d23);
        if tgt ~= cur && dwell < dwell_min, tgt = cur; end
        if tgt ~= cur
            n_switch = n_switch + 1;  cur = tgt;  dwell = 0;
        else
            dwell = dwell + 1;
        end
        R = log2(cur);
        g = 10^(gamma_dB(t)/10);
        ber = (2/R)*qfunc(sqrt(2*R*g)*sin(pi/cur));
        per = 1 - (1-ber)^L;
        sb = sb + L*(rand>=per);
        ss = ss + L/R;
    end
    T_avg = sb/ss;
end
