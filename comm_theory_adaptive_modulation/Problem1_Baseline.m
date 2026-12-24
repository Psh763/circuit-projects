%% =====================================================================
%  EEE3430 / 2026 Spring / Project 1
%  Problem 1 : Baseline System Analysis (QPSK / 8PSK / 16PSK over AWGN)
%
%  QPSK / 8PSK / 16PSK 의 BER, PER, throughput 을 이론과 simulation 으로
%  구해서 비교하고, 적응 변조에 쓸 throughput 교차점을 찾는 코드.
%
%  강의 참고
%   - Lect.8 (Phase Shift Keying)         : M-PSK 신호 모델, signal space
%   - Lect.8 Part1 slide 13 (Gray coding) : 인접 오류 -> 1 비트 오류
%   - Lect.8 slide 21~24                  : E_m = E_g/2, d_min 식
%   - Lect.9 (AWGN)                       : 잡음 분산 sigma^2 = N0/2
% =====================================================================
clear; close all; clc;
rng(2026);

%% 1) 시스템 파라미터
M_list   = [4 8 16];               % QPSK / 8PSK / 16PSK
R_list   = log2(M_list);           % bits per symbol = [2 3 4]
EbN0_dB  = 0:1:20;                 % 0~20 dB
EbN0_lin = 10.^(EbN0_dB/10);
L        = 100;                    % packet length [bits]
Nbits    = 1e5;                    % Monte Carlo bit 수 (각 SNR 점마다)

%% 2) 이론 BER
%  Gray-coded M-PSK 의 근사식 BER ~= (2/R) Q( sqrt(2 R g) sin(pi/M) ) 을
%  각 변조에 대해 SNR 전 구간에서 계산한다.
BER_theo = zeros(3, length(EbN0_dB));
for i = 1:3
    M = M_list(i);  R = R_list(i);
    BER_theo(i,:) = (2/R) .* qfunc( sqrt(2*R*EbN0_lin) .* sin(pi/M) );
end

%% 3) Monte Carlo (경험적) BER
%  실제로 비트를 만들어 송수신하면서 오류율을 직접 세는 부분이다. 비트를 균등
%  random 으로 생성하므로 송신 심볼이 자연스럽게 equal-probable 이 된다.
fprintf('Monte Carlo 시뮬레이션\n');
BER_sim = zeros(3, length(EbN0_dB));
for i = 1:3
    M = M_list(i);  R = R_list(i);
    fprintf('  %2d-PSK : ', M);
    for j = 1:length(EbN0_dB)
        % [송신] 비트를 정수 라벨 n 으로 묶고, Gray->binary 변환으로 실제
        % constellation 위치 p 를 구한 뒤 단위 에너지 심볼 s 를 만든다.
        % Gray coding 으로 인접 신호점의 라벨이 1 비트만 다르게 배치된다.
        Nsym = floor(Nbits/R);
        bits = randi([0 1], 1, Nsym*R);
        bm  = reshape(bits, R, Nsym).';
        w   = 2.^(R-1:-1:0).';
        n   = bm * w;
        p = n;
        for k = 1:R-1
            p = bitxor(p, floor(n/2^k));
        end
        s = exp(1j*2*pi*p/M).';

        % [채널] AWGN 을 더한다. Es=1 정규화에서 N0 = 1/(R*Eb/N0) 이고
        % 실수 축당 잡음 분산은 sigma^2 = N0/2 이다 (Lect.9).
        N0    = 1 / (R*EbN0_lin(j));
        sigma = sqrt(N0/2);
        r     = s + sigma*( randn(size(s)) + 1j*randn(size(s)) );

        % [수신] 위상을 가장 가까운 격자로 양자화하는 minimum-distance 검파로
        % 위치 p_hat 을 구하고, binary->Gray 역변환을 거쳐 비트를 복원한 뒤
        % 송신 비트와 비교해 BER 을 측정한다.
        p_hat = mod( round( angle(r) * M/(2*pi) ), M );
        n_hat = bitxor(p_hat, floor(p_hat/2));
        bm_hat = zeros(Nsym, R);
        for k = 1:R
            bm_hat(:,k) = bitand( floor(n_hat(:)/2^(R-k)), 1 );
        end
        bits_hat = reshape(bm_hat.', 1, []);
        BER_sim(i,j) = sum(bits ~= bits_hat) / length(bits);
        fprintf('.');
    end
    fprintf(' 완료\n');
end

%% 4) PER & throughput
%  이론 BER 로부터 PER = 1-(1-BER)^L 과 throughput T = R(1-PER) 를 계산한다.
PER_theo  = 1 - (1-BER_theo).^L;
Tput_theo = R_list(:) .* (1 - PER_theo);

%% 5) throughput 교차점 찾기 (적응 변조 임계값)
%  더 조밀한 0.05 dB 격자에서 throughput 을 다시 계산하고, 한 변조가 다른
%  변조를 추월하기 시작하는 SNR 을 교차점으로 잡는다. 이 값이 Problem 2 의
%  switching threshold 기준이 된다.
fine_dB  = 0:0.05:20;
fine_lin = 10.^(fine_dB/10);
Tfine    = zeros(3, length(fine_dB));
for i = 1:3
    M = M_list(i);  R = R_list(i);
    ber = (2/R)*qfunc( sqrt(2*R*fine_lin)*sin(pi/M) );
    per = 1 - (1-ber).^L;
    Tfine(i,:) = R*(1-per);
end

idx12 = find( Tfine(2,:) > Tfine(1,:), 1, 'first' );   % 8PSK 가 QPSK 추월
if isempty(idx12)
    warning('QPSK-8PSK 교차점을 못 찾았습니다. SNR 범위/격자를 확인하세요.');
    gamma_c12 = NaN;
else
    gamma_c12 = fine_dB(idx12);
end

idx23 = find( Tfine(3,:) > Tfine(2,:), 1, 'first' );   % 16PSK 가 8PSK 추월
if isempty(idx23)
    warning('8PSK-16PSK 교차점을 못 찾았습니다.');
    gamma_c23 = NaN;
else
    gamma_c23 = fine_dB(idx23);
end

fprintf('\n[ 처리량 교차점 ]\n');
fprintf('  QPSK <-> 8PSK   = %.2f dB\n', gamma_c12);
fprintf('  8PSK <-> 16PSK  = %.2f dB\n', gamma_c23);

%% 6) 그래프 (BER / PER / throughput)
col = {'b','r','k'};  mk = {'o','s','^'};

% 이론 곡선(선) 과 simulation 결과(점) 를 같은 축에 그려 BER 을 비교
figure('Name','BER','Position',[80 80 700 480]);
for i = 1:3
    semilogy(EbN0_dB, BER_theo(i,:), [col{i} '-'],'LineWidth',1.5); hold on;
    semilogy(EbN0_dB, max(BER_sim(i,:),1e-7), [col{i} mk{i}], ...
             'MarkerFaceColor',col{i},'MarkerSize',7);
end
grid on; xlabel('E_b/N_0 [dB]'); ylabel('BER');
title('Theoretical vs Empirical BER  (Gray-coded M-PSK, AWGN)');
legend('QPSK 이론','QPSK 시뮬','8PSK 이론','8PSK 시뮬', ...
       '16PSK 이론','16PSK 시뮬','Location','SouthWest');
ylim([1e-6 1]);

% PER 곡선 (이론 BER 기반)
figure('Name','PER','Position',[100 100 700 480]);
for i = 1:3
    semilogy(EbN0_dB, PER_theo(i,:), [col{i} '-'],'LineWidth',1.6); hold on;
end
grid on; xlabel('E_b/N_0 [dB]'); ylabel('PER');
title(sprintf('Packet Error Rate (L = %d)', L));
legend('QPSK','8PSK','16PSK','Location','SouthWest');
ylim([1e-4 1]);

% throughput 곡선 + 교차점을 dashed line 으로 표시
figure('Name','Throughput','Position',[120 120 700 480]);
for i = 1:3
    plot(EbN0_dB, Tput_theo(i,:), [col{i} '-'],'LineWidth',1.8); hold on;
end
if ~isnan(gamma_c12)
    xline(gamma_c12,'k--','QPSK->8PSK','LabelOrientation','horizontal');
end
if ~isnan(gamma_c23)
    xline(gamma_c23,'k--','8PSK->16PSK','LabelOrientation','horizontal');
end
grid on; xlabel('E_b/N_0 [dB]'); ylabel('Normalized Throughput [bits/symbol]');
title('Normalized Throughput');
legend('QPSK (R=2)','8PSK (R=3)','16PSK (R=4)','Location','SouthEast');
ylim([0 4.2]);

%% 7) Problem 2 에서 쓸 결과 저장
save('baseline_results.mat', ...
     'EbN0_dB','BER_theo','PER_theo','Tput_theo', ...
     'M_list','R_list','L','gamma_c12','gamma_c23');
fprintf('\nbaseline_results.mat 저장 완료\n');
