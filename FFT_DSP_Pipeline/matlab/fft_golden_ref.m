%% ========================================================================
%  fft_golden_ref.m
%  GOLDEN REFERENCE for the VHDL FFT DSP pipeline (16-bit datapath).
%
%  Models the EXACT hardware signal path so the Vivado simulation can be
%  checked against it:
%     data_5.csv --> x16 = sat(round(csv*4096),int16)        (testbench feeds this)
%               --> Hann window (Q15, bit-exact to hann_window.vhd)
%               --> 1024-pt FFT (UNNORMALISED, like the radix-2^2 core: no 1/N)
%               --> Mag^2 = round(Re)^2 + round(Im)^2          (mag_calc, 54-bit)
%               --> Top-10 over bins 1..511                    (top10_sorter)
%               --> GRMS/P5 over bins 0..256, P5 = sqrt(sum*C) (grms_block)
%
%  No toolboxes required (Hann is computed directly, matching hann_coeffs.mem).
%
%  Agreement expectation vs hardware:
%    * Top-10 BIN numbers : exact match.
%    * Magnitudes / sum    : match within fixed-point rounding (a few LSB / %),
%                            because the HW accumulates Q1.17-twiddle rounding
%                            over 5 stages; this script uses the ideal FFT.
%  ========================================================================
clear; clc;

%% ---- parameters (MUST match the VHDL generics) ----
N           = 1024;
CSV_FILE = 'C:/FFT/FFT_DSP_Pipeline/input.csv'; % SHARED input: the VHDL testbench reads this exact same file. Edit this ONE file to test a new signal; both MATLAB and the sim stay in sync.
OUT_FILE    = 'C:\FFT\FFT_DSP_Pipeline\matlab\golden_results.txt';
INPUT_SCALE = 4096;            % csv -> integer sample
IN_MIN      = -32768;  IN_MAX = 32767;   % 16-bit signed saturation
SHIFT       = 15;              % Q15 Hann rescale (arithmetic >>15)
TOP_K       = 10;
TOP_BIN_MIN = 1;   TOP_BIN_MAX  = 511;   % top-10 band (DC excluded)
GRMS_BIN_MIN= 0;   GRMS_BIN_MAX = 256;   % GRMS band (257 bins)
FRAC_BITS   = 34;             % P5 fixed-point fractional bits (Q34)
% C matches the MATLAB GRMS formula AND undoes the hardware input x4096 scaling:
%   P5 = sqrt( sum(re^2+im^2 over bins 0..256) * C )
C   = (2.85/1024)^2 * (1/15.625) * (1/257) * 2000 * (1/INPUT_SCALE^2);
CQ2 = round(C * 2^(2*FRAC_BITS));        % = 67876508  (HW grms_scale constant)

%% ---- 1) read CSV, quantise to 16-bit (this is what the testbench drives) ----
fid = fopen(CSV_FILE,'r');
assert(fid>0, 'cannot open %s', CSV_FILE);
s = fscanf(fid, '%f');  fclose(fid);
assert(numel(s)>=N, 'csv has %d rows, need %d', numel(s), N);
s = s(1:N);
x16 = round(s * INPUT_SCALE);
x16 = min(max(x16, IN_MIN), IN_MAX);

%% ---- 2) Hann window, BIT-EXACT to hann_window.vhd ----
n     = (0:N-1).';
w     = 0.5*(1 - cos(2*pi*n/(N-1)));       % symmetric Hann, length N
coeff = round(w * 32767);                  % Q15 (== hann_coeffs.mem)
p     = x16 .* coeff;                       % integer product
xw    = floor((p + 2^(SHIFT-1)) / 2^SHIFT); % round-half-up + arithmetic >>15
xw    = min(max(xw, IN_MIN), IN_MAX);       % 16-bit saturate (won't fire)

%% ---- 3) unnormalised FFT + magnitude-squared (integer model) ----
X    = fft(xw);                 % length-N DFT, NO 1/N scaling (matches growth core)
re_i = round(real(X));          % integer model of the 27-bit HW real output
im_i = round(imag(X));          % integer model of the 27-bit HW imag output
magP = re_i.^2 + im_i.^2;       % Mag^2 = Re^2 + Im^2  (mag_calc)

%% ---- 4) Top-10 over bins TOP_BIN_MIN..TOP_BIN_MAX (0-indexed FFT bins) ----
bins      = (TOP_BIN_MIN:TOP_BIN_MAX).';   % 0-indexed bin numbers
band      = magP(bins + 1);                % MATLAB is 1-indexed
[sm, idx] = sort(band, 'descend');
top_bins  = bins(idx(1:TOP_K));
top_mags  = sm(1:TOP_K);

%% ---- 5) GRMS / P5 over bins GRMS_BIN_MIN..GRMS_BIN_MAX ----
gidx     = (GRMS_BIN_MIN:GRMS_BIN_MAX) + 1;
S        = sum(magP(gidx));                % integer sum (== grms_accumulator)
P5_float = sqrt(double(S) * C);            % ideal physical-ish P5
rad      = double(S) * CQ2;                % radicand (== grms_scale)
P5q      = floor(sqrt(rad));               % isqrt -> P5 in Q24 (== grms_sqrt)
P5_hw    = P5q / 2^FRAC_BITS;              % == grms P5 output

%% ---- 6) print + save ----
fprintf('\n=== GOLDEN REFERENCE (16-bit datapath) ===\n');
fprintf(' rank |  bin  |      magnitude^2\n');
fprintf(' -----+-------+--------------------\n');
for k = 1:TOP_K
    fprintf('  %2d  | %4d  | %18.0f\n', k-1, top_bins(k), top_mags(k));
end
fprintf('\n GRMS sum (bins %d..%d) = %.0f\n', GRMS_BIN_MIN, GRMS_BIN_MAX, S);
fprintf(' C                     = %.15e\n', C);
fprintf(' CQ2 = round(C*2^68)   = %d\n', CQ2);
fprintf(' P5 (float sqrt(S*C))  = %.4f grms\n', P5_float);
fprintf(' P5 (HW Q34: P5q/2^34) = %.4f grms   (P5q = %d)\n', P5_hw, P5q);

fprintf('\n hex (for waveform/TB compare):\n');
for k = 1:TOP_K
    fprintf('   rank %2d  bin=%-4d  magsq=0x%s\n', k-1, top_bins(k), dec2hex(top_mags(k)));
end
fprintf('   GRMS_SUM = 0x%s   P5Q = 0x%s\n', dec2hex(S), dec2hex(P5q));

fid = fopen(OUT_FILE,'w');
fprintf(fid, '# FFT pipeline golden reference (16-bit, x4096 input, bins 1..511 / GRMS 0..256)\n');
fprintf(fid, 'rank bin magsq_dec magsq_hex\n');
for k = 1:TOP_K
    fprintf(fid, '%d %d %.0f %s\n', k-1, top_bins(k), top_mags(k), dec2hex(top_mags(k)));
end
fprintf(fid, 'GRMS_SUM_DEC %.0f\n', S);
fprintf(fid, 'GRMS_SUM_HEX %s\n', dec2hex(S));
fprintf(fid, 'CQ2 %d\n', CQ2);
fprintf(fid, 'P5Q_DEC %d\n', P5q);
fprintf(fid, 'P5Q_HEX %s\n', dec2hex(P5q));
fprintf(fid, 'P5_HW %.8f\n', P5_hw);
fprintf(fid, 'P5_FLOAT %.8f\n', P5_float);
fclose(fid);
fprintf('\nSaved golden results to %s\n', OUT_FILE);

%% ---- export the quantised stimulus for the VHDL testbench ----
STIM_FILE = 'C:\FFT\FFT_DSP_Pipeline\matlab\x16_input.txt';
fid = fopen(STIM_FILE,'w');
fprintf(fid, '%d\n', x16);          % 1024 signed integers, one per line
fclose(fid);
fprintf('Saved stimulus (%d samples) to %s\n', numel(x16), STIM_FILE);
