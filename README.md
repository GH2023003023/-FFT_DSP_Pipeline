# FFT DSP Pipeline — 1024-point radix-2² SDF FFT (VHDL) + MATLAB golden reference

This package contains everything needed to **rebuild the Vivado project** and **run the MATLAB
golden model** on a fresh PC. No build artifacts are included — Vivado regenerates them.

> ⚠️ **IMPORTANT — paths are absolute.** The VHDL and MATLAB files reference data files by the
> hard-coded path `C:/FFT/FFT_DSP_Pipeline/...`. You **must** place this project at exactly
> `C:\FFT\FFT_DSP_Pipeline` on the new PC, or those files won't be found.

---

## What's inside
```
FFT_DSP_Pipeline/
  vhdl_src/      22 VHDL files (design + 2 testbenches)
  coeffs/        Hann window + input coefficient .mem files
  twiddle/       FFT twiddle-factor .mem files (read at runtime)
  matlab/        fft_golden_ref.m + test data (data_5.csv, test_signal.csv)
  input.csv      SHARED input — both Vivado and MATLAB read THIS file
  demo_signal.csv
  create_fft_project.tcl   rebuilds the whole Vivado project
```

---

## 1) Download & extract from GitHub

**Option A — ZIP (no git needed):**
1. On the GitHub repo page, click the green **Code** button → **Download ZIP**.
2. You get `FFT_DSP_Pipeline-main.zip` (or similar). Right-click → **Extract All...**
3. Inside the extracted folder you'll find the `FFT_DSP_Pipeline` folder.
4. **Move/copy that `FFT_DSP_Pipeline` folder to `C:\FFT\`** so the final path is exactly:
   ```
   C:\FFT\FFT_DSP_Pipeline\
   ```

**Option B — git clone:**
```powershell
git clone <your-repo-url> C:\FFT\temp_repo
move C:\FFT\temp_repo\FFT_DSP_Pipeline C:\FFT\FFT_DSP_Pipeline
```
End result must be `C:\FFT\FFT_DSP_Pipeline\`.

---

## 2) Run in Vivado (2025.2)

1. Open **Vivado 2025.2**.
2. **Tools → Run Tcl Script...** (or paste in the Tcl Console):
   ```tcl
   source C:/FFT/FFT_DSP_Pipeline/create_fft_project.tcl
   ```
   This creates the project, adds all sources, sets **VHDL-2008**, and sets the top modules.
3. **Flow Navigator → SIMULATION → Run Behavioral Simulation.**
   The Tcl console prints the Top-10 bins and the GRMS/P5 result, and writes `sim_results.txt`.
   - For the AXI version: set top = `fft_axi_lite`, sim top = `tb_fft_axi`.

> If you ever see `ERROR: [VRFC 10-1449] this construct is only supported in VHDL 1076-2008`,
> it means a file wasn't tagged VHDL-2008. The script tags them all, so just rebuild with it.

---

## 3) Run the MATLAB golden reference

1. Open MATLAB.
2. In the Command Window:
   ```matlab
   cd C:/FFT/FFT_DSP_Pipeline/matlab
   fft_golden_ref
   ```
3. It reads `C:/FFT/FFT_DSP_Pipeline/input.csv`, prints the Top-10 + GRMS/P5, and writes
   `golden_results.txt`. No toolboxes required.

---

## 4) Testing a new signal

`input.csv` is the **single shared input** — both Vivado and MATLAB read it.
Replace its contents with **1024 numbers, one per line** (decimal, keep |value| ≲ 8 to avoid
clipping). Re-run Vivado and MATLAB, then compare `sim_results.txt` vs `golden_results.txt`.
Bin numbers should match exactly; magnitudes/GRMS match within fixed-point tolerance.
