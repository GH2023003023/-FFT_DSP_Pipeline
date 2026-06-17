#==============================================================================
# create_fft_project.tcl  -  builds the FFT DSP Pipeline project in Vivado 2025.2
#
# USAGE:
#   1. Extract the package so this folder exists:  C:\FFT\FFT_DSP_Pipeline
#      (the .mem / .csv data paths inside the VHDL are absolute and assume this).
#   2. Open Vivado 2025.2  ->  Tcl Console  ->  type:
#        source C:/FFT/FFT_DSP_Pipeline/create_fft_project.tcl
#   3. Flow Navigator -> SIMULATION -> Run Behavioral Simulation
#        (Tcl console prints Top-10 bins and  P5Q = 0x728D8738A -> P5 = 1.7899 grms)
#      or  SYNTHESIS -> Run Synthesis  (part xc7z020clg484-1).
#==============================================================================
set root "C:/FFT/FFT_DSP_Pipeline"

create_project FFT_DSP_Pipeline "$root/vivado_proj" -part xc7z020clg484-1 -force

# --- design sources: every .vhd except the testbenches ---
foreach f [glob "$root/vhdl_src/*.vhd"] {
    if {[string match "*tb_*" [file tail $f]]} { continue }
    add_files -norecurse $f
}

# --- testbenches into the simulation fileset ---
add_files -fileset sim_1 -norecurse "$root/vhdl_src/tb_fft_pipeline.vhd"
add_files -fileset sim_1 -norecurse "$root/vhdl_src/tb_fft_axi.vhd"

# --- VHDL-2008 for all files, set tops ---
set_property file_type "VHDL 2008" [get_files *.vhd]
set_property top fft_pipeline_top [get_filesets sources_1]
set_property top tb_fft_pipeline  [get_filesets sim_1]
update_compile_order -fileset sources_1
update_compile_order -fileset sim_1

puts "==================================================================="
puts " Project built. Top (synth) = fft_pipeline_top ; Top (sim) = tb_fft_pipeline"
puts " Run Behavioral Simulation to see Top-10 + P5 (expect P5 = 1.7899 grms)."
puts " For the AXI4-Lite version, set top = fft_axi_lite and use tb_fft_axi."
puts "==================================================================="
