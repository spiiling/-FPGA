
create_clock -name clk -period 20.0 -waveform {0 10} [get_ports {clk}]

# PLL1 (Gowin_PLL_m0)
create_generated_clock -name cam_xclk -source [get_ports {clk}] -master_clock clk -divide_by 50  -multiply_by 24 [get_pins {Gowin_PLL_m0/PLLA_inst/CLKOUT0}]
create_generated_clock -name caux_clk -source [get_ports {clk}] -master_clock clk -divide_by 127 -multiply_by 24 [get_pins {Gowin_PLL_m0/PLLA_inst/CLKOUT1}]
create_generated_clock -name mem_clk  -source [get_ports {clk}] -master_clock clk -divide_by 3   -multiply_by 24 [get_pins {Gowin_PLL_m0/PLLA_inst/CLKOUT2}]

# PLL2 (u_tmds_pll)
create_generated_clock -name clk_tmds_5x -source [get_ports {clk}] -master_clock clk -divide_by 40  -multiply_by 297 [get_pins {u_tmds_pll/PLLA_inst/CLKOUT0}]
create_generated_clock -name clk_74_25   -source [get_ports {clk}] -master_clock clk -divide_by 200 -multiply_by 297 [get_pins {u_tmds_pll/PLLA_inst/CLKOUT1}]

# DDR PLL
create_generated_clock -name clk_x1 -source [get_pins {Gowin_PLL_m0/PLLA_inst/CLKOUT2}] -master_clock mem_clk -divide_by 4 -multiply_by 1 [get_pins {u_ddr3/gw3_top/u_ddr_phy_top/fclkdiv/CLKOUT}]

create_clock -name cmos_pclk -period 41.67 -waveform {0 20.835} [get_ports {cmos_pclk}]
create_clock -name cmos2_pclk -period 41.67 -waveform {0 20.835} [get_ports {cmos2_pclk}]
create_clock -name cmos3_pclk -period 41.67 -waveform {0 20.835} [get_ports {cmos3_pclk}]

create_generated_clock -name cmos_16bit_clk_gen -source [get_ports {cmos_pclk}] -divide_by 2 [get_nets {cmos_16bit_clk}]
create_generated_clock -name cmos2_16bit_clk_gen -source [get_ports {cmos2_pclk}] -divide_by 2 [get_nets {cmos2_16bit_clk}]
create_generated_clock -name cmos3_16bit_clk_gen -source [get_ports {cmos3_pclk}] -divide_by 2 [get_nets {cmos3_16bit_clk}]


set_clock_groups -asynchronous 
    -group [get_clocks {clk cam_xclk caux_clk mem_clk clk_tmds_5x clk_74_25 clk_x1}] 
    -group [get_clocks {cmos_pclk}] 
    -group [get_clocks {cmos2_pclk}] 
    -group [get_clocks {cmos3_pclk}]