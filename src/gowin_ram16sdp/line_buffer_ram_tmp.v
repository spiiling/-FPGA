//Copyright (C)2014-2025 Gowin Semiconductor Corporation.
//All rights reserved.
//File Title: Template file for instantiation
//Tool Version: V1.9.11.03 (64-bit)
//Part Number: GW5AT-LV60PG484AC1/I0
//Device: GW5AT-60
//Device Version: B
//Created Time: Fri Sep 19 00:09:58 2025

//Change the instance name and port connections to the signal names
//--------Copy here to design--------

    line_buffer_ram your_instance_name(
        .dout(dout), //output [15:0] dout
        .wre(wre), //input wre
        .wad(wad), //input [9:0] wad
        .di(di), //input [15:0] di
        .rad(rad), //input [9:0] rad
        .clk(clk) //input clk
    );

//--------Copy end-------------------
