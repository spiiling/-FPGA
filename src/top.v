module top #(
    parameter USE_TPG = "false",
    parameter DDR_BYPASS = "false"
)(
	input                  clk,
	input                  rst_n,      
    // --- 一号摄像头 ---
	inout                  cmos_scl,       //cmos i2c clock
	inout                  cmos_sda,       //cmos i2c data
	input                  cmos_vsync,     //cmos vsync
	input                  cmos_href,      //cmos hsync refrence,data valid
	input                  cmos_pclk,      //cmos pxiel clock
	input  [7:0]           cmos_db,        //cmos data
                                           // end
    // --- 二号摄像头 ---
    inout                  cmos2_scl,      
    inout                  cmos2_sda,
    input                  cmos2_vsync,
    input                  cmos2_href,
    input                  cmos2_pclk,
    input  [7:0]           cmos2_db,       // end
    // --- 三号摄像头 ---
    inout                  cmos3_scl,
    inout                  cmos3_sda,
    input                  cmos3_vsync,
    input                  cmos3_href,
    input                  cmos3_pclk,
    input  [7:0]           cmos3_db,       // end

    // --- 按键输入 ---
    input                  key_left,       // 连接到 AB13
    input                  key_right,      // 连接到 Y12
	output                 cmos_rst_n,     //cmos reset 
	output                 cmos_pwdn,      //cmos power down
	
	output [4:0]           state_led,

	output [15:0]          ddr_addr,       //ROW_WIDTH=16
	output [2:0]           ddr_bank,       //BANK_WIDTH=3
	output                 ddr_cs,
	output                 ddr_ras,
	output                 ddr_cas,
	output                 ddr_we,
	output                 ddr_ck,
	output                 ddr_ck_n,
	output                 ddr_cke,
	output                 ddr_odt,
	output                 ddr_reset_n,
	output [1:0]           ddr_dm,         //DM_WIDTH=4
	inout  [15:0]          ddr_dq,         //DQ_WIDTH=32
	inout  [1:0]           ddr_dqs,        //DQS_WIDTH=4
	inout  [1:0]           ddr_dqs_n,      //DQS_WIDTH=4
  
    output                 tmds_clk_n_0,
    output                 tmds_clk_p_0,
    output [2:0]           tmds_d_n_0, //{r,g,b}
    output [2:0]           tmds_d_p_0,
    output                 hpd_en,

    inout  [31:0]          pad_io_HSPI_HD,
    output                 pad_o_HSPI_HTCLK,
    output                 pad_o_HSPI_HTREQ,
    input                  pad_i_HSPI_HTRDY,
    output                 pad_o_HSPI_HTVLD

);

//memory interface
    wire                   memory_clk         ;
    wire                   dma_clk         	  ;
    wire                   DDR_pll_lock       ;
    wire                   cmd_ready          ;
    wire[2:0]              cmd                ;
    wire                   cmd_en             ;
    //wire[5:0]              app_burst_number   ;
    wire[ADDR_WIDTH-1:0]   addr               ;
    wire                   wr_data_rdy        ;
    wire                   wr_data_en         ;
    wire                   wr_data_end        ;
    wire[DATA_WIDTH-1:0]   wr_data            ;   
    wire[DATA_WIDTH/8-1:0] wr_data_mask       ;   
    wire                   rd_data_valid      ;  
    wire                   rd_data_end        ;//unused 
    wire[DATA_WIDTH-1:0]   rd_data            ;   
    wire                   init_calib_complete;
    wire                   err;
    wire                   TMDS_DDR_pll_lock  ;

    //According to IP parameters to choose
    `define	    WR_VIDEO_WIDTH_32
    `define	DEF_WR_VIDEO_WIDTH 32

    `define	    RD_VIDEO_WIDTH_32
    `define	DEF_RD_VIDEO_WIDTH 32

    `define	USE_THREE_FRAME_BUFFER

    `define	DEF_ADDR_WIDTH 29 
    `define	DEF_SRAM_DATA_WIDTH 128
    
    //=========================================================
    //SRAM parameters
    parameter ADDR_WIDTH          = `DEF_ADDR_WIDTH;        
    parameter DATA_WIDTH          = `DEF_SRAM_DATA_WIDTH;   
    parameter WR_VIDEO_WIDTH      = `DEF_WR_VIDEO_WIDTH;  
    parameter RD_VIDEO_WIDTH      = `DEF_RD_VIDEO_WIDTH;  
    wire                            video_clk;  //video pixel clock
    //-------------------
    //syn_code
    wire                      syn_off0_re;      // ofifo read enable signal
    wire                      syn_off0_vs;
    wire                      syn_off0_hs;

    wire                      off0_syn_de  ;
    wire [RD_VIDEO_WIDTH-1:0] off0_syn_data;

    wire[15:0]                      cmos_16bit_data;
    wire                            cmos_16bit_clk;
    wire                            cmos_16bit_wr;

    wire[15:0] 						write_data;

    wire[9:0]                       lut_index;
    wire[31:0]                      lut_data;
    wire i2c_done;
    wire i2c_err;

    assign cmos_pwdn = 1'b0;
//    assign cmos_rst_n = 1'b1;
    assign cmos_rst_n = cmos_reset;
    assign hpd_en = 1;



    //状态指示灯
    assign state_led[4] = cam2_fifo_full;
    assign state_led[3] = i2c_err;
    assign state_led[2] = ~TMDS_DDR_pll_lock;
    assign state_led[1] = ~DDR_pll_lock; 
    assign state_led[0] = ~init_calib_complete; //DDR3初始化指示灯

    //generate the CMOS sensor clock and the SDRAM controller, I2C controller clock
    wire [1:0]  DDRPLL_MDR_OPC;
    wire        DDRPLL_MDR_AINC;
    wire [7:0]  DDRPLL_MDR_DO;
    wire [7:0]  DDRPLL_MDR_DI;
    DDR_PLL Gowin_PLL_m0(
    	.clkin                     (clk                         ),
    	.clkout0                   (cmos_clk 	              	),
        .clkout1                   (aux_clk 	              	),
        .clkout2                   (memory_clk 	              	),
    	.lock 					   (DDR_pll_lock 				),
        .reset                     (~rst_n ),
            //25/60K Extra Control
        .mdclk                     (clk),
        .mdopc                     (DDRPLL_MDR_OPC), //input [1:0] mdopc
        .mdainc                    (DDRPLL_MDR_AINC), //input mdainc
        .mdrdo                     (DDRPLL_MDR_DO), //output [7:0] mdrdo
        .mdwdi                     (DDRPLL_MDR_DI) //input [7:0] mdwdi
	);

    // Reset for camera sensor
    reg [31:0] cmos_reset_delay_cnt;
    reg cmos_reset;
    reg cmos_start_config;
    always@(posedge clk or negedge rst_n)
    begin
        if(!rst_n)
        begin
            cmos_reset_delay_cnt <= 0;
            cmos_reset <= 0;
            cmos_start_config <= 0;
        end else begin
            if(cmos_reset_delay_cnt == 32'd3_000_000)
            begin
                cmos_reset_delay_cnt <= cmos_reset_delay_cnt;
                cmos_reset <= 1'b1;
                cmos_start_config <= 1'b1;
            end else if(cmos_reset_delay_cnt == 32'd100_000)
            begin
                cmos_reset_delay_cnt <= cmos_reset_delay_cnt + 1;
                cmos_reset <= 1'b1;
                cmos_start_config <= 1'b0;
            end else begin
                cmos_reset_delay_cnt <= cmos_reset_delay_cnt + 1;
                cmos_reset <= cmos_reset;
                cmos_start_config <= cmos_start_config;
            end
            
        end
    end

    //configure look-up table
    // --- I2C Controller for Camera 1 ---
    wire [9:0]  lut_index_cam1;
    wire [31:0] lut_data_cam1;
    wire        i2c_done_cam1;
    wire        i2c_err_cam1;

    lut_final_transplant #(
        .HActive(12'd1280), .VActive(12'd720), .HTotal(13'd1892), .VTotal(13'd740), .USE_4vs3_frame("false")
    ) lut_final_transplant_m0 (
        .lut_index(lut_index_cam1),
        .lut_data(lut_data_cam1)
    );

    i2c_config i2c_config_m0 (
        .rst           (~cmos_start_config),
        .clk           (clk),
        .clk_div_cnt   (16'd1000),
        .i2c_addr_2byte(1'b1),
        .lut_index     (lut_index_cam1),
        .lut_dev_addr  (8'h78), // Using default address for Cam 1
        .lut_reg_addr  (lut_data_cam1[23:8]),
        .lut_reg_data  (lut_data_cam1[7:0]),
        .error         (i2c_err_cam1),
        .done          (i2c_done_cam1),
        .i2c_scl       (cmos_scl), // Connects to Cam 1 SCL
        .i2c_sda       (cmos_sda)  // Connects to Cam 1 SDA
    );

    // --- I2C Controller for Camera 2 ---
    wire [9:0]  lut_index_cam2;
    wire [31:0] lut_data_cam2;
    wire        i2c_done_cam2;
    wire        i2c_err_cam2;

    lut_final_transplant #(
        .HActive(12'd1280), .VActive(12'd720), .HTotal(13'd1892), .VTotal(13'd740), .USE_4vs3_frame("false")
    ) lut_final_transplant_m1 ( // New instance name
        .lut_index(lut_index_cam2),
        .lut_data(lut_data_cam2)
    );

    i2c_config i2c_config_m1 ( // New instance name
        .rst           (~cmos_start_config),
        .clk           (clk),
        .clk_div_cnt   (16'd1000),
        .i2c_addr_2byte(1'b1),
        .lut_index     (lut_index_cam2),
        .lut_dev_addr  (8'h78), // Using the SAME address, because it's on a separate bus
        .lut_reg_addr  (lut_data_cam2[23:8]),
        .lut_reg_data  (lut_data_cam2[7:0]),
        .error         (i2c_err_cam2),
        .done          (i2c_done_cam2),
        .i2c_scl       (cmos2_scl), // Connects to Cam 2 SCL
        .i2c_sda       (cmos2_sda)  // Connects to Cam 2 SDA
    );

    // --- I2C Controller for Camera 3 ---
    wire [9:0]  lut_index_cam3;
    wire [31:0] lut_data_cam3;
    wire        i2c_done_cam3;
    wire        i2c_err_cam3;

    lut_final_transplant #(
        .HActive(12'd1280), .VActive(12'd720), .HTotal(13'd1892), .VTotal(13'd740), .USE_4vs3_frame("false")
    ) lut_final_transplant_m2 ( 
        .lut_index(lut_index_cam3),
        .lut_data(lut_data_cam3)
    );

    i2c_config i2c_config_m2 (
        .rst           (~cmos_start_config),
        .clk           (clk),
        .clk_div_cnt   (16'd1000),
        .i2c_addr_2byte(1'b1),
        .lut_index     (lut_index_cam3),
        .lut_dev_addr  (8'h78), 
        .lut_reg_addr  (lut_data_cam3[23:8]),
        .lut_reg_data  (lut_data_cam3[7:0]),
        .error         (i2c_err_cam3),
        .done          (i2c_done_cam3),
        .i2c_scl       (cmos3_scl), // Connects to Cam 3 SCL
        .i2c_sda       (cmos3_sda)  // Connects to Cam 3 SDA
    );


    assign i2c_done = i2c_done_cam1 & i2c_done_cam2 & i2c_done_cam3;
    assign i2c_err  = i2c_err_cam1 | i2c_err_cam2 | i2c_err_cam3;
    
    //CMOS sensor 8bit data is converted to 16bit data
    cmos_8_16bit cmos_8_16bit_m0(
    	.rst                        (~rst_n                   ),
    	.pclk                       (cmos_pclk                ),
    	.pdata_i                    (cmos_db                  ),
    	.de_i                       (cmos_href                ),
    	.pdata_o                    (cmos_16bit_data          ),
    	.hblank                     (cmos_16bit_wr            ),
    	.de_o                       (cmos_16bit_clk           )
    );
// 二号摄像头
    wire [15:0] cmos2_16bit_data;
    wire        cmos2_16bit_wr;
    wire        cmos2_16bit_clk;

    reg  cmos2_vsync_d0, cmos2_vsync_d1;
    wire cam2_vsync_pulse;

    always @(posedge cmos2_16bit_clk or negedge rst_n) begin
        if (!rst_n) begin
            cmos2_vsync_d0 <= 1'b0;
            cmos2_vsync_d1 <= 1'b0;
        end else begin
            cmos2_vsync_d0 <= cmos2_vsync;
            cmos2_vsync_d1 <= cmos2_vsync_d0;
        end
    end

    assign cam2_vsync_pulse = ~cmos2_vsync_d1 && cmos2_vsync_d0;
    reg  cam2_vsync_sync0, cam2_vsync_sync1;
    wire cam2_vsync_synced_pulse;

    always @(posedge cmos_16bit_clk or negedge rst_n) begin
        if (!rst_n) begin
            cam2_vsync_sync0 <= 1'b0;
            cam2_vsync_sync1 <= 1'b0;
        end else begin
            cam2_vsync_sync0 <= cam2_vsync_pulse;
            cam2_vsync_sync1 <= cam2_vsync_sync0;
        end
    end
    assign cam2_vsync_synced_pulse = cam2_vsync_sync1;

    cmos_8_16bit cmos_8_16bit_m1( // New instance name
    	.rst                        (~rst_n),
    	.pclk                       (cmos2_pclk),
    	.pdata_i                    (cmos2_db),
    	.de_i                       (cmos2_href),
    	.pdata_o                    (cmos2_16bit_data),
    	.hblank                     (cmos2_16bit_wr),
    	.de_o                       (cmos2_16bit_clk)
    );

    wire [15:0] write_data_cam2;
    assign write_data_cam2 = {cmos2_16bit_data[15:11], cmos2_16bit_data[10:5], cmos2_16bit_data[4:0]};
    
    // --- 三号摄像头数据转换和同步 ---
    wire [15:0] cmos3_16bit_data;
    wire        cmos3_16bit_wr;
    wire        cmos3_16bit_clk;

    cmos_8_16bit cmos_8_16bit_m2( // New instance name
        .rst                        (~rst_n),
        .pclk                       (cmos3_pclk),
        .pdata_i                    (cmos3_db),
        .de_i                       (cmos3_href),
        .pdata_o                    (cmos3_16bit_data),
        .hblank                     (cmos3_16bit_wr),
        .de_o                       (cmos3_16bit_clk)
    );

    // 定义连接FIFO的信号 
    wire [15:0] cam2_fifo_rdata;
    wire        cam2_fifo_empty;
    wire        cam2_fifo_full;
    wire        cam2_fifo_wr_en;
    wire        cam2_fifo_rd_en; 
    assign cam2_fifo_wr_en = cmos2_16bit_wr;
    wire cam2_fifo_reset = ~rst_n;


    reg  cmos3_vsync_d0, cmos3_vsync_d1;
    wire cam3_vsync_pulse;

    always @(posedge cmos3_16bit_clk or negedge rst_n) begin
        if (!rst_n) begin
            cmos3_vsync_d0 <= 1'b0;
            cmos3_vsync_d1 <= 1'b0;
        end else begin
            cmos3_vsync_d0 <= cmos3_vsync;
            cmos3_vsync_d1 <= cmos3_vsync_d0;
        end
    end
    assign cam3_vsync_pulse = ~cmos3_vsync_d1 && cmos3_vsync_d0;

    reg  cam3_vsync_sync0, cam3_vsync_sync1;
    wire cam3_vsync_synced_pulse;

    always @(posedge cmos_16bit_clk or negedge rst_n) begin
        if (!rst_n) begin
            cam3_vsync_sync0 <= 1'b0;
            cam3_vsync_sync1 <= 1'b0;
        end else begin
            cam3_vsync_sync0 <= cam3_vsync_pulse;
            cam3_vsync_sync1 <= cam3_vsync_sync0;
        end
    end
    assign cam3_vsync_synced_pulse = cam3_vsync_sync1;


    fifo_cam2 u_cam2_fifo (
        // 写端口
        .WrClk(cmos2_16bit_clk), 
        .WrEn(cam2_fifo_wr_en),  
        .Data(write_data_cam2), 
        .Full(cam2_fifo_full), 

        // 读端口
        .RdClk(cmos_16bit_clk), 
        .RdEn(cam2_fifo_rd_en),
        .Q(cam2_fifo_rdata), 
        .Empty(cam2_fifo_empty),
        .Reset(cam2_fifo_reset),
        .Almost_Full(),
        .Almost_Empty()
    );

    wire [15:0] write_data_cam3;
    assign write_data_cam3 = {cmos3_16bit_data[15:11], cmos3_16bit_data[10:5], cmos3_16bit_data[4:0]};

    wire [15:0] cam3_fifo_rdata;
    wire        cam3_fifo_empty;
    wire        cam3_fifo_full;
    wire        cam3_fifo_wr_en = cmos3_16bit_wr;
    wire        cam3_fifo_rd_en;
    wire        cam3_fifo_reset = ~rst_n;

    fifo_cam2 u_cam3_fifo ( 
        .WrClk(cmos3_16bit_clk),
        .WrEn(cmos3_16bit_wr),
        .Data(write_data_cam3),
        .Full(cam3_fifo_full),
        .RdClk(cmos_16bit_clk),
        .RdEn(cam3_fifo_rd_en),
        .Q(cam3_fifo_rdata),
        .Empty(cam3_fifo_empty),
        .Reset(cam3_fifo_reset),
        .Almost_Full(),
        .Almost_Empty()
    );

    wire out_de;
    wire [9:0] lcd_x,lcd_y;
    //assign write_data = {cmos_16bit_data[7:0], cmos_16bit_data[15:8]};
    assign write_data = {cmos_16bit_data[15:11], cmos_16bit_data[10:5], cmos_16bit_data[4:0]};
    vga_timing #(
        .H_ACTIVE(16'd1280), 
        .H_FP(16'd110),
        .H_SYNC(16'd40),
        .H_BP(16'd220),
        .V_ACTIVE(16'd720),
        .V_FP(16'd5),
        .V_SYNC(16'd5),
        .V_BP(16'd20), 	
        .HS_POL(1'b1),   	
        .VS_POL(1'b1)
    ) vga_timing_m0(
        .clk (video_clk),
        .rst (~rst_n),
        .active_x(lcd_x),
        .active_y(lcd_y),
        .hs(syn_off0_hs),
        .vs(syn_off0_vs),
        .de(out_de)
    );
    

    //Test pattern generate
    ///--------------------------
    wire        tp0_vs_in  ;
    wire        tp0_hs_in  ;
    wire        tp0_de_in ;
    wire [ 7:0] tp0_data_r;
    wire [ 7:0] tp0_data_g;
    wire [ 7:0] tp0_data_b;

    generate if(USE_TPG == "true")         
    begin
        testpattern testpattern_inst_1280
        (
            .I_pxl_clk   (video_clk    ),//pixel clock
            .I_rst_n     (rst_n        ),//low active 
            .I_mode      (3'b000       ),//data select
            .I_single_r  (8'd255       ),
            .I_single_g  (8'd255       ),
            .I_single_b  (8'd255       ),                  //800x600    //1024x768   //1280x720   //1920x1080 
            .I_h_total   (12'd1650     ),//hor total time  // 12'd1056  // 12'd1344  // 12'd1650  // 12'd2200
            .I_h_sync    (12'd40       ),//hor sync time   // 12'd128   // 12'd136   // 12'd40    // 12'd44  
            .I_h_bporch  (12'd220      ),//hor back porch  // 12'd88    // 12'd160   // 12'd220   // 12'd148 
            .I_h_res     (12'd1280     ),//hor resolution  // 12'd800   // 12'd1024  // 12'd1280  // 12'd1920
            .I_v_total   (12'd750      ),//ver total time  // 12'd628   // 12'd806   // 12'd750   // 12'd1125 
            .I_v_sync    (12'd5        ),//ver sync time   // 12'd4     // 12'd6     // 12'd5     // 12'd5   
            .I_v_bporch  (12'd20       ),//ver back porch  // 12'd23    // 12'd29    // 12'd20    // 12'd36  
            .I_v_res     (12'd720      ),//ver resolution  // 12'd600   // 12'd768   // 12'd720   // 12'd1080 
            .I_hs_pol    (1'b1         ),//0,负极性;1,正极性
            .I_vs_pol    (1'b1         ),//0,负极性;1,正极性
            .O_de        (tp0_de_in    ),   
            .O_hs        (tp0_hs_in    ),
            .O_vs        (tp0_vs_in    ),
            .O_data_r    (tp0_data_r   ),   
            .O_data_g    (tp0_data_g   ),
            .O_data_b    (tp0_data_b   )
        );
    end
    endgenerate
    
// MODIFIED: Input data for DDR Buffer with a MUX to select camera
wire fb_vin_clk;
wire fb_vin_vsync;
wire [15:0] fb_vin_data;
wire fb_vin_de;

// =======================================================================
// =================== [START] OPTIMIZED STITCHING LOGIC ===================
// =======================================================================
generate if(USE_TPG == "false")
begin //CMOS DATA

// =======================================================================
//   [优化] 图像处理参数定义
// =======================================================================
localparam IMG_WIDTH             = 1280;
localparam IMG_HEIGHT            = 720;  // [确认] 请确保这是您摄像头的实际有效行数
localparam OVERLAP_WIDTH         = 150;
localparam MAX_STRETCH_OFFSET    = 72;   

localparam NON_OVERLAP_WIDTH     = IMG_WIDTH - OVERLAP_WIDTH;
localparam PANORAMA_WIDTH        = NON_OVERLAP_WIDTH * 3;

// 用于硬件友好定点数计算的参数
localparam SCALE_SHIFT           = 20; 
localparam SCALE_FACTOR          = (1 << SCALE_SHIFT) / ((IMG_WIDTH/2) * (IMG_HEIGHT/2));


// =======================================================================
//   行缓冲及写入逻辑
// =======================================================================
reg [15:0] cam1_line_buffer [0:IMG_WIDTH-1];
reg [10:0] line_buffer_wr_ptr_cam1;
reg [15:0] cam2_line_buffer [0:IMG_WIDTH-1];
reg [10:0] line_buffer_wr_ptr_cam2;
reg [15:0] cam3_line_buffer [0:IMG_WIDTH-1];
reg [10:0] line_buffer_wr_ptr_cam3;

// 摄像头1(中央)行缓冲写入
always @(posedge cmos_16bit_clk or negedge rst_n) begin
    if (!rst_n) begin
        line_buffer_wr_ptr_cam1 <= 11'd0;
    end
    else if (cmos_vsync) begin 
        line_buffer_wr_ptr_cam1 <= 11'd0;
    end
    else if (cmos_16bit_wr) begin
        cam1_line_buffer[line_buffer_wr_ptr_cam1] <= write_data;
        line_buffer_wr_ptr_cam1 <= (line_buffer_wr_ptr_cam1 == IMG_WIDTH-1) ? 11'd0 : line_buffer_wr_ptr_cam1 + 1;
    end
end

// 摄像头2(左侧)行缓冲写入
wire read_from_fifo2 = !cam2_fifo_empty;
assign cam2_fifo_rd_en = read_from_fifo2;

always @(posedge cmos_16bit_clk or negedge rst_n) begin
    if(!rst_n) begin
        line_buffer_wr_ptr_cam2 <= 11'd0;
    end
    else if (cam2_vsync_synced_pulse) begin
        line_buffer_wr_ptr_cam2 <= 11'd0;
    end
    else if (read_from_fifo2) begin
        cam2_line_buffer[line_buffer_wr_ptr_cam2] <= cam2_fifo_rdata;
        line_buffer_wr_ptr_cam2 <= (line_buffer_wr_ptr_cam2 == IMG_WIDTH-1) ? 11'd0 : line_buffer_wr_ptr_cam2 + 1;
    end
end

// 摄像头3(右侧)行缓冲写入
wire read_from_fifo3 = !cam3_fifo_empty;
assign cam3_fifo_rd_en = read_from_fifo3;
always @(posedge cmos_16bit_clk or negedge rst_n) begin
    if(!rst_n) begin
        line_buffer_wr_ptr_cam3 <= 11'd0;
    end
    else if (cam3_vsync_synced_pulse) begin 
        line_buffer_wr_ptr_cam3 <= 11'd0;
    end
    else if (read_from_fifo3) begin
        cam3_line_buffer[line_buffer_wr_ptr_cam3] <= cam3_fifo_rdata;
        line_buffer_wr_ptr_cam3 <= (line_buffer_wr_ptr_cam3 == IMG_WIDTH-1) ? 11'd0 : line_buffer_wr_ptr_cam3 + 1;
    end
end


// =======================================================================
//   计数器 和 控制逻辑
// =======================================================================
reg [10:0] pixel_counter;
always @(posedge cmos_16bit_clk or negedge rst_n) begin
    if (!rst_n) begin
        pixel_counter <= 0;
    end else if (cmos_16bit_wr) begin
        pixel_counter <= (pixel_counter == IMG_WIDTH - 1) ? 0 : pixel_counter + 1;
    end else begin
        pixel_counter <= 0;
    end
end

reg [10:0] line_counter; 
always @(posedge cmos_16bit_clk or negedge rst_n) begin
    if (!rst_n) begin
        line_counter <= 0;
    end 
    else if (cmos_vsync) begin
        line_counter <= 0;
    end 
    else if (cmos_16bit_wr && pixel_counter == IMG_WIDTH - 1) begin
        line_counter <= line_counter + 1;
    end
end

// [优化] 为流水线创建同步寄存器，使代码更清晰
reg [10:0] pixel_counter_s1, line_counter_s1;
reg signed [12:0] horizontal_offset_s1;

always @(posedge cmos_16bit_clk or negedge rst_n) begin
    if (!rst_n) begin
        pixel_counter_s1 <= 0;
        line_counter_s1 <= 0;
        horizontal_offset_s1 <= 0;
    end else begin
        // 将主时钟域的控制信号同步到像素时钟域
        pixel_counter_s1 <= pixel_counter;
        line_counter_s1  <= line_counter;
        horizontal_offset_s1 <= horizontal_offset; // 假设 horizontal_offset 已在 clk 域同步
    end
end

// 按键消抖
reg [19:0] debounce_cnt_left;
reg [19:0] debounce_cnt_right;
reg key_left_reg, key_right_reg;
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        debounce_cnt_left <= 20'd0;
        debounce_cnt_right <= 20'd0;
        key_left_reg <= 1'b1;
        key_right_reg <= 1'b1;
    end else begin
        if (key_left == 1'b0) begin 
            if (debounce_cnt_left < 20'd1_000_000) 
                debounce_cnt_left <= debounce_cnt_left + 1;
            else
                key_left_reg <= 1'b0;
        end else begin 
            debounce_cnt_left <= 20'd0;
            key_left_reg <= 1'b1;
        end
        if (key_right == 1'b0) begin 
            if (debounce_cnt_right < 20'd1_000_000)
                debounce_cnt_right <= debounce_cnt_right + 1;
            else
                key_right_reg <= 1'b0;
        end else begin 
            debounce_cnt_right <= 20'd0;
            key_right_reg <= 1'b1;
        end
    end
end

// 平移控制逻辑
localparam ROTATION_STEP = 8; 
localparam ROTATION_PERIOD = 416_667;
reg signed [12:0] horizontal_offset;
reg [20:0] rotation_speed_cnt;
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        horizontal_offset <= 0;
        rotation_speed_cnt <= 0;
    end else begin
        if (key_left_reg == 1'b0) begin
            if (rotation_speed_cnt < ROTATION_PERIOD) begin
                rotation_speed_cnt <= rotation_speed_cnt + 1;
            end else begin
                rotation_speed_cnt <= 0;
                if (horizontal_offset < ROTATION_STEP)
                    horizontal_offset <= horizontal_offset - ROTATION_STEP + PANORAMA_WIDTH;
                else
                    horizontal_offset <= horizontal_offset - ROTATION_STEP;
            end
        end else if (key_right_reg == 1'b0) begin
            if (rotation_speed_cnt < ROTATION_PERIOD) begin
                rotation_speed_cnt <= rotation_speed_cnt + 1;
            end else begin
                rotation_speed_cnt <= 0;
                if (horizontal_offset >= PANORAMA_WIDTH - ROTATION_STEP)
                    horizontal_offset <= horizontal_offset + ROTATION_STEP - PANORAMA_WIDTH;
                else
                    horizontal_offset <= horizontal_offset + ROTATION_STEP;
            end
        end else begin
            rotation_speed_cnt <= 0;
        end
    end
end

// =======================================================================
//   核心图像处理与拼接流水线
// =======================================================================

// [FIX] 增加初始同步逻辑，防止开机花屏
reg cam1_vsync_seen, cam2_vsync_seen, cam3_vsync_seen;
reg pipeline_enable;

always @(posedge cmos_16bit_clk or negedge rst_n) begin
    if (!rst_n) begin
        cam1_vsync_seen <= 1'b0;
        cam2_vsync_seen <= 1'b0;
        cam3_vsync_seen <= 1'b0;
        pipeline_enable <= 1'b0;
    end else begin
        if (cmos_vsync)
            cam1_vsync_seen <= 1'b1;
        if (cam2_vsync_synced_pulse)
            cam2_vsync_seen <= 1'b1;
        if (cam3_vsync_synced_pulse)
            cam3_vsync_seen <= 1'b1;
        
        if (cam1_vsync_seen && cam2_vsync_seen && cam3_vsync_seen)
            pipeline_enable <= 1'b1;
    end
end

// 全景坐标系定义
localparam CAM2_START_PANO = 0;
localparam CAM1_START_PANO = NON_OVERLAP_WIDTH;
localparam CAM3_START_PANO = NON_OVERLAP_WIDTH * 2;
localparam BLEND21_START   = CAM1_START_PANO;
localparam BLEND21_END     = CAM1_START_PANO + OVERLAP_WIDTH;
localparam BLEND13_START   = CAM3_START_PANO;
localparam BLEND13_END     = CAM3_START_PANO + OVERLAP_WIDTH;
localparam BLEND32_START   = 0;
localparam BLEND32_END     = OVERLAP_WIDTH;

// --- 流水线 Stage 0 ---
wire  signed [13:0] pano_coord_base_s1;
reg   signed [12:0] pano_coord_wrapped_s1;
wire  signed [10:0] y_dist_from_center_s1 = line_counter_s1 - (IMG_HEIGHT/2);
wire  signed [10:0] abs_y_dist_from_center_s1 = (y_dist_from_center_s1[10]) ? -y_dist_from_center_s1 : y_dist_from_center_s1;

reg [15:0] data_left_s1, data_right_s1, direct_data_s1;
reg [7:0]  alpha_s1;
reg        is_blending_s1;

// --- 流水线 Stage 1 ---
reg [13:0] r_mult_sum_s2;
reg [14:0] g_mult_sum_s2;
reg [13:0] b_mult_sum_s2;
reg [15:0] stitched_data_s2;
reg        is_blending_s2;

// --- 流水线 Stage 2 ---
reg [15:0] final_data_s3;
reg        vsync_s3, de_s3;

assign fb_vin_data  = final_data_s3;
assign fb_vin_de    = de_s3 && pipeline_enable; // [FIX] 只有在系统同步后才输出有效数据
assign fb_vin_vsync = vsync_s3;
assign fb_vin_clk   = cmos_16bit_clk;

assign pano_coord_base_s1 = horizontal_offset_s1 + pixel_counter_s1;

// 临时计算变量
reg signed [11:0] cam_x_coord, cam_x_left, cam_x_right;
reg signed [12:0] stretched_x_coord, stretched_x_left, stretched_x_right;
reg signed [10:0] x_dist_from_center;
reg signed [12:0] stretch_offset;
reg signed [31:0] temp_calc;

always @(posedge cmos_16bit_clk or negedge rst_n) begin
    if (!rst_n) begin
        pano_coord_wrapped_s1 <= 0;
        is_blending_s1 <= 0;
        data_left_s1 <= 0; data_right_s1 <= 0; direct_data_s1 <= 0; alpha_s1 <= 0;
        
        r_mult_sum_s2 <= 0; g_mult_sum_s2 <= 0; b_mult_sum_s2 <= 0;
        stitched_data_s2 <= 0; is_blending_s2 <= 0;

        final_data_s3 <= 0; vsync_s3 <= 0; de_s3 <= 0;
    end else begin
        // =======================================================
        // --- STAGE 2 -> STAGE 3 : 最终输出 ---
        // =======================================================
        if (is_blending_s2) begin
            final_data_s3 <= { r_mult_sum_s2[12:8], g_mult_sum_s2[13:8], b_mult_sum_s2[12:8] };
        end else begin
            final_data_s3 <= stitched_data_s2;
        end
        vsync_s3 <= cmos_vsync;
        de_s3 <= cmos_16bit_wr;

        // =======================================================
        // --- STAGE 1 -> STAGE 2 : 执行乘法和选择 ---
        // =======================================================
        is_blending_s2 <= is_blending_s1;
        if (is_blending_s1) begin
            r_mult_sum_s2 <= (data_left_s1[15:11] * (8'd255 - alpha_s1)) + (data_right_s1[15:11] * alpha_s1);
            g_mult_sum_s2 <= (data_left_s1[10:5]  * (8'd255 - alpha_s1)) + (data_right_s1[10:5]  * alpha_s1);
            b_mult_sum_s2 <= (data_left_s1[4:0]   * (8'd255 - alpha_s1)) + (data_right_s1[4:0]   * alpha_s1);
        end else begin
            stitched_data_s2 <= direct_data_s1;
        end

        // =======================================================
        // --- STAGE 0 -> STAGE 1 : 坐标计算与数据查找 ---
        // =======================================================
        if (pano_coord_base_s1 >= PANORAMA_WIDTH)
            pano_coord_wrapped_s1 <= pano_coord_base_s1 - PANORAMA_WIDTH;
        else if (pano_coord_base_s1 < 0)
            pano_coord_wrapped_s1 <= pano_coord_base_s1 + PANORAMA_WIDTH;
        else
            pano_coord_wrapped_s1 <= pano_coord_base_s1;
			
        is_blending_s1 <= 1'b0;

        if (pano_coord_wrapped_s1 >= BLEND21_START && pano_coord_wrapped_s1 < BLEND21_END) begin
            is_blending_s1 <= 1'b1;
            cam_x_left  = pano_coord_wrapped_s1 - CAM2_START_PANO;
            cam_x_right = pano_coord_wrapped_s1 - CAM1_START_PANO;
            
            x_dist_from_center = cam_x_left - (IMG_WIDTH/2);
            temp_calc = x_dist_from_center * abs_y_dist_from_center_s1;
            stretch_offset = (((temp_calc * MAX_STRETCH_OFFSET) * SCALE_FACTOR) >>> SCALE_SHIFT);
            stretched_x_left = cam_x_left - stretch_offset;

            x_dist_from_center = cam_x_right - (IMG_WIDTH/2);
            temp_calc = x_dist_from_center * abs_y_dist_from_center_s1;
            stretch_offset = (((temp_calc * MAX_STRETCH_OFFSET) * SCALE_FACTOR) >>> SCALE_SHIFT);
            stretched_x_right = cam_x_right - stretch_offset;
            
            data_left_s1  <= cam2_line_buffer[(stretched_x_left < 0) ? 0 : (stretched_x_left >= IMG_WIDTH) ? IMG_WIDTH-1 : stretched_x_left];
            data_right_s1 <= cam1_line_buffer[(stretched_x_right < 0) ? 0 : (stretched_x_right >= IMG_WIDTH) ? IMG_WIDTH-1 : stretched_x_right];
            alpha_s1 <= ((pano_coord_wrapped_s1 - BLEND21_START) * 255) / OVERLAP_WIDTH;
        end
        else if (pano_coord_wrapped_s1 >= BLEND13_START && pano_coord_wrapped_s1 < BLEND13_END) begin
            is_blending_s1 <= 1'b1;
            cam_x_left  = pano_coord_wrapped_s1 - CAM1_START_PANO;
            cam_x_right = pano_coord_wrapped_s1 - CAM3_START_PANO;

            x_dist_from_center = cam_x_left - (IMG_WIDTH/2); 
            temp_calc = x_dist_from_center * abs_y_dist_from_center_s1;
            stretch_offset = (((temp_calc * MAX_STRETCH_OFFSET) * SCALE_FACTOR) >>> SCALE_SHIFT);
            stretched_x_left = cam_x_left - stretch_offset;

            x_dist_from_center = cam_x_right - (IMG_WIDTH/2); 
            temp_calc = x_dist_from_center * abs_y_dist_from_center_s1;
            stretch_offset = (((temp_calc * MAX_STRETCH_OFFSET) * SCALE_FACTOR) >>> SCALE_SHIFT);
            stretched_x_right = cam_x_right - stretch_offset;

            data_left_s1  <= cam1_line_buffer[(stretched_x_left < 0) ? 0 : (stretched_x_left >= IMG_WIDTH) ? IMG_WIDTH-1 : stretched_x_left];
            data_right_s1 <= cam3_line_buffer[(stretched_x_right < 0) ? 0 : (stretched_x_right >= IMG_WIDTH) ? IMG_WIDTH-1 : stretched_x_right];
            alpha_s1 <= ((pano_coord_wrapped_s1 - BLEND13_START) * 255) / OVERLAP_WIDTH;
        end
        else if (pano_coord_wrapped_s1 >= BLEND32_START && pano_coord_wrapped_s1 < BLEND32_END) begin
            is_blending_s1 <= 1'b1;
            cam_x_left  = NON_OVERLAP_WIDTH + pano_coord_wrapped_s1;
            cam_x_right = pano_coord_wrapped_s1;

            x_dist_from_center = cam_x_left - (IMG_WIDTH/2); 
            temp_calc = x_dist_from_center * abs_y_dist_from_center_s1;
            stretch_offset = (((temp_calc * MAX_STRETCH_OFFSET) * SCALE_FACTOR) >>> SCALE_SHIFT);
            stretched_x_left = cam_x_left - stretch_offset;
            
            x_dist_from_center = cam_x_right - (IMG_WIDTH/2); 
            temp_calc = x_dist_from_center * abs_y_dist_from_center_s1;
            stretch_offset = (((temp_calc * MAX_STRETCH_OFFSET) * SCALE_FACTOR) >>> SCALE_SHIFT);
            stretched_x_right = cam_x_right - stretch_offset;

            data_left_s1  <= cam3_line_buffer[(stretched_x_left < 0) ? 0 : (stretched_x_left >= IMG_WIDTH) ? IMG_WIDTH-1 : stretched_x_left]; 
            data_right_s1 <= cam2_line_buffer[(stretched_x_right < 0) ? 0 : (stretched_x_right >= IMG_WIDTH) ? IMG_WIDTH-1 : stretched_x_right];
            alpha_s1 <= ((pano_coord_wrapped_s1 - BLEND32_START) * 255) / OVERLAP_WIDTH;
        end
        else begin
            if (pano_coord_wrapped_s1 < CAM1_START_PANO) 
                cam_x_coord = pano_coord_wrapped_s1 - CAM2_START_PANO;
            else if (pano_coord_wrapped_s1 < CAM3_START_PANO)
                cam_x_coord = pano_coord_wrapped_s1 - CAM1_START_PANO;
            else 
                cam_x_coord = pano_coord_wrapped_s1 - CAM3_START_PANO;

            x_dist_from_center = cam_x_coord - (IMG_WIDTH/2);
            temp_calc = x_dist_from_center * abs_y_dist_from_center_s1;
            stretch_offset = (((temp_calc * MAX_STRETCH_OFFSET) * SCALE_FACTOR) >>> SCALE_SHIFT);
            stretched_x_coord = cam_x_coord - stretch_offset;

            if (stretched_x_coord < 0) stretched_x_coord = 0;
            if (stretched_x_coord >= IMG_WIDTH) stretched_x_coord = IMG_WIDTH - 1;

            if (pano_coord_wrapped_s1 < CAM1_START_PANO) 
                direct_data_s1 <= cam2_line_buffer[stretched_x_coord];
            else if (pano_coord_wrapped_s1 < CAM3_START_PANO)
                direct_data_s1 <= cam1_line_buffer[stretched_x_coord];
            else 
                direct_data_s1 <= cam3_line_buffer[stretched_x_coord];
        end
    end
end

end
endgenerate
// =====================================================================
// =================== [END] OPTIMIZED STITCHING LOGIC ===================
// =====================================================================
    
    Video_Frame_Buffer_Top Video_Frame_Buffer_Top_inst
    ( 
        .I_rst_n              (init_calib_complete ),
        .I_dma_clk            (dma_clk          ),
    `ifdef USE_THREE_FRAME_BUFFER 
        .I_wr_halt            (1'd0             ), //1:halt,  0:no halt
        .I_rd_halt            (1'd0             ), //1:halt,  0:no halt
    `endif

        // video data input       
        .I_vin0_clk           (fb_vin_clk   ),
        .I_vin0_vs_n          (~fb_vin_vsync),//只接收负极性
        .I_vin0_de            (fb_vin_de    ),
        .I_vin0_data          (fb_vin_data  ),
        .O_vin0_fifo_full     (             ),

        // video data output            
        .I_vout0_clk          (video_clk        ),
        .I_vout0_vs_n         (~syn_off0_vs     ),//只接收负极性
        .I_vout0_de           (out_de           ),
        .O_vout0_den          (off0_syn_de      ),
        .O_vout0_data         (off0_syn_data    ),
        .O_vout0_fifo_empty   (                 ),
        // ddr write request
        .I_cmd_ready          (cmd_ready          ),
        .O_cmd                (cmd                ),//0:write;  1:read
        .O_cmd_en             (cmd_en             ),
    //    .O_app_burst_number   (app_burst_number   ),
        .O_addr               (addr               ),//[ADDR_WIDTH-1:0]
        .I_wr_data_rdy        (wr_data_rdy        ),
        .O_wr_data_en         (wr_data_en         ),//
        .O_wr_data_end        (wr_data_end        ),//
        .O_wr_data            (wr_data            ),//[DATA_WIDTH-1:0]
        .O_wr_data_mask       (wr_data_mask       ),
        .I_rd_data_valid      (rd_data_valid      ),
        .I_rd_data_end        (rd_data_end        ),//unused 
        .I_rd_data            (rd_data            ),//[DATA_WIDTH-1:0]
        .I_init_calib_complete(init_calib_complete)
    ); 

    reg [1:0] DDRPLL_LOCK_R;
    wire DDRPLL_STOP;
    reg DDRPLL_STOP_R;
    reg DDRPLL_WR;

    always@(posedge clk)
    begin
        DDRPLL_LOCK_R[0] <= DDR_pll_lock;
        DDRPLL_LOCK_R[1] <= DDRPLL_LOCK_R[0];

        DDRPLL_STOP_R <= DDRPLL_STOP;

        if(!DDRPLL_LOCK_R[1])
            DDRPLL_WR <= 1'b0;
        else if(~DDRPLL_STOP & DDRPLL_STOP_R) begin
            DDRPLL_WR <= 1'b1;
        end else if(DDRPLL_STOP & (~DDRPLL_STOP_R))begin
            DDRPLL_WR <= 1'b1;
        end else begin
            DDRPLL_WR <= 1'b0;
        end
    end
    // for 25K & 60K, not for 138K
    pll_mDRP_intf DDRPLL_STOP_inst(
        .clk(clk),
        .rst_n(rst_n),
        .pll_lock(DDRPLL_LOCK_R[1]),
        .wr(DDRPLL_WR),
        .mdrp_inc(DDRPLL_MDR_AINC),
        .mdrp_op(DDRPLL_MDR_OPC),
        .mdrp_wdata(DDRPLL_MDR_DI),
        .mdrp_rdata(DDRPLL_MDR_DO)
    );    

    DDR3MI u_ddr3
    (
        .clk                (clk                ),
        .memory_clk         (memory_clk         ),
        .pll_stop           (DDRPLL_STOP        ),
        .pll_lock           (DDR_pll_lock       ),
        .rst_n              (rst_n              ),
        //    .app_burst_number   (app_burst_number   ),
        .cmd_ready          (cmd_ready          ),
        .cmd                (cmd                ),
        .cmd_en             (cmd_en             ),
        .addr               (addr               ),
        .wr_data_rdy        (wr_data_rdy        ),
        .wr_data            (wr_data            ),
        .wr_data_en         (wr_data_en         ),
        .wr_data_end        (wr_data_end        ),
        .wr_data_mask       (wr_data_mask       ),
        .rd_data            (rd_data            ),
        .rd_data_valid      (rd_data_valid      ),
        .rd_data_end        (rd_data_end        ),
        .sr_req             (1'b0               ),
        .ref_req            (1'b0               ),
        .sr_ack             (                   ),
        .ref_ack            (                   ),
        .init_calib_complete(init_calib_complete),
        .clk_out            (dma_clk            ),
        .burst              (1'b1               ),
        // mem interface
        .ddr_rst            (                 ),
        .O_ddr_addr         (ddr_addr         ),
        .O_ddr_ba           (ddr_bank         ),
        .O_ddr_cs_n         (ddr_cs           ),
        .O_ddr_ras_n        (ddr_ras          ),
        .O_ddr_cas_n        (ddr_cas          ),
        .O_ddr_we_n         (ddr_we           ),
        .O_ddr_clk          (ddr_ck           ),
        .O_ddr_clk_n        (ddr_ck_n         ),
        .O_ddr_cke          (ddr_cke          ),
        .O_ddr_odt          (ddr_odt          ),
        .O_ddr_reset_n      (ddr_reset_n      ),
        .O_ddr_dqm          (ddr_dm           ),
        .IO_ddr_dq          (ddr_dq           ),
        .IO_ddr_dqs         (ddr_dqs          ),
        .IO_ddr_dqs_n       (ddr_dqs_n        )
    );


    // DDR Output video Timing Align
    //---------------------------------------------
    wire [4:0] lcd_r,lcd_b;
    wire [5:0] lcd_g;
    wire lcd_vs,lcd_de,lcd_hs,lcd_dclk;
    
    assign {lcd_r,lcd_g,lcd_b}    = off0_syn_de ? off0_syn_data[15:0] : 16'h0000;//{r,g,b}
    assign lcd_vs      			  = Pout_vs_dn[1];//syn_off0_vs;
    assign lcd_hs      			  = Pout_hs_dn[1];//syn_off0_hs;
    assign lcd_de      			  = Pout_de_dn[1];//off0_syn_de;
    assign lcd_dclk    			  = video_clk;//video_clk_phs;

    reg  [1:0]  Pout_hs_dn;
    reg  [1:0]  Pout_vs_dn;
    reg  [1:0]  Pout_de_dn;

    always@(posedge video_clk or negedge rst_n)
    begin
        if(!rst_n)
            begin                          
                Pout_hs_dn  <= {2'b11};
                Pout_vs_dn  <= {2'b11}; 
                Pout_de_dn  <= {2'b00}; 
            end
        else 
            begin                          
                Pout_hs_dn  <= {Pout_hs_dn[0],syn_off0_hs};
                Pout_vs_dn  <= {Pout_vs_dn[0],syn_off0_vs}; 
                Pout_de_dn  <= {Pout_de_dn[0],out_de}; 
            end
    end

    //==============================================================================
    //TMDS TX(HDMI4)
    wire serial_clk;
    wire hdmi4_rst_n;

    TMDS_PLL u_tmds_pll(
        .clkin     (clk              ),     //input clk 
        .clkout0   (serial_clk       ),     //output clk x5ni
        .clkout1   (video_clk        ),     //output clk x1
        .lock      (TMDS_DDR_pll_lock)      //output lock
        );

    assign hdmi4_rst_n = rst_n & TMDS_DDR_pll_lock;

    wire dvi0_rgb_clk;
    wire dvi0_rgb_vs ;
    wire dvi0_rgb_hs ;
    wire dvi0_rgb_de ;
    wire [7:0] dvi0_rgb_r  ;
    wire [7:0] dvi0_rgb_g  ;
    wire [7:0] dvi0_rgb_b  ;

    wire dvi1_rgb_clk;
    wire dvi1_rgb_vs ;
    wire dvi1_rgb_hs ;
    wire dvi1_rgb_de ;
    wire [7:0] dvi1_rgb_r  ;
    wire [7:0] dvi1_rgb_g  ;
    wire [7:0] dvi1_rgb_b  ;

generate if(DDR_BYPASS == "true")
begin
    //DVI directly use TPG video
    assign dvi0_rgb_clk = video_clk ;
    assign dvi0_rgb_vs  = tp0_vs_in ;
    assign dvi0_rgb_hs  = tp0_hs_in ;
    assign dvi0_rgb_de  = tp0_de_in ;
    assign dvi0_rgb_r   = tp0_data_r;
    assign dvi0_rgb_g   = tp0_data_g;
    assign dvi0_rgb_b   = tp0_data_b;
end else begin
    assign dvi0_rgb_clk = lcd_dclk;
    assign dvi0_rgb_vs  = lcd_vs;
    assign dvi0_rgb_hs  = lcd_hs;
    assign dvi0_rgb_de  = lcd_de;
    assign dvi0_rgb_r   = {lcd_r,3'd0};
    assign dvi0_rgb_g   = {lcd_g,2'd0};
    assign dvi0_rgb_b   = {lcd_b,3'd0};
end
endgenerate

    DVI_TX_Top DVI_TX_Top_inst0
    (
        .I_rst_n       (hdmi4_rst_n   ),  //asynchronous reset, low active
        .I_serial_clk  (serial_clk    ),

        //CMOS
        .I_rgb_clk     (dvi0_rgb_clk),  //pixel clock
        .I_rgb_vs      (dvi0_rgb_vs ), 
        .I_rgb_hs      (dvi0_rgb_hs ),    
        .I_rgb_de      (dvi0_rgb_de ), 
        .I_rgb_r       (dvi0_rgb_r  ), 
        .I_rgb_g       (dvi0_rgb_g  ),  
        .I_rgb_b       (dvi0_rgb_b  ),  

        .O_tmds_clk_p  (tmds_clk_p_0  ),
        .O_tmds_clk_n  (tmds_clk_n_0  ),
        .O_tmds_data_p (tmds_d_p_0    ),  //{r,g,b}
        .O_tmds_data_n (tmds_d_n_0    )
    );
endmodule