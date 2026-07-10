// efac_auth24_axi.v
// EFAC — AXI4-Lite wrapper cho efac_auth24 (24-dim Manhattan distance core)
//
// QUYET DINH THIET KE: lo[]/hi[] (range calibration) HARDCODE bang parameter,
// KHONG expose qua AXI - vi cac gia tri nay hiem khi doi (chi doi khi
// calibrate lai nhu da lam voi lux/eco2/tvoc truoc). Giam tu ~75 register
// AXI xuong con 27, don gian hoa driver dang ke.
//
// Register map (AXI4-Lite, base offset tu 0x00, moi register 32-bit):
//   0x00            ctrl       W   bit[0] = start pulse (auto-clear sau 1 chu ky)
//   0x04            status     R   bit[0] = valid_out, bit[1] = granted
//   0x08            distance   R   bits[7:0] = 8-bit Manhattan distance (0-168)
//   0x0C - 0x68     sensor[0..23]  W   24 x 32-bit (chi dung 16-bit thap)
//                    sensor[i] tai offset = 0x0C + i*4
//   0x6C            vec_out_lo R   vec_out[31:0]  (36 bit thap cua 72-bit)
//   0x70            vec_out_hi R   vec_out[71:32] (40 bit cao)
//
// Cach dung tu Python (mmap, giong efac_pl_driver.py cu):
//   for i in range(24): write_reg(0x0C + i*4, sensor_value[i])
//   write_reg(0x00, 1)               # start pulse
//   poll read_reg(0x04) bit0 == 1    # cho valid_out
//   distance = read_reg(0x08) & 0xFF
//   granted  = (read_reg(0x04) >> 1) & 1

`timescale 1ns/1ps

module efac_auth24_axi #(
    parameter integer C_S_AXI_ADDR_WIDTH = 8,
    parameter integer C_S_AXI_DATA_WIDTH = 32,

    // REF vector — default tam dung gia tri Room C cu cho 7 chieu dau,
    // 17 chieu moi (tu 24-dim) default = 4 (gia tri giua thang do 0-7).
    // CAN OVERRIDE khi enroll thuc te xong, dung dung quy trinh
    // efac_collect_label.py --label REF roi tinh lai REF[24] moi.
    parameter [2:0] REF0=4,  REF1=1,  REF2=4,  REF3=5,  REF4=5,  REF5=3,  REF6=5,
    parameter [2:0] REF7=4,  REF8=4,  REF9=4,  REF10=2, REF11=4, REF12=4, REF13=4,
    parameter [2:0] REF14=4, REF15=4, REF16=4, REF17=4, REF18=4, REF19=4, REF20=4,
    parameter [2:0] REF21=4, REF22=4, REF23=4,
    parameter [7:0] THRESHOLD = 8'd20,

    // Range calibration HARDCODE — khop dung FP_RANGE trong auth_fingerprint.h
    // (da sua lux/eco2/tvoc). Don vi: theo dung scale ESP32 gui (vd temp*10
    // de giu 1 chu so thap phan dang so nguyen 16-bit, xem note ben duoi).
    parameter [15:0] LO0=16'd0,    HI0=16'd500,    // temp x10  (0-50.0C)
    parameter [15:0] LO1=16'd0,    HI1=16'd1000,   // humidity x10 (0-100.0%)
    parameter [15:0] LO2=16'd8000, HI2=16'd10800,  // pressure x10 (800-1080 hPa)
    parameter [15:0] LO3=16'd0,    HI3=16'd3000,   // altitude (0-3000m)
    parameter [15:0] LO4=16'd0,    HI4=16'd2000,   // lux (0-2000, da sua)
    parameter [15:0] LO5=16'd0,    HI5=16'd150,    // uv x10 (0-15.0)
    parameter [15:0] LO6=16'd0,    HI6=16'd2000,   // mag_x offset+ (xem note)
    parameter [15:0] LO7=16'd0,    HI7=16'd2000,   // mag_y
    parameter [15:0] LO8=16'd0,    HI8=16'd2000,   // mag_z
    parameter [15:0] LO9=16'd0,    HI9=16'd2000,   // mag_magnitude
    parameter [15:0] LO10=16'd0,   HI10=16'd400,   // accel_mag x100 (0-4.0g)
    parameter [15:0] LO11=16'd0,   HI11=16'd250,   // gyro_mag (0-250 dps)
    parameter [15:0] LO12=16'd400, HI12=16'd2000,  // eco2 (da sua)
    parameter [15:0] LO13=16'd0,   HI13=16'd1000,  // tvoc (da sua)
    parameter [15:0] LO14=16'd0,   HI14=16'd50,    // fft_band0 (PLACEHOLDER)
    parameter [15:0] LO15=16'd0,   HI15=16'd50,
    parameter [15:0] LO16=16'd0,   HI16=16'd50,
    parameter [15:0] LO17=16'd0,   HI17=16'd50,
    parameter [15:0] LO18=16'd0,   HI18=16'd50,
    parameter [15:0] LO19=16'd0,   HI19=16'd50,
    parameter [15:0] LO20=16'd0,   HI20=16'd50,
    parameter [15:0] LO21=16'd0,   HI21=16'd50,
    parameter [15:0] LO22=16'd0,   HI22=16'd50,    // wifi_ap_count
    parameter [15:0] LO23=16'd0,   HI23=16'd100    // wifi_rssi offset+ (xem note)
)(
    input  wire                              S_AXI_ACLK,
    input  wire                              S_AXI_ARESETN,
    input  wire [C_S_AXI_ADDR_WIDTH-1:0]     S_AXI_AWADDR,
    input  wire [2:0]                        S_AXI_AWPROT,
    input  wire                              S_AXI_AWVALID,
    output wire                              S_AXI_AWREADY,
    input  wire [C_S_AXI_DATA_WIDTH-1:0]     S_AXI_WDATA,
    input  wire [(C_S_AXI_DATA_WIDTH/8)-1:0] S_AXI_WSTRB,
    input  wire                              S_AXI_WVALID,
    output wire                              S_AXI_WREADY,
    output wire [1:0]                        S_AXI_BRESP,
    output wire                              S_AXI_BVALID,
    input  wire                              S_AXI_BREADY,
    input  wire [C_S_AXI_ADDR_WIDTH-1:0]     S_AXI_ARADDR,
    input  wire [2:0]                        S_AXI_ARPROT,
    input  wire                              S_AXI_ARVALID,
    output wire                              S_AXI_ARREADY,
    output wire [C_S_AXI_DATA_WIDTH-1:0]     S_AXI_RDATA,
    output wire [1:0]                        S_AXI_RRESP,
    output wire                              S_AXI_RVALID,
    input  wire                              S_AXI_RREADY
);

    // ── AXI4-Lite handshake — pattern chuan, giong template Xilinx ────
    reg                            axi_awready;
    reg                            axi_wready;
    reg [1:0]                      axi_bresp;
    reg                            axi_bvalid;
    reg [C_S_AXI_ADDR_WIDTH-1:0]   axi_araddr;
    reg                            axi_arready;
    reg [C_S_AXI_DATA_WIDTH-1:0]   axi_rdata;
    reg [1:0]                      axi_rresp;
    reg                            axi_rvalid;

    assign S_AXI_AWREADY = axi_awready;
    assign S_AXI_WREADY  = axi_wready;
    assign S_AXI_BRESP   = axi_bresp;
    assign S_AXI_BVALID  = axi_bvalid;
    assign S_AXI_ARREADY = axi_arready;
    assign S_AXI_RDATA   = axi_rdata;
    assign S_AXI_RRESP   = axi_rresp;
    assign S_AXI_RVALID  = axi_rvalid;

    reg [C_S_AXI_ADDR_WIDTH-1:0] axi_awaddr;
    wire slv_reg_wren = axi_wready && S_AXI_WVALID && axi_awready && S_AXI_AWVALID;
    wire slv_reg_rden = axi_arready && S_AXI_ARVALID && ~axi_rvalid;

    // ── Write address channel ──────────────────────────────────────
    always @(posedge S_AXI_ACLK) begin
        if (!S_AXI_ARESETN) begin
            axi_awready <= 1'b0;
            axi_awaddr  <= 0;
        end else begin
            if (~axi_awready && S_AXI_AWVALID && S_AXI_WVALID) begin
                axi_awready <= 1'b1;
                axi_awaddr  <= S_AXI_AWADDR;
            end else begin
                axi_awready <= 1'b0;
            end
        end
    end

    // ── Write data channel ─────────────────────────────────────────
    always @(posedge S_AXI_ACLK) begin
        if (!S_AXI_ARESETN)
            axi_wready <= 1'b0;
        else
            axi_wready <= (~axi_wready && S_AXI_WVALID && S_AXI_AWVALID) ? 1'b1 : 1'b0;
    end

    // ── Write response channel ─────────────────────────────────────
    always @(posedge S_AXI_ACLK) begin
        if (!S_AXI_ARESETN) begin
            axi_bvalid <= 1'b0;
            axi_bresp  <= 2'b0;
        end else begin
            if (axi_awready && S_AXI_AWVALID && ~axi_bvalid && axi_wready && S_AXI_WVALID) begin
                axi_bvalid <= 1'b1;
                axi_bresp  <= 2'b0;   // OKAY
            end else if (S_AXI_BREADY && axi_bvalid) begin
                axi_bvalid <= 1'b0;
            end
        end
    end

    // ── Read address channel ───────────────────────────────────────
    always @(posedge S_AXI_ACLK) begin
        if (!S_AXI_ARESETN) begin
            axi_arready <= 1'b0;
            axi_araddr  <= 0;
        end else begin
            if (~axi_arready && S_AXI_ARVALID) begin
                axi_arready <= 1'b1;
                axi_araddr  <= S_AXI_ARADDR;
            end else begin
                axi_arready <= 1'b0;
            end
        end
    end

    // ── Read data channel ──────────────────────────────────────────
    always @(posedge S_AXI_ACLK) begin
        if (!S_AXI_ARESETN) begin
            axi_rvalid <= 1'b0;
            axi_rresp  <= 2'b0;
        end else begin
            if (axi_arready && S_AXI_ARVALID && ~axi_rvalid) begin
                axi_rvalid <= 1'b1;
                axi_rresp  <= 2'b0;
            end else if (axi_rvalid && S_AXI_RREADY) begin
                axi_rvalid <= 1'b0;
            end
        end
    end

    // ── Sensor registers (write-only tu PS) ────────────────────────
    reg [31:0] sensor_reg [0:23];
    reg        ctrl_start_pulse;

    integer k;
    always @(posedge S_AXI_ACLK) begin
        if (!S_AXI_ARESETN) begin
            for (k=0;k<24;k=k+1) sensor_reg[k] <= 32'd0;
            ctrl_start_pulse <= 1'b0;
        end else begin
            ctrl_start_pulse <= 1'b0;   // auto-clear moi chu ky, chi len 1 dung 1 chu ky khi ghi
            if (slv_reg_wren) begin
                case (axi_awaddr[7:2])   // chia 4 vi moi register cach 4 byte
                    6'h00: ctrl_start_pulse <= S_AXI_WDATA[0];   // 0x00 ctrl
                    6'h03: sensor_reg[0]  <= S_AXI_WDATA;        // 0x0C
                    6'h04: sensor_reg[1]  <= S_AXI_WDATA;        // 0x10
                    6'h05: sensor_reg[2]  <= S_AXI_WDATA;        // 0x14
                    6'h06: sensor_reg[3]  <= S_AXI_WDATA;        // 0x18
                    6'h07: sensor_reg[4]  <= S_AXI_WDATA;        // 0x1C
                    6'h08: sensor_reg[5]  <= S_AXI_WDATA;        // 0x20
                    6'h09: sensor_reg[6]  <= S_AXI_WDATA;        // 0x24
                    6'h0A: sensor_reg[7]  <= S_AXI_WDATA;        // 0x28
                    6'h0B: sensor_reg[8]  <= S_AXI_WDATA;        // 0x2C
                    6'h0C: sensor_reg[9]  <= S_AXI_WDATA;        // 0x30
                    6'h0D: sensor_reg[10] <= S_AXI_WDATA;        // 0x34
                    6'h0E: sensor_reg[11] <= S_AXI_WDATA;        // 0x38
                    6'h0F: sensor_reg[12] <= S_AXI_WDATA;        // 0x3C
                    6'h10: sensor_reg[13] <= S_AXI_WDATA;        // 0x40
                    6'h11: sensor_reg[14] <= S_AXI_WDATA;        // 0x44
                    6'h12: sensor_reg[15] <= S_AXI_WDATA;        // 0x48
                    6'h13: sensor_reg[16] <= S_AXI_WDATA;        // 0x4C
                    6'h14: sensor_reg[17] <= S_AXI_WDATA;        // 0x50
                    6'h15: sensor_reg[18] <= S_AXI_WDATA;        // 0x54
                    6'h16: sensor_reg[19] <= S_AXI_WDATA;        // 0x58
                    6'h17: sensor_reg[20] <= S_AXI_WDATA;        // 0x5C
                    6'h18: sensor_reg[21] <= S_AXI_WDATA;        // 0x60
                    6'h19: sensor_reg[22] <= S_AXI_WDATA;        // 0x64
                    6'h1A: sensor_reg[23] <= S_AXI_WDATA;        // 0x68
                    default: ; // 0x04(status)/0x08(distance)/0x6C/0x70 la READ-ONLY, bo qua write
                endcase
            end
        end
    end

    // ── Core 24-dim — instantiate efac_auth24 da verify ─────────────
    wire        core_valid_out, core_granted;
    wire [7:0]  core_distance;
    wire [71:0] core_vec_out;

    efac_auth24 #(
        .REF0(REF0),  .REF1(REF1),  .REF2(REF2),  .REF3(REF3),
        .REF4(REF4),  .REF5(REF5),  .REF6(REF6),  .REF7(REF7),
        .REF8(REF8),  .REF9(REF9),  .REF10(REF10),.REF11(REF11),
        .REF12(REF12),.REF13(REF13),.REF14(REF14),.REF15(REF15),
        .REF16(REF16),.REF17(REF17),.REF18(REF18),.REF19(REF19),
        .REF20(REF20),.REF21(REF21),.REF22(REF22),.REF23(REF23),
        .THRESHOLD(THRESHOLD)
    ) core (
        .clk(S_AXI_ACLK),
        .rst_n(S_AXI_ARESETN),
        .valid_in(ctrl_start_pulse),
        .sensor0(sensor_reg[0][15:0]),   .sensor1(sensor_reg[1][15:0]),
        .sensor2(sensor_reg[2][15:0]),   .sensor3(sensor_reg[3][15:0]),
        .sensor4(sensor_reg[4][15:0]),   .sensor5(sensor_reg[5][15:0]),
        .sensor6(sensor_reg[6][15:0]),   .sensor7(sensor_reg[7][15:0]),
        .sensor8(sensor_reg[8][15:0]),   .sensor9(sensor_reg[9][15:0]),
        .sensor10(sensor_reg[10][15:0]), .sensor11(sensor_reg[11][15:0]),
        .sensor12(sensor_reg[12][15:0]), .sensor13(sensor_reg[13][15:0]),
        .sensor14(sensor_reg[14][15:0]), .sensor15(sensor_reg[15][15:0]),
        .sensor16(sensor_reg[16][15:0]), .sensor17(sensor_reg[17][15:0]),
        .sensor18(sensor_reg[18][15:0]), .sensor19(sensor_reg[19][15:0]),
        .sensor20(sensor_reg[20][15:0]), .sensor21(sensor_reg[21][15:0]),
        .sensor22(sensor_reg[22][15:0]), .sensor23(sensor_reg[23][15:0]),
        .lo0(LO0),   .hi0(HI0),   .lo1(LO1),   .hi1(HI1),
        .lo2(LO2),   .hi2(HI2),   .lo3(LO3),   .hi3(HI3),
        .lo4(LO4),   .hi4(HI4),   .lo5(LO5),   .hi5(HI5),
        .lo6(LO6),   .hi6(HI6),   .lo7(LO7),   .hi7(HI7),
        .lo8(LO8),   .hi8(HI8),   .lo9(LO9),   .hi9(HI9),
        .lo10(LO10), .hi10(HI10), .lo11(LO11), .hi11(HI11),
        .lo12(LO12), .hi12(HI12), .lo13(LO13), .hi13(HI13),
        .lo14(LO14), .hi14(HI14), .lo15(LO15), .hi15(HI15),
        .lo16(LO16), .hi16(HI16), .lo17(LO17), .hi17(HI17),
        .lo18(LO18), .hi18(HI18), .lo19(LO19), .hi19(HI19),
        .lo20(LO20), .hi20(HI20), .lo21(LO21), .hi21(HI21),
        .lo22(LO22), .hi22(HI22), .lo23(LO23), .hi23(HI23),
        .valid_out(core_valid_out),
        .granted(core_granted),
        .distance(core_distance),
        .vec_out(core_vec_out)
    );

    // ── Status/distance latch — giu ket qua on dinh cho PS doc, ─────
    // KHONG bi mat khi core tu dong clear sau 1 chu ky (giong RTL 7-dim cu)
    reg latched_valid, latched_granted;
    reg [7:0] latched_distance;
    reg [71:0] latched_vec_out;

    always @(posedge S_AXI_ACLK) begin
        if (!S_AXI_ARESETN) begin
            latched_valid    <= 1'b0;
            latched_granted  <= 1'b0;
            latched_distance <= 8'd0;
            latched_vec_out  <= 72'd0;
        end else if (core_valid_out) begin
            latched_valid    <= 1'b1;
            latched_granted  <= core_granted;
            latched_distance <= core_distance;
            latched_vec_out  <= core_vec_out;
        end else if (ctrl_start_pulse) begin
            // Khi bat dau 1 lan authenticate moi, ha valid xuong 0
            // de PS biet ket qua cu da "tieu thu", dang doi ket qua moi
            latched_valid <= 1'b0;
        end
    end

    // ── Read multiplexer ────────────────────────────────────────────
    always @(*) begin
        case (axi_araddr[7:2])
            6'h00: axi_rdata = 32'd0;                                    // 0x00 ctrl (write-only, doc ve 0)
            6'h01: axi_rdata = {30'd0, latched_granted, latched_valid};  // 0x04 status
            6'h02: axi_rdata = {24'd0, latched_distance};                // 0x08 distance
            6'h1B: axi_rdata = latched_vec_out[31:0];                    // 0x6C vec_out_lo
            6'h1C: axi_rdata = {24'd0, latched_vec_out[71:64]};          // 0x70 vec_out_hi (chi 8 bit cao con lai)
            default: axi_rdata = 32'd0;
        endcase
    end

endmodule
