// tb_efac_auth24_axi.v
// Testbench cho AXI wrapper - mo phong dung AXI4-Lite write/read protocol
// (khong dung VIP, tu lam transaction don gian de verify logic)

`timescale 1ns/1ps

module tb_efac_auth24_axi;

    reg clk, rst_n;
    reg [7:0]  awaddr; reg awvalid; wire awready;
    reg [31:0] wdata;  reg wvalid;  wire wready;
    wire [1:0] bresp;  wire bvalid; reg bready;
    reg [7:0]  araddr; reg arvalid; wire arready;
    wire [31:0] rdata; wire [1:0] rresp; wire rvalid; reg rready;

    integer i;
    integer errors = 0;
    integer tests = 0;

    efac_auth24_axi dut (
        .S_AXI_ACLK(clk), .S_AXI_ARESETN(rst_n),
        .S_AXI_AWADDR(awaddr), .S_AXI_AWPROT(3'b0), .S_AXI_AWVALID(awvalid), .S_AXI_AWREADY(awready),
        .S_AXI_WDATA(wdata), .S_AXI_WSTRB(4'hF), .S_AXI_WVALID(wvalid), .S_AXI_WREADY(wready),
        .S_AXI_BRESP(bresp), .S_AXI_BVALID(bvalid), .S_AXI_BREADY(bready),
        .S_AXI_ARADDR(araddr), .S_AXI_ARPROT(3'b0), .S_AXI_ARVALID(arvalid), .S_AXI_ARREADY(arready),
        .S_AXI_RDATA(rdata), .S_AXI_RRESP(rresp), .S_AXI_RVALID(rvalid), .S_AXI_RREADY(rready)
    );

    always #5 clk = ~clk;

    // ── Task: AXI write don gian (gop AW+W vao 1 lan, cho B response) ──
    task axi_write;
        input [7:0]  addr;
        input [31:0] data;
        begin
            awaddr  = addr; wdata = data;
            awvalid = 1'b1; wvalid = 1'b1; bready = 1'b1;
            @(posedge clk);
            while (!(awready && wready)) @(posedge clk);
            @(posedge clk);
            awvalid = 1'b0; wvalid = 1'b0;
            while (!bvalid) @(posedge clk);
            @(posedge clk);
            bready = 1'b0;
        end
    endtask

    // ── Task: AXI read don gian ─────────────────────────────────────
    task axi_read;
        input  [7:0]  addr;
        output [31:0] data;
        begin
            araddr = addr; arvalid = 1'b1; rready = 1'b1;
            @(posedge clk);
            while (!arready) @(posedge clk);
            @(posedge clk);
            arvalid = 1'b0;
            while (!rvalid) @(posedge clk);
            data = rdata;
            @(posedge clk);
            rready = 1'b0;
        end
    endtask

    reg [31:0] read_val;

    task check_val;
        input [31:0] actual, expected;
        input [255:0] name;
        begin
            tests = tests + 1;
            if (actual !== expected) begin
                errors = errors + 1;
                $display("[FAIL] %s: got=0x%08X expect=0x%08X", name, actual, expected);
            end else begin
                $display("[PASS] %s: 0x%08X (dung)", name, actual);
            end
        end
    endtask

    initial begin
        clk=0; rst_n=0;
        awaddr=0; awvalid=0; wdata=0; wvalid=0; bready=0;
        araddr=0; arvalid=0; rready=0;
        #20 rst_n = 1;
        #20;

        // ═══ TEST A: Ghi 24 sensor = 0, kich hoat, doc distance ═══
        // (giong TEST 1 cua RTL core - all-zero, ky vong distance=93)
        $display("\n=== TEST A: Ghi all-zero qua AXI, kich hoat, doc distance ===");
        for (i=0;i<24;i=i+1)
            axi_write(8'h0C + i*4, 32'd0);

        axi_write(8'h00, 32'd1);   // ctrl: start pulse

        // Doi PL xu ly - poll status den khi valid=1
        read_val = 0;
        i = 0;
        while (read_val[0] == 0 && i < 50) begin
            axi_read(8'h04, read_val);
            i = i + 1;
        end
        check_val(read_val[0], 1'b1, "Status valid_out=1 sau poll");

        axi_read(8'h08, read_val);
        check_val(read_val, 32'd93, "Distance qua AXI (all-zero)");

        // ═══ TEST B: Ghi sensor khop REF, ky vong distance=0 ═══
        // QUAN TRONG: gia tri nay PHAI tinh theo dung LO/HI THUC TE cua
        // AXI wrapper (khac voi range dong nhat (0,700) trong tb_efac_auth24.v
        // goc), vi moi chieu co range rieng. Da tinh doc lap bang Python
        // de moi gia tri quantise dung ve REF[i].
        $display("\n=== TEST B: Ghi sensor khop REF qua AXI (dung range thuc te) ===");
        axi_write(8'h0C + 0*4,  32'd281);   // temp range(0,500)    -> q=4
        axi_write(8'h0C + 1*4,  32'd188);   // humidity range(0,1000) -> q=1
        axi_write(8'h0C + 2*4,  32'd9575);  // pressure range(8000,10800) -> q=4
        axi_write(8'h0C + 3*4,  32'd2063);  // altitude range(0,3000) -> q=5
        axi_write(8'h0C + 4*4,  32'd1375);  // lux range(0,2000) -> q=5
        axi_write(8'h0C + 5*4,  32'd66);    // uv range(0,150) -> q=3
        axi_write(8'h0C + 6*4,  32'd1375);  // mag_x range(0,2000) -> q=5
        axi_write(8'h0C + 7*4,  32'd1125);  // mag_y range(0,2000) -> q=4
        axi_write(8'h0C + 8*4,  32'd1125);  // mag_z range(0,2000) -> q=4
        axi_write(8'h0C + 9*4,  32'd1125);  // mag_magnitude range(0,2000) -> q=4
        axi_write(8'h0C + 10*4, 32'd125);   // accel_mag range(0,400) -> q=2
        axi_write(8'h0C + 11*4, 32'd141);   // gyro_mag range(0,250) -> q=4
        axi_write(8'h0C + 12*4, 32'd1300);  // eco2 range(400,2000) -> q=4
        axi_write(8'h0C + 13*4, 32'd563);   // tvoc range(0,1000) -> q=4
        for (i=14;i<22;i=i+1)
            axi_write(8'h0C + i*4, 32'd28); // fft_band0-7 range(0,50) -> q=4
        axi_write(8'h0C + 22*4, 32'd28);    // wifi_ap_count range(0,50) -> q=4
        axi_write(8'h0C + 23*4, 32'd56);    // wifi_rssi range(0,100) -> q=4

        axi_write(8'h00, 32'd1);

        read_val = 0;
        i = 0;
        while (read_val[0] == 0 && i < 50) begin
            axi_read(8'h04, read_val);
            i = i + 1;
        end

        axi_read(8'h08, read_val);
        check_val(read_val, 32'd0, "Distance qua AXI (matched REF)");

        $display("\n========================================");
        $display("TONG KET AXI WRAPPER: %0d/%0d PASS, %0d FAIL", tests-errors, tests, errors);
        if (errors == 0)
            $display("=== AXI WRAPPER OK - SAN SANG DUA VAO VIVADO BLOCK DESIGN ===");
        else
            $display("=== CO LOI - CAN SUA TRUOC KHI DUNG ===");
        $display("========================================\n");

        $finish;
    end

endmodule
