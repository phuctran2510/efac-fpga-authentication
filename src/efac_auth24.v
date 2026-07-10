// efac_auth24.v
// EFAC — Mo rong tu efac_auth.v (7-dim) len 24-dim Manhattan distance
// 
// Khac biet so voi efac_auth.v cu:
//   - 24 sensor input thay 7, moi gia tri van quantize 3-bit (0-7)
//   - Manhattan distance toi da = 24*7 = 168 -> can 8-bit (khong phai 6-bit nhu cu)
//   - REF[24] thay REF[7] - dung lam parameter, sua duoc khi instantiate
//   - vec_out mo rong thanh 72-bit (24*3-bit) thay 21-bit (7*3-bit)
//
// 4-stage pipeline GIU NGUYEN cau truc giong ban cu (da verify timing tot):
//   S1 (combinational): quantise 24 input thanh 3-bit
//   S2 (registered): |q[i]-REF[i]| cho 24 chieu, Level-1 adder (12 cap)
//   S3 (registered): Level-2+3 adder tree -> 8-bit Manhattan distance
//   S4 (registered): threshold compare, output register

module efac_auth24 #(
    parameter [2:0] REF0=4,  REF1=1,  REF2=4,  REF3=5,  REF4=5,  REF5=3,  REF6=5,
    parameter [2:0] REF7=4,  REF8=4,  REF9=4,  REF10=2, REF11=4, REF12=4, REF13=4,
    parameter [2:0] REF14=4, REF15=4, REF16=4, REF17=4, REF18=4, REF19=4, REF20=4,
    parameter [2:0] REF21=4, REF22=4, REF23=4,
    parameter [7:0] THRESHOLD = 8'd20   // theta cho 24-dim, default tam = 20
)(
    input  wire        clk,
    input  wire        rst_n,
    input  wire         valid_in,
    input  wire [15:0]  sensor0,  sensor1,  sensor2,  sensor3,
    input  wire [15:0]  sensor4,  sensor5,  sensor6,  sensor7,
    input  wire [15:0]  sensor8,  sensor9,  sensor10, sensor11,
    input  wire [15:0]  sensor12, sensor13, sensor14, sensor15,
    input  wire [15:0]  sensor16, sensor17, sensor18, sensor19,
    input  wire [15:0]  sensor20, sensor21, sensor22, sensor23,
    input  wire [15:0]  lo0,  hi0,  lo1,  hi1,  lo2,  hi2,  lo3,  hi3,
    input  wire [15:0]  lo4,  hi4,  lo5,  hi5,  lo6,  hi6,  lo7,  hi7,
    input  wire [15:0]  lo8,  hi8,  lo9,  hi9,  lo10, hi10, lo11, hi11,
    input  wire [15:0]  lo12, hi12, lo13, hi13, lo14, hi14, lo15, hi15,
    input  wire [15:0]  lo16, hi16, lo17, hi17, lo18, hi18, lo19, hi19,
    input  wire [15:0]  lo20, hi20, lo21, hi21, lo22, hi22, lo23, hi23,
    output reg          valid_out,
    output reg          granted,
    output reg  [7:0]   distance,
    output reg  [71:0]  vec_out
);

    // ── Stage 1: quantise — combinational, giong dung formula cu ───
    function [2:0] quantise;
        input [15:0] val, lo, hi;
        reg [31:0] num;
        begin
            if (val <= lo) quantise = 3'b000;
            else if (val >= hi) quantise = 3'b111;
            else begin
                num = (val - lo) * 8;
                quantise = num / (hi - lo);
            end
        end
    endfunction

    wire [2:0] q0,q1,q2,q3,q4,q5,q6,q7,q8,q9,q10,q11;
    wire [2:0] q12,q13,q14,q15,q16,q17,q18,q19,q20,q21,q22,q23;

    assign q0  = quantise(sensor0,  lo0,  hi0);
    assign q1  = quantise(sensor1,  lo1,  hi1);
    assign q2  = quantise(sensor2,  lo2,  hi2);
    assign q3  = quantise(sensor3,  lo3,  hi3);
    assign q4  = quantise(sensor4,  lo4,  hi4);
    assign q5  = quantise(sensor5,  lo5,  hi5);
    assign q6  = quantise(sensor6,  lo6,  hi6);
    assign q7  = quantise(sensor7,  lo7,  hi7);
    assign q8  = quantise(sensor8,  lo8,  hi8);
    assign q9  = quantise(sensor9,  lo9,  hi9);
    assign q10 = quantise(sensor10, lo10, hi10);
    assign q11 = quantise(sensor11, lo11, hi11);
    assign q12 = quantise(sensor12, lo12, hi12);
    assign q13 = quantise(sensor13, lo13, hi13);
    assign q14 = quantise(sensor14, lo14, hi14);
    assign q15 = quantise(sensor15, lo15, hi15);
    assign q16 = quantise(sensor16, lo16, hi16);
    assign q17 = quantise(sensor17, lo17, hi17);
    assign q18 = quantise(sensor18, lo18, hi18);
    assign q19 = quantise(sensor19, lo19, hi19);
    assign q20 = quantise(sensor20, lo20, hi20);
    assign q21 = quantise(sensor21, lo21, hi21);
    assign q22 = quantise(sensor22, lo22, hi22);
    assign q23 = quantise(sensor23, lo23, hi23);

    // ── Stage 2: registered abs-diff + Level-1 adder (12 cap) ───────
    reg s2_valid;
    reg [2:0] q_s2 [0:23];
    reg [3:0] d [0:23];   // |q[i]-REF[i]|, max=7, can 4-bit cho an toan cong
    reg [4:0] p [0:11];   // 12 cap Level-1, max=7+7=14, can 5-bit

    integer i;
    reg [2:0] qarr [0:23];
    reg [2:0] refarr [0:23];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s2_valid <= 1'b0;
            for (i=0;i<24;i=i+1) d[i] <= 4'd0;
            for (i=0;i<12;i=i+1) p[i] <= 5'd0;
        end else begin
            s2_valid <= valid_in;

            qarr[0]=q0;   qarr[1]=q1;   qarr[2]=q2;   qarr[3]=q3;
            qarr[4]=q4;   qarr[5]=q5;   qarr[6]=q6;   qarr[7]=q7;
            qarr[8]=q8;   qarr[9]=q9;   qarr[10]=q10; qarr[11]=q11;
            qarr[12]=q12; qarr[13]=q13; qarr[14]=q14; qarr[15]=q15;
            qarr[16]=q16; qarr[17]=q17; qarr[18]=q18; qarr[19]=q19;
            qarr[20]=q20; qarr[21]=q21; qarr[22]=q22; qarr[23]=q23;

            refarr[0]=REF0;   refarr[1]=REF1;   refarr[2]=REF2;   refarr[3]=REF3;
            refarr[4]=REF4;   refarr[5]=REF5;   refarr[6]=REF6;   refarr[7]=REF7;
            refarr[8]=REF8;   refarr[9]=REF9;   refarr[10]=REF10; refarr[11]=REF11;
            refarr[12]=REF12; refarr[13]=REF13; refarr[14]=REF14; refarr[15]=REF15;
            refarr[16]=REF16; refarr[17]=REF17; refarr[18]=REF18; refarr[19]=REF19;
            refarr[20]=REF20; refarr[21]=REF21; refarr[22]=REF22; refarr[23]=REF23;

            for (i=0;i<24;i=i+1) begin
                if (qarr[i] >= refarr[i])
                    d[i] <= qarr[i] - refarr[i];
                else
                    d[i] <= refarr[i] - qarr[i];
            end

            // Level-1: cong tung cap (0+1, 2+3, ..., 22+23) = 12 ket qua
            for (i=0;i<12;i=i+1)
                p[i] <= d[i*2] + d[i*2+1];
        end
    end

    // ── Stage 3: Level-2+3 adder tree (TO HOP, mot chu ky duy nhat) ──
    // FIX: p2/p3 truoc day la THANH GHI rieng, nhung duoc tinh PHU THUOC
    // NHAU (p3 tu p2, sum tu p3) trong CUNG 1 always block. Voi non-blocking
    // assignment, ca 3 deu doc gia tri CU truoc canh clock - nghia la can
    // 3 chu ky rieng de hoan tat, nhung code cu chi cho 1 chu ky -> sum bi
    // tre 2 chu ky so voi s3_valid. Sua: p2/p3 chuyen thanh WIRE to hop,
    // chi DUY NHAT sum la thanh ghi - toan bo adder tree hoan tat trong
    // dung 1 chu ky Stage 3, dong bo voi s3_valid.
    reg s3_valid;
    wire [5:0] p2 [0:5];   // 6 cap tu 12 Level-1, max=14+14=28, can 6-bit
    wire [6:0] p3 [0:2];   // 3 cap tu 6 Level-2, max=28+28=56, can 7-bit
    reg  [7:0] sum;        // 24*7=168 toi da, can 8-bit

    assign p2[0] = p[0]+p[1];   assign p2[1] = p[2]+p[3];
    assign p2[2] = p[4]+p[5];   assign p2[3] = p[6]+p[7];
    assign p2[4] = p[8]+p[9];   assign p2[5] = p[10]+p[11];

    assign p3[0] = p2[0]+p2[1];
    assign p3[1] = p2[2]+p2[3];
    assign p3[2] = p2[4]+p2[5];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s3_valid <= 1'b0;
            sum <= 8'd0;
        end else begin
            s3_valid <= s2_valid;
            sum <= p3[0] + p3[1] + p3[2];
        end
    end

    // ── Stage 4: threshold compare + output register ───────────────
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            valid_out <= 1'b0;
            granted   <= 1'b0;
            distance  <= 8'd0;
            vec_out   <= 72'd0;
        end else begin
            valid_out <= s3_valid;
            distance  <= sum;
            granted   <= (sum <= THRESHOLD);
            vec_out   <= {q23,q22,q21,q20,q19,q18,q17,q16,q15,q14,q13,q12,
                          q11,q10,q9,q8,q7,q6,q5,q4,q3,q2,q1,q0};
        end
    end

endmodule
