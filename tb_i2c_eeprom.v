// ============================================================
// File    : tb_i2c_eeprom.v
// Author  : yhchang888
// Desc    : Testbench for I2C Slave EEPROM
//           - Write 0xAB to addr 0x05
//           - Write 0xCD to addr 0x06
//           - Read back from addr 0x05
// ============================================================
`timescale 1ns/1ps
module tb_i2c_eeprom;

// sys_clk = 50MHz -> period = 20ns
parameter CLK_PERIOD = 20;

// I2C SCL = 100kHz -> half period = 5000ns
parameter I2C_HALF = 5000;

reg  sys_clk;
reg  sys_rst_n;
reg  scl;
wire sda_pad;
reg  sda_drive;
reg  sda_val;

assign sda_pad = sda_drive ? sda_val : 1'bz;

// ── DUT ─────────────────────────────────────────────────────
i2c_eeprom #(
    .DEVICE_ADDR(7'b1010_000),
    .MEM_SIZE   (64)
) uut (
    .sys_clk  (sys_clk),
    .sys_rst_n(sys_rst_n),
    .scl_pad  (scl),
    .sda_pad  (sda_pad)
);

// ── Clock Generation ─────────────────────────────────────────
initial sys_clk = 0;
always #(CLK_PERIOD/2) sys_clk = ~sys_clk;

// ── I2C Tasks ────────────────────────────────────────────────

task i2c_start;
    begin
        sda_drive = 1; sda_val = 1; scl = 1;
        #I2C_HALF;
        sda_val = 0;      // SDA falling while SCL=1 -> START
        #I2C_HALF;
        scl = 0;
        #I2C_HALF;
    end
endtask

task i2c_stop;
    begin
        sda_drive = 1; sda_val = 0; scl = 0;
        #I2C_HALF;
        scl = 1;
        #I2C_HALF;
        sda_val = 1;      // SDA rising while SCL=1 -> STOP
        #I2C_HALF;
    end
endtask

task send_byte;
    input [7:0] data;
    integer j;
    begin
        for (j = 7; j >= 0; j = j - 1) begin
            sda_drive = 1;
            sda_val   = data[j];
            scl = 0; #I2C_HALF;
            scl = 1; #I2C_HALF;
        end
        scl = 0;
        // Release SDA for ACK from slave
        sda_drive = 0;
        #I2C_HALF;
        scl = 1; #I2C_HALF;
        $display("  [TB] ACK from slave: SDA=%b", sda_pad);
        scl = 0; #I2C_HALF;
    end
endtask

task recv_byte;
    output [7:0] data;
    integer j;
    reg [7:0] tmp;
    begin
        sda_drive = 0;
        for (j = 7; j >= 0; j = j - 1) begin
            scl = 0; #I2C_HALF;
            scl = 1; #I2C_HALF;
            tmp[j] = sda_pad;
        end
        data = tmp;
        // Send NACK to end read
        scl = 0; #I2C_HALF;
        sda_drive = 1; sda_val = 1;
        scl = 1; #I2C_HALF;
        scl = 0; #I2C_HALF;
    end
endtask

reg [7:0] rd;

initial begin
    $dumpfile("i2c_eeprom.vcd");
    $dumpvars(0, tb_i2c_eeprom);

    sys_rst_n = 0;
    scl = 1; sda_drive = 1; sda_val = 1;
    #200;
    sys_rst_n = 1;
    #200;

    // ── Test 1: Write 0xAB to addr 0x05 ─────────────────────
    $display("=== WRITE 0xAB to addr 0x05 ===");
    i2c_start;
    send_byte(8'b1010_0000);  // device addr + W
    send_byte(8'h05);          // memory addr
    send_byte(8'hAB);          // data
    i2c_stop;
    #(I2C_HALF*4);

    // ── Test 2: Write 0xCD to addr 0x06 ─────────────────────
    $display("=== WRITE 0xCD to addr 0x06 ===");
    i2c_start;
    send_byte(8'b1010_0000);
    send_byte(8'h06);
    send_byte(8'hCD);
    i2c_stop;
    #(I2C_HALF*4);

    // ── Test 3: Read from addr 0x05 ─────────────────────────
    $display("=== READ from addr 0x05 ===");
    i2c_start;
    send_byte(8'b1010_0000);  // device addr + W (set mem pointer)
    send_byte(8'h05);          // memory addr
    i2c_start;                 // ReSTART
    send_byte(8'b1010_0001);  // device addr + R
    recv_byte(rd);
    $display("  Read[0x05] = 0x%02X (expect 0xAB)", rd);
    i2c_stop;
    #(I2C_HALF*4);

    $display("=== ALL TESTS DONE ===");
    $finish;
end

endmodule
