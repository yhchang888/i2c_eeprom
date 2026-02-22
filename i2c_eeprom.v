// ============================================================
// File    : i2c_eeprom.v
// Author  : yhchang888
// Desc    : I2C Slave EEPROM, 64 Bytes
//           - 2-FF synchronizer for SCL & SDA (Metastability Protection)
//           - All logic runs in sys_clk domain
//           - START/STOP detected via synchronized signals
// ============================================================
module i2c_eeprom #(
    parameter DEVICE_ADDR = 7'b1010_000,
    parameter MEM_SIZE    = 64
)(
    input  wire sys_clk,    // Internal system clock (e.g. 50MHz)
    input  wire sys_rst_n,  // Active-low reset
    input  wire scl_pad,    // SCL from I/O pad
    inout  wire sda_pad     // SDA from I/O pad
);

// ============================================================
// 1. 2-FF Synchronizer for SCL
// ============================================================
reg scl_sync0, scl_sync1, scl_sync2;

always @(posedge sys_clk or negedge sys_rst_n) begin
    if (!sys_rst_n) begin
        scl_sync0 <= 1'b1;
        scl_sync1 <= 1'b1;
    end else begin
        scl_sync0 <= scl_pad;    // FF1: may be metastable
        scl_sync1 <= scl_sync0;  // FF2: stable output
    end
end

always @(posedge sys_clk or negedge sys_rst_n) begin
    if (!sys_rst_n) scl_sync2 <= 1'b1;
    else            scl_sync2 <= scl_sync1;
end

wire scl_rise = scl_sync1 & ~scl_sync2;  // SCL rising edge (1 cycle pulse)
wire scl_fall = ~scl_sync1 & scl_sync2;  // SCL falling edge (1 cycle pulse)
wire scl_s    = scl_sync1;               // Current stable SCL level

// ============================================================
// 2. 2-FF Synchronizer for SDA
// ============================================================
reg sda_sync0, sda_sync1, sda_sync2;

wire sda_in = sda_pad;

always @(posedge sys_clk or negedge sys_rst_n) begin
    if (!sys_rst_n) begin
        sda_sync0 <= 1'b1;
        sda_sync1 <= 1'b1;
    end else begin
        sda_sync0 <= sda_in;
        sda_sync1 <= sda_sync0;
    end
end

always @(posedge sys_clk or negedge sys_rst_n) begin
    if (!sys_rst_n) sda_sync2 <= 1'b1;
    else            sda_sync2 <= sda_sync1;
end

wire sda_rise = sda_sync1 & ~sda_sync2;
wire sda_fall = ~sda_sync1 & sda_sync2;
wire sda_s    = sda_sync1;

// ============================================================
// 3. START / STOP Detection (in sys_clk domain)
//    START : SDA falling edge while SCL=1
//    STOP  : SDA rising edge while SCL=1
// ============================================================
wire start_det = scl_s & sda_fall;
wire stop_det  = scl_s & sda_rise;

// ============================================================
// 4. SDA Output Control (Tristate)
// ============================================================
reg sda_out;
reg sda_oe;   // 1 = drive SDA, 0 = high-Z (release bus)

assign sda_pad = sda_oe ? sda_out : 1'bz;

// ============================================================
// 5. FSM State Definitions
// ============================================================
localparam  IDLE          = 4'd0,
            RECV_ADDR     = 4'd1,
            ACK_ADDR      = 4'd2,
            RECV_MEM_ADDR = 4'd3,
            ACK_MEM_ADDR  = 4'd4,
            RECV_DATA     = 4'd5,
            ACK_DATA      = 4'd6,
            SEND_DATA     = 4'd7,
            WAIT_NACK     = 4'd8;

reg [3:0] state;

// ============================================================
// 6. Working Registers
// ============================================================
reg [7:0] shift_reg;    // TX/RX shift register
reg [2:0] bit_cnt;      // Bit counter 7 -> 0
reg [7:0] mem_addr;     // Memory address pointer
reg       rw_bit;       // 0=Write, 1=Read
reg [7:0] mem [0:MEM_SIZE-1];   // 64-byte memory array

// ============================================================
// 7. Main FSM (all in sys_clk domain)
// ============================================================
always @(posedge sys_clk or negedge sys_rst_n) begin
    if (!sys_rst_n) begin
        state     <= IDLE;
        sda_oe    <= 0;
        sda_out   <= 1;
        bit_cnt   <= 3'd7;
        shift_reg <= 8'd0;
        mem_addr  <= 8'd0;
        rw_bit    <= 0;
    end

    // Highest priority: STOP -> return to IDLE
    else if (stop_det) begin
        state  <= IDLE;
        sda_oe <= 0;
    end

    // START / ReSTART -> begin receiving device address
    else if (start_det) begin
        state   <= RECV_ADDR;
        bit_cnt <= 3'd7;
        sda_oe  <= 0;
    end

    // SCL rising edge: sample SDA (receive mode)
    else if (scl_rise) begin
        case (state)

            // Receive 7-bit device address + R/W bit
            RECV_ADDR: begin
                shift_reg[bit_cnt] <= sda_s;
                if (bit_cnt == 0) begin
                    if (shift_reg[7:1] == DEVICE_ADDR) begin
                        rw_bit <= sda_s;
                        state  <= ACK_ADDR;
                    end else begin
                        state  <= IDLE;  // Address mismatch, ignore
                    end
                end else begin
                    bit_cnt <= bit_cnt - 1;
                end
            end

            // Receive memory address byte
            RECV_MEM_ADDR: begin
                shift_reg[bit_cnt] <= sda_s;
                if (bit_cnt == 0) begin
                    mem_addr <= {shift_reg[7:1], sda_s};
                    state    <= ACK_MEM_ADDR;
                end else begin
                    bit_cnt <= bit_cnt - 1;
                end
            end

            // Receive data byte (write operation)
            RECV_DATA: begin
                shift_reg[bit_cnt] <= sda_s;
                if (bit_cnt == 0) begin
                    state <= ACK_DATA;
                end else begin
                    bit_cnt <= bit_cnt - 1;
                end
            end

            // Wait for NACK/ACK from master (read operation)
            WAIT_NACK: begin
                if (sda_s == 1'b1) begin
                    // NACK: master is done, wait for STOP
                    state  <= IDLE;
                    sda_oe <= 0;
                end else begin
                    // ACK: master wants more, send next byte
                    mem_addr  <= mem_addr + 1;
                    shift_reg <= mem[mem_addr[5:0] + 1];
                    bit_cnt   <= 3'd7;
                    state     <= SEND_DATA;
                end
            end

            default:;

        endcase
    end

    // SCL falling edge: drive SDA (ACK / send data)
    else if (scl_fall) begin
        case (state)

            // Send ACK after device address
            ACK_ADDR: begin
                sda_out <= 1'b0;
                sda_oe  <= 1'b1;
                bit_cnt <= 3'd7;
                if (rw_bit) begin
                    // Read mode: load data from memory
                    shift_reg <= mem[mem_addr[5:0]];
                    state     <= SEND_DATA;
                end else begin
                    // Write mode: receive memory address
                    state <= RECV_MEM_ADDR;
                end
            end

            // Send ACK after memory address
            ACK_MEM_ADDR: begin
                sda_out <= 1'b0;
                sda_oe  <= 1'b1;
                bit_cnt <= 3'd7;
                if (rw_bit) begin
                    shift_reg <= mem[mem_addr[5:0]];
                    state     <= SEND_DATA;
                end else begin
                    state <= RECV_DATA;
                end
            end

            // Send ACK after data write, store to memory
            ACK_DATA: begin
                mem[mem_addr[5:0]] <= shift_reg;
                mem_addr           <= mem_addr + 1;
                sda_out <= 1'b0;
                sda_oe  <= 1'b1;
                bit_cnt <= 3'd7;
                state   <= RECV_DATA;  // Continue receiving (page write)
            end

            // Send data bits MSB first
            SEND_DATA: begin
                sda_out <= shift_reg[bit_cnt];
                sda_oe  <= 1'b1;
                if (bit_cnt == 0) begin
                    sda_oe <= 1'b0;   // Release SDA for ACK/NACK from master
                    state  <= WAIT_NACK;
                end else begin
                    bit_cnt <= bit_cnt - 1;
                end
            end

            // Release bus in IDLE
            IDLE: begin
                sda_oe <= 1'b0;
            end

            default:;

        endcase
    end
end

// ============================================================
// 8. Memory Initialization
// ============================================================
integer idx;
initial begin
    for (idx = 0; idx < MEM_SIZE; idx = idx + 1)
        mem[idx] = 8'h00;
end

endmodule
