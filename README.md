# i2c_eeprom

I2C Slave EEPROM implemented in Verilog
64 Bytes register file, with Metastability Protection

Author : yhchang888

===========================================================================
TABLE OF CONTENTS
===========================================================================

  1. Overview
  2. File Structure
  3. I2C Protocol Specification
  4. System Architecture
  5. FSM State Machine
  6. Metastability Protection
  7. Port List
  8. Parameters
  9. Simulation
  10. Waveform Example

===========================================================================
1. OVERVIEW
===========================================================================

This project implements a fully functional I2C Slave EEPROM in Verilog.
All internal logic runs in a single sys_clk domain to avoid clock domain
crossing issues. External SCL and SDA signals are passed through 2-FF
synchronizers before being used by the FSM.

Features:
  - 64 bytes internal memory (address 0x00 ~ 0x3F)
  - 7-bit I2C device address (default: 7'b1010_000)
  - Supports Write and Random Read operations
  - Sequential (page) write support with auto address increment
  - 2-FF synchronizer on SCL and SDA for metastability protection
  - START / STOP / ReSTART detection in sys_clk domain
  - Active-low asynchronous reset

===========================================================================
2. FILE STRUCTURE
===========================================================================

  i2c_eeprom/
  |
  +-- i2c_eeprom.v          Top-level I2C EEPROM module (with protection)
  +-- tb_i2c_eeprom.v       Testbench (write + read verification)
  +-- README.md             This file

===========================================================================
3. I2C PROTOCOL SPECIFICATION
===========================================================================

  Device Address : 7'b1010_000  (0x50 for write, 0x51 for read)
  Data Width     : 8-bit
  Memory Size    : 64 Bytes (6-bit address)
  Clock          : Standard Mode 100kHz / Fast Mode 400kHz

  --- Write Operation ---

  Master                         Slave
  ------                         -----
  START
  [DEV_ADDR(7-bit)] + W(0) -->
                                 ACK
  [MEM_ADDR(8-bit)]         -->
                                 ACK
  [DATA(8-bit)]             -->
                                 ACK
  STOP

  --- Random Read Operation ---

  Master                         Slave
  ------                         -----
  START
  [DEV_ADDR] + W(0)         -->
                                 ACK
  [MEM_ADDR(8-bit)]         -->
                                 ACK
  ReSTART
  [DEV_ADDR] + R(1)         -->
                                 ACK
                            <--  [DATA(8-bit)]
  NACK
  STOP

  --- Bit Transfer Timing ---

         ___     ___     ___
  SCL  _|   |___|   |___|   |___
       ____         __________
  SDA      |_______|

        ^sample   ^sample   ^sample
        (on SCL rising edge)

  SDA is sampled on SCL rising edge.
  SDA is driven on SCL falling edge.

===========================================================================
4. SYSTEM ARCHITECTURE
===========================================================================

                    +--------------------------------------------------+
                    |                  sys_clk domain                  |
                    |                                                   |
  SCL (pad) ------->|  +----------+   +-------------+                  |
                    |  | 2-FF Sync|-->| Edge Detect |--+               |
                    |  +----------+   +-------------+  |               |
                    |                                   v               |
  SDA (pad) ------->|  +----------+   +-------------+  +----------+    |
                    |  | 2-FF Sync|-->| Edge Detect |->| START /  |    |
                    |  +----------+   +-------------+  | STOP Det.|    |
                    |                                   +----+-----+    |
                    |                                        |          |
                    |                                        v          |
                    |                                   +----------+    |
                    |                                   |   FSM    |    |
                    |                                   | (9 state)|    |
                    |                                   +----+-----+    |
                    |                                        |          |
                    |                                        v          |
                    |                                  +-----------+    |
                    |                                  | Shift Reg |    |
                    |                                  +-----------+    |
                    |                                        |          |
                    |                                        v          |
                    |                                  +-----------+    |
                    |                                  | 64-Byte   |    |
                    |                                  | Memory    |    |
                    |                                  +-----------+    |
                    |                                        |          |
                    |                                        v          |
                    |                                  +----------+     |
  SDA (pad) <-------|<---------------------------------| SDA Out  |     |
                    |                                  | Control  |     |
                    |                                  +----------+     |
                    +--------------------------------------------------+

===========================================================================
5. FSM STATE MACHINE
===========================================================================

  +--------+
  |  IDLE  |<----------------------------------------------+
  +--------+                                               |
       |                                                   |
       | START detected                                    | STOP detected
       v                                                   | (any state)
  +-----------+  addr mismatch  +--------+                 |
  | RECV_ADDR |---------------->|  IDLE  |                 |
  +-----------+                 +--------+                 |
       |                                                   |
       | addr match                                        |
       v                                                   |
  +----------+                                             |
  | ACK_ADDR |                                             |
  +----------+                                             |
       |                                                   |
       +--- rw=0 (Write) ---+--- rw=1 (Read) ---+         |
       |                    |                   |         |
       v                    v                   v         |
  +--------------+    +-----------+      +-----------+    |
  | RECV_MEM_ADDR|    | SEND_DATA |      | SEND_DATA |    |
  +--------------+    +-----------+      +-----------+    |
       |                    |                   |         |
       v                    v                   v         |
  +-------------+     +-----------+      +----------+     |
  | ACK_MEM_ADDR|     | WAIT_NACK |      |WAIT_NACK |     |
  +-------------+     +-----------+      +----------+     |
       |                    |                   |         |
       v                    | NACK              | NACK    |
  +-----------+             +-------------------+-------->+
  | RECV_DATA |             | ACK: loop back to SEND_DATA
  +-----------+             +-----------------------------+
       |
       v
  +----------+
  | ACK_DATA |--- write to mem[], addr++ ---> RECV_DATA (page write loop)
  +----------+

  State Summary:
  IDLE          : Waiting for START condition
  RECV_ADDR     : Receiving 7-bit device address + R/W bit
  ACK_ADDR      : Sending ACK after device address
  RECV_MEM_ADDR : Receiving 8-bit memory address
  ACK_MEM_ADDR  : Sending ACK after memory address
  RECV_DATA     : Receiving 8-bit data (write mode)
  ACK_DATA      : Sending ACK and writing to memory
  SEND_DATA     : Sending 8-bit data (read mode)
  WAIT_NACK     : Waiting for NACK or ACK from master

===========================================================================
6. METASTABILITY PROTECTION
===========================================================================

  Problem:
  --------
  SCL and SDA are asynchronous external signals. Sampling them directly
  with internal logic may cause metastability: the flip-flop output gets
  stuck at an intermediate voltage (between logic 0 and logic 1) and
  fails to resolve to a valid logic level before the next clock edge.

  This leads to unpredictable behavior and system failures.

  Solution: 2-FF Synchronizer
  ----------------------------
  Each external signal passes through two flip-flops clocked by sys_clk:

    External Signal
         |
         |    sys_clk    sys_clk
         |    +------+   +------+
         +--->|  FF1 |-->|  FF2 |--> Stable synchronized signal
              +------+   +------+
              (may be      (resolved,
              metastable)   stable)

  FF1 may become metastable, but it has one full clock period to resolve.
  FF2 samples the (now resolved) output of FF1. The probability that FF2
  still sees a metastable value is exponentially small.

  MTBF Formula:
  -------------
    MTBF = exp(Tr / tau) / (fc * fd)

    Tr  = resolution time available (1 clock period = 1/fc)
    tau = flip-flop metastability time constant (technology dependent)
    fc  = sys_clk frequency
    fd  = frequency of asynchronous signal transitions

  Example:
    sys_clk = 50 MHz (Tr = 20ns)
    I2C SCL = 100 kHz (fd = 200k transitions/sec)
    Typical FPGA tau ~ 0.03 ns

    MTBF = exp(20 / 0.03) / (50e6 * 200e3)
         >> millions of years

  Edge Detection:
  ---------------
  After synchronization, a third register (sync2) is added for edge detect:

    scl_rise = scl_sync1 &  ~scl_sync2   (rising edge: 1-cycle pulse)
    scl_fall = ~scl_sync1 & scl_sync2    (falling edge: 1-cycle pulse)

  START / STOP Detection:
  -----------------------
  Detected in sys_clk domain using synchronized signals:

    START : scl_s=1 AND sda_fall (SDA falling while SCL high)
    STOP  : scl_s=1 AND sda_rise (SDA rising while SCL high)

  Original (dangerous):
    wire start_det = scl & scl_prev & sda_prev & (~sda);  // async!

  Fixed (safe):
    wire start_det = scl_s & sda_fall;  // fully synchronous

  Comparison Table:
  -----------------
  +-------------------+---------------------------+---------------------------+
  | Item              | Original (Unsafe)         | Protected (Safe)          |
  +-------------------+---------------------------+---------------------------+
  | SCL usage         | posedge scl as clock      | 2-FF sync + edge detect   |
  | SDA sampling      | direct async read         | 2-FF sync, sample sda_s   |
  | START/STOP detect | combinational async logic | scl_s & sda_fall/rise     |
  | Clock domain      | multiple async clocks     | single sys_clk domain     |
  | Metastability     | high risk                 | negligible (MTBF >> life) |
  | Latency added     | none                      | +2 clock cycles (ok)      |
  +-------------------+---------------------------+---------------------------+

  Rule of thumb: sys_clk should be at least 10x faster than I2C SCL.
    100kHz I2C -> sys_clk >= 1MHz  (use 50MHz for comfortable margin)
    400kHz I2C -> sys_clk >= 4MHz  (use 50MHz for comfortable margin)

===========================================================================
7. PORT LIST
===========================================================================

  +------------+--------+-------+--------------------------------------+
  | Port       | Dir    | Width | Description                          |
  +------------+--------+-------+--------------------------------------+
  | sys_clk    | input  |   1   | Internal system clock (e.g. 50MHz)   |
  | sys_rst_n  | input  |   1   | Active-low asynchronous reset        |
  | scl_pad    | input  |   1   | I2C SCL from I/O pad                 |
  | sda_pad    | inout  |   1   | I2C SDA from I/O pad (bidirectional) |
  +------------+--------+-------+--------------------------------------+

===========================================================================
8. PARAMETERS
===========================================================================

  +-------------+----------------+---------------------------------------+
  | Parameter   | Default        | Description                           |
  +-------------+----------------+---------------------------------------+
  | DEVICE_ADDR | 7'b1010_000    | 7-bit I2C device address              |
  | MEM_SIZE    | 64             | Memory size in bytes (max 256)        |
  +-------------+----------------+---------------------------------------+

  Instantiation example:

    i2c_eeprom #(
        .DEVICE_ADDR(7'b1010_001),   // address = 0x51/0x52 (A0=1)
        .MEM_SIZE   (64)
    ) u_eeprom (
        .sys_clk  (clk_50m),
        .sys_rst_n(rst_n),
        .scl_pad  (i2c_scl),
        .sda_pad  (i2c_sda)
    );

===========================================================================
9. SIMULATION
===========================================================================

  Requirements:
    - Any Verilog simulator: Icarus Verilog, ModelSim, Vivado Sim, etc.

  Using Icarus Verilog (iverilog):
  --------------------------------
    # Compile
    iverilog -o sim.out i2c_eeprom.v tb_i2c_eeprom.v

    # Run simulation
    vvp sim.out

    # View waveform (requires GTKWave)
    gtkwave i2c_eeprom.vcd

  Expected console output:
  ------------------------
    === WRITE 0xAB to addr 0x05 ===
      [TB] ACK from slave: SDA=0
      [TB] ACK from slave: SDA=0
      [TB] ACK from slave: SDA=0
    === WRITE 0xCD to addr 0x06 ===
      [TB] ACK from slave: SDA=0
      [TB] ACK from slave: SDA=0
      [TB] ACK from slave: SDA=0
    === READ from addr 0x05 ===
      [TB] ACK from slave: SDA=0
      [TB] ACK from slave: SDA=0
      [TB] ACK from slave: SDA=0
      Read[0x05] = 0xAB (expect 0xAB)
    === ALL TESTS DONE ===

===========================================================================
10. WAVEFORM EXAMPLE (Write 0xAB to addr 0x05)
===========================================================================

  SCL  _|--|__|--|__|--|__|--|__|--|--|__|--|__|--|__|--|__|--|__|--|__|--
  SDA  --|__________|----|__|--|----|__|--|--|__|----|__|--|----|__|--|-

       START  DEV_ADDR+W(0)     ACK  MEM_ADDR(0x05)   ACK  DATA(0xAB)

  Bit order: MSB first

  Device address byte: 1 0 1 0 0 0 0 0  (0xA0, last bit=W=0)
  Memory address byte: 0 0 0 0 0 1 0 1  (0x05)
  Data byte:           1 0 1 0 1 0 1 1  (0xAB)

===========================================================================
LICENSE
===========================================================================

  MIT License
  Copyright (c) 2026 yhchang888

  Permission is hereby granted, free of charge, to any person obtaining
  a copy of this software and associated documentation files, to deal in
  the Software without restriction, including without limitation the
  rights to use, copy, modify, merge, publish, distribute, sublicense,
  and/or sell copies of the Software.

===========================================================================
