`default_nettype none
`include "defines.vh"
// Register interface for the I3C controller.
//
// Provides:
//   - CPU register read and write access.
//   - Command field extraction from REG_CTRL.
//   - Transmit FIFO write requests.
//   - Receive FIFO read requests.
//   - Controller status reporting.
//   - Dynamic-address register updates after DAA completion.
//
// Reset:
//   rst_n is an asynchronous active-low reset.
//
// Register addresses are defined externally, for example in defines.vh

module i3c_reg_interface (
  input  wire         clk,
  input  wire         rst_n,
  // CPU register access interface
  input  wire         wr_en,
  input  wire         rd_en,
  input  wire [6:0]   addrs,
  input  wire [31:0]  w_reg_data,
  input  wire [7:0]   w_data,
  output reg  [31:0]  rd_data,
  output reg  [7:0]   r_data,
  // Transmit FIFO write interface
  output reg          Tx_wr_en,
  output reg  [7:0]   Tx_wdata,
  // Receive FIFO read interface
  output reg          Rx_rd_en,
  input  wire [7:0]   Rx_rdata,
  // Command configuration inputs
  input  wire         cmd_dc_type,
  input  wire [6:0]   daa_dyn_addr,
  // Decoded command outputs
  output reg          cmd_start,
  output reg  [1:0]   cmd_type,
  output reg          cmd_dev_type,
  output reg  [6:0]   cmd_addr,
  output reg  [7:0]   cmd_ccc,
  output reg  [7:0]   cmd_len,
  output reg          cmd_dir,
  output reg          cmd_mode,
  // Command and protocol status inputs
  input  wire         CMD_BUSY,
  input  wire         SDR_BUSY,
  input  wire         SDR_DONE,
  input  wire         DAA_DONE,
  input  wire         DAA_BUSY,
  // FIFO status inputs
  input  wire         Tx_FULL,
  input  wire         Tx_EMPTY,
  input  wire         Rx_FULL,
  input  wire         Rx_EMPTY,
  // SDR bit-engine and bus status inputs
  input  wire         SDR_BIT_DONE,
  input  wire         SDR_BIT_BUSY,
  input  wire         BUS_IDLE,
  // HDR-related status inputs
  input  wire         HDR_BUSY,
  input  wire         HDR_DONE,
  input  wire         HDR_BIT_DONE,
  input  wire         HDR_BIT_BUSY,
  // Interrupt status input
  input  wire         IRQ
);
  // Software-visible register storage.
  // CTRL holds the most recently written command-control word.
  // DYNADDR holds the dynamic address captured after DAA completion.
  // STATUS collects controller and interface status bits.
  reg [31:0] CTRL;
  reg [6:0]  DYNADDR;
  reg [16:0] STATUS;
  // Register access, command decoding, FIFO requests, and status capture.
  // The asynchronous active-low reset initializes the stored state.
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      CTRL         <= 32'd0;
      STATUS       <= 17'd0;
      DYNADDR      <= 7'd0;
      Tx_wr_en     <= 1'b0;
      Tx_wdata     <= 8'd0;
      Rx_rd_en     <= 1'b0;
      cmd_start    <= 1'b0;
      cmd_type     <= 2'b00;
      cmd_dev_type <= 1'b0;
      cmd_mode     <= 1'b0;
      cmd_addr     <= 7'd0;
      cmd_len      <= 8'd0;
      cmd_dir      <= 1'b0;
      cmd_ccc      <= 8'd0;
      rd_data      <= 32'd0;
      r_data       <= 8'd0;
    end else begin
      // These are one-cycle request pulses. Clear them by default so that
      // they are asserted only when the corresponding access is decoded.
      Tx_wr_en  <= 1'b0;
      Rx_rd_en  <= 1'b0;
      cmd_start <= 1'b0;
      // Process CPU writes.
      if (wr_en) begin
        case (addrs)
          `REG_CTRL: begin
            // Store the complete command-control register.
            CTRL <= w_reg_data;
            // Capture the command type supplied by the external interface.
            cmd_dev_type <= cmd_dc_type;
            // Decode command fields from the written control word.
            // These fields are captured on the same clock edge as CTRL.
            cmd_start <= w_reg_data[31];
            cmd_mode  <= w_reg_data[26];
            cmd_type  <= w_reg_data[25:24];
            cmd_ccc   <= w_reg_data[23:16];
            cmd_dir   <= w_reg_data[15];
            cmd_len   <= w_reg_data[14:7];
            cmd_addr  <= w_reg_data[6:0];
          end
          `REG_WDATAB: begin
            // Request a transmit FIFO write using the supplied data byte.
            Tx_wr_en <= 1'b1;
            Tx_wdata <= w_data;
          end
          default: begin
            // Unmapped write addresses do not modify the registers.
          end
        endcase
      end
      // Process CPU reads.
      if (rd_en) begin
        case (addrs)
          `REG_STATUS: begin
            // STATUS occupies the lower 17 bits of the read word.
            // The upper 15 bits are returned as zero.
            rd_data <= {15'd0, STATUS};
          end
          `REG_CTRL: begin
            // Return the stored command-control word.
            rd_data <= CTRL;
          end
          `REG_DYNADDR: begin
            // Return the stored 7-bit dynamic address.
            // The upper 25 bits are returned as zero.
            rd_data <= {25'd0, DYNADDR};
          end
          `REG_RDATAB: begin
            // Request a receive FIFO read and capture its data output.
            // The FIFO timing determines whether Rx_rdata is already valid
            // on this clock edge.
            Rx_rd_en <= 1'b1;
            r_data   <= Rx_rdata;
          end
          default: begin
            // Unmapped read addresses leave the read-data registers unchanged.
          end
        endcase
      end
      // Capture the current controller status inputs.
      // Each bit reflects its corresponding input sampled at this clock edge.
      STATUS[0]  <= CMD_BUSY;
      STATUS[1]  <= SDR_BUSY;
      STATUS[2]  <= SDR_DONE;
      STATUS[3]  <= DAA_DONE;
      STATUS[4]  <= DAA_BUSY;
      STATUS[5]  <= Tx_FULL;
      STATUS[6]  <= Tx_EMPTY;
      STATUS[7]  <= Rx_FULL;
      STATUS[8]  <= Rx_EMPTY;
      STATUS[9]  <= SDR_BIT_DONE;
      STATUS[10] <= SDR_BIT_BUSY;
      STATUS[11] <= BUS_IDLE;
      STATUS[12] <= HDR_BUSY;
      STATUS[13] <= HDR_DONE;
      STATUS[14] <= HDR_BIT_DONE;
      STATUS[15] <= HDR_BIT_BUSY;
      STATUS[16] <= IRQ;
      // Update the software-visible dynamic-address register when DAA
      // reports completion.
      if (DAA_DONE)
        DYNADDR <= daa_dyn_addr;
    end
  end

endmodule