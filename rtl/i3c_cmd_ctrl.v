`default_nettype none
// Module: i3c_cmd_ctrl
// Description:
//   Decodes incoming I3C commands and generates control signals for the
//   SDR, Dynamic Address Assignment (DAA), and HDR execution paths.
//
//   The module accepts command fields from the register interface, decodes
//   Common Command Codes (CCCs), and prepares the corresponding transfer
//   parameters. It also tracks command activity and coordinates transitions
//   between SDR, DAA, and HDR operations.
//
// Main functions:
//   1. Decode command type and CCC values.
//   2. Generate start pulses for SDR, DAA, and HDR operations.
//   3. Configure SDR address, direction, and transfer length.
//   4. Configure CCC-specific read sequences and repeated-start handling.
//   5. Hold command-busy status until the relevant completion signal arrives.
//   6. Indicate when an HDR operation is pending and when RSTDAA completes.
//
// Notes:
//   - CCC macro definitions must be provided by the surrounding project.
//   - This module uses an asynchronous, active-low reset.

module i3c_cmd_ctrl (
  input  wire        clk,
  input  wire        rst_n,
  input  wire        cmd_start,
  input  wire [1:0]  cmd_type,
  input  wire [6:0]  cmd_addr,
  input  wire        cmd_mode,
  input  wire [7:0]  cmd_ccc,
  input  wire [7:0]  cmd_len,
  input  wire        cmd_dir,
  output reg         start_sdr,
  output reg  [6:0]  sdr_addr,
  output reg  [7:0]  sdr_len,
  output reg         sdr_dir,
  output reg         sdr_is_ccc,
  output reg  [7:0]  sdr_ccc_code,
  output reg         sdr_ccc_is_read,
  output reg  [7:0]  sdr_read_len,
  output reg         sdr_has_restart,
  output reg         start_daa,
  output reg         start_hdr,
  input  wire        sdr_done,
  input  wire        daa_done,
  input  wire        hdr_done,
  input  wire        be_done,
  output reg         hdr_pending,
  output reg         cmd_busy,
  output reg         shift_hold,
  output reg         rstdaa_done
);
// CCC decode signals identify supported command codes and command classes.
wire ccc_is_entdaa;
wire ccc_is_rstdAA;
wire ccc_is_directed;
wire ccc_is_read;
wire ccc_is_getpid;
wire ccc_is_getbcr;
wire ccc_is_getdcr;
// Detect individual CCC values using project-defined macro constants.
assign ccc_is_getpid = (cmd_ccc == `CCC_GETPID);
assign ccc_is_getbcr = (cmd_ccc == `CCC_GETBCR);
assign ccc_is_getdcr = (cmd_ccc == `CCC_GETDCR);
assign ccc_is_entdaa = (cmd_ccc == `CCC_ENTDAA);
assign ccc_is_rstdAA = (cmd_ccc == `CCC_RSTDAA);
// The most significant CCC bit is used here to classify directed commands// and read commands, according to the existing implementation.
assign ccc_is_directed = cmd_ccc[7];
assign ccc_is_read     = cmd_ccc[7];
// Sequential command-control logic with asynchronous active-low reset.
always @(posedge clk or negedge rst_n) begin
  if (!rst_n) begin    // Reset command start controls and operation status.
    start_sdr       <= 0;
    start_daa       <= 0;
    start_hdr       <= 0;
    cmd_busy        <= 0;
    // Reset SDR transfer parameters.
    sdr_addr        <= 0;
    sdr_len         <= 0;
    sdr_dir         <= 0;
    sdr_is_ccc      <= 0;
    sdr_ccc_code    <= 0;
    sdr_ccc_is_read <= 0;
    sdr_read_len    <= 0;
    sdr_has_restart <= 0;
    // Reset HDR sequencing and data-shift control.
    hdr_pending     <= 0;
    shift_hold      <= 0;
    // Clear the RSTDAA completion pulse.
    rstdaa_done     <= 1'b0;
  end else begin    // Default the operation-start signals low each cycle. They are asserted for one clock cycle when a command is launched.
    rstdaa_done <= 1'b0;
    start_sdr   <= 0;
    start_daa   <= 0;
    start_hdr   <= 0;
    // Accept a new command only when the command engine is idle.
    if (cmd_start && !cmd_busy) begin
      cmd_busy    <= 1'b1;
      hdr_pending <= 1'b0;
      // Select the SDR/CCC/DAA path when HDR mode is not requested.
      if (cmd_mode == 1'b0) begin
        sdr_has_restart <= 1'b0;
        sdr_read_len    <= 8'd0;
        // Decode the command type.
        case (cmd_type)
          // Standard SDR transfer.
          2'd0,2'd1: begin
            start_sdr  <= 1'b1;
            sdr_addr   <= cmd_addr;
            sdr_len    <= cmd_len;
            sdr_dir    <= cmd_dir;
            sdr_is_ccc <= 1'b0;
          end
          // Common Command Code (CCC) operation.
          2'd2: begin
            sdr_is_ccc      <= 1'b1;
            sdr_ccc_code    <= cmd_ccc;
            sdr_ccc_is_read <= ccc_is_read;
            // Directed CCCs use the supplied address.
            // Broadcast CCCs use the broadcast address 0x7E.
            if (ccc_is_directed)
              sdr_addr <= cmd_addr;
            else
              sdr_addr <= 7'h7E;
            // ENTDAA starts the dynamic address assignment sequence.
            if (ccc_is_entdaa) begin
              start_daa <= 1'b1;
            end
            // GETPID sends the CCC byte and then reads six PID bytes.
            else if (ccc_is_getpid) begin
              start_sdr       <= 1'b1;
              sdr_is_ccc      <= 1'b1;
              sdr_ccc_code    <= cmd_ccc;
              sdr_dir         <= 1'b0;
              sdr_len         <= 1;
              sdr_read_len    <= 6;
              sdr_has_restart <= 1'b1;
              shift_hold      <= 1'b1;
            end
            // GETBCR sends the CCC byte and reads one response byte.
            else if (ccc_is_getbcr) begin
              start_sdr       <= 1'b1;
              sdr_is_ccc      <= 1'b1;
              sdr_ccc_code    <= cmd_ccc;
              sdr_dir         <= 1'b0;
              sdr_len         <= 1;
              sdr_read_len    <= 1;
              sdr_has_restart <= 1'b1;
              shift_hold      <= 1'b0;
            end
            // GETDCR sends the CCC byte and reads one response byte.
            else if (ccc_is_getdcr) begin
              start_sdr       <= 1'b1;
              sdr_dir         <= 1'b0;
              sdr_len         <= 1;
              sdr_read_len    <= 1;
              sdr_has_restart <= 1'b1;
            end
            // RSTDAA sends the CCC byte as a write operation.
            else if (ccc_is_rstdAA) begin
              start_sdr       <= 1'b1;
              sdr_is_ccc      <= 1'b0;
              sdr_ccc_code    <= cmd_ccc;
              sdr_dir         <= 1'b0;
              sdr_len         <= 1;
              sdr_has_restart <= 1'b1;
            end
            // Default CCC handling uses the supplied transfer parameters.
            else begin
              start_sdr       <= 1'b1;
              sdr_len         <= cmd_len;
              sdr_dir         <= cmd_dir;
              sdr_has_restart <= 1'b0;
            end
          end
          // Direct DAA command path.
          2'd3: begin
            start_daa <= 1'b1;
          end
        endcase
      end
      // HDR mode: initiate the address phase and mark the HDR operation
      // as pending until the bit engine signals completion.
      else begin
        start_sdr    <= 1'b1;
        sdr_addr     <= cmd_addr;
        sdr_len      <= 0;
        sdr_dir      <= cmd_dir;
        sdr_is_ccc   <= 1'b0;
        sdr_ccc_code <= 0;
        hdr_pending  <= 1'b1;
      end
    end
    // Start HDR processing after the preceding bit-engine phase completes.
    if (be_done && hdr_pending) begin
      start_hdr   <= 1'b1;
      hdr_pending <= 1'b0;
      sdr_len     <= cmd_len;
      sdr_dir     <= cmd_dir;
    end
    // Release command-busy status when the relevant operation completes.    
    // SDR completion does not release the command while HDR is pending.
    if (daa_done || hdr_done || (sdr_done && !hdr_pending)) begin
      cmd_busy <= 1'b0;
      // Report RSTDAA completion when the associated SDR operation finishes.
      if (ccc_is_rstdAA && sdr_done)
        rstdaa_done <= 1'b1;
    end
  end
end

endmodule