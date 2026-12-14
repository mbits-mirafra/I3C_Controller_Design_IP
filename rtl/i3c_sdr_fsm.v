`default_nettype none

// Module: i3c_sdr_fsm
// Description:
//   Controls the I3C/I2C SDR transfer sequence and coordinates data
//   transfers with the bit engine.
//
//   The FSM handles address transmission, write and read data phases,
//   repeated-start sequences, STOP generation, and error termination.
//   It also manages transmit readiness, receive-data capture, byte counting,
//   and per-device push-pull control.
//
// Main functions:
//   1. Transmit the target address and transfer direction.
//   2. Check address acknowledgement and I3C parity status.
//   3. Coordinate SDR write and read operations with the bit engine.
//   4. Handle directed CCC read sequences using a repeated START.
//   5. Capture received data and generate rx_valid.
//   6. Generate last_byte to indicate the final byte of a transfer.
//   7. Handle arbitration loss, NACK, parity errors, and STOP termination.

module i3c_sdr_fsm (
  input  wire        clk,
  input  wire        rst_n,
  input  wire        start,
  input  wire [6:0]  addr,
  input  wire        dir,        // 0 = write, 1 = read
  input  wire [7:0]  len,
  input  wire [7:0]  sdr_read_len,
  input  wire        dev_type,   // 1 = I3C static, 0 = I2C static
  input  wire [7:0]  tx_data,
  input  wire        tx_valid,
  output reg         tx_ready,
  output reg  [7:0]  rx_data,
  output reg         rx_valid,
  input  wire        rx_ready,
  // Bit engine interface
  output reg         be_valid,
  output reg         be_rd_wr,
  output reg  [7:0]  be_tx_data,
  output reg         last_byte,
  input  wire [7:0]  be_rx_data,
  input  wire        be_busy,
  input  wire        be_done,
  input  wire        be_nack,
  input  wire        parity_error,
  input  wire        arbitration_lost,
  input  wire        sdr_has_restart, // Indicates a directed CCC read
  input  wire        sdr_is_ccc,
  input  wire [7:0]  sdr_ccc_code,
  output reg         busy,
  output reg         done,
  output reg         error,
  output reg         s_r,
  output reg         push_pull,
  output reg  [6:0]  sdr_addr,
  input  wire        dt_is_i3c,  // Device-table I3C indication
  input  wire [6:0]  dyn_addr,
  input  wire        start_hdr,
  input  wire        cmd_mode,
  input  wire        pid_done,
  input  wire        shift_done
);
// State encoding for the SDR transfer controller.
localparam [3:0]
  IDLE        = 4'd0,
  SEND_ADDR   = 4'd1,
  WAIT_ADDR   = 4'd2,
  SEND_WR     = 4'd3,
  WAIT_WR     = 4'd4,
  RESTART     = 4'd5,
  SEND_ADDR_R = 4'd6,
  WAIT_ADDR_R = 4'd7,
  SEND_RD     = 4'd8,
  WAIT_RD     = 4'd9,
  STOP        = 4'd10,
  ERROR       = 4'd11;
// Current and next FSM states.
reg [3:0] state;
reg [3:0] next_state;
// Tracks the remaining byte count for the active transfer.
reg [7:0] byte_cnt;
// Registered push-pull selection for the active transfer phase.
reg push_pull_hold;
// Indicates whether the current target is treated as an I3C device.
// The device-table indication and command-level device type are combined.
wire is_i3c;
assign is_i3c = dt_is_i3c || dev_type;
// State register with asynchronous active-low reset.
always @(posedge clk or negedge rst_n) begin
  if (!rst_n)
    state <= IDLE;
  else
    state <= next_state;
end
// Byte counter and receive-data capture.
// The counter is loaded when a new transfer starts and when the FSM
// enters the repeated-start read sequence. It is decremented when the
// relevant write or read byte completes.
// During the read phase, received data is captured from the bit engine
// and rx_valid is asserted for one clock cycle.
always @(posedge clk or negedge rst_n) begin
  if (!rst_n) begin
    byte_cnt <= 8'd0;
    rx_valid <= 1'b0;
  end else begin
    rx_valid <= 1'b0;
    case (state)
      // Load the initial transfer length when a command starts.
      IDLE: begin
        if (start) begin
          byte_cnt <= len;
        end
      end
      // Load the number of response bytes for a repeated-start read.
      RESTART: begin
        if (!be_busy)
          byte_cnt <= sdr_read_len;
      end
      // Decrement the remaining count after a completed write byte.
      WAIT_WR: begin
        if (!be_busy && be_done)
          byte_cnt <= byte_cnt - 1'b1;
      end
      // Capture received data and decrement the count after a read event.
      WAIT_RD: begin
        if ((!be_busy && be_done) || shift_done) begin
          rx_data  <= be_rx_data;
          rx_valid <= 1'b1;
          byte_cnt <= byte_cnt - 1'b1;
        end
      end
      default: ;
    endcase
  end
end
// Assert last_byte when exactly one byte remains in the transfer.
always @(*) begin
  last_byte = (byte_cnt == 8'd1);
end
// Push-pull control.
// During write and read data phases, the device classification determines
// whether push-pull signaling is enabled. Other states select the default
// open-drain behavior through push_pull_hold.
always @(posedge clk or negedge rst_n) begin
  if (!rst_n)
    push_pull_hold <= 1'b0;
  else begin
    case (state)
      SEND_WR,
      WAIT_WR,
      SEND_RD,
      WAIT_RD:
        push_pull_hold <= is_i3c;
      default:
        push_pull_hold <= 1'b0;
    endcase
  end
end
// Drive the push-pull output from its registered control signal.
always @(*) begin
  push_pull = push_pull_hold;
end
// Next-state logic and bit-engine control generation.
// Default assignments keep control outputs inactive unless the current
// state explicitly requests an operation. busy reflects whether the FSM
// is outside IDLE; done and error are asserted in their terminal states.
always @(*) begin
  next_state = state;
  be_valid   = 1'b0;
  be_rd_wr   = 1'b0;
  be_tx_data = 8'd0;
  tx_ready   = 1'b0;
  s_r        = 1'b0;
  busy  = (state != IDLE);
  done  = 1'b0;
  error = 1'b0;
  // Arbitration loss takes priority over normal state transitions.
  if (arbitration_lost) begin
    next_state = ERROR;
  end else begin
    case (state)
      // Wait for a new transfer request.
      IDLE: begin
        if (start)
          next_state = SEND_ADDR;
      end
      // Present the target address and direction to the bit engine.
      SEND_ADDR: begin
        be_valid   = 1;
        be_rd_wr   = 0;
        // Note: this is a temporary solution
        // Bug: this uses the final incremented dyn_addr instead of addr assigned to intended target
        // Need to correct this in the future version
        // be_tx_data = is_i3c ? {dyn_addr, dir} : {addr, dir};
        be_tx_data = {addr, dir};
        sdr_addr   = addr;
        if (!be_busy)
          next_state = WAIT_ADDR;
      end
      // Wait for the address phase to complete and check its status.
      WAIT_ADDR: begin
        if (!be_busy && be_done) begin
          if (is_i3c) begin
            // Abort the transfer on an I3C address parity error or NACK.
            if (parity_error || be_nack)
              next_state = ERROR;
            else if (dir)
              next_state = SEND_RD;
            else
              next_state = SEND_WR;
          end else begin
            // I2C address phases check NACK status.
            if (be_nack)
              next_state = ERROR;
            else if (dir)
              next_state = SEND_RD;
            else
              next_state = SEND_WR;
          end
        end
      end
      // Prepare the next write-data byte.
      SEND_WR: begin
        // Leave the write phase when HDR mode is requested.
        if (start_hdr || cmd_mode == 1)
          next_state = STOP;
        else if (tx_valid) begin
          tx_ready = 1'b1;
          be_valid = 1'b1;
          be_rd_wr = 1'b0;
          // Wait for the bit engine to become available.
          if (be_valid && !be_busy)
            next_state = WAIT_WR;
        end
      end
      // Wait for the write-data byte to complete.
      WAIT_WR: begin
        // For the directed CCC sequence, transmit the CCC code.
        // Otherwise, transmit the data supplied by the transmit FIFO.
        if (sdr_has_restart) begin
          be_tx_data = sdr_ccc_code;
        end else begin
          be_tx_data = tx_data;
        end
        if (!be_busy && be_done) begin
          // Abort an I3C write if a parity error is reported.
          if (is_i3c && parity_error)
            next_state = ERROR;
          // Continue to the repeated-start phase for a directed CCC read.
          else if (sdr_has_restart && sdr_is_ccc)
            next_state = RESTART;
          // Stop after the final byte.
          else if (byte_cnt == 8'd1)
            next_state = STOP;
          // Otherwise, request the next write byte.
          else
            next_state = SEND_WR;
        end
      end
      // Generate the repeated-start request for the bit engine.
      RESTART: begin
        be_valid = 1'b1;
        be_rd_wr = 1'b0;
        s_r      = 1'b1;
        if (!be_busy)
          next_state = SEND_ADDR_R;
      end
      // Transmit the target address with the read bit set.
      SEND_ADDR_R: begin
        be_rd_wr   = 1'b0;
        be_valid   = 1'b1;
        be_tx_data = {addr, 1'b1};
        if (!be_busy)
          next_state = WAIT_ADDR_R;
      end
      // Wait for the repeated-start address phase to complete.
      WAIT_ADDR_R: begin
        if (!be_busy && be_done) begin
          // Abort if the I3C address phase reports parity error or NACK.
          if (is_i3c && (parity_error || be_nack))
            next_state = ERROR;
          else if (!is_i3c && be_nack)
            next_state = ERROR;
          else
            next_state = SEND_RD;
        end
      end
      // Request a read-data byte from the bit engine.
      SEND_RD: begin
        be_valid = 1'b1;
        be_rd_wr = 1'b1;
        // Leave the SDR read path when HDR mode is requested.
        if (start_hdr || cmd_mode == 1)
          next_state = STOP;
        else if (!be_busy)
          next_state = WAIT_RD;
      end
      // Wait for a read-data byte and handle completion conditions.
      WAIT_RD: begin
        be_rd_wr = 1'b1;
        // PID completion can terminate the current read sequence.
        if (pid_done)
          next_state = STOP;
        if (!be_busy && be_done) begin
          // Treat a read-data handshake failure as an error.
          if (!rx_ready)
            next_state = ERROR;
          else if (byte_cnt == 8'd1)
            next_state = STOP;
          else
            next_state = SEND_RD;
        end
      end
      // Complete the transfer and return to IDLE.
      STOP: begin
        done       = 1'b1;
        next_state = IDLE;
      end
      // Report an error and return to IDLE.
      ERROR: begin
        error      = 1'b1;
        done       = 1'b1;
        next_state = IDLE;
      end
      // Recover to IDLE if an invalid state encoding is encountered.
      default: next_state = IDLE;
    endcase
  end
end

endmodule

`default_nettype wire