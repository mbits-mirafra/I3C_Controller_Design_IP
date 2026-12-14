`default_nettype none

// Module: i3c_bit_engine
// Description:
//   Implements the bit-level transfer engine for the I3C controller.
//   Handles START and STOP conditions, byte transfers, ACK/NACK processing,
//   PID transfers, parity checking, arbitration-loss detection, and IBI-related
//   address and T-bit handling.
//
// Main functions:
//   1. Generate START and STOP conditions.
//   2. Shift transmitted and received data, MSB first.
//   3. Support push-pull and open-drain SDA operation.
//   4. Process ACK/NACK responses and report parity errors.
//   5. Support PID transfer sequences and indicate transfer progress.
//   6. Capture IBI target addresses and process IBI ACK decisions.
//   7. Report transaction status through busy, txn_done, and related flags.

module i3c_bit_engine (
  input  wire       clk,
  input  wire       rst_n,
  input  wire       last_byte,
  // Inputs from higher-level FSMs.
  input  wire       valid,          // New high-level command available.
  input  wire       rd_wr,          // 1: read; 0: write.
  input  wire [7:0] tx_data,        // Byte to transmit.
  output reg  [7:0] rx_data,        // Received byte.
  input  wire       arb_mode,       // Arbitration mode, used for DAA.
  input  wire       s_r,            // Indicates repeated START.
  input  wire       push_pull,      // 1: push-pull; 0: open-drain.
  input  wire       shift_hold,
  // PHY / SDA interface.
  input  wire       scl_i,          // Sampled SCL input.
  input  wire       sda_i,          // Sampled SDA input.
  output reg        sda_o,          // SDA drive value when sda_oe is asserted.
  output reg        sda_oe,         // 1: drive SDA; 0: release SDA.
  // Transfer status and error reporting.
  output reg        busy,           // Bit engine is performing a transfer.
  output reg        nack,           // A NACK was observed.
  output wire       txn_done,       // Transaction-completion pulse.
  output reg        start_done,
  output reg        stop_done,
  output reg        parity_error,
  output reg        arbitration_lost,
  output reg        pid_done,
  output reg        shift_done,
  // In-band interrupt interface.
  input  wire       ibi_adrs_active,
  input  wire       ibi_active,
  output reg        ibi_tbit,
  input  wire       hotjoin_req,
  input  wire       valid_adrs,
  output reg        ibi_addr_cap_en, // One-cycle pulse: target address ready.
  output reg  [6:0] ibi_addr_cap,    // Captured target address.
  input  wire       ibi_ack_ok       // FSM indicates whether to ACK the address.
);
// Debug-only assignment retained as a comment from the original RTL.
// assign sda_i = sda_oe ? sda_o : 1'b1;
// FSM state encoding.
localparam [2:0]
  IDLE      = 3'd0,  // Wait for a valid command and transmit data.
  START     = 3'd1,  // Generate the START condition.
  SHIFT     = 3'd2,  // Perform a read or write byte transfer.
  ACK       = 3'd3,  // Process the ACK/NACK or parity/T-bit slot.
  WAIT      = 3'd4,  // Wait for the next byte request.
  STOP      = 3'd5,  // Generate the STOP condition.
  PID_SHIFT = 3'd6;  // Transfer PID data.
// FSM registers.
reg [2:0] state, next;
// Shift register for the current byte or address.
reg [7:0] shift_reg;
// Bit and byte counters.
reg [2:0] bit_cnt;
reg [2:0] byte_cnt;
// SDA control registers used to retain START/STOP drive values.
reg s_o, s_oe;
// Repeated-START and command-valid tracking.
reg sr_latch;
reg v_latch;
// IBI ACK decision tracking.
reg ack_hold;
reg ibi_ack_value;
// Parity tracking.
reg parity_reg;
reg par_hold; // Retain parity on SDA through the ninth SCL cycle.

// SCL edge detection registers.
reg scl_q, scl_qq;
wire scl_rise = (scl_q == 1'b1) && (scl_qq == 1'b0);
wire scl_fall = (scl_q == 1'b0) && (scl_qq == 1'b1);
// Sample SCL and detect rising and falling edges.
always @(posedge clk or negedge rst_n) begin
  if (!rst_n) begin
    scl_q     <= 1'b1;
    scl_qq    <= 1'b1;
    ibi_tbit  <= 1'b0;
  end else begin
    scl_q  <= scl_i;
    scl_qq <= scl_q;
  end
end

// Latch valid until an SCL falling edge.
// This supports multi-byte transactions when valid is not continuously asserted.
always @(posedge clk or negedge rst_n) begin
  if (!rst_n)
    v_latch <= 1'b0;
  else begin
    if (valid && !busy)
      v_latch <= 1'b1;
    else if (scl_fall)
      v_latch <= 1'b0;
    else
      v_latch <= v_latch;
  end
end

// Capture the IBI ACK decision during the address ACK slot.
always @(posedge clk or negedge rst_n) begin
  if (!rst_n) begin
    ack_hold      <= 1'b0;
    ibi_ack_value <= 1'b1;
  end else if (state == ACK && scl_rise && ibi_active && ibi_adrs_active) begin
    ack_hold      <= 1'b1;
    // A valid Hot-Join address is ACKed; an invalid address is NACKed.
    ibi_ack_value <= (shift_reg[7:1] == 7'h02);
  end else if (ack_hold && scl_fall) begin
    ack_hold <= 1'b0;
  end
end

// Retain push-pull write parity through the ninth SCL cycle.
// ACK exits on the detected rising edge, so parity is held into WAIT and
// released on the ninth falling edge.
always @(posedge clk or negedge rst_n) begin
  if (!rst_n)
    par_hold <= 1'b0;
  else if (state == ACK && !rd_wr && push_pull)
    par_hold <= 1'b1;
  else if (scl_fall || state == STOP || state == IDLE)
    par_hold <= 1'b0;
end

// Indicate completion of the final PID byte.
always @(posedge clk or negedge rst_n) begin
  if (!rst_n)
    pid_done <= 1'b0;
  else begin
    if (state == PID_SHIFT && scl_fall &&
        bit_cnt == 0 && byte_cnt == 3'd5)
      pid_done <= 1'b1;
    else if (state == WAIT)
      pid_done <= 1'b0;
  end
end

// Capture the target address during the first received address byte.
// ibi_addr_cap_en is cleared by default and asserted for one cycle on capture.
always @(posedge clk or negedge rst_n) begin
  if (!rst_n) begin
    ibi_addr_cap_en <= 1'b0;
    ibi_addr_cap    <= 7'd0;
  end else begin
    ibi_addr_cap_en <= 1'b0;
    if (state == SHIFT && rd_wr && ibi_adrs_active &&
        bit_cnt == 3'd0 && scl_rise) begin
      ibi_addr_cap_en <= 1'b1;
      ibi_addr_cap    <= {shift_reg[6:0]};
    end
  end
end

// Sequential FSM state register.
always @(posedge clk or negedge rst_n) begin
  if (!rst_n)
    state <= IDLE;
  else
    state <= next;
end

// Next-state logic.
always @(*) begin
  if (arb_mode)
    next = WAIT;
  else begin
    case (state)
      IDLE: begin
        next = (valid && !busy) ? START : IDLE;
      end
      START: begin
        next = scl_fall ?
               ((shift_hold && rd_wr) ? PID_SHIFT : SHIFT) :
               START;
      end
      PID_SHIFT: begin
        if (bit_cnt == 0 && byte_cnt == 3'd5 && scl_fall)
          next = ACK;
        else
          next = PID_SHIFT;
      end
      SHIFT: begin
        next = ((bit_cnt == 0) && scl_fall) ? ACK : SHIFT;
      end
      ACK: begin
        next = scl_rise ? WAIT : ACK;
      end
      WAIT: begin
        if (hotjoin_req)
          next = STOP;
        else if (pid_done)
          next = STOP;
        else if (shift_hold && rd_wr)
          next = PID_SHIFT;
        else if (s_r)
          next = IDLE;
        else if (valid_adrs && ibi_active && scl_fall)
          next = STOP;
        else if (v_latch && scl_fall)
          next = SHIFT;
        else if (!v_latch && scl_fall)
          next = STOP;
        else
          next = WAIT;
      end
      STOP: begin
        next = stop_done ? IDLE : STOP;
      end
      default: begin
        next = IDLE;
      end
    endcase
  end
end

// SDA output logic for push-pull and open-drain operation.
always @(*) begin
  if (push_pull) begin
    // Push-pull mode.
    case (state)
      IDLE: begin
        {sda_oe, sda_o} = 2'b01;
      end
      START: begin
        {sda_oe, sda_o} = {s_oe, s_o};
      end
      SHIFT,
      PID_SHIFT: begin
        {sda_oe, sda_o} = rd_wr ? 2'b01 : {1'b1, shift_reg[7]};
      end
      ACK: begin
        if (!rd_wr)
          {sda_oe, sda_o} = {1'b1, parity_reg};
        else
          {sda_oe, sda_o} = {1'b1, last_byte};
      end
      WAIT: begin
        if (par_hold && !rd_wr)
          {sda_oe, sda_o} = {1'b1, parity_reg};
        else
          {sda_oe, sda_o} = 2'b01;
      end
      STOP: begin
        {sda_oe, sda_o} = {s_oe, s_o};
      end
      default: begin
        {sda_oe, sda_o} = 2'b01;
      end
    endcase
  end else begin
    // Open-drain mode. SDA is driven low when enabled and released when disabled.
    sda_o = 1'b0;
    case (state)
      IDLE: begin
        sda_oe = 1'b0;
      end
      START: begin
        {sda_oe, sda_o} = {s_oe, s_o};
      end
      SHIFT,
      PID_SHIFT: begin
        sda_oe = rd_wr ? 1'b0 : ~shift_reg[7];
      end
      ACK: begin
        if (rd_wr) begin
          if (ibi_active && ibi_adrs_active) begin
            // ACK the valid Hot-Join address or an address approved by the FSM.
            if (ibi_ack_ok || shift_reg[7:1] == 7'h02)
              sda_oe = 1'b1;
            else
              sda_oe = 1'b0;
          end else if (ibi_active && !ibi_adrs_active) begin
            // Payload T-bit slot.
            sda_oe = 1'b0;
          end else begin
            sda_oe = 1'b1;
          end
        end else begin
          // Open-drain write ACK slot belongs to the target.
          // Do not drive an ACK for address headers, I2C data, or 7E+W.
          sda_oe = 1'b0;
        end
      end
      WAIT: begin
        if (ack_hold && ibi_active) begin
          if (ibi_ack_value || ibi_ack_ok)
            sda_oe = 1'b1;
          else
            sda_oe = 1'b0;
        end else if (ibi_active && !ibi_tbit) begin
          sda_oe = 1'b1;
        end else begin
          sda_oe = 1'b0;
        end
      end
      STOP: begin
        {sda_oe, sda_o} = {s_oe, s_o};
      end
      default: begin
        {sda_oe, sda_o} = 2'b01;
      end
    endcase
  end
end

// Sequential transfer control, counters, data registers, and status flags.
always @(posedge clk or negedge rst_n) begin
  if (!rst_n) begin
    bit_cnt         <= 'b0;
    sr_latch        <= 'b0;
    shift_reg       <= 'b0;
    busy            <= 'b0;
    nack            <= 'b0;
    rx_data         <= 'b0;
    start_done      <= 'b0;
    stop_done       <= 'b0;
    s_oe            <= 'b0;
    s_o             <= 1'b1;
    shift_done      <= 1'b0;
    parity_error    <= 1'b0;
    arbitration_lost<= 1'b0;
    byte_cnt        <= 3'd0;
    parity_reg      <= 'b0;
  end else begin
    // Retain the SDA control values used by the combinational output logic.
    case (state)
      IDLE: begin
        shift_done       <= 1'b0;
        parity_error     <= 1'b0;
        arbitration_lost <= 1'b0;
        bit_cnt          <= 3'd7;
        byte_cnt         <= 3'd0;
        shift_reg        <= rd_wr ? 8'b0 : tx_data;
        if (!rd_wr)
          parity_reg <= ^tx_data;
        busy       <= valid;
        start_done <= valid ? 1'b1 : 1'b0;
        stop_done  <= 1'b0;
        if (sr_latch) begin
          s_o  <= 1'b1;
          s_oe <= 1'b1;
        end else begin
          s_o  <= 1'b1;
          s_oe <= 1'b0;
        end
      end
      START: begin
        busy <= 1'b1;
        s_o  <= sda_o;
        s_oe <= sda_oe;
        if (scl_i) begin
          s_o  <= 1'b0;
          s_oe <= 1'b1;
        end
      end
      SHIFT: begin
        busy     <= 1'b1;
        sr_latch <= 1'b0;
        if (!rd_wr && sda_oe && sda_o && !sda_i)
          arbitration_lost <= 1'b1;
        if (scl_fall)
          bit_cnt <= (bit_cnt == 0) ? 3'd7 : bit_cnt - 1'b1;
        if (rd_wr && scl_rise)
          shift_reg <= {shift_reg[6:0], sda_i};
        else if (!rd_wr && scl_fall)
          shift_reg <= {shift_reg[6:0], 1'b0};
      end
      PID_SHIFT: begin
        busy      <= 1'b1;
        shift_done <= 1'b0;
        if (rd_wr && scl_rise)
          shift_reg <= {shift_reg[6:0], sda_i};
        if (scl_fall) begin
          if (bit_cnt == 0) begin
            bit_cnt   <= 3'd7;
            rx_data   <= {shift_reg[6:0], sda_i};
            shift_reg <= 'b0;
            shift_done <= 1'b1;
            byte_cnt  <= byte_cnt + 1;
          end else begin
            bit_cnt <= bit_cnt - 1;
          end
        end
      end
      ACK: begin
        busy <= 1'b1;
        if (push_pull) begin
          if (!rd_wr && scl_rise) begin
            parity_error <= (sda_i != parity_reg);
            nack         <= 1'b0;
          end else if (rd_wr && scl_rise) begin
            rx_data      <= shift_reg;
            parity_error <= 1'b0;
          end
        end else begin
          if (!rd_wr && scl_rise)
            nack <= sda_i;
          else if (rd_wr && scl_rise) begin
            rx_data  <= shift_reg;
            ibi_tbit <= sda_i;
          end
        end
      end
      WAIT: begin
        if (scl_fall)
          nack <= 1'b0;
        bit_cnt   <= 3'd7;
        shift_reg <= rd_wr ? 8'b0 : tx_data;
        busy      <= v_latch;
        sr_latch  <= s_r ? 1'b1 : sr_latch;
        if (!rd_wr && scl_fall)
          parity_reg <= ^tx_data;
      end
      STOP: begin
        ibi_tbit   <= 1'b0;
        parity_reg <= 1'b0;
        nack       <= 1'b0;
        busy       <= 1'b0;
        s_oe       <= 1'b1;
        if (!scl_i)
          s_o <= 1'b0;
        else begin
          s_o       <= 1'b1;
          stop_done <= 1'b1;
        end
      end
      default: begin
        bit_cnt          <= bit_cnt;
        shift_reg        <= shift_reg;
        busy             <= busy;
        nack             <= nack;
        s_o              <= sda_o;
        s_oe             <= sda_oe;
        stop_done        <= 1'b0;
        start_done       <= 1'b0;
      end
    endcase
  end
end

// Assert transaction completion while waiting for another byte and no
// latched command remains pending.
assign txn_done = (state == WAIT) && !v_latch;

endmodule