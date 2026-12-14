`default_nettype none

// Module: i3c_daa_fsm
// Description:
//   Controls the Dynamic Address Assignment (DAA) procedure for the
//   I3C controller.
//
//   The FSM coordinates the broadcast address phases, ENTDAA command,
//   repeated START generation, target arbitration, dynamic-address
//   assignment, and device-table write operations.
//
// Main functions:
//   1. Initiate DAA when start_daa is asserted.
//   2. Send the broadcast address with the write direction.
//   3. Send the ENTDAA command.
//   4. Generate a repeated START and send the broadcast address with
//      the read direction.
//   5. Sample arbitration bits from SDA on detected SCL rising edges.
//   6. Extract PID, BCR, and DCR from the captured arbitration data.
//   7. Transmit the assigned dynamic address with its parity bit.
//   8. Generate device-table write data and the write-enable pulse.
//   9. Signal DAA completion when the procedure terminates.

module i3c_daa_fsm (
  input  wire         clk,
  input  wire         rst_n,
  input  wire         start_daa,  // Start request from the command FSM
  output reg          daa_done,   // Indicates DAA completion
  output reg          start_r,    // Repeated-START request to the bit engine
  output reg          push_pull,  // Open-drain/push-pull control
  // Bit engine interface
  output reg          valid,      // Request a bit-engine operation
  output reg          rd_wr,      // 1 = read, 0 = write
  output reg  [7:0]   tx_data,    // Byte sent to the bit engine
  output reg          arb_mode,   // Arbitration mode control
  input  wire         sda_i,      // Sampled SDA bus value
  input  wire         scl_i,      // Sampled SCL bus value
  input  wire         busy,       // Bit-engine busy indication
  input  wire         nack,       // Bit-engine NACK indication
  input  wire         be_done,    // Bit-engine transaction completion
  output reg          daa_busy,   // Indicates that DAA is active
  // Device-table interface
  output reg  [47:0]  pid,        // Captured target PID
  output reg  [7:0]   bcr,        // Captured Bus Characteristics Register
  output reg  [7:0]   dcr,        // Captured Device Characteristics Register
  output reg  [6:0]   dyn_addr,   // Dynamic-address allocation value
  output reg          dt_en,      // Device-table write enable
  output reg  [70:0]  dt_wr_data  // Device-table write data
);
// State encoding for the DAA controller.
localparam [4:0]
  IDLE        = 5'd0, // Wait for a DAA request
  SEND_7E_W   = 5'd1, // Send broadcast address 0x7E with write direction
  SEND_ENTDAA = 5'd2, // Send the ENTDAA command
  REP_START   = 5'd3, // Request a repeated START
  SEND_7E_R   = 5'd4, // Send broadcast address 0x7E with read direction
  ARB_BITS    = 5'd5, // Capture PID, BCR, and DCR arbitration bits
  ASSIGN      = 5'd6, // Send and record the dynamic address
  LOOP        = 5'd7, // Continue DAA or terminate
  STOP        = 5'd8; // Finish the DAA procedure
// Current and next FSM states.
reg [4:0] state;
reg [4:0] next;
// Number of arbitration bits remaining to be sampled.
reg [6:0] bit_cnt;
// Shift register used to capture arbitration data.
reg [63:0] arb_shift;
// Odd/even parity calculation for the dynamic address, as implemented.
wire parity = ~^dyn_addr;

// SCL synchronizing registers used to detect bus-clock edges.
reg scl_q;
reg scl_qq;
// Detect an SCL rising edge from the registered SCL samples.
wire scl_rise = (scl_q == 1'b1) && (scl_qq == 1'b0);
// Detect an SCL falling edge from the registered SCL samples.
wire scl_fall = (scl_q == 1'b0) && (scl_qq == 1'b1);
// Sample SCL and retain the previous registered value for edge detection.
always @(posedge clk or negedge rst_n) begin
  if (!rst_n) begin
    scl_q  <= 1'b1;
    scl_qq <= 1'b1;
  end else begin
    scl_q  <= scl_i;
    scl_qq <= scl_q;
  end
end

// State register with asynchronous active-low reset.
always @(posedge clk or negedge rst_n) begin
  if (!rst_n)
    state <= IDLE;
  else
    state <= next;
end
// Next-state logic.
// Transitions depend on the current state, bit-engine completion,
// NACK status, repeated-START control, and the arbitration bit count.
always @* begin
  case (state)
    IDLE        : next = start_daa          ? SEND_7E_W : IDLE;
    SEND_7E_W   : next = be_done && !busy   ? nack      ? STOP : SEND_ENTDAA : SEND_7E_W;
    SEND_ENTDAA : next = be_done && !busy   ? nack      ? STOP : REP_START   : SEND_ENTDAA;
    REP_START   : next = !busy && start_r   ? SEND_7E_R : REP_START;
    SEND_7E_R   : next = be_done            ? nack      ? STOP : ARB_BITS    : SEND_7E_R;
    ARB_BITS    : next = (bit_cnt == 7'd0)  ? ASSIGN    : ARB_BITS;
    ASSIGN      : next = be_done && !busy   ? LOOP      : ASSIGN;
    LOOP        : next = nack               ? STOP      : REP_START;
    STOP        : next = IDLE;
    default     : next = IDLE;
  endcase
end
// Registered output and data-path logic.
// Control outputs are assigned according to the current FSM state.
// The arbitration shift register captures SDA on detected SCL rising
// edges, while the ASSIGN state prepares the device information,
// assigned address, and device-table write data.
always @(posedge clk or negedge rst_n) begin
  if (!rst_n) begin
    // Reset bit-engine controls.
    valid      <= 'b0;
    rd_wr      <= 'b0;
    tx_data    <= 'b0;
    arb_mode   <= 'b0;
    // Reset arbitration capture state.
    bit_cnt    <= 7'd64;
    arb_shift  <= 'b0;
    // Reset captured device information.
    pid        <= 'b0;
    bcr        <= 'b0;
    dcr        <= 'b0;
    // Initialize the dynamic-address allocation value.
    dyn_addr   <= 7'h08;
    // Reset DAA control outputs.
    daa_done   <= 'b0;
    start_r    <= 'b0;
    push_pull  <= 'b0;
    // Reset device-table write controls.
    dt_en      <= 'b0;
    dt_wr_data <= 'b0;
  end else begin
    // Default pulse-style outputs to inactive.
    valid    <= 1'b0;
    start_r  <= 1'b0;
    daa_done <= 1'b0;
    dt_en    <= 1'b0;
    // Indicate whether the FSM is outside its idle state.
    daa_busy <= (state != IDLE);
    case (state)
      // Send the broadcast address 0x7E with write direction.
      SEND_7E_W: begin
        push_pull <= 1'b0;
        // Request the bit-engine operation.
        valid   <= 1'b1;
        rd_wr   <= 1'b0;
        tx_data <= {7'h7E, 1'b0};
      end
      // Send the ENTDAA command to begin dynamic-address assignment.
      SEND_ENTDAA: begin
        push_pull <= 1'b1;
        valid     <= !busy && !be_done ? 1'b1 : 1'b0;
        rd_wr     <= 1'b0;
        tx_data   <= 8'h07;
      end
      // Request a repeated START through the bit engine.
      REP_START: begin
        start_r <= 1'b1;
      end
      // Send the broadcast address 0x7E with read direction.
      // Arbitration mode is disabled while the address is transmitted.
      SEND_7E_R: begin
        push_pull <= 1'b1;
        valid     <= !busy && !be_done ? 1'b1 : 1'b0;
        rd_wr     <= 1'b0;
        tx_data   <= {7'h7E, 1'b1};
        arb_mode  <= 1'b0;
      end
      // Capture arbitration data from SDA on each detected SCL rising edge.
      // Shift the sampled bit into the least significant end of arb_shift
      // and decrement the number of remaining bits.
      ARB_BITS: begin
        push_pull <= 1'b1;
        arb_mode  <= 1'b1;
        if (scl_rise) begin
          arb_shift <= {arb_shift[62:0], sda_i};
          bit_cnt   <= bit_cnt - 1;
        end
      end
      // Extract the target information and transmit the assigned address.
      // The parity bit is appended to the seven-bit dynamic address.
      // Device-table write data is prepared from the captured arbitration
      // information and the current SDA and dynamic-address values.
      ASSIGN: begin
        arb_mode <= 1'b0;
        pid <= arb_shift[63:16];
        bcr <= arb_shift[15:8];
        dcr <= arb_shift[7:0];
        valid   <= !busy ? 1 : 0;
        rd_wr   <= 1'b0;
        tx_data <= {dyn_addr, parity};
        dt_wr_data <= {
          arb_shift[62:16],
          arb_shift[15:8],
          arb_shift[7:0],
          sda_i,
          dyn_addr
        };
        // Reload the arbitration bit count for the next target.
        bit_cnt <= 7'd64;
      end
      // Enable the device-table write and update the address allocator.
      // DAA completion is asserted when NACK is observed.
      LOOP: begin
        dt_en <= 1'b1;
        if (nack)
          daa_done <= 1'b1;
        dyn_addr <= dyn_addr + 1;
      end
      // Terminate DAA and signal completion.
      STOP: begin
        valid    <= 1'b0;
        daa_done <= 1'b1;
      end
    endcase
  end
end

endmodule