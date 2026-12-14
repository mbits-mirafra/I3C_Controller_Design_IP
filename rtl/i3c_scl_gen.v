`default_nettype none

// Module: i3c_scl_gen
// Description:
//   Generates the SCL clock for the I3C controller using a programmable
//   clock divider. Supports push-pull and open-drain SCL output modes.
//
// Main functions:
//   1. Generate SCL using a configurable frequency.
//   2. Use DEFAULT_SCL_HZ when the requested frequency is zero.
//   3. Clamp the requested frequency between MIN_SCL_HZ and MAX_SCL_HZ.
//   4. Generate SCL by toggling the registered clock phase after each
//      calculated half-period.
//   5. Handle START/STOP handshaking through scl_start and scl_stop.
//   6. Hold SCL high during IDLE and STOP states.
//   7. Track a bus-idle interval before returning from STOP to IDLE.
//
// Parameters:
//   CLK_FREQ_HZ    - Input clock frequency in Hz.
//   DEFAULT_SCL_HZ - Default SCL frequency when scl_hz_cfg is zero.
//   MIN_SCL_HZ     - Minimum permitted SCL frequency.
//   MAX_SCL_HZ     - Maximum permitted SCL frequency.

module i3c_scl_gen #(
  parameter integer CLK_FREQ_HZ    = 100_000_000, // Input clock frequency.
  parameter integer DEFAULT_SCL_HZ = 1_000_000,  // Default SCL frequency.
  parameter integer MIN_SCL_HZ     = 1_000_000,  // Minimum SCL frequency.
  parameter integer MAX_SCL_HZ     = 12_500_000  // Maximum SDR SCL frequency.
) (
  input  wire        clk,
  input  wire        rst_n,        // Asynchronous active-low reset.
  // START/STOP handshake from the SDR FSM.
  input  wire        scl_start,    // Enable continuous SCL generation.
  input  wire        scl_stop,     // Request SCL to remain high.
  input  wire        push_pull,    // 1: push-pull; 0: open-drain.
  input  wire [31:0] scl_hz_cfg,   // Requested SCL frequency; zero selects default.
  // PHY interface. Both outputs are combinationally assigned from state.
  output reg         scl_o,        // SCL drive value when scl_oe is asserted.
  output reg         scl_oe        // 1: drive SCL; 0: release SCL.
);

// FSM state encoding.
// The state values use a Gray-code-like encoding.
localparam [1:0]
  IDLE = 2'b00,
  RUN  = 2'b01,
  STOP = 2'b11;
// FSM registers.
reg [1:0] state, next;

// Clock-divider signals.
// half_period represents the number of input-clock cycles in a half-period.
reg [31:0] half_period;    // Registered half-period in input-clock cycles.
reg [31:0] half_period_n;  // Combinational next half-period value.
reg [31:0] count;          // Counter for the current half-period.
reg        scl_phase;      // SCL phase: 1 = high, 0 = low.

// Bus-idle timing signals.
reg       bus_idle;        // Indicates completion of the STOP-state idle timer.
reg [7:0] bus_idle_cnt;    // Counter for the bus-idle interval.

// Intermediate variables used to calculate the requested divider.
integer req_hz = 0;
integer tmp = 0;

// Calculate the next half-period.
// Formula:
//   N = CLK_FREQ_HZ / (2 * req_hz)
// The requested frequency defaults to DEFAULT_SCL_HZ when zero and is then
// clamped to the configured minimum and maximum limits.
always @(*) begin
  half_period_n = 32'd1;
  req_hz = (scl_hz_cfg == 32'd0) ? DEFAULT_SCL_HZ : scl_hz_cfg;
  if (req_hz < MIN_SCL_HZ)
    req_hz = MIN_SCL_HZ;
  if (req_hz > MAX_SCL_HZ)
    req_hz = MAX_SCL_HZ;
  tmp = CLK_FREQ_HZ / (2 * req_hz);
  if (tmp < 1)
    tmp = 1;
  half_period_n = tmp;
end

// Sequential FSM state register.
always @(posedge clk or negedge rst_n) begin
  if (!rst_n)
    state <= IDLE;
  else
    state <= next;
end

// FSM next-state logic.
always @ * begin
  case (state)
    IDLE   : next = scl_start ? RUN  : IDLE;
    RUN    : next = scl_stop  ? STOP : RUN;
    STOP   : next = bus_idle  ? IDLE : STOP;
    default: next = IDLE;
  endcase
end
// SCL output logic.
// In IDLE and STOP, SCL is driven high. In RUN, the output behavior depends
// on the selected push-pull or open-drain mode.
always @(*) begin
  case (state)
    IDLE: begin
      {scl_o, scl_oe} = 2'b10;
    end
    RUN: begin
      if (push_pull) begin
        scl_oe = 1'b1;
        scl_o  = scl_phase;
      end else begin
        scl_oe = scl_phase ? 1'b0 : 1'b1;
        scl_o  = 1'b0;
      end
    end
    STOP: begin
      {scl_o, scl_oe} = 2'b10;
    end
  endcase
end

// Clock-divider and bus-idle counter logic.
always @(posedge clk or negedge rst_n) begin
  if (!rst_n) begin
    half_period  <= 'd0;
    count        <= 'd0;
    scl_phase    <= 'b1;
    bus_idle     <= 'b0;
    bus_idle_cnt <= 8'b0;
  end else begin
    case (state)
      IDLE: begin
      end
      RUN: begin
        // Update the registered half-period from the calculated value.
        half_period <= half_period_n;
        // Toggle SCL phase when the current half-period count is reached.
        if (count == half_period - 1) begin
          count     <= 32'd0;
          scl_phase <= ~scl_phase;
        end else begin
          count <= count + 1;
        end
      end
      STOP: begin
        // Count the bus-idle interval before allowing a return to IDLE.
        if (bus_idle_cnt < 19) begin
          bus_idle_cnt <= bus_idle_cnt + 1;
          bus_idle     <= 1'b0;
        end else begin
          bus_idle     <= 1'b1;
          bus_idle_cnt <= 8'b0;
        end
      end
      default: begin
        half_period  <= 'd0;
        count        <= 'd0;
        scl_phase    <= 'b1;
        bus_idle     <= 'b0;
        bus_idle_cnt <= 8'b0;
      end
    endcase
  end
end

endmodule