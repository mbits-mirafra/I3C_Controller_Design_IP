`default_nettype none

// Module: i3c_ibi_detector
// Description:
//   Detects a potential in-band interrupt (IBI) request by monitoring SDA
//   for a falling edge while SCL is high and the bus has remained idle
//   for a sufficient number of clock cycles.
//
// Main functions:
//   1. Count consecutive clock cycles during which bus_idle is asserted.
//   2. Indicate stable idle when idle_cnt exceeds two.
//   3. Track the previous SDA value to detect a falling edge.
//   4. Generate a one-cycle ibi_request pulse when the detection conditions
//      are satisfied.
//
// Inputs:
//   clk      - System clock.
//   rst_n    - Asynchronous active-low reset for the SDA edge detector.
//   scl      - SCL input.
//   sda      - SDA input.
//   bus_idle - Indicates that the bus is idle.
//
// Output:
//   ibi_request - One-cycle pulse indicating a detected IBI request.

module i3c_ibi_detector (
  input  wire clk,
  input  wire rst_n,
  input  wire scl,
  input  wire sda,
  input  wire bus_idle,
  output reg  ibi_request
);

// Previous sampled SDA value.
reg sda_prev;
// Counts consecutive clock cycles during which bus_idle is asserted.
reg [3:0] idle_cnt;
// Idle-duration counter.
// The counter increments while bus_idle is high and resets to zero otherwise.
// This block retains the original behavior and has no reset input in its
// sensitivity list.
always @(posedge clk) begin
  if (bus_idle)
    idle_cnt <= idle_cnt + 1;
  else
    idle_cnt <= 0;
end
// The bus is considered stably idle when idle_cnt is greater than two.
wire stable_idle = (idle_cnt > 2);
// SDA edge detection and IBI request pulse generation.
// sda_prev stores the previous SDA sample. ibi_request defaults to zero
// each cycle and is asserted for one cycle when stable_idle and SCL are high
// and SDA transitions from high to low.
always @(posedge clk or negedge rst_n) begin
  if (!rst_n) begin
    sda_prev    <= 1'b1;
    ibi_request <= 1'b0;
  end else begin
    sda_prev    <= sda;
    ibi_request <= 1'b0;
    if (stable_idle && scl && sda_prev && !sda)
      ibi_request <= 1'b1;
  end
end

endmodule