`default_nettype none

// Module: i3c_ibi_regs
// Description:
//   Stores IBI address and payload information when a valid IBI event is
//   received. Generates an interrupt request to indicate that new IBI
//   information is available.
//
// Main functions:
//   1. Capture the IBI address and payload when ibi_valid is asserted.
//   2. Assert irq for one clock cycle when ibi_valid is asserted.
//   3. Retain the captured address and payload until the next valid IBI
//      event or reset.

module i3c_ibi_regs (
  input wire       clk,
  input wire       rst_n,
  // IBI input information.
  input wire       ibi_valid,
  input wire [6:0] ibi_addr,
  input wire [7:0] ibi_payload,
  // Interrupt outputs and captured IBI information.
  output reg       irq,
  output reg [6:0] irq_addr,
  output reg [7:0] irq_payload
);

// Capture IBI information and generate the interrupt pulse.
// On reset, clear the interrupt and captured information.
// When ibi_valid is asserted, capture the address and payload and assert irq.
// Otherwise, clear irq while retaining the previously captured address
// and payload.
always @(posedge clk or negedge rst_n) begin
  if (!rst_n) begin
    irq         <= 1'b0;
    irq_addr    <= 7'd0;
    irq_payload <= 8'd0;
  end else begin
    if (ibi_valid) begin
      irq         <= 1'b1;
      irq_addr    <= ibi_addr;
      irq_payload <= ibi_payload;
    end else begin
      irq <= 1'b0;
    end
  end
end

endmodule