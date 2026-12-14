`default_nettype none

// Module: i3c_Tx_FIFO
// Description:
//   Synchronous write/read FIFO used to buffer transmit data for the I3C
//   controller.
//
//   The FIFO stores WIDTH-bit data words in a memory array with DEPTH entries.
//   Independent write and read pointers track the next memory locations for
//   write and read operations. An additional pointer bit distinguishes full
//   and empty conditions when the pointers wrap around.
//
// Parameters:
//   WIDTH      - Width of each FIFO data word.
//   DEPTH      - Number of entries in the FIFO memory.
//   ADDR_BITS  - Number of address bits used to index the FIFO memory.
//
// Inputs:
//   clk        - FIFO clock.
//   rst_n      - Asynchronous active-low reset.
//   wr_en      - Write request; accepted only when the FIFO is not full.
//   din        - Data word to be written into the FIFO.
//   rd_en      - Read request; accepted only when the FIFO is not empty.
//
// Outputs:
//   dout       - Data word returned by an accepted read operation.
//   valid      - Asserted when the FIFO is not empty.
//   full       - Asserted when the FIFO cannot accept another write.
//   empty      - Asserted when the FIFO contains no unread entries.
//
// Operation:
//   - A write stores din at the current write-pointer address and advances
//     the write pointer when wr_en is asserted and full is deasserted.
//   - A read loads dout from the current read-pointer address and advances
//     the read pointer when rd_en is asserted and empty is deasserted.
//   - Both pointers are reset to zero by rst_n.
//   - Memory and dout are also cleared during reset.
//
// Reset behavior:
//   The asynchronous active-low reset clears the memory array, both pointers,
//   and the output register.

module i3c_Tx_FIFO #(
  parameter WIDTH     = 8,
  parameter DEPTH     = 16,
  parameter ADDR_BITS = 4
)(
  input  wire             clk,
  input  wire             rst_n,
  input  wire             wr_en,
  input  wire [WIDTH-1:0] din,
  input  wire             rd_en,
  output reg  [WIDTH-1:0] dout,
  output wire             valid,
  output wire             full,
  output wire             empty
);
// FIFO storage array.
reg [WIDTH-1:0] mem [0:DEPTH-1];
// Pointers include one extra bit beyond the memory address width.
// The additional bit is used to distinguish full from empty after wraparound.
reg [ADDR_BITS:0] wr_ptr;
reg [ADDR_BITS:0] rd_ptr;
// The FIFO is empty when both pointers match, including their wrap bits.
assign empty = (wr_ptr == rd_ptr);
// The FIFO is full when the address portions match but the wrap bits differ.
assign full = (wr_ptr[ADDR_BITS] != rd_ptr[ADDR_BITS]) &&
              (wr_ptr[ADDR_BITS-1:0] == rd_ptr[ADDR_BITS-1:0]);
// Data is available for reading whenever the FIFO is not empty.
assign valid = !empty;
// Loop variable used to clear all memory entries during reset.
integer i;
// FIFO memory access and pointer management.
always @(posedge clk or negedge rst_n) begin
  if (!rst_n) begin
    // Clear all FIFO memory locations.
    for (i = 0; i < DEPTH; i = i + 1)
      mem[i] <= 0;
    // Reset the write and read pointers.
    wr_ptr <= 0;
    rd_ptr <= 0;
    // Clear the registered read-data output.
    dout <= 0;
  end else begin
    // Accept a write only when the FIFO is not full.
    if (wr_en && !full) begin
      mem[wr_ptr[ADDR_BITS-1:0]] <= din;
      wr_ptr <= wr_ptr + 1'b1;
    end
    // Accept a read only when the FIFO is not empty.
    // The selected memory word is registered on the rising clock edge.
    if (rd_en && !empty) begin
      dout   <= mem[rd_ptr[ADDR_BITS-1:0]];
      rd_ptr <= rd_ptr + 1'b1;
    end
  end
end

endmodule