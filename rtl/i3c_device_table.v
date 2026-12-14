`default_nettype none

// Module: i3c_device_table
// Description:
//   Stores device information collected during Dynamic Address Assignment
//   (DAA) and provides combinational lookups for SDR address classification
//   and device-presence checks.
//
//   Each memory entry stores D_WIDTH bits of device information. The default
//   configuration uses 71 bits for the PID, BCR, DCR, and dynamic address.
//   Entries are written sequentially using an internal index.
//
// Main functions:
//   1. Store device information when wr_en is asserted.
//   2. Clear all entries and reset the write index on reset.
//   3. Clear all entries when rstdaa_done is asserted.
//   4. Identify whether an SDR address matches a stored device entry.
//   5. Report whether a requested lookup address is present in the table.
//
// Parameters:
//   A_WIDTH - Width of the memory index.
//   D_WIDTH - Width of each stored device-information entry.

module i3c_device_table #(
  parameter A_WIDTH = 7,
  parameter D_WIDTH = 71  // {PID[47:0], BCR[7:0], DCR[7:0], DYN_ADDR[6:0]}
)(
  input  wire               clk,
  input  wire               rst_n,
  input  wire               wr_en,
  input  wire [D_WIDTH-1:0] wr_data,
  input  wire [6:0]         sdr_addr,
  output reg                is_i3c_dyn,
  input  wire               lookup_en,
  input  wire [6:0]         lookup_addr,
  output reg                device_known,
  input  wire               rstdaa_done
);
// Device-information storage.
// The number of entries is determined by the address-index width.
reg [D_WIDTH-1:0] mem [0:(1<<A_WIDTH)-1];
// Index of the memory location used for the next write.
reg [A_WIDTH-1:0] idx;
// Loop variable used when clearing and searching the memory.
integer i;
// Sequential memory write and clear logic.
// The memory is cleared asynchronously when rst_n is deasserted.
// An RSTDAA completion event also clears the memory and resets the index.
// Otherwise, each accepted write stores wr_data at the current index and
// advances the index by one.
always @(posedge clk or negedge rst_n) begin
  if (!rst_n) begin
    idx <= 0;
    // Initialize every device-table entry.
    for (i = 0; i < (1<<A_WIDTH); i = i + 1)
      mem[i] <= {D_WIDTH{1'b0}};
  end else if (rstdaa_done) begin
    // Clear the table when the RSTDAA completion signal is asserted.
    idx <= 0;
    for (i = 0; i < (1<<A_WIDTH); i = i + 1)
      mem[i] <= {D_WIDTH{1'b0}};
  end else begin
    // Store a new device entry and advance the write index.
    if (wr_en) begin
      mem[idx] <= wr_data;
      idx      <= idx + 1'b1;
    end
  end
end
// Dynamic-address classification.
// Scan the stored entries and assert is_i3c_dyn when a nonzero entry has
// a matching seven-bit address in its least significant bits.
always @(*) begin
  is_i3c_dyn = 1'b0;
  for (i = 0; i < (1<<A_WIDTH); i = i + 1) begin
    if ((mem[i] != 0) && (mem[i][6:0] == sdr_addr))
      is_i3c_dyn = 1'b1;
  end
end
// Device lookup.
// The lookup is enabled only when lookup_en is asserted. If any nonzero
// memory entry contains an address matching lookup_addr, device_known
// is asserted.
always @(*) begin
  device_known = 1'b0;
  if (lookup_en) begin
    for (i = 0; i < (1<<A_WIDTH); i = i + 1) begin
      if ((mem[i] != 0) && (mem[i][6:0] == lookup_addr))
        device_known = 1'b1;
    end
  end
end

endmodule