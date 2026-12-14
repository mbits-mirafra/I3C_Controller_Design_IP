`default_nettype none
`include "defines.vh"
// Module : I3C_TOP
// Description:
//   Top-level integration module for the I3C controller.
//
//   This module connects the CPU/register interface, command controller,
//   transmit and receive FIFOs, SDR and DAA state machines, bit engine,
//   SCL generator, device table, IBI logic, and HDR-related logic.
//
// Main functions:
//   1. Accept commands and data through the CPU/register interface.
//   2. Route command information to the appropriate protocol controller.
//   3. Route transmit and receive data through the FIFOs.
//   4. Select the active protocol controller's bit-engine signals.
//   5. Generate SCL and control the SDA output interface.
//   6. Track discovered devices and route IBI-related information.
//
// Clock and reset:
//   clk   : System clock.
//   rst_n : Asynchronous active-low reset.
//
// Notes:
//   - External signals are exposed through the SDA/SCL ports below.
//   - The presence of HDR-related logic does not, by itself, establish
//     that HDR functionality is supported or verified in a release.
//   - This formatting pass preserves the existing design structure.

module i3c_top (
  input  wire         clk,
  input  wire         rst_n,
  // CPU / Register Interface
  input  wire         wr_en,
  input  wire         rd_en,
  input  wire [6:0]   addrs,
  input  wire [31:0]  w_reg_data,
  input  wire [7:0]   w_data,
  input  wire         cmd_dc_type,

  output wire [31:0]  rd_data,
  output wire [7:0]   r_data,
  // SCL / SDA Interface
  inout  wire         scl_i,
  inout  wire         sda_i
);
  // SCL and SDA Internal Signals
  wire scl_oe;    // Enables internal SCL output driver.
  wire scl_o;     // Internally generated SCL output value.
  wire sda_oe;    // Enables internal SDA output driver.
  wire sda_o;     // Internally generated SDA output value.
  
  // Transmit FIFO Interface 
  // Data flows from register interface into TX FIFO and then to selected protocol controller.
  wire        tx_wr_en;
  wire [7:0]  tx_wdata;
  wire        tx_valid;
  wire        tx_ready1;
  wire        tx_ready2;
  wire        tx_ready;
  wire [7:0]  tx_rdata;
  wire        tx_full;
  wire        tx_empty;
  // A protocol controller can consume the TX FIFO data when it asserts its  // corresponding ready signal.
  assign tx_ready = tx_ready1 || tx_ready2;
  // Receive FIFO Interface  
  // RX data can originate from the SDR or HDR receive path.
  wire        rx_rd_en;
  wire [7:0]  rx_wdata1;
  wire [7:0]  rx_wdata2;
  wire [7:0]  rx_wdata;

  wire        rx_valid1;
  wire        rx_valid2;
  wire        rx_valid;
  wire [7:0]  rx_rdata;
  wire        rx_ready;
  wire        rx_full;
  wire        rx_empty;
  // Combine the receive-valid signals from the protocol controllers.
  assign rx_valid = rx_valid1 || rx_valid2;
  // Select valid receive data for the RX FIFO.  
  // SDR data has priority if both valid signals are asserted simultaneously.
  assign rx_wdata = rx_valid1 ? rx_wdata1 : rx_valid2 ? rx_wdata2 : 8'h00;
  // Command Controller Interface
  wire        cmd_start;
  wire [1:0]  cmd_type;
  wire        sdr_dev_type;
  wire        dev_type;
  wire [6:0]  cmd_addr;
  wire [7:0]  cmd_ccc;
  wire [7:0]  cmd_len;
  wire        cmd_dir;
  wire        cmd_mode;
  wire        cmd_dev_type;
  wire        hdr_pending;
  wire        shift_hold;
  // SDR State-Machine Status and Control
  wire        sdr_done;
  wire        sdr_busy;
  wire        sdr_error;
  wire        be_nack;
  wire [7:0]  sdr_ccc_code;
  wire [7:0]  sdr_read_len;
  wire        sdr_ccc_is_read;
  wire        sdr_has_restart;
  wire        sdr_is_ccc;
  wire        push_pull1;
  wire        start_sdr;
  wire        start_daa;
  wire        sdr_dir1;
  wire [6:0]  sdr_addr;
  wire [7:0]  sdr_len;
  wire        cmd_busy;
  wire        stop_read;
  wire        ccc_read;
  wire        s_r1;
  wire        shift_done;
  // Additional SDR and bit-engine status signals.
  wire        start_r1;
  wire        start_r2;
  wire        sdr_active;
  wire [7:0]  sdr_be_tx_data;
  wire        sdr_be_rw;
  wire        sdr_valid;
  wire        sdr_push_pull;
  wire [6:0]  sdr_addr1;
  wire        is_i3c1;
  // Dynamic Address Assignment (DAA) Interface
  wire        daa_start;
  wire        daa_error;
  wire [6:0]  dyn_addr;
  wire        daa_busy;
  wire        daa_done;
  wire [6:0]  daa_dyn_addr;
  wire [47:0] pid;
  wire [7:0]  bcr;
  wire [7:0]  dcr;
  wire        start_daa_final;
  wire        daa_be_rw;
  wire [7:0]  daa_be_tx_data;
  wire        daa_valid;
  wire        daa_push_pull;
  // Device-table write interface.  
  // The 71-bit word carries the device information assembled by the DAA FSM.
  wire        dt_en;
  wire [70:0] dt_wr_data;
  // Shared Bit-Engine Interface  
  // The SDR, DAA, and IBI paths share the bit engine. Selection logic below  
  // determines which controller supplies its transmit/control signals.
  wire        be_done1;
  wire        arb_mode1;
  wire [7:0]  be_tx_data1;
  wire [7:0]  be_rx_data;
  wire        be_start;
  wire        be_rw;
  wire        be_valid;
  wire        be_busy1;
  wire        start;
  wire        stop;
  wire        parity_error;
  wire        arbitration_lost;
  wire        last_byte;
  wire        pid_done;
  // Device-Table Lookup Interface
  wire        lookup_en;
  wire [6:0]  lookup_addr;
  wire        device_known;
  wire        rstdaa_done;
  // In-Band Interrupt (IBI) Interface
  wire        ibi_request1;
  wire        ibi_request;
  wire        ibi_valid;
  wire [6:0]  ibi_addr;
  wire [7:0]  ibi_payload;
  // Interrupt-register outputs.
  wire [7:0]  irq_payload;
  wire [6:0]  irq_addr;
  wire        irq;
  // Signals used by the IBI controller and shared bit engine.
  wire        ibi_be_valid;
  wire        ibi_be_rw;
  wire        ibi_be_done;
  reg         ibi_active;
  // Hot-Join request and status signals.
  wire        hotjoin_req;
  wire        hotjoin_request;
  wire        hotjoin_active;
  // Indicates that the protocol controller and bit engine are idle.
  wire        bus_idle;
  // HDR-Related Interface Signals  
  // These signals connect the HDR FSM and DDR engine.
  wire [1:0]  mode;
  wire        start_hdr;
  wire        hdr_valid;
  wire        hdr_rw;
  wire [15:0] hdr_tx_data;
  wire [15:0] hdr_rx_data;
  wire        hdr_done;
  wire        hdr_done1;
  wire        hdr_busy;
  wire        hdr_busy1;
  wire        hdr_active;
  wire        hdr_start_sig;
  wire        hdr_stop_sig;
  // SCL Generator Control
  wire        scl_start_sdr;
  wire        scl_stop_sdr;
  wire        push_pull_sdr;
  wire        scl_start_hdr;
  wire        scl_stop_hdr;
  wire        push_pull_hdr;
  wire        scl_start_final;
  wire        scl_stop_final;
  // SDA Output Selection
  wire        sda_o_sdr;
  wire        sda_oe_sdr;
  wire        sda_o_hdr;
  wire        sda_oe_hdr;
  // Select the SDA output and output-enable signals for the active path.
  assign sda_o  = hdr_active ? sda_o_hdr  : sda_o_sdr;
  assign sda_oe = hdr_active ? sda_oe_hdr : sda_oe_sdr;
  // SCL configuration parameter. Retained from the original design.
  parameter integer CLK_FREQ_HZ = 100_000_000;
  // Shared Bus and Protocol-Selection Logic
  // HDR is considered active during either its start phase or its busy phase.
  assign hdr_active = start_hdr | hdr_busy;
  // Select the SDR path when:  
  //   - the command is in SDR mode; or  
  //   - an HDR-mode command is pending its HDR address phase;  
  // and HDR is not currently active, the command is not DAA, the CCC code  
  // is not 8'h07, and DAA is not busy.
  assign sdr_active =
      ((cmd_mode == 1'b0) ||
      ((cmd_mode == 1'b1) && hdr_pending))
      & ~hdr_active
      & ~(cmd_type == 2'b11)
      & ~(sdr_ccc_code == 8'h07)
      & ~daa_busy;
  // Select the bit engine's push-pull control.  
  // HDR uses push-pull mode while active; otherwise the active SDR or DAA  
  // controller supplies the push-pull selection.
  assign push_pull1 = hdr_active ? 1'b1 : sdr_active ? sdr_push_pull : daa_push_pull;
  // Select the start/restart control source for the bit engine.
  assign s_r1 = hdr_active ? 1'b0 : sdr_active ? start_r1 : start_r2;
  // The bus is idle only when the SDR FSM, DAA FSM, bit engine, and HDR bit  
  // engine are all inactive.
  assign bus_idle = ~sdr_busy &&
                    ~daa_busy &&
                    ~be_busy1 &&
                    ~hdr_busy1;
  // IBI and Hot-Join Request Qualification
  // Remember an IBI request until the IBI path reports valid data or Hot-Join request is detected.
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n)
      ibi_active <= 1'b0;
    else if (ibi_request1)
      ibi_active <= 1'b1;
    else if (ibi_valid || hotjoin_req)
      ibi_active <= 1'b0;
  end
  // An IBI request is accepted here only when the requesting device is known.
  assign ibi_request = ibi_request1 & device_known;
  // A Hot-Join request is identified when a request is present and the  
  // device-table lookup does not identify a known device.
  assign hotjoin_request = hotjoin_req & ~device_known;
  // Start DAA either from the command controller or from Hot-Join detection.
  assign start_daa_final = start_daa | hotjoin_req;
  // Shared Bit-Engine Input Multiplexers
  // Select the read/write control for the shared bit engine.
  assign be_rw = ibi_active ? ibi_be_rw : sdr_active ? sdr_be_rw : daa_be_rw;
  // Select the valid signal for the shared bit engine.
  assign be_valid = ibi_active ? ibi_be_valid : sdr_active ? sdr_valid : daa_valid;
  // Select the transmit byte for the shared bit engine.  
  // DAA has priority while DAA is busy. Otherwise, select IBI data placeholder,  
  // SDR data, or DAA data according to the existing control conditions.
  assign be_tx_data1 = daa_busy   ? daa_be_tx_data : ibi_active ? 8'h00 : sdr_active ? sdr_be_tx_data : daa_be_tx_data;
  // The bit engine's transaction-complete indication is also used by the IBI path.
  assign ibi_be_done = be_done1;
  // SCL and SDA Output-Interface Assignments
  // Expose the generated SCL value when its output enable is asserted;  
  // otherwise, release the SCL signal to high impedance.
  assign scl_i = scl_oe ? scl_o : 1'bz;
  // Existing SDA line assignment retained from the original RTL.  
  // Review the top-level SDA electrical interface before changing this:  
  // sda_i is declared as an input, but is also driven by this assignment.
  assign sda_i = sda_oe ? sda_o : 1'bz;
  // The SCL generator receives start/stop requests from the active protocol  
  // path. HDR control takes priority when HDR is active.
  assign scl_start_final = hdr_active ? hdr_start_sig : start;
  assign scl_stop_final  = hdr_active ? hdr_stop_sig  : stop;
  
  // Module 1: Register Interface  
  // Provides CPU-visible register access and command/data register signals.  
  // It also receives controller status and FIFO status information.
  i3c_reg_interface x1 (
    .clk            (clk),
    .rst_n          (rst_n),
    // CPU register access.
    .wr_en          (wr_en),
    .rd_en          (rd_en),
    .addrs          (addrs),
    .w_reg_data     (w_reg_data),
    .w_data         (w_data),
    .rd_data        (rd_data),
    .r_data         (r_data),
    // TX FIFO write interface.
    .Tx_wr_en       (tx_wr_en),
    .Tx_wdata       (tx_wdata),
    // RX FIFO read interface.
    .Rx_rd_en       (rx_rd_en),
    .Rx_rdata       (rx_rdata),
    // Command and protocol status.
    .CMD_BUSY       (cmd_busy),
    .SDR_BUSY       (sdr_busy),
    .SDR_DONE       (sdr_done),
    .DAA_DONE       (daa_done),
    .DAA_BUSY       (daa_busy),
    // FIFO status.
    .Tx_FULL        (tx_full),
    .Tx_EMPTY       (tx_empty),
    .Rx_FULL        (rx_full),
    .Rx_EMPTY       (rx_empty),
    // Bit-engine and bus status.
    .SDR_BIT_DONE   (be_done1),
    .SDR_BIT_BUSY   (be_busy1),
    .BUS_IDLE       (bus_idle),
    // HDR-related status.
    .HDR_BUSY       (hdr_busy),
    .HDR_DONE       (hdr_done),
    .HDR_BIT_DONE   (hdr_done1),
    .HDR_BIT_BUSY   (hdr_busy1),
    // Interrupt and DAA address information.
    .IRQ            (irq),
    .daa_dyn_addr   (dyn_addr),
    // Command outputs.
    .cmd_dc_type    (cmd_dc_type),
    .cmd_start      (cmd_start),
    .cmd_type       (cmd_type),
    .cmd_mode       (cmd_mode),
    .cmd_addr       (cmd_addr),
    .cmd_ccc        (cmd_ccc),
    .cmd_len        (cmd_len),
    .cmd_dir        (cmd_dir),
    .cmd_dev_type   (cmd_dev_type)
  );
  // Module 2: Command Controller  
  // Decodes the programmed command and starts the relevant protocol path.  
  // It also tracks completion and busy status for command sequencing.
  i3c_cmd_ctrl x2 (
    .clk              (clk),
    .rst_n            (rst_n),
    // Command input from the register interface.
    .cmd_start        (cmd_start),
    .cmd_type         (cmd_type),
    .cmd_mode         (cmd_mode),
    .cmd_addr         (cmd_addr),
    .cmd_ccc          (cmd_ccc),
    .cmd_len          (cmd_len),
    .cmd_dir          (cmd_dir),
    // SDR command outputs.
    .start_sdr        (start_sdr),
    .sdr_addr         (sdr_addr),
    .sdr_len          (sdr_len),
    .sdr_dir          (sdr_dir1),
    .sdr_is_ccc       (sdr_is_ccc),
    .sdr_ccc_code     (sdr_ccc_code),
    .sdr_ccc_is_read  (sdr_ccc_is_read),
    .sdr_read_len     (sdr_read_len),
    .sdr_has_restart  (sdr_has_restart),
    // DAA/HDR command control.
    .start_daa        (start_daa),
    .start_hdr        (start_hdr),
    // Completion and status feedback.
    .sdr_done         (sdr_done),
    .daa_done         (daa_done),
    .hdr_done         (hdr_done),
    .cmd_busy         (cmd_busy),
    .be_done          (be_done1),
    .hdr_pending      (hdr_pending),
    .shift_hold       (shift_hold),
    .rstdaa_done      (rstdaa_done)
  );
  // Module 3: Transmit FIFO  
  // Buffers data written by the CPU until the active protocol controller consumes it.
  i3c_Tx_FIFO x3 (
    .clk            (clk),
    .rst_n          (rst_n),
    .wr_en          (tx_wr_en),
    .din             (tx_wdata),
    .rd_en           (tx_ready),
    .dout            (tx_rdata),
    .valid           (tx_valid),
    .full            (tx_full),
    .empty           (tx_empty)
  );
  // Module 4: Receive FIFO  
  // Buffers received data for subsequent CPU access.
  i3c_Rx_FIFO x4 (
    .clk            (clk),
    .rst_n          (rst_n),
    .wr_en           (rx_valid),
    .din             (rx_wdata),
    .rd_en           (rx_rd_en),
    .dout            (rx_rdata),
    .valid           (rx_ready),
    .full            (rx_full),
    .empty           (rx_empty)
  );
  // Module 5: SDR State Machine  
  // Controls SDR transfers and interfaces with the TX/RX FIFOs, bit engine and device table.
  i3c_sdr_fsm x5 (
    .clk              (clk),
    .rst_n            (rst_n),
    // Command inputs.
    .start            (start_sdr),
    .addr             (sdr_addr),
    .dir              (sdr_dir1),
    .len              (sdr_len),
    .sdr_read_len     (sdr_read_len),
    .dev_type         (cmd_dev_type),
    // TX FIFO interface.
    .tx_data          (tx_rdata),
    .tx_valid         (tx_valid),
    .tx_ready         (tx_ready1),
    // RX FIFO interface.
    .rx_data          (rx_wdata1),
    .rx_valid         (rx_valid1),
    .rx_ready         (rx_ready),
    // Bit-engine interface.
    .be_valid         (sdr_valid),
    .be_rd_wr         (sdr_be_rw),
    .be_tx_data       (sdr_be_tx_data),
    .last_byte        (last_byte),
    .be_rx_data       (be_rx_data),
    .be_busy          (be_busy1),
    .be_done          (be_done1),
    .be_nack          (be_nack),
    // SDR status and error reporting.
    .busy             (sdr_busy),
    .done             (sdr_done),
    .error            (sdr_error),
    .parity_error     (parity_error),
    .arbitration_lost (arbitration_lost),
    .sdr_has_restart  (sdr_has_restart),
    // Bus and data-path control.
    .s_r              (start_r1),
    .push_pull        (sdr_push_pull),
    .sdr_addr         (sdr_addr1),
    .dt_is_i3c        (is_i3c1),
    .dyn_addr         (dyn_addr),
    // HDR transition and command context.
    .start_hdr        (hdr_start_sig),
    .cmd_mode         (cmd_mode),
    .sdr_ccc_code     (sdr_ccc_code),
    .sdr_is_ccc       (sdr_is_ccc),
    // Additional bit-engine status.
    .pid_done         (pid_done),
    .shift_done       (shift_done)
  );
  // Module 6: Dynamic Address Assignment State Machine  
  // Performs DAA and generates device information for the device table.
  i3c_daa_fsm x6 (
    .clk            (clk),
    .rst_n          (rst_n),
    // DAA control.
    .start_daa      (start_daa_final),
    .daa_done       (daa_done),
    .start_r        (start_r2),
    .push_pull      (daa_push_pull),
    .valid          (daa_valid),
    .rd_wr          (daa_be_rw),
    .tx_data        (daa_be_tx_data),
    .arb_mode       (arb_mode1),
    // Bus sampling.
    .sda_i          (sda_i),
    .scl_i          (scl_i),
    // Shared bit-engine status.
    .busy           (be_busy1),
    .nack           (be_nack),
    .be_done        (be_done1),
    // Discovered device information.
    .pid            (pid),
    .bcr            (bcr),
    .dcr            (dcr),
    .dyn_addr       (dyn_addr),
    // Device-table write interface.
    .dt_en          (dt_en),
    .daa_busy       (daa_busy),
    .dt_wr_data     (dt_wr_data)
  );
  // Module 7: Device Table  
  // Stores device information and supports dynamic-address lookup for SDR transactions and IBI request qualification.
  i3c_device_table x7 (
    .clk           (clk),
    .rst_n         (rst_n),
    // Device-table update.
    .wr_en         (dt_en),
    .wr_data       (dt_wr_data),
    // SDR address lookup.
    .sdr_addr      (sdr_addr1),
    .is_i3c_dyn    (is_i3c1),
    .lookup_en     (lookup_en),
    .lookup_addr   (lookup_addr),
    .device_known  (device_known),
    // Reset Dynamic Address completion.
    .rstdaa_done   (rstdaa_done)
  );
  // Module 8: Bit Engine  
  // Performs bit-level transfers and reports protocol events to the higher-level state machines.
  i3c_bit_engine x8 (
    .clk              (clk),
    .rst_n            (rst_n),
    // Selected transaction controls and data.
    .valid            (be_valid),
    .rd_wr            (be_rw),
    .tx_data           (be_tx_data1),
    .rx_data           (be_rx_data),
    .arb_mode         (arb_mode1),
    .s_r              (s_r1),
    // Bus inputs and SDA output controls.
    .scl_i            (scl_i),
    .sda_i            (sda_i),
    .sda_o            (sda_o_sdr),
    .sda_oe           (sda_oe_sdr),
    // Transaction status.
    .busy             (be_busy1),
    .nack             (be_nack),
    .push_pull        (push_pull1),
    .txn_done         (be_done1),
    .start_done       (start),
    .stop_done        (stop),
    .last_byte        (last_byte),
    .parity_error     (parity_error),
    .arbitration_lost (arbitration_lost),
    // Coordination with command and protocol state machines.
    .shift_hold       (shift_hold),
    .pid_done         (pid_done),
    .shift_done       (shift_done),
    .hotjoin_req      (hotjoin_req)
  );
  // Module 9: SCL Generator  
  // Generates the SCL output using the selected start/stop controls, push-pull mode, and configured SCL frequency.
  i3c_scl_gen x9 (
    .clk          (clk),
    .rst_n        (rst_n),
    .scl_start    (scl_start_final),
    .scl_stop     (scl_stop_final),
    .push_pull    (push_pull1),
    .scl_hz_cfg   (12500000),
    .scl_o        (scl_o),
    .scl_oe       (scl_oe)
  );
  // Module 10: IBI Detector  
  // Monitors the bus for an in-band interrupt request.
  i3c_ibi_detector x10 (
    .clk          (clk),
    .rst_n        (rst_n),
    .scl          (scl_i),
    .sda          (sda_i),
    .bus_idle     (bus_idle),
    .ibi_request  (ibi_request1)
  );
  // Module 11: IBI State Machine  
  // Handles the IBI transaction path and interfaces with the shared bit engine and device-table lookup logic.
  i3c_ibi_fsm x11 (
    .clk          (clk),
    .rst_n        (rst_n),

    .ibi_request  (ibi_request1),
    // Shared bit-engine interface.
    .be_valid     (ibi_be_valid),
    .be_rd_wr     (ibi_be_rw),
    .be_rx_data   (be_rx_data),
    .be_busy      (be_busy1),
    .be_done      (be_done1),
    // IBI transaction data and status.
    .ibi_addr     (ibi_addr),
    .ibi_payload  (ibi_payload),
    .ibi_valid    (ibi_valid),
    // Device-table lookup.
    .lookup_en    (lookup_en),
    .lookup_addr  (lookup_addr),
    .device_known (device_known),
    // Hot-Join and DAA status.
    .hotjoin_req  (hotjoin_req),
    .daa_done     (daa_done)
  );
  // Module 12: IBI Registers  
  // Captures IBI address/payload information and generates interrupt outputs.
  i3c_ibi_regs x12 (
    .clk          (clk),
    .rst_n        (rst_n),
    .ibi_addr     (ibi_addr),
    .ibi_payload  (ibi_payload),
    .ibi_valid    (ibi_valid),
    .irq          (irq),
    .irq_addr     (irq_addr),
    .irq_payload  (irq_payload)
  );
  // Module 13: HDR State Machine  
  // Handles the HDR transaction-control path and provides 16-bit data transfers to/from the HDR DDR engine.  
  // rx_wdata2 is deliberately declared as 8 bits because this connection carries the HDR FSM's 8-bit receive-data output.
  i3c_hdr_fsm x13 (
    .clk          (clk),
    .rst_n        (rst_n),
    .start_hdr    (start_hdr),
    .hdr_len      (sdr_len),
    .hdr_dir      (sdr_dir1),
    // TX FIFO interface.
    .tx_data      (tx_rdata),
    .tx_valid     (tx_valid),
    .tx_ready     (tx_ready2),
    // RX FIFO interface.
    .rx_data      (rx_wdata2),
    .rx_valid     (rx_valid2),
    .rx_ready     (rx_ready),
    // HDR data-engine interface.
    .hdr_valid    (hdr_valid),
    .hdr_rw       (hdr_rw),
    .hdr_tx_data  (hdr_tx_data),
    .hdr_rx_data  (hdr_rx_data),
    .hdr_done     (hdr_done1),
    .hdr_busy     (hdr_busy1),
    // HDR bus start/stop indications.
    .hdr_start    (hdr_start_sig),
    .hdr_stop     (hdr_stop_sig),
    // State-machine status.
    .busy         (hdr_busy),
    .done         (hdr_done)
  );
  // Module 14: HDR DDR Engine  
  // Performs the HDR data transfer at the DDR bit-engine level and controls the HDR SDA output.
  i3c_hdr_ddr_engine x14 (
    .clk          (clk),
    .rst_n        (rst_n),
    // HDR transaction data/control.
    .valid        (hdr_valid),
    .rw           (hdr_rw),
    .tx_data      (hdr_tx_data),
    .rx_data      (hdr_rx_data),
    // Bus interface.
    .scl_i        (scl_i),
    .sda_i        (sda_i),
    .sda_o        (sda_o_hdr),
    .sda_oe       (sda_oe_hdr),
    // HDR start/stop indications.
    .hdr_start    (hdr_start_sig),
    .hdr_stop     (hdr_stop_sig),
    // Engine status.
    .busy         (hdr_busy1),
    .done         (hdr_done1)
  );

endmodule