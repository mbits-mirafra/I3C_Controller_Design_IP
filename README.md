# I3C Controller Design IP

**A Modular RTL Implementation of an I3C Controller**

## Overview

The I3C Controller Design IP is a synthesizable RTL implementation of a **single-master Improved Inter-Integrated Circuit (I3C) controller**, designed for integration into FPGA and ASIC-based systems.

The controller provides host-controlled I3C communication through a register interface and supports SDR (Single Data Rate) transactions, Dynamic Address Assignment (DAA), Common Command Codes (CCC), and basic In-Band Interrupt (IBI) handling.

The design follows a modular architecture, separating command control, protocol sequencing, data buffering, and bit-level bus operations into dedicated RTL modules.

This release implements a defined subset of I3C functionality. It is not a complete implementation of the MIPI I3C specification.

## Key Features

- **SDR Transactions**
  - Private write transactions.
  - Private read transactions.
  - Address ACK/NACK detection and handling.
  - Repeated START and STOP conditions.
  - Data parity generation.

- **Dynamic Address Assignment (DAA)**
  - Dynamic address allocation.
  - Multiple target address assignment.
  - Device information storage.
  - Device table for dynamic address lookup.

- **Common Command Codes (CCC)**
  - Basic CCC command handling.
  - ENTDAA support.
  - Partial CCC implementation.

- **In-Band Interrupts (IBI)**
  - Basic IBI request detection and processing.
  - IBI ACK/NACK handling.
  - Hot-Join detection and processing.

- **Data Management**
  - Dedicated TX and RX FIFOs.
  - Host-accessible transmit and receive data registers.

- **Controller Architecture**
  - Modular FSM-based implementation.
  - Dedicated bit engine for bus-level operations.
  - Programmable command and status registers.
  - Synchronous internal logic with active-low asynchronous reset.

## Architecture

The controller is organized into functional RTL blocks, each responsible for a specific part of the communication process.

### Block-Level Description

| Module | Description |
|---|---|
| `I3C_TOP` | Top-level integration of the controller |
| `i3c_reg_interface` | Host-accessible register interface |
| `i3c_cmd_ctrl` | Command decoding and transaction coordination |
| `i3c_sdr_fsm` | SDR transaction sequencing |
| `i3c_daa_fsm` | Dynamic Address Assignment |
| `i3c_device_table` | Device information and dynamic address storage |
| `i3c_bit_engine` | Bit-level bus signalling and sampling |
| `i3c_scl_gen` | SCL timing and generation |
| `i3c_Tx_FIFO` | Transmit data buffering |
| `i3c_Rx_FIFO` | Receive data buffering |
| `i3c_ibi_detector` | IBI request detection |
| `i3c_ibi_fsm` | IBI and Hot-Join processing |
| `i3c_ibi_regs` | IBI-related status and data registers |

The repository also contains HDR-related RTL modules, which are excluded from the supported functionality of this release.

### Controller Operation

The controller follows a host-driven transaction model:

1. The host configures the controller through the register interface.
2. The command controller decodes the requested operation.
3. The appropriate protocol FSM is activated.
4. The SDR FSM or DAA FSM manages the transaction sequence.
5. The bit engine performs the required SDA/SCL signalling.
6. Transmit and receive FIFOs manage transaction data.
7. Completion and status information are made available to the host.

## Supported Functionality

The following table summarizes the functionality covered by this release.

| Feature | Support | Verification Status |
|---|---|---|
| SDR Private Write | Yes | Verified |
| SDR Private Read | Yes | Verified |
| Address ACK/NACK Handling | Yes | Verified |
| TX/RX Data FIFOs | Yes | Verified |
| Data Parity Generation | Yes | Verified |
| Dynamic Address Assignment | Yes | Verified |
| Multiple Target DAA | Yes | Verified |
| DAA-to-SDR Address Handoff | Yes | Verified |
| Common Command Codes | Partial | Limited |
| In-Band Interrupts | Basic | Verified |
| Hot-Join | Yes | Verified |
| HDR-DDR | No | Not supported |
| Multi-Master Arbitration | No | Not supported |

Verification status refers to the documented release testing and should not be interpreted as exhaustive compliance certification.

## Register Interface

The controller provides a host-accessible register interface for configuration, command issuance, data transfers, and status monitoring.

The documented register set includes:

| Register | Offset | Description |
|---|---|---|
| `REG_STATUS` | `0x008` | Controller and transaction status |
| `REG_CTRL` | `0x00C` | Command and transaction configuration |
| `REG_WDATAB` | `0x030` | Transmit data |
| `REG_RDATAB` | `0x040` | Receive data |
| `REG_DYNADDR` | `0x064` | Dynamic address register |

The control register supports selection of the following command types:

- Private Write
- Private Read
- CCC Commands
- DAA Initiation

The status register provides information about command execution, SDR activity, DAA status, FIFO conditions, bit-engine activity, and interrupt status.

For complete register definitions, field descriptions, and access permissions, refer to the register specification in the `doc/` directory.

**Note:** The register specification contains some field-width inconsistencies. Consult the release RTL and validated register definitions before using it as a software programming reference.

## Transaction Flow

### SDR Private Write

1. The host loads transmit data into the TX FIFO.
2. The host programs the target address and transfer parameters.
3. The command controller initiates the SDR transaction.
4. The SDR FSM generates the address phase.
5. The target ACK/NACK response is sampled.
6. On ACK, data bytes are transmitted through the bit engine.
7. Parity and transaction termination are handled.
8. The controller generates STOP and reports completion.

### SDR Private Read

1. The host programs the target address and transfer parameters.
2. The command controller initiates the SDR read transaction.
3. The SDR FSM generates the address phase with the read direction.
4. The target ACK/NACK response is sampled.
5. The bit engine captures incoming data.
6. Received data is stored in the RX FIFO.
7. The controller terminates the transaction and reports completion.
8. The host retrieves received data through the receive data register.

### Dynamic Address Assignment

The DAA controller manages dynamic address allocation for connected targets.

The documented sequence includes:

1. DAA initiation through the host control interface.
2. Broadcast address and ENTDAA command transmission.
3. Repeated START and target identification data reception.
4. Dynamic address assignment.
5. Device table update.
6. Address allocation for subsequent targets.
7. DAA termination when no additional unaddressed target responds.

The device table retains assigned device addresses for subsequent controller transactions.

## Clocking and Reset

- The internal controller logic operates using a single system clock domain.
- SCL and SDA signals are synchronized into the internal clock domain.
- The design uses an asynchronous, active-low reset (`rst_n`).
- Clock stretching is not supported in this release.

## Repository Structure

```text
I3C_Controller_Design_IP/
│
├── rtl/
│   └── RTL source files
│
├── doc/
│   ├── i3c_controller_spec_v2.md
│   └── register_file.md
│
├── LICENSE
└── README.md
```

Refer to the repository for the current source-file organization and available documentation.

## Getting Started

Clone the repository:

```bash
git clone https://github.com/mbits-mirafra/I3C_Controller_Design_IP.git
```

Navigate to the project directory:

```bash
cd I3C_Controller_Design_IP
```

The RTL source files are available in the `rtl/` directory.

Review the documentation in `doc/` before integrating the controller into a larger design.

Simulation and synthesis should be performed using the appropriate source files and constraints for the target design environment.

## Limitations and Future Scope

The following functionality is outside the scope of this release:

- **HDR Modes:** HDR-DDR functionality is not supported. Existing HDR-related RTL is unverified and excluded from the supported feature set.
- **Multi-Master Operation:** Bus arbitration and multi-master collision detection are not implemented.
- **Advanced CCC Operations:** Only a subset of CCC functionality is implemented and tested. Multi-byte CCC transfers remain unverified.
- **Clock Stretching:** Target-controlled SCL stretching is not supported.
- **Error Recovery:** Automatic retries and comprehensive bus recovery mechanisms are not implemented.
- **Advanced IBI Handling:** The implementation provides basic IBI handling rather than comprehensive support for all IBI scenarios.

These limitations should be considered when integrating the IP into a system.

## Documentation

Additional project documentation is available in the `doc/` directory:

- **Controller Specification:** Architecture, functionality, and implementation details.
- **Register Specification:** Register addresses, field definitions, and access permissions.
---
