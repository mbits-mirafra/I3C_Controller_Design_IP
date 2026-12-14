# I3C Controller Design IP

A synthesizable RTL implementation of an **Improved Inter-Integrated Circuit (I3C) Controller**, designed to provide a reusable digital controller IP for I3C-based communication systems.

## Overview

The I3C Controller Design IP is an RTL-based implementation of an I3C controller intended for integration into SoC and FPGA-based designs.

The design provides a hardware interface for managing I3C communication transactions, handling protocol-related control operations, and interfacing with the surrounding system.

The IP is organized into modular RTL blocks to support easier development, debugging, verification, and integration.

**Note:** This implementation targets a defined subset of I3C functionality. It should not be assumed to implement the complete MIPI I3C specification.

## Repository Structure

```text
I3C_Controller_Design_IP/
│
├── rtl/
│   └── RTL source files
│
├── doc/
│   └── Design documentation
│
├── LICENSE
└── README.md
```

## Architecture

The controller is implemented using modular RTL blocks, with individual modules responsible for different aspects of controller operation.

Refer to the documentation in the `doc/` directory for detailed information about the architecture, module interfaces, and design functionality.

## Features

The supported functionality, protocol operations, and controller capabilities are documented in the design documentation.

Refer to the feature specification for the definitive list of implemented features and limitations.

## RTL Implementation

- **HDL:** Verilog
- **RTL Style:** Modular, synthesizable RTL
- **Target Platforms:** FPGA and ASIC integration
- **Design Organization:** Hierarchical RTL modules

## Integration

The IP is intended to be integrated into a larger digital system as an I3C controller subsystem.

Before integration:

1. Review the design documentation.
2. Understand the supported protocol operations and limitations.
3. Identify the top-level module and its interface requirements.
4. Configure the RTL source file list for the target design environment.
5. Run the required simulation and synthesis checks.

## Verification

Verification information, supported test scenarios, and known limitations should be maintained alongside the design documentation.

Refer to the project documentation for the current verification status.

## Documentation

Additional design information is available in the [`doc/`](doc/) directory.

This includes:
- Design architecture
- Register descriptions
- Supported functionality
- Module-level interface details

---
