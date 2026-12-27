# AMBA AHB-Lite Single-Master, Single-Slave Subsystem

A synthesizable Verilog HDL implementation of a single-master, single-slave **AMBA AHB-Lite** protocol subsystem, verified with a self-checking testbench.

## Directory Structure

```text
amba-ahb-protocol/
├── rtl/
│   ├── ahb_manager.v       # AHB-Lite Manager (behavioral/pipelined)
│   ├── ahb_manager_fsm.v   # FSM-based AHB-Lite Manager with error-cancel handling
│   ├── ahb_subordinate.v   # 1 KB SRAM Subordinate with wait-states & 2-cycle ERROR
│   └── ahb_top.v           # Top-level interconnect wiring
├── tb/
│   └── tb_ahb_top.v        # Self-checking testbench
├── docs/                   # Add block diagrams & waveform screenshots here
├── .gitignore
└── README.md
```

## Features
- **Transfer Types (`HTRANS`):** `IDLE`, `BUSY`, `NONSEQ`, and `SEQ`
- **Burst Modes (`HBURST`):** `SINGLE`, `INCR` (undefined-length), `INCR4/8/16`, and `WRAP4/8/16`
- **Transfer Sizes (`HSIZE`):** Byte (8-bit), Halfword (16-bit), and Word (32-bit) with proper byte-lane writes
- **Wait States:** Configurable `WAIT_CYCLES` parameter in `ahb_subordinate`
- **Error Handling:** 2-cycle `HRESP`/`HREADYOUT` ERROR response for out-of-bounds accesses (`>= 0x400`)

## Simulation (Icarus Verilog)

```bash
iverilog -o sim.out rtl/ahb_manager.v rtl/ahb_subordinate.v rtl/ahb_top.v tb/tb_ahb_top.v
vvp sim.out
gtkwave tb_ahb_top.vcd
```

## Testbench Coverage
1. Single word read/write transactions
2. Byte and halfword sub-word lane writes
3. `INCR4` burst with mid-burst `BUSY` cycle
4. `WRAP4` burst boundary wrapping (`0x48 -> 0x4C -> 0x40 -> 0x44`)
5. Undefined-length `INCR` burst (3 beats)
6. Out-of-bounds address triggering 2-cycle `ERROR` response
