// Compute Socket v1 - Canonical Contract Constants (Layer A)
// MIT / Apache-2.0 clean interface header; zero vendor IP, zero GPL coupling.
// Intentionally unguarded so each module scope may `include it for module-local localparams.

// Identification & Sentinel Words
localparam [31:0] SOCK_MAGIC           = 32'h534F_434B; // ASCII "SOCK"
localparam [31:0] SOCK_ABI_VER         = 32'h0001_0000; // ABI v1.0
localparam [31:0] SOCK_CSR_TIMEOUT_VAL = 32'hDEAD_50C0;
localparam [31:0] SOCK_CSR_IN_RST_VAL  = 32'hDEAD_50C1;

// Standard 2 KiB Compute Socket CSR Window (BAR0 0x800..0xFFF -> local 0x000..0x7FC)
localparam [10:0] SOCK_REG_MAGIC       = 11'h000; // RO: "SOCK" (0x534F_434B)
localparam [10:0] SOCK_REG_ABI_VER     = 11'h004; // RO: 0x0001_0000
localparam [10:0] SOCK_REG_VENDOR_ID   = 11'h008; // RO: vendor ASCII / ID
localparam [10:0] SOCK_REG_KERNEL_ID   = 11'h00C; // RO: kernel ID
localparam [10:0] SOCK_REG_CAP_FLAGS   = 11'h010; // RO: capability bitmask
localparam [10:0] SOCK_REG_CLK_KHZ     = 11'h014; // RO: compute clock freq in kHz
localparam [10:0] SOCK_REG_CTRL        = 11'h018; // RW/W1P: [0]=START, [1]=ABORT, [2]=CLR_DONE
localparam [10:0] SOCK_REG_STATUS      = 11'h01C; // RO: [0]=BUSY, [1]=DONE_STICKY, [2]=ERR_STICKY
localparam [10:0] SOCK_REG_CYCLE_CNT   = 11'h020; // RO: free-running or last-run cycle counter
localparam [10:0] SOCK_REG_SCRATCH     = 11'h024; // RW: 32-bit scratchpad

// Capability Bits
localparam [31:0] SOCK_CAP_CH0         = 32'h0000_0001;
localparam [31:0] SOCK_CAP_CH1         = 32'h0000_0002;
localparam [31:0] SOCK_CAP_AXIS256     = 32'h0000_0004;
localparam [31:0] SOCK_CAP_DSP48       = 32'h0000_0008;
localparam [31:0] SOCK_CAP_SELFTEST    = 32'h0000_0010;

// Shell DDR3 Subsystem AUX Tags reserved for Compute Socket v1
localparam [3:0]  DDR_AUX_SOCK_WR      = 4'd6;
localparam [3:0]  DDR_AUX_SOCK_RD      = 4'd7;

// Shell Supervisor CSR Offsets inside BAR0 0x300..0x3FF
localparam [5:0]  SHELL_REG_SOCK_CTRL_IDX   = 6'h20; // 0x380
localparam [5:0]  SHELL_REG_SOCK_STATUS_IDX = 6'h21; // 0x384
