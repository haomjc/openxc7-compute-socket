// Compute Socket v2 - Multi-Kernel Concurrent Fabric Constants (Layer A)
// Clean MIT / Apache-2.0 header; intentionally unguarded for module-local inclusion.

localparam [31:0] SOCK_V2_MAGIC          = 32'h534F_434B; // "SOCK"
localparam [31:0] SOCK_V2_ABI_VER        = 32'h0002_0000; // ABI v2.0
localparam [31:0] SOCK_V2_VENDOR_ID      = 32'h4F50_454E; // "OPEN"
localparam [31:0] SOCK_V2_KERNEL_ID      = 32'h0002_FFFF; // Multi-slot meta-kernel
localparam [31:0] SOCK_V2_SCRATCH_RST    = 32'h534F_4332; // "SOC2"

// Fabric Directory & Router CSR Offsets (local 0x000..0x0FF -> BAR0 0x800..0x8FF)
localparam [7:0]  SV2_REG_MAGIC          = 8'h00; // RO
localparam [7:0]  SV2_REG_ABI_VER        = 8'h04; // RO
localparam [7:0]  SV2_REG_VENDOR_ID      = 8'h08; // RO
localparam [7:0]  SV2_REG_KERNEL_ID      = 8'h0C; // RO
localparam [7:0]  SV2_REG_CAP_FLAGS      = 8'h10; // RO
localparam [7:0]  SV2_REG_CLK_KHZ        = 8'h14; // RO
localparam [7:0]  SV2_REG_SLOT_COUNT     = 8'h18; // RO
localparam [7:0]  SV2_REG_SLOT_RST_MASK  = 8'h1C; // RW: bit i holds slot i in reset
localparam [7:0]  SV2_REG_AXIS_ROUTE_CFG = 8'h20; // RW: [0]=CHAIN_EN, [3:1]=S0, [6:4]=S1
localparam [7:0]  SV2_REG_SCRATCH        = 8'h24; // RW: default "SOC2"
localparam [7:0]  SV2_REG_AXIS_ROUTE_ACT = 8'h28; // RO: active latched route & busy state
localparam [7:0]  SV2_REG_DIR_BASE       = 8'h30; // RO: slot i -> +8*i (KID), +8*i+4 (CAPS)
