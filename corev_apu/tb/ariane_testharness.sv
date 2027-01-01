// Copyright 2018 ETH Zurich and University of Bologna.
// Copyright and related rights are licensed under the Solderpad Hardware
// License, Version 0.51 (the "License"); you may not use this file except in
// compliance with the License.  You may obtain a copy of the License at
// http://solderpad.org/licenses/SHL-0.51. Unless required by applicable law
// or agreed to in writing, software, hardware and materials distributed under
// this License is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
// CONDITIONS OF ANY KIND, either express or implied. See the License for the
// specific language governing permissions and limitations under the License.
//
// Author: Florian Zaruba, ETH Zurich
// Date: 19.03.2017
// Description: Test-harness for Ariane
//              Instantiates an AXI-Bus and memories

`include "axi/assign.svh"
`include "rvfi_types.svh"
`include "iti_types.svh"

`ifdef VERILATOR
`include "custom_uvm_macros.svh"
`else
`include "uvm_macros.svh"
`endif

module ariane_testharness #(
  parameter config_pkg::cva6_cfg_t CVA6Cfg = build_config_pkg::build_config(cva6_config_pkg::cva6_cfg),
  //
  parameter int unsigned AXI_USER_WIDTH    = CVA6Cfg.AxiUserWidth,
  parameter int unsigned AXI_USER_EN       = CVA6Cfg.AXI_USER_EN,
  parameter int unsigned AXI_ADDRESS_WIDTH = 64,
  parameter int unsigned AXI_DATA_WIDTH    = 64,
  parameter bit          InclSimDTM        = 1'b1,
  parameter int unsigned NUM_WORDS         = 2**25,         // memory size
  parameter bit          StallRandomOutput = 1'b0,
  parameter bit          StallRandomInput  = 1'b0,
  parameter bit          ENABLE_COALESCE      = 1'b0,
  parameter int unsigned WATCHDOG_CYCLES      = 3,
  parameter int unsigned AW_WATCHDOG_CYCLES   = 18,
  parameter bit          ENABLE_VLSU_COALESCE = 1'b1,
  parameter int unsigned VLSU_COALESCE_WAIT   = 4,
`ifdef VLSU_VL1D_NO_PREFETCH
  parameter bit          VLSU_VL1D_PREFETCH   = 1'b0,
`else
  parameter bit          VLSU_VL1D_PREFETCH   = 1'b1,
`endif
`ifdef VLSU_MEM_BACKEND_VL1D
  parameter bit          VLSU_MEM_BACKEND     = 1'b1
`else
  parameter bit          VLSU_MEM_BACKEND     = 1'b0
`endif
) (
  input  logic                           clk_i,
  input  logic                           rtc_i,
  input  logic                           rst_ni,
  output logic [31:0]                    exit_o
);

  localparam [7:0] hart_id = '0;

  // RVFI
  localparam type rvfi_instr_t = `RVFI_INSTR_T(CVA6Cfg);
  localparam type rvfi_csr_elmt_t = `RVFI_CSR_ELMT_T(CVA6Cfg);
  localparam type rvfi_csr_t = `RVFI_CSR_T(CVA6Cfg, rvfi_csr_elmt_t);
  localparam type rvfi_to_iti_t = `RVFI_TO_ITI_T(CVA6Cfg);
  localparam type iti_to_encoder_t = `ITI_TO_ENCODER_T(CVA6Cfg);

  // RVFI PROBES
  localparam type rvfi_probes_instr_t = `RVFI_PROBES_INSTR_T(CVA6Cfg);
  localparam type rvfi_probes_csr_t = `RVFI_PROBES_CSR_T(CVA6Cfg);
  localparam type rvfi_probes_t = struct packed {
    rvfi_probes_csr_t csr;
    rvfi_probes_instr_t instr;
  };

  // disable test-enable
  logic        test_en;
  logic        ndmreset;
  logic        ndmreset_n;
  logic        debug_req_core;

  int          jtag_enable;
  logic        init_done;
  logic [31:0] jtag_exit, dmi_exit;
  logic [31:0] rvfi_exit;
  logic [31:0] tracer_exit;
  logic [31:0] tandem_exit;

  logic        jtag_TCK;
  logic        jtag_TMS;
  logic        jtag_TDI;
  logic        jtag_TRSTn;
  logic        jtag_TDO_data;
  logic        jtag_TDO_driven;

  logic        debug_req_valid;
  logic        debug_req_ready;
  logic        debug_resp_valid;
  logic        debug_resp_ready;

  logic        jtag_req_valid;
  logic [6:0]  jtag_req_bits_addr;
  logic [1:0]  jtag_req_bits_op;
  logic [31:0] jtag_req_bits_data;
  logic        jtag_resp_ready;
  logic        jtag_resp_valid;

  logic        dmi_req_valid;
  logic        dmi_resp_ready;
  logic        dmi_resp_valid;

  dm::dmi_req_t  jtag_dmi_req;
  dm::dmi_req_t  dmi_req;

  dm::dmi_req_t  debug_req;
  dm::dmi_resp_t debug_resp;

  assign test_en = 1'b0;

  AXI_BUS #(
    .AXI_ADDR_WIDTH ( AXI_ADDRESS_WIDTH       ),
    .AXI_DATA_WIDTH ( AXI_DATA_WIDTH          ),
    .AXI_ID_WIDTH   ( ariane_axi_soc::IdWidth ),
    .AXI_USER_WIDTH ( AXI_USER_WIDTH          )
  ) slave[ariane_soc::NrSlaves-1:0]();

  AXI_BUS #(
    .AXI_ADDR_WIDTH ( AXI_ADDRESS_WIDTH            ),
    .AXI_DATA_WIDTH ( AXI_DATA_WIDTH               ),
    .AXI_ID_WIDTH   ( ariane_axi_soc::IdWidthSlave ),
    .AXI_USER_WIDTH ( AXI_USER_WIDTH               )
  ) master[ariane_soc::NB_PERIPHERALS-1:0]();

  rstgen i_rstgen_main (
    .clk_i        ( clk_i                ),
    .rst_ni       ( rst_ni & (~ndmreset) ),
    .test_mode_i  ( test_en              ),
    .rst_no       ( ndmreset_n           ),
    .init_no      (                      ) // keep open
  );

  // ---------------
  // Debug
  // ---------------
  assign init_done = rst_ni;

  logic debug_enable;
  initial begin
    if (!$value$plusargs("jtag_rbb_enable=%b", jtag_enable)) jtag_enable = 'h0;
    if ($test$plusargs("debug_disable")) debug_enable = 'h0; else debug_enable = 'h1;
    if (!CVA6Cfg.IS_XLEN32 & !CVA6Cfg.IS_XLEN64) $error("CVA6Cfg.XLEN different from 32 and 64");
  end

  // debug if MUX
  assign debug_req_valid     = (jtag_enable[0]) ? jtag_req_valid     : dmi_req_valid;
  assign debug_resp_ready    = (jtag_enable[0]) ? jtag_resp_ready    : dmi_resp_ready;
  assign debug_req           = (jtag_enable[0]) ? jtag_dmi_req       : dmi_req;
  if (ariane_pkg::RVFI) begin
    // A program under the proxy kernel ends through HTIF, reported by the
    // SimDTM, and never writes the tohost the RVFI tracer watches
    assign exit_o              = (jtag_enable[0]) ? jtag_exit          :
                                 (dmi_exit[0])    ? dmi_exit           : rvfi_exit;
  end else begin
    assign exit_o              = (jtag_enable[0]) ? jtag_exit          : dmi_exit;
  end
  assign jtag_resp_valid     = (jtag_enable[0]) ? debug_resp_valid   : 1'b0;
  assign dmi_resp_valid      = (jtag_enable[0]) ? 1'b0               : debug_resp_valid;

  // SiFive's SimJTAG Module
  // Converts to DPI calls
  SimJTAG i_SimJTAG (
    .clock                ( clk_i                ),
    .reset                ( ~rst_ni              ),
    .enable               ( jtag_enable[0]       ),
    .init_done            ( init_done            ),
    .jtag_TCK             ( jtag_TCK             ),
    .jtag_TMS             ( jtag_TMS             ),
    .jtag_TDI             ( jtag_TDI             ),
    .jtag_TRSTn           ( jtag_TRSTn           ),
    .jtag_TDO_data        ( jtag_TDO_data        ),
    .jtag_TDO_driven      ( jtag_TDO_driven      ),
    .exit                 ( jtag_exit            )
  );

  logic dmi_rst_n; // DTM reset: synchronous clear for the DM response queue
  dmi_jtag i_dmi_jtag (
    .clk_i            ( clk_i           ),
    .rst_ni           ( rst_ni          ),
    .testmode_i       ( test_en         ),
    .dmi_req_o        ( jtag_dmi_req    ),
    .dmi_req_valid_o  ( jtag_req_valid  ),
    .dmi_req_ready_i  ( debug_req_ready ),
    .dmi_resp_i       ( debug_resp      ),
    .dmi_resp_ready_o ( jtag_resp_ready ),
    .dmi_resp_valid_i ( jtag_resp_valid ),
    .dmi_rst_no       ( dmi_rst_n       ),
    .tck_i            ( jtag_TCK        ),
    .tms_i            ( jtag_TMS        ),
    .trst_ni          ( jtag_TRSTn      ),
    .td_i             ( jtag_TDI        ),
    .td_o             ( jtag_TDO_data   ),
    .tdo_oe_o         ( jtag_TDO_driven )
  );

  // SiFive's SimDTM Module
  // Converts to DPI calls
  logic [1:0] debug_req_bits_op;
  assign dmi_req.op = dm::dtm_op_e'(debug_req_bits_op);

  if (InclSimDTM) begin
    SimDTM i_SimDTM (
      .clk                  ( clk_i                 ),
      .reset                ( ~rst_ni               ),
      .debug_req_valid      ( dmi_req_valid         ),
      .debug_req_ready      ( debug_req_ready       ),
      .debug_req_bits_addr  ( dmi_req.addr          ),
      .debug_req_bits_op    ( debug_req_bits_op     ),
      .debug_req_bits_data  ( dmi_req.data          ),
      .debug_resp_valid     ( dmi_resp_valid        ),
      .debug_resp_ready     ( dmi_resp_ready        ),
      .debug_resp_bits_resp ( debug_resp.resp       ),
      .debug_resp_bits_data ( debug_resp.data       ),
      .exit                 ( dmi_exit              )
    );
  end else begin
    assign dmi_req_valid = '0;
    assign debug_req_bits_op = '0;
    assign dmi_exit = 1'b0;
  end

  // this delay window allows the core to read and execute init code
  // from the bootrom before the first debug request can interrupt
  // core. this is needed in cases where an fsbl is involved that
  // expects a0 and a1 to be initialized with the hart id and a
  // pointer to the dev tree, respectively.
  localparam int unsigned DmiDelCycles = 500;

  logic debug_req_core_ungtd;
  int dmi_del_cnt_d, dmi_del_cnt_q;

  assign dmi_del_cnt_d  = (dmi_del_cnt_q) ? dmi_del_cnt_q - 1 : 0;
  assign debug_req_core = (dmi_del_cnt_q) ? 1'b0 :
                          (!debug_enable) ? 1'b0 : debug_req_core_ungtd;

  always_ff @(posedge clk_i or negedge rst_ni) begin : p_dmi_del_cnt
    if(!rst_ni) begin
      dmi_del_cnt_q <= DmiDelCycles;
    end else begin
      dmi_del_cnt_q <= dmi_del_cnt_d;
    end
  end

  ariane_axi::req_t    dm_axi_m_req;
  ariane_axi::resp_t   dm_axi_m_resp;

  logic                dm_slave_req;
  logic                dm_slave_we;
  logic [64-1:0]       dm_slave_addr;
  logic [64/8-1:0]     dm_slave_be;
  logic [64-1:0]       dm_slave_wdata;
  logic [64-1:0]       dm_slave_rdata;

  logic                dm_master_req;
  logic [64-1:0]       dm_master_add;
  logic                dm_master_we;
  logic [64-1:0]       dm_master_wdata;
  logic [64/8-1:0]     dm_master_be;
  logic                dm_master_gnt;
  logic                dm_master_r_valid;
  logic [64-1:0]       dm_master_r_rdata;

  // debug module
  dm_top #(
    .NrHarts              ( 1                           ),
    .BusWidth             ( AXI_DATA_WIDTH              ),
    .SelectableHarts      ( 1'b1                        )
  ) i_dm_top (
    .clk_i                ( clk_i                       ),
    .rst_ni               ( rst_ni                      ), // PoR
    .testmode_i           ( test_en                     ),
    .next_dm_addr_i       ( '0                          ), // no next debug module
    .ndmreset_ack_i       ( ndmreset                    ),
    .master_r_err_i       ( '0                          ),
    .master_r_other_err_i ( '0                          ),
    .ndmreset_o           ( ndmreset                    ),
    .dmactive_o           (                             ), // active debug session
    .debug_req_o          ( debug_req_core_ungtd        ),
    .unavailable_i        ( '0                          ),
    .hartinfo_i           ( {ariane_pkg::DebugHartInfo} ),
    .slave_req_i          ( dm_slave_req                ),
    .slave_we_i           ( dm_slave_we                 ),
    .slave_addr_i         ( dm_slave_addr               ),
    .slave_be_i           ( dm_slave_be                 ),
    .slave_wdata_i        ( dm_slave_wdata              ),
    .slave_rdata_o        ( dm_slave_rdata              ),
    .master_req_o         ( dm_master_req               ),
    .master_add_o         ( dm_master_add               ),
    .master_we_o          ( dm_master_we                ),
    .master_wdata_o       ( dm_master_wdata             ),
    .master_be_o          ( dm_master_be                ),
    .master_gnt_i         ( dm_master_gnt               ),
    .master_r_valid_i     ( dm_master_r_valid           ),
    .master_r_rdata_i     ( dm_master_r_rdata           ),
    .dmi_rst_ni           ( dmi_rst_n                   ),
    .dmi_req_valid_i      ( debug_req_valid             ),
    .dmi_req_ready_o      ( debug_req_ready             ),
    .dmi_req_i            ( debug_req                   ),
    .dmi_resp_valid_o     ( debug_resp_valid            ),
    .dmi_resp_ready_i     ( debug_resp_ready            ),
    .dmi_resp_o           ( debug_resp                  )
  );


  axi2mem #(
    .AXI_ID_WIDTH   ( ariane_axi_soc::IdWidthSlave ),
    .AXI_ADDR_WIDTH ( AXI_ADDRESS_WIDTH            ),
    .AXI_DATA_WIDTH ( AXI_DATA_WIDTH               ),
    .AXI_USER_WIDTH ( AXI_USER_WIDTH               )
  ) i_dm_axi2mem (
    .clk_i      ( clk_i                     ),
    .rst_ni     ( rst_ni                    ),
    .slave      ( master[ariane_soc::Debug] ),
    .req_o      ( dm_slave_req              ),
    .we_o       ( dm_slave_we               ),
    .addr_o     ( dm_slave_addr             ),
    .be_o       ( dm_slave_be               ),
    .user_o     (                           ),
    .data_o     ( dm_slave_wdata            ),
    .user_i     ( '0                        ),
    .data_i     ( dm_slave_rdata            )
  );

  `AXI_ASSIGN_FROM_REQ(slave[1], dm_axi_m_req)
  `AXI_ASSIGN_TO_RESP(dm_axi_m_resp, slave[1])

  axi_adapter #(
    .CVA6Cfg               ( CVA6Cfg                   ),
    .DATA_WIDTH            ( AXI_DATA_WIDTH            ),
    .axi_req_t             ( ariane_axi::req_t         ),
    .axi_rsp_t             ( ariane_axi::resp_t        )
  ) i_dm_axi_master (
    .clk_i                 ( clk_i                     ),
    .rst_ni                ( rst_ni                    ),
    .req_i                 ( dm_master_req             ),
    .type_i                ( ariane_pkg::SINGLE_REQ    ),
    .amo_i                 ( ariane_pkg::AMO_NONE      ),
    .gnt_o                 ( dm_master_gnt             ),
    .addr_i                ( dm_master_add             ),
    .we_i                  ( dm_master_we              ),
    .wdata_i               ( dm_master_wdata           ),
    .be_i                  ( dm_master_be              ),
    .size_i                ( 2'b11                     ), // always do 64bit here and use byte enables to gate
    .id_i                  ( '0                        ),
    .valid_o               ( dm_master_r_valid         ),
    .rdata_o               ( dm_master_r_rdata         ),
    .id_o                  (                           ),
    .critical_word_o       (                           ),
    .critical_word_valid_o (                           ),
    .axi_req_o             ( dm_axi_m_req              ),
    .axi_resp_i            ( dm_axi_m_resp             )
  );


  // ---------------
  // ROM
  // ---------------
  logic                         rom_req;
  logic [AXI_ADDRESS_WIDTH-1:0] rom_addr;
  logic [AXI_DATA_WIDTH-1:0]    rom_rdata;

  axi2mem #(
    .AXI_ID_WIDTH   ( ariane_axi_soc::IdWidthSlave ),
    .AXI_ADDR_WIDTH ( AXI_ADDRESS_WIDTH            ),
    .AXI_DATA_WIDTH ( AXI_DATA_WIDTH               ),
    .AXI_USER_WIDTH ( AXI_USER_WIDTH               )
  ) i_axi2rom (
    .clk_i  ( clk_i                   ),
    .rst_ni ( ndmreset_n              ),
    .slave  ( master[ariane_soc::ROM] ),
    .req_o  ( rom_req                 ),
    .we_o   (                         ),
    .addr_o ( rom_addr                ),
    .be_o   (                         ),
    .user_o (                         ),
    .data_o (                         ),
    .user_i ( '0                      ),
    .data_i ( rom_rdata               )
  );

  bootrom i_bootrom (
    .clk_i      ( clk_i     ),
    .req_i      ( rom_req   ),
    .addr_i     ( rom_addr  ),
    .rdata_o    ( rom_rdata )
  );

  // ------------------------------
  // GPIO
  // ------------------------------

  // GPIO not implemented, adding an error slave here

  ariane_axi_soc::req_slv_t  gpio_req;
  ariane_axi_soc::resp_slv_t gpio_resp;
  `AXI_ASSIGN_TO_REQ(gpio_req, master[ariane_soc::GPIO])
  `AXI_ASSIGN_FROM_RESP(master[ariane_soc::GPIO], gpio_resp)
  axi_err_slv #(
    .AxiIdWidth ( ariane_axi_soc::IdWidthSlave ),
    .req_t      ( ariane_axi_soc::req_slv_t    ),
    .resp_t     ( ariane_axi_soc::resp_slv_t   )
  ) i_gpio_err_slv (
    .clk_i      ( clk_i      ),
    .rst_ni     ( ndmreset_n ),
    .test_i     ( test_en    ),
    .slv_req_i  ( gpio_req ),
    .slv_resp_o ( gpio_resp )
  );


  // ------------------------------
  // Memory + Exclusive Access
  // ------------------------------
  AXI_BUS #(
    .AXI_ADDR_WIDTH ( AXI_ADDRESS_WIDTH            ),
    .AXI_DATA_WIDTH ( AXI_DATA_WIDTH               ),
    .AXI_ID_WIDTH   ( ariane_axi_soc::IdWidthSlave ),
    .AXI_USER_WIDTH ( AXI_USER_WIDTH               )
  ) dram();

  logic                         req;
  logic                         we;
  logic [AXI_ADDRESS_WIDTH-1:0] addr;
  logic [AXI_DATA_WIDTH/8-1:0]  be;
  logic [AXI_DATA_WIDTH-1:0]    wdata;
  logic [AXI_DATA_WIDTH-1:0]    rdata;
  logic [AXI_USER_WIDTH-1:0]    wuser;
  logic [AXI_USER_WIDTH-1:0]    ruser;

  axi_riscv_atomics_wrap #(
    .AXI_ADDR_WIDTH ( AXI_ADDRESS_WIDTH            ),
    .AXI_DATA_WIDTH ( AXI_DATA_WIDTH               ),
    .AXI_ID_WIDTH   ( ariane_axi_soc::IdWidthSlave ),
    .AXI_USER_WIDTH ( AXI_USER_WIDTH               ),
    .AXI_MAX_WRITE_TXNS ( 1  ),
    .RISCV_WORD_WIDTH   ( 64 )
  ) i_axi_riscv_atomics (
    .clk_i,
    .rst_ni ( ndmreset_n               ),
    .slv    ( master[ariane_soc::DRAM] ),
    .mst    ( dram                     )
  );

  AXI_BUS #(
    .AXI_ADDR_WIDTH ( AXI_ADDRESS_WIDTH            ),
    .AXI_DATA_WIDTH ( AXI_DATA_WIDTH               ),
    .AXI_ID_WIDTH   ( ariane_axi_soc::IdWidthSlave ),
    .AXI_USER_WIDTH ( AXI_USER_WIDTH               )
  ) dram_delayed();

  axi_delayer_intf #(
    .AXI_ID_WIDTH        ( ariane_axi_soc::IdWidthSlave ),
    .AXI_ADDR_WIDTH      ( AXI_ADDRESS_WIDTH            ),
    .AXI_DATA_WIDTH      ( AXI_DATA_WIDTH               ),
    .AXI_USER_WIDTH      ( AXI_USER_WIDTH               ),
    .STALL_RANDOM_INPUT  ( StallRandomInput             ),
    .STALL_RANDOM_OUTPUT ( StallRandomOutput            ),
    .FIXED_DELAY_INPUT   ( 0                            ),
    .FIXED_DELAY_OUTPUT  ( 0                            )
  ) i_axi_delayer (
    .clk_i  ( clk_i        ),
    .rst_ni ( ndmreset_n   ),
    .slv    ( dram         ),
    .mst    ( dram_delayed )
  );

  axi2mem #(
    .AXI_ID_WIDTH   ( ariane_axi_soc::IdWidthSlave ),
    .AXI_ADDR_WIDTH ( AXI_ADDRESS_WIDTH            ),
    .AXI_DATA_WIDTH ( AXI_DATA_WIDTH               ),
    .AXI_USER_WIDTH ( AXI_USER_WIDTH               )
  ) i_axi2mem (
    .clk_i  ( clk_i        ),
    .rst_ni ( ndmreset_n   ),
    .slave  ( dram_delayed ),
    .req_o  ( req          ),
    .we_o   ( we           ),
    .addr_o ( addr         ),
    .be_o   ( be           ),
    .user_o ( wuser        ),
    .data_o ( wdata        ),
    .user_i ( ruser        ),
    .data_i ( rdata        )
  );

  sram #(
    .DATA_WIDTH ( AXI_DATA_WIDTH ),
    .USER_WIDTH ( AXI_USER_WIDTH ),
    .USER_EN    ( AXI_USER_EN    ),
`ifdef VERILATOR
    .SIM_INIT   ( "none"         ),
`else
    .SIM_INIT   ( "zeros"        ),
`endif
    .NUM_WORDS  ( NUM_WORDS      )
  ) i_sram (
    .clk_i      ( clk_i                                                                       ),
    .rst_ni     ( rst_ni                                                                      ),
    .req_i      ( req                                                                         ),
    .we_i       ( we                                                                          ),
    .addr_i     ( addr[$clog2(NUM_WORDS)-1+$clog2(AXI_DATA_WIDTH/8):$clog2(AXI_DATA_WIDTH/8)] ),
    .wuser_i    ( wuser                                                                       ),
    .wdata_i    ( wdata                                                                       ),
    .be_i       ( be                                                                          ),
    .ruser_o    ( ruser                                                                       ),
    .rdata_o    ( rdata                                                                       )
  );

  // ---------------
  // AXI Xbar
  // ---------------

  axi_pkg::xbar_rule_64_t [ariane_soc::NB_PERIPHERALS-1:0] addr_map;

  assign addr_map = '{
    '{ idx: ariane_soc::Debug,    start_addr: ariane_soc::DebugBase,    end_addr: ariane_soc::DebugBase + ariane_soc::DebugLength       },
    '{ idx: ariane_soc::ROM,      start_addr: ariane_soc::ROMBase,      end_addr: ariane_soc::ROMBase + ariane_soc::ROMLength           },
    '{ idx: ariane_soc::CLINT,    start_addr: ariane_soc::CLINTBase,    end_addr: ariane_soc::CLINTBase + ariane_soc::CLINTLength       },
    '{ idx: ariane_soc::PLIC,     start_addr: ariane_soc::PLICBase,     end_addr: ariane_soc::PLICBase + ariane_soc::PLICLength         },
    '{ idx: ariane_soc::UART,     start_addr: ariane_soc::UARTBase,     end_addr: ariane_soc::UARTBase + ariane_soc::UARTLength         },
    '{ idx: ariane_soc::Timer,    start_addr: ariane_soc::TimerBase,    end_addr: ariane_soc::TimerBase + ariane_soc::TimerLength       },
    '{ idx: ariane_soc::SPI,      start_addr: ariane_soc::SPIBase,      end_addr: ariane_soc::SPIBase + ariane_soc::SPILength           },
    '{ idx: ariane_soc::Ethernet, start_addr: ariane_soc::EthernetBase, end_addr: ariane_soc::EthernetBase + ariane_soc::EthernetLength },
    '{ idx: ariane_soc::GPIO,     start_addr: ariane_soc::GPIOBase,     end_addr: ariane_soc::GPIOBase + ariane_soc::GPIOLength         },
    '{ idx: ariane_soc::DRAM,     start_addr: ariane_soc::DRAMBase,     end_addr: ariane_soc::DRAMBase + ariane_soc::DRAMLength         }
  };

  localparam axi_pkg::xbar_cfg_t AXI_XBAR_CFG = '{
    NoSlvPorts: unsigned'(ariane_soc::NrSlaves),
    NoMstPorts: unsigned'(ariane_soc::NB_PERIPHERALS),
    MaxMstTrans: unsigned'(1), // Probably requires update
    MaxSlvTrans: unsigned'(1), // Probably requires update
    FallThrough: 1'b0,
    LatencyMode: axi_pkg::NO_LATENCY,
    AxiIdWidthSlvPorts: unsigned'(ariane_axi_soc::IdWidth),
    AxiIdUsedSlvPorts: unsigned'(ariane_axi_soc::IdWidth),
    UniqueIds: 1'b0,
    AxiAddrWidth: unsigned'(AXI_ADDRESS_WIDTH),
    AxiDataWidth: unsigned'(AXI_DATA_WIDTH),
    NoAddrRules: unsigned'(ariane_soc::NB_PERIPHERALS)
  };

  axi_xbar_intf #(
    .AXI_USER_WIDTH ( AXI_USER_WIDTH          ),
    .Cfg            ( AXI_XBAR_CFG            ),
    .rule_t         ( axi_pkg::xbar_rule_64_t )
  ) i_axi_xbar (
    .clk_i                 ( clk_i      ),
    .rst_ni                ( ndmreset_n ),
    .test_i                ( test_en    ),
    .slv_ports             ( slave      ),
    .mst_ports             ( master     ),
    .addr_map_i            ( addr_map   ),
    .en_default_mst_port_i ( '0         ),
    .default_mst_port_i    ( '0         )
  );

  // ---------------
  // CLINT
  // ---------------
  logic ipi;
  logic timer_irq;

  ariane_axi_soc::req_slv_t  axi_clint_req;
  ariane_axi_soc::resp_slv_t axi_clint_resp;

  clint #(
    .CVA6Cfg        ( CVA6Cfg                      ),
    .AXI_ADDR_WIDTH ( AXI_ADDRESS_WIDTH            ),
    .AXI_DATA_WIDTH ( AXI_DATA_WIDTH               ),
    .AXI_ID_WIDTH   ( ariane_axi_soc::IdWidthSlave ),
    .NR_CORES       ( 1                            ),
    .axi_req_t      ( ariane_axi_soc::req_slv_t    ),
    .axi_resp_t     ( ariane_axi_soc::resp_slv_t   )
  ) i_clint (
    .clk_i       ( clk_i          ),
    .rst_ni      ( ndmreset_n     ),
    .testmode_i  ( test_en        ),
    .axi_req_i   ( axi_clint_req  ),
    .axi_resp_o  ( axi_clint_resp ),
    .rtc_i       ( rtc_i          ),
    .timer_irq_o ( timer_irq      ),
    .ipi_o       ( ipi            )
  );

  `AXI_ASSIGN_TO_REQ(axi_clint_req, master[ariane_soc::CLINT])
  `AXI_ASSIGN_FROM_RESP(master[ariane_soc::CLINT], axi_clint_resp)

  // ---------------
  // Peripherals
  // ---------------
  logic tx, rx;
  logic [1:0] irqs;

  ariane_peripherals #(
    .AxiAddrWidth ( AXI_ADDRESS_WIDTH            ),
    .AxiDataWidth ( AXI_DATA_WIDTH               ),
    .AxiIdWidth   ( ariane_axi_soc::IdWidthSlave ),
    .AxiUserWidth ( AXI_USER_WIDTH               ),
`ifndef VERILATOR
    .InclUART     ( 1'b1                     ),
`else
    .InclUART     ( 1'b0                     ),
`endif
    .InclSPI      ( 1'b0                     ),
    .InclEthernet ( 1'b0                     )
  ) i_ariane_peripherals (
    .clk_i     ( clk_i                        ),
    .rst_ni    ( ndmreset_n                   ),
    .plic      ( master[ariane_soc::PLIC]     ),
    .uart      ( master[ariane_soc::UART]     ),
    .spi       ( master[ariane_soc::SPI]      ),
    .ethernet  ( master[ariane_soc::Ethernet] ),
    .timer     ( master[ariane_soc::Timer]    ),
    .irq_o     ( irqs                         ),
    .rx_i      ( rx                           ),
    .tx_o      ( tx                           ),
    .eth_txck  ( ),
    .eth_rxck  ( ),
    .eth_rxctl ( ),
    .eth_rxd   ( ),
    .eth_rst_n ( ),
    .eth_tx_en ( ),
    .eth_txd   ( ),
    .phy_mdio  ( ),
    .eth_mdc   ( ),
    .mdio      ( ),
    .mdc       ( ),
    .spi_clk_o ( ),
    .spi_mosi  ( ),
    .spi_miso  ( ),
    .spi_ss    ( )
  );

  uart_bus #(.BAUD_RATE(115200), .PARITY_EN(0)) i_uart_bus (.rx(tx), .tx(rx), .rx_en(1'b1));

  // ---------------
  // Core
  // ---------------
  ariane_axi::req_t    axi_ariane_req;
  ariane_axi::resp_t   axi_ariane_resp;
  ariane_axi::req_t    axi_merged_req;
  ariane_axi::resp_t   axi_merged_resp;
  rvfi_probes_t rvfi_probes;
  rvfi_csr_t rvfi_csr;
  rvfi_instr_t [CVA6Cfg.NrCommitPorts-1:0]  rvfi_instr;
  rvfi_to_iti_t rvfi_to_iti;
  iti_to_encoder_t iti_to_encoder;

  ariane #(
    .CVA6Cfg              ( CVA6Cfg             ),
    .rvfi_probes_instr_t  ( rvfi_probes_instr_t ),
    .rvfi_probes_csr_t    ( rvfi_probes_csr_t   ),
    .rvfi_probes_t        ( rvfi_probes_t       ),
    .noc_req_t            ( ariane_axi::req_t    ),
    .noc_resp_t           ( ariane_axi::resp_t   ),
    .ENABLE_VLSU_COALESCE ( ENABLE_VLSU_COALESCE ),
    .VLSU_COALESCE_WAIT   ( VLSU_COALESCE_WAIT   ),
    .VLSU_MEM_BACKEND     ( VLSU_MEM_BACKEND     ),
    .VLSU_VL1D_PREFETCH   ( VLSU_VL1D_PREFETCH   )
  ) i_ariane (
    .clk_i                ( clk_i               ),
    .rst_ni               ( ndmreset_n          ),
    .boot_addr_i          ( ariane_soc::ROMBase ), // start fetching from ROM
    .hart_id_i            ( {56'h0, hart_id}    ),
    .irq_i                ( irqs                ),
    .ipi_i                ( ipi                 ),
    .time_irq_i           ( timer_irq           ),
    .rvfi_probes_o        ( rvfi_probes         ),
// Disable Debug when simulating with Spike
`ifdef SPIKE_TANDEM
    .debug_req_i          ( 1'b0                ),
`else
    .debug_req_i          ( debug_req_core      ),
`endif
    .noc_req_o            ( axi_ariane_req      ),
    .noc_resp_i           ( axi_ariane_resp     )
  );

  logic [63:0] axi_merger_slv_ar_cnt;
  logic [63:0] axi_merger_mst_ar_cnt;
  logic [63:0] axi_merger_merged_ar_cnt;
  logic [63:0] axi_merger_slv_aw_cnt;
  logic [63:0] axi_merger_mst_aw_cnt;
  logic [63:0] axi_merger_merged_aw_cnt;

  axi_burst_merger #(
    .ENABLE_COALESCE        ( VLSU_MEM_BACKEND ? 1'b0 : ENABLE_COALESCE ),
    .WATCHDOG_CYCLES        ( WATCHDOG_CYCLES    ),
    .AW_WATCHDOG_CYCLES     ( AW_WATCHDOG_CYCLES ),
    .ARID_COALESCE_MASK     ( 6'b10_0000         ),
    .ARID_COALESCE_MATCH    ( 6'b10_0000         ),
    .AWID_COALESCE_MASK     ( 6'b10_0000         ),
    .AWID_COALESCE_MATCH    ( 6'b10_0000         ),
    .REQUIRE_FULL_CACHEABLE ( 1'b1               ),
    .axi_req_t              ( ariane_axi::req_t  ),
    .axi_resp_t             ( ariane_axi::resp_t )
  ) i_axi_burst_merger (
    .clk_i           ( clk_i                    ),
    .rst_ni          ( ndmreset_n               ),
    .slv_req_i       ( axi_ariane_req           ),
    .slv_resp_o      ( axi_ariane_resp          ),
    .mst_req_o       ( axi_merged_req           ),
    .mst_resp_i      ( axi_merged_resp          ),
    .slv_ar_cnt_o    ( axi_merger_slv_ar_cnt    ),
    .mst_ar_cnt_o    ( axi_merger_mst_ar_cnt    ),
    .merged_ar_cnt_o ( axi_merger_merged_ar_cnt ),
    .slv_aw_cnt_o    ( axi_merger_slv_aw_cnt    ),
    .mst_aw_cnt_o    ( axi_merger_mst_aw_cnt    ),
    .merged_aw_cnt_o ( axi_merger_merged_aw_cnt )
  );

  // ---------------------------------------------------------------------------
  // Configurable Behavioral AXI4 Main-Memory Latency Model (+dram_latency=<N>)
  // ---------------------------------------------------------------------------
  // Inserted between i_axi_burst_merger (axi_merged_req/resp) and slave[0].
  //   - dram_latency == 0: 0-cycle combinational bypass (bit-identical behavior).
  //   - dram_latency  > 0: pipelined multi-ID per-transaction DDR latency model:
  //       * AR/R path: accepts pipelined multi-ID AR requests up to R-FIFO beat
  //         credit capacity, drains SRAM R beats immediately into r_fifo_q
  //         (preserving multi-ID ordering & RLAST with zero WAR/RAW hazards),
  //         and delays beat 0 of each burst by dram_latency cycles while
  //         streaming subsequent beats back-to-back at 1 beat/cycle.
  //       * AW/W/B path: drains SRAM B responses into b_fifo_q and delays each
  //         B delivery by dram_latency cycles per write burst.
  //
  // +dram_latency_mode=serial (default): the latency counter restarts for the burst at
  //   the FIFO head, so queued bursts are charged one after another. Matches the Ara
  //   +l2_lat sweep.
  // +dram_latency_mode=pipelined: every beat / B response is released dram_latency
  //   cycles after it was queued, so outstanding bursts overlap. An isolated burst has
  //   the same latency in both modes.
  // +dram_latency_roi=1: apply dram_latency only between the ROI hints (see p_roi_monitor)
  //   and 1 cycle elsewhere. Shortens benchmark setup and self-checks.
  int unsigned dram_latency;
  int unsigned dram_latency_eff;
  bit          dram_lat_pipelined;
  bit          dram_lat_roi_only;
  logic        roi_active_q;
  string       dram_lat_mode;
  initial begin
    if (!$value$plusargs("dram_latency=%d", dram_latency)) dram_latency = 0;
    if (!$value$plusargs("dram_latency_mode=%s", dram_lat_mode)) dram_lat_mode = "serial";
    if (dram_lat_mode != "serial" && dram_lat_mode != "pipelined")
      $fatal(1, "+dram_latency_mode must be serial or pipelined, got '%s'", dram_lat_mode);
    dram_lat_pipelined = (dram_lat_mode == "pipelined");
    if (!$value$plusargs("dram_latency_roi=%d", dram_lat_roi_only)) dram_lat_roi_only = 1'b0;
  end
  assign dram_latency_eff = (dram_lat_roi_only && !roi_active_q && (dram_latency != 0)) ? 32'd1 : dram_latency;

  ariane_axi::req_t  axi_dram_req;
  ariane_axi::resp_t axi_dram_resp;

  localparam int unsigned DRAM_LAT_R_DEPTH = 256;
  localparam int unsigned DRAM_LAT_R_PTR_W = $clog2(DRAM_LAT_R_DEPTH);
  localparam int unsigned DRAM_LAT_B_DEPTH = 32;
  localparam int unsigned DRAM_LAT_B_PTR_W = $clog2(DRAM_LAT_B_DEPTH);

  ariane_axi::r_chan_t         dram_lat_r_fifo_q [DRAM_LAT_R_DEPTH];
  logic [DRAM_LAT_R_PTR_W-1:0] dram_lat_r_wptr_q;
  logic [DRAM_LAT_R_PTR_W-1:0] dram_lat_r_rptr_q;
  logic [DRAM_LAT_R_PTR_W:0]   dram_lat_r_cnt_q;
  logic [DRAM_LAT_R_PTR_W:0]   dram_lat_r_credits_q;
  logic                        dram_lat_r_active_q;
  logic [31:0]                 dram_lat_r_delay_q;

  ariane_axi::b_chan_t         dram_lat_b_fifo_q [DRAM_LAT_B_DEPTH];
  logic [DRAM_LAT_B_PTR_W-1:0] dram_lat_b_wptr_q;
  logic [DRAM_LAT_B_PTR_W-1:0] dram_lat_b_rptr_q;
  logic [DRAM_LAT_B_PTR_W:0]   dram_lat_b_cnt_q;
  logic [DRAM_LAT_B_PTR_W:0]   dram_lat_b_credits_q;
  logic [31:0]                 dram_lat_b_delay_q;

  logic [63:0] dram_lat_now_q;
  logic [63:0] dram_lat_r_ts_q [DRAM_LAT_R_DEPTH];
  logic [63:0] dram_lat_b_ts_q [DRAM_LAT_B_DEPTH];

  logic [DRAM_LAT_R_PTR_W:0]   dram_lat_ar_beats;
  logic [DRAM_LAT_R_PTR_W:0]   dram_lat_atop_beats;
  logic                        dram_lat_r_can_accept_ar;
  logic                        dram_lat_b_can_accept_aw;
  logic                        dram_lat_r_fifo_empty;
  logic                        dram_lat_b_fifo_empty;
  logic                        dram_lat_r_release;
  logic                        dram_lat_b_release;
  logic                        dram_lat_ar_hs;
  logic                        dram_lat_aw_hs;
  logic                        dram_lat_r_push;
  logic                        dram_lat_r_pop;
  logic                        dram_lat_b_push;
  logic                        dram_lat_b_pop;

  assign dram_lat_ar_beats        = (DRAM_LAT_R_PTR_W+1)'({1'b0, axi_merged_req.ar.len}) + (DRAM_LAT_R_PTR_W+1)'(1);
  assign dram_lat_r_can_accept_ar = ({1'b0, dram_lat_r_credits_q} + {1'b0, dram_lat_ar_beats}) <= (DRAM_LAT_R_PTR_W+2)'(DRAM_LAT_R_DEPTH);
  // An atomic AW with ATOP_R_RESP also returns R beats: they need R credits like an AR burst
  assign dram_lat_atop_beats      = axi_merged_req.aw.atop[axi_pkg::ATOP_R_RESP]
                                  ? (DRAM_LAT_R_PTR_W+1)'({1'b0, axi_merged_req.aw.len}) + (DRAM_LAT_R_PTR_W+1)'(1) : '0;
  assign dram_lat_b_can_accept_aw = (dram_lat_b_credits_q < (DRAM_LAT_B_PTR_W+1)'(DRAM_LAT_B_DEPTH)) &&
                                    ((dram_lat_atop_beats == '0) ||
                                     (({2'b0, dram_lat_r_credits_q} + {2'b0, dram_lat_atop_beats} +
                                       (axi_merged_req.ar_valid ? {2'b0, dram_lat_ar_beats} : '0))
                                      <= (DRAM_LAT_R_PTR_W+3)'(DRAM_LAT_R_DEPTH)));

  assign dram_lat_r_fifo_empty = (dram_lat_r_cnt_q == '0);
  assign dram_lat_b_fifo_empty = (dram_lat_b_cnt_q == '0);

  assign dram_lat_r_release = !dram_lat_r_fifo_empty &&
                              (dram_lat_pipelined
                               ? ((dram_lat_now_q - dram_lat_r_ts_q[dram_lat_r_rptr_q]) >= 64'(dram_latency_eff))
                               : (dram_lat_r_active_q || (dram_lat_r_delay_q >= (dram_latency_eff - 32'd1))));
  assign dram_lat_b_release = !dram_lat_b_fifo_empty &&
                              (dram_lat_pipelined
                               ? ((dram_lat_now_q - dram_lat_b_ts_q[dram_lat_b_rptr_q]) >= 64'(dram_latency_eff))
                               : (dram_lat_b_delay_q >= (dram_latency_eff - 32'd1)));

  always_comb begin
    if (dram_latency == 0) begin
      // 0-cycle combinational pass-through
      axi_dram_req    = axi_merged_req;
      axi_merged_resp = axi_dram_resp;
    end else begin
      axi_dram_req    = axi_merged_req;
      axi_merged_resp = axi_dram_resp;

      // AR channel: credit-gated pass-through so r_fifo_q can never overflow
      if (!dram_lat_r_can_accept_ar) begin
        axi_dram_req.ar_valid    = 1'b0;
        axi_merged_resp.ar_ready = 1'b0;
      end

      // AW channel: credit-gated pass-through so b_fifo_q can never overflow
      if (!dram_lat_b_can_accept_aw) begin
        axi_dram_req.aw_valid    = 1'b0;
        axi_merged_resp.aw_ready = 1'b0;
      end

      // R channel: drain SRAM beats immediately into r_fifo_q; release beat 0
      // after dram_latency cycles and stream remaining beats through RLAST
      axi_dram_req.r_ready    = 1'b1;
      axi_merged_resp.r_valid = dram_lat_r_release;
      axi_merged_resp.r       = dram_lat_r_fifo_q[dram_lat_r_rptr_q];

      // B channel: drain SRAM B responses immediately into b_fifo_q; release
      // each B after dram_latency cycles
      axi_dram_req.b_ready    = 1'b1;
      axi_merged_resp.b_valid = dram_lat_b_release;
      axi_merged_resp.b       = dram_lat_b_fifo_q[dram_lat_b_rptr_q];
    end
  end

  assign dram_lat_ar_hs  = (dram_latency != 0) && axi_dram_req.ar_valid && axi_dram_resp.ar_ready;
  assign dram_lat_aw_hs  = (dram_latency != 0) && axi_dram_req.aw_valid && axi_dram_resp.aw_ready;
  assign dram_lat_r_push = (dram_latency != 0) && axi_dram_resp.r_valid && axi_dram_req.r_ready;
  assign dram_lat_r_pop  = (dram_latency != 0) && axi_merged_resp.r_valid && axi_merged_req.r_ready;
  assign dram_lat_b_push = (dram_latency != 0) && axi_dram_resp.b_valid && axi_dram_req.b_ready;
  assign dram_lat_b_pop  = (dram_latency != 0) && axi_merged_resp.b_valid && axi_merged_req.b_ready;

  always_ff @(posedge clk_i or negedge ndmreset_n) begin : p_dram_latency_shim
    if (!ndmreset_n) begin
      dram_lat_r_wptr_q    <= '0;
      dram_lat_r_rptr_q    <= '0;
      dram_lat_r_cnt_q     <= '0;
      dram_lat_r_credits_q <= '0;
      dram_lat_r_active_q  <= 1'b0;
      dram_lat_r_delay_q   <= 32'd0;
      dram_lat_b_wptr_q    <= '0;
      dram_lat_b_rptr_q    <= '0;
      dram_lat_b_cnt_q     <= '0;
      dram_lat_b_credits_q <= '0;
      dram_lat_b_delay_q   <= 32'd0;
      for (int unsigned i = 0; i < DRAM_LAT_R_DEPTH; i++) begin
        dram_lat_r_fifo_q[i] <= '0;
      end
      for (int unsigned i = 0; i < DRAM_LAT_B_DEPTH; i++) begin
        dram_lat_b_fifo_q[i] <= '0;
      end
    end else if (dram_latency != 0) begin
      // R-beat FIFO push / pop & credit tracking
      if (dram_lat_r_push) begin
        dram_lat_r_fifo_q[dram_lat_r_wptr_q] <= axi_dram_resp.r;
        dram_lat_r_ts_q[dram_lat_r_wptr_q]   <= dram_lat_now_q;
        dram_lat_r_wptr_q                    <= dram_lat_r_wptr_q + DRAM_LAT_R_PTR_W'(1);
      end
      if (dram_lat_r_pop) begin
        dram_lat_r_rptr_q <= dram_lat_r_rptr_q + DRAM_LAT_R_PTR_W'(1);
      end
      unique case ({dram_lat_r_push, dram_lat_r_pop})
        2'b10:   dram_lat_r_cnt_q <= dram_lat_r_cnt_q + (DRAM_LAT_R_PTR_W+1)'(1);
        2'b01:   dram_lat_r_cnt_q <= dram_lat_r_cnt_q - (DRAM_LAT_R_PTR_W+1)'(1);
        default: ;
      endcase
      dram_lat_r_credits_q <= dram_lat_r_credits_q
                            + (dram_lat_ar_hs ? dram_lat_ar_beats : '0)
                            + (dram_lat_aw_hs ? dram_lat_atop_beats : '0)
                            - (dram_lat_r_pop ? (DRAM_LAT_R_PTR_W+1)'(1) : '0);

      // Read burst per-transaction latency FSM
      if (!dram_lat_r_active_q) begin
        if (dram_lat_r_pop) begin
          dram_lat_r_delay_q  <= 32'd0;
          dram_lat_r_active_q <= !dram_lat_r_fifo_q[dram_lat_r_rptr_q].last;
        end else if (!dram_lat_r_fifo_empty && (dram_lat_r_delay_q < (dram_latency_eff - 32'd1))) begin
          dram_lat_r_delay_q <= dram_lat_r_delay_q + 32'd1;
        end
      end else begin
        if (dram_lat_r_pop && dram_lat_r_fifo_q[dram_lat_r_rptr_q].last) begin
          dram_lat_r_active_q <= 1'b0;
          dram_lat_r_delay_q  <= 32'd0;
        end
      end

      // B-response FIFO push / pop & credit tracking
      if (dram_lat_b_push) begin
        dram_lat_b_fifo_q[dram_lat_b_wptr_q] <= axi_dram_resp.b;
        dram_lat_b_ts_q[dram_lat_b_wptr_q]   <= dram_lat_now_q;
        dram_lat_b_wptr_q                    <= dram_lat_b_wptr_q + DRAM_LAT_B_PTR_W'(1);
      end
      if (dram_lat_b_pop) begin
        dram_lat_b_rptr_q <= dram_lat_b_rptr_q + DRAM_LAT_B_PTR_W'(1);
      end
      unique case ({dram_lat_b_push, dram_lat_b_pop})
        2'b10:   dram_lat_b_cnt_q <= dram_lat_b_cnt_q + (DRAM_LAT_B_PTR_W+1)'(1);
        2'b01:   dram_lat_b_cnt_q <= dram_lat_b_cnt_q - (DRAM_LAT_B_PTR_W+1)'(1);
        default: ;
      endcase
      dram_lat_b_credits_q <= dram_lat_b_credits_q
                            + (dram_lat_aw_hs ? (DRAM_LAT_B_PTR_W+1)'(1) : '0)
                            - (dram_lat_b_pop ? (DRAM_LAT_B_PTR_W+1)'(1) : '0);

      // Write B-response per-transaction latency counter
      if (dram_lat_b_pop) begin
        dram_lat_b_delay_q <= 32'd0;
      end else if (!dram_lat_b_fifo_empty && (dram_lat_b_delay_q < (dram_latency_eff - 32'd1))) begin
        dram_lat_b_delay_q <= dram_lat_b_delay_q + 32'd1;
      end
    end
  end

  always_ff @(posedge clk_i or negedge ndmreset_n) begin : p_dram_lat_now
    if (!ndmreset_n) dram_lat_now_q <= '0;
    else             dram_lat_now_q <= dram_lat_now_q + 64'd1;
  end

  // pragma translate_off
  // Benchmark region-of-interest monitor. Software marks regions with custom-use HINTs
  // (rd = x0, architecturally no-ops; see verif/tb/vlsu_bench/bench.h):
  //   slti  x0, x0, 1        region start        slti  x0, x0, 2   last vector op retired
  //   slti  x0, x0, 3        stores drained
  //   sltiu x0, rs1, id      rs1 = mcycle delta to region end   (1 <= id < 1024)
  //   sltiu x0, rs1, id+1024 rs1 = mcycle delta to drained; prints the [roi] line
  generate
    if (VLSU_MEM_BACKEND) begin : gen_roi_monitor
`ifndef VLSU_PRE_SKID_RTL  // define it to run this harness on RTL that predates the mem_req skid
      // host_drain_wcb_i and scalar loads rely on this: no store may hide in the mem_req skid
      a_skid_store_pending : assert property (@(posedge clk_i) disable iff (!ndmreset_n)
          i_ariane.gen_cvxif.gen_COPRO_EXAMPLE.i_vlsu_top.gen_private_vl1d_axi_backend.i_vlsu_vl1d_axi_adapter.i_core.skid_has_store
          |-> i_ariane.gen_cvxif.gen_COPRO_EXAMPLE.i_vlsu_top.vlsu_st_pending_o)
      else $error("[vl1d_skid] store in skid while vlsu_st_pending_o is low");
`endif
`ifndef VLSU_PRE_ORDER_RTL  // define it to run this harness on RTL without the WCB line interlock
      // No scalar store or AMO reaches the D$ while vector data of its 64 B line has no write response:
      // that data is older and would overwrite the scalar one.
      logic wcb_line_hit;
      always_comb begin
        wcb_line_hit = 1'b0;
        for (int unsigned i = 0; i < 4; i++) begin
          // 1..3: OPEN, DRAIN_AWW, WAIT_B
          if ((i_ariane.gen_cvxif.gen_COPRO_EXAMPLE.i_vlsu_top.gen_private_vl1d_axi_backend.i_vlsu_vl1d_axi_adapter.i_core.wcb_q[i].state inside {3'd1, 3'd2, 3'd3}) &&
              (i_ariane.gen_cvxif.gen_COPRO_EXAMPLE.i_vlsu_top.gen_private_vl1d_axi_backend.i_vlsu_vl1d_axi_adapter.i_core.wcb_q[i].line_addr == i_ariane.dcache_snoop_st_paddr[CVA6Cfg.PLEN-1:6]))
            wcb_line_hit = 1'b1;
        end
      end
      a_scalar_st_after_wcb : assert property (@(posedge clk_i) disable iff (!ndmreset_n)
          i_ariane.dcache_snoop_st_valid |-> !wcb_line_hit)
      else $fatal(1, "[wcb_order] scalar store overtook older vector data of its line");
      // The interlock only waits for AXI, so it always ends
      int unsigned st_hold_cyc_q;
      always_ff @(posedge clk_i or negedge ndmreset_n) begin
        if (!ndmreset_n) st_hold_cyc_q <= '0;
        else if (i_ariane.host_st_valid && i_ariane.host_st_conflict) st_hold_cyc_q <= st_hold_cyc_q + 1;
        else st_hold_cyc_q <= '0;
      end
      a_st_hold_ends : assert property (@(posedge clk_i) disable iff (!ndmreset_n) st_hold_cyc_q < 20000)
      else $fatal(1, "[wcb_order] scalar store held back forever");
`endif
      typedef logic [4:0][63:0] roi_cnt_t;
      roi_cnt_t roi_now, roi_t0_q, roi_t1_q, roi_t2_q;
      assign roi_now = {i_ariane.vl1d_wcb_flush, i_ariane.vl1d_rd_merge, i_ariane.vl1d_rd_miss, i_ariane.vl1d_rd_hit,
                        i_ariane.gen_cvxif.gen_COPRO_EXAMPLE.i_vlsu_top.vlsu_busy_cycles_q};
      // Blocking on purpose: both report hints can retire in the same cycle
      /* verilator lint_off BLKSEQ */
      logic [63:0] roi_mcycle;
      always_ff @(posedge clk_i or negedge ndmreset_n) begin : p_roi_monitor
        if (!ndmreset_n) begin
          roi_active_q <= 1'b0;
        end else begin
          for (int unsigned p = 0; p < CVA6Cfg.NrCommitPorts; p++) begin
            if (rvfi_instr[p].valid[0] && (rvfi_instr[p].insn[14:0] == 15'h2013)) begin
              unique case (rvfi_instr[p].insn[31:20])
                12'd1: begin roi_t0_q <= roi_now; roi_active_q <= 1'b1; end
                12'd2: roi_t1_q <= roi_now;
                12'd3: begin roi_t2_q <= roi_now; roi_active_q <= 1'b0; end
                default: ;
              endcase
            end else if (rvfi_instr[p].valid[0] && (rvfi_instr[p].insn[14:0] == 15'h3013)) begin
              if (rvfi_instr[p].insn[31:20] < 12'd1024) begin
                roi_mcycle = 64'(rvfi_instr[p].rs1_rdata);
              end else begin
                $display("[roi] id=%0d mcycle=%0d mcycle_drained=%0d vlsu_busy=%0d rd_hit=%0d rd_miss=%0d rd_merge=%0d wcb_flush=%0d",
                         rvfi_instr[p].insn[29:20], roi_mcycle, 64'(rvfi_instr[p].rs1_rdata),
                         roi_t1_q[0] - roi_t0_q[0], roi_t1_q[1] - roi_t0_q[1], roi_t1_q[2] - roi_t0_q[2],
                         roi_t1_q[3] - roi_t0_q[3], roi_t2_q[4] - roi_t0_q[4]);
              end
            end
          end
        end
      end
      /* verilator lint_on BLKSEQ */
    end else begin : gen_no_roi_monitor
      assign roi_active_q = 1'b0;
    end
  endgenerate

  final begin
    $display("[dram_latency] dram_latency=%0d mode=%s roi_only=%0d", dram_latency, dram_lat_mode, dram_lat_roi_only);
  end

  generate
    if (CVA6Cfg.MemSubsystem != config_pkg::MEM_OBI) begin : gen_l1d_perf_mon
      localparam int VLSU_SID = (CVA6Cfg.MmuPresent ? 1 : 0) + (CVA6Cfg.RVZCMT ? 1 : 0) + 3;

      logic [63:0] l1d_rd_hits;
      logic [63:0] l1d_rd_misses;
      logic [63:0] l1d_wr_hits;
      logic [63:0] l1d_wr_misses;
      logic [63:0] vlsu_l1d_rd_hits;
      logic [63:0] vlsu_l1d_rd_misses;
      logic [63:0] vlsu_l1d_wr_hits;
      logic [63:0] vlsu_l1d_wr_misses;

      logic evt_rd_req, evt_rd_miss, evt_wr_req, evt_wr_miss;
      logic st1_is_vlsu, st2_is_vlsu;
      logic prev_wr_miss_q;

      assign evt_rd_req  = i_ariane.i_cva6.gen_cache_subsystem.i_cache_subsystem.i_dcache.i_hpdcache.hpdcache_ctrl_i.evt_read_req_o;
      assign evt_rd_miss = i_ariane.i_cva6.gen_cache_subsystem.i_cache_subsystem.i_dcache.i_hpdcache.hpdcache_ctrl_i.evt_cache_read_miss_o;
      assign evt_wr_req  = i_ariane.i_cva6.gen_cache_subsystem.i_cache_subsystem.i_dcache.i_hpdcache.hpdcache_ctrl_i.evt_write_req_o;
      assign evt_wr_miss = i_ariane.i_cva6.gen_cache_subsystem.i_cache_subsystem.i_dcache.i_hpdcache.hpdcache_ctrl_i.evt_cache_write_miss_o;

      assign st1_is_vlsu = (int'(i_ariane.i_cva6.gen_cache_subsystem.i_cache_subsystem.i_dcache.i_hpdcache.hpdcache_ctrl_i.st1_req_q.req.sid) == VLSU_SID);
      assign st2_is_vlsu = (int'(i_ariane.i_cva6.gen_cache_subsystem.i_cache_subsystem.i_dcache.i_hpdcache.hpdcache_ctrl_i.st2_mshr_alloc_sid_q) == VLSU_SID);

      always_ff @(posedge clk_i or negedge ndmreset_n) begin : p_l1d_perf_cnt
        if (!ndmreset_n) begin
          l1d_rd_hits        <= 64'd0;
          l1d_rd_misses      <= 64'd0;
          l1d_wr_hits        <= 64'd0;
          l1d_wr_misses      <= 64'd0;
          vlsu_l1d_rd_hits   <= 64'd0;
          vlsu_l1d_rd_misses <= 64'd0;
          vlsu_l1d_wr_hits   <= 64'd0;
          vlsu_l1d_wr_misses <= 64'd0;
          prev_wr_miss_q     <= 1'b0;
        end else begin
          prev_wr_miss_q <= evt_wr_miss;

          // Exclude Stage-2 write-allocate MSHR allocations (evt_wr_miss on prior cycle)
          // so write misses are not double-counted as read misses.
          if (evt_rd_miss) begin
            if (!prev_wr_miss_q) begin
              l1d_rd_misses <= l1d_rd_misses + 64'd1;
              if (st2_is_vlsu) vlsu_l1d_rd_misses <= vlsu_l1d_rd_misses + 64'd1;
            end
          end else if (evt_rd_req) begin
            l1d_rd_hits <= l1d_rd_hits + 64'd1;
            if (st1_is_vlsu) vlsu_l1d_rd_hits <= vlsu_l1d_rd_hits + 64'd1;
          end

          if (evt_wr_miss) begin
            l1d_wr_misses <= l1d_wr_misses + 64'd1;
            if (st1_is_vlsu) vlsu_l1d_wr_misses <= vlsu_l1d_wr_misses + 64'd1;
          end else if (evt_wr_req) begin
            l1d_wr_hits <= l1d_wr_hits + 64'd1;
            if (st1_is_vlsu) vlsu_l1d_wr_hits <= vlsu_l1d_wr_hits + 64'd1;
          end
        end
      end

      final begin
        $display("[l1d_perf] l1d_rd_hits=%0d l1d_rd_misses=%0d l1d_wr_hits=%0d l1d_wr_misses=%0d l1d_hits=%0d l1d_misses=%0d vlsu_rd_hits=%0d vlsu_rd_misses=%0d vlsu_wr_hits=%0d vlsu_wr_misses=%0d",
                 l1d_rd_hits, l1d_rd_misses, l1d_wr_hits, l1d_wr_misses,
                 l1d_rd_hits + l1d_wr_hits, l1d_rd_misses + l1d_wr_misses,
                 vlsu_l1d_rd_hits, vlsu_l1d_rd_misses, vlsu_l1d_wr_hits, vlsu_l1d_wr_misses);
        if (VLSU_MEM_BACKEND) begin
          $display("[vl1d_perf] rd_hit=%0d rd_miss=%0d rd_merge=%0d snoop_inval=%0d mshr_poison=%0d wcb_flush=%0d host_inval=%0d mst_ar=%0d mst_aw=%0d scalar_rd_hit=%0d scalar_rd_miss=%0d",
                   i_ariane.vl1d_rd_hit, i_ariane.vl1d_rd_miss, i_ariane.vl1d_rd_merge,
                   i_ariane.vl1d_snoop_inval, i_ariane.vl1d_mshr_poison,
                   i_ariane.vl1d_wcb_flush, i_ariane.vl1d_host_inval,
                   axi_merger_mst_ar_cnt, axi_merger_mst_aw_cnt,
                   l1d_rd_hits - vlsu_l1d_rd_hits, l1d_rd_misses - vlsu_l1d_rd_misses);
        end
      end
    end
  endgenerate
  // pragma translate_on

  `AXI_ASSIGN_FROM_REQ(slave[0], axi_dram_req)
  `AXI_ASSIGN_TO_RESP(axi_dram_resp, slave[0])

  // -------------
  // Simulation Helper Functions
  // -------------
  // check for response errors
  always_ff @(posedge clk_i) begin : p_assert
    if (axi_ariane_req.r_ready &&
      axi_ariane_resp.r_valid &&
      axi_ariane_resp.r.resp inside {axi_pkg::RESP_DECERR, axi_pkg::RESP_SLVERR}) begin
      $warning("R Response Errored");
    end
    if (axi_ariane_req.b_ready &&
      axi_ariane_resp.b_valid &&
      axi_ariane_resp.b.resp inside {axi_pkg::RESP_DECERR, axi_pkg::RESP_SLVERR}) begin
      $warning("B Response Errored");
    end
  end

    cva6_iti #(
        .CVA6Cfg   (CVA6Cfg),
        .CAUSE_LEN  (iti_pkg::CAUSE_LEN),
        .ITYPE_LEN (iti_pkg::ITYPE_LEN),
        .IRETIRE_LEN (iti_pkg::IRETIRE_LEN),
        .block_mode(0),
        .rvfi_to_iti_t(rvfi_to_iti_t),
        .iti_to_encoder_t(iti_to_encoder_t)
    ) i_cva6_iti (
        .clk_i  (clk_i),
        .rst_ni (ndmreset_n),
        // inputs from rvfi
        .valid_i(rvfi_to_iti.valid),
        .rvfi_to_iti_i(rvfi_to_iti),
        .valid_o(),
        .iti_to_encoder_o(iti_to_encoder)
    );

    logic                    packet_valid;
    te_pkg::it_packet_type_e [0:0] packet_type;
    logic [te_pkg::P_LEN-1:0] packet_length;
    logic [te_pkg::PAYLOAD_LEN-1:0] packet_payload;

    rv_tracer #(
        .N(1),
        .ONLY_BRANCHES(1)
    ) i_encoder(
        .clk_i               (clk_i),
        .rst_ni              (rst_ni),
        .valid_i             (iti_to_encoder.valid),
        .itype_i             (iti_to_encoder.itype),
        .cause_i             (iti_to_encoder.cause),
        .tval_i              (iti_to_encoder.tval),
        .priv_i              (iti_to_encoder.priv),
        .iaddr_i             (iti_to_encoder.iaddr),
        .iretire_i           (iti_to_encoder.iretire),
        .ilastsize_i         (iti_to_encoder.ilastsize),
        .time_i              (iti_to_encoder.cycles),
        .tvec_i              ('0),
        .epc_i               ('0),
        .encapsulator_ready_i('1),
        .paddr_i             ('0),
        .pwrite_i            ('0),
        .psel_i              ('0),
        .penable_i           ('0),
        .pwdata_i            ('0),
        .packet_valid_o      (packet_valid),
        .packet_type_o       (packet_type),
        .packet_length_o     (packet_length),
        .packet_payload_o    (packet_payload),
        .stall_o             (),
        .pready_o            (),
        .prdata_o            ()
    );

    logic                           encap_valid;
    encap_pkg::encap_fifo_entry_s   encap_fifo_entry_i;
    encap_pkg::encap_fifo_entry_s   encap_fifo_entry_o;
    logic                           encap_fifo_full;
    logic                           encap_fifo_empty;
    logic                           encap_fifo_pop;

    encapsulator i_encapsulator (
        .clk_i              (clk_i),
        .valid_i            (packet_valid),
        .packet_length_i    (packet_length),
        .flow_i             ('0),
        .timestamp_present_i('1),
        //.srcid_i(),
        .timestamp_i        (rvfi_to_iti.cycles),
        //.type_i(),
        .trace_payload_i    (packet_payload),
        .valid_o            (encap_valid),
        .encap_fifo_entry_o (encap_fifo_entry_i)
    );

    // The slicer drains one packet every NUM_SLICES cycles while nothing holds
    // the encoder back, so a burst of taken branches can fill this FIFO. A packet
    // that finds it full is dropped: only the slice stream loses it, encaps.traces
    // is written before the FIFO.
    localparam int unsigned ENCAP_FIFO_DEPTH = 64;

    fifo_v3 # (
        .DEPTH(ENCAP_FIFO_DEPTH),
        .dtype(encap_pkg::encap_fifo_entry_s)
    ) i_fifo_encap (
        .clk_i     (clk_i),
        .rst_ni    (rst_ni),
        .flush_i   ('0),
        .testmode_i('0),
        .full_o    (encap_fifo_full),
        .empty_o   (encap_fifo_empty),
        .usage_o   (),
        .data_i    (encap_fifo_entry_i),
        .push_i    (encap_valid && !encap_fifo_full),
        .data_o    (encap_fifo_entry_o),
        .pop_i     (encap_fifo_pop)
    );

    // pragma translate_off
    int unsigned encap_fifo_dropped = 0;
    always_ff @(posedge clk_i) begin
        if (rst_ni && encap_valid && encap_fifo_full) begin
            if (encap_fifo_dropped == 0)
                $warning("Instruction trace: encapsulator FIFO full (DEPTH=%0d) at cycle %0d, packet dropped from the slice stream; encaps.traces stays complete",
                         ENCAP_FIFO_DEPTH, rvfi_to_iti.cycles);
            encap_fifo_dropped <= encap_fifo_dropped + 1;
        end
    end
    final begin
        if (encap_fifo_dropped != 0)
            $display("Instruction trace: %0d packet(s) dropped by the encapsulator FIFO (DEPTH=%0d)",
                     encap_fifo_dropped, ENCAP_FIFO_DEPTH);
    end
    // pragma translate_on
    localparam DATA_LEN = 8;

    logic                           slicer_valid;
    logic [DATA_LEN-1:0]            slice;
    logic [$clog2(DATA_LEN)-4:0]    valid_bytes;

    slicer_DPTI #(
        .SLICE_LEN(DATA_LEN),
        .NO_TIME ('0)
    ) i_slicer (
        .clk_i             (clk_i),
        .rst_ni            (rst_ni),
        .valid_i           (!encap_fifo_empty),
        .encap_fifo_entry_i(encap_fifo_entry_o),
        .fifo_full_i       ('0), // usrFull DPTI in ariane_xilinx
        .valid_o           (slicer_valid),
        .slice_o           (slice),
        .done_o            (encap_fifo_pop)
    );

  cva6_rvfi #(
      .CVA6Cfg   (CVA6Cfg),
      .rvfi_instr_t(rvfi_instr_t),
      .rvfi_csr_t(rvfi_csr_t),
      .rvfi_probes_instr_t(rvfi_probes_instr_t),
      .rvfi_probes_csr_t(rvfi_probes_csr_t),
      .rvfi_probes_t(rvfi_probes_t),
      .rvfi_to_iti_t(rvfi_to_iti_t)
  ) i_cva6_rvfi (
      .clk_i        (clk_i),
      .rst_ni       (rst_ni),
      .rvfi_probes_i(rvfi_probes),
      .rvfi_instr_o (rvfi_instr),
      .rvfi_to_iti_o   (rvfi_to_iti),
      .rvfi_csr_o   (rvfi_csr)
  );

  rvfi_tracer  #(
    .CVA6Cfg(CVA6Cfg),
    .rvfi_instr_t(rvfi_instr_t),
    .rvfi_csr_t(rvfi_csr_t),
    //
    .HART_ID(hart_id),
    .DEBUG_START(0),
    .DEBUG_STOP(0)
  ) i_rvfi_tracer (
    .clk_i(clk_i),
    .rst_ni(rst_ni),
    .rvfi_i(rvfi_instr),
    .rvfi_csr_i(rvfi_csr),
    .end_of_test_o(tracer_exit)
  );

`ifdef SPIKE_TANDEM
    spike #(
        .CVA6Cfg ( CVA6Cfg ),
        .rvfi_instr_t(rvfi_instr_t),
        .rvfi_csr_t(rvfi_csr_t)
    ) i_spike (
        .clk_i,
        .rst_ni,
        .clint_tick_i   ( rtc_i    ),
        .rvfi_i         ( rvfi_instr ),
        .rvfi_csr_i     ( rvfi_csr ),
        .end_of_test_o  ( tandem_exit )
    );
    initial begin
        $display("Running binary in tandem mode");
    end

    bit tandem_timeout_enable;
    bit [31:0] tandem_timeout;
    localparam TANDEM_TIMEOUT_THRESHOLD = 60;

    // Tandem timeout logic
    always_ff @(posedge clk_i) begin
        if(tandem_timeout > TANDEM_TIMEOUT_THRESHOLD)
            tandem_timeout_enable <= 0;
        else if (tracer_exit)
            tandem_timeout_enable <= 1;

        if (tandem_timeout_enable)
            tandem_timeout <= tandem_timeout + 1;
    end

    always_ff @(posedge clk_i) begin
        if (tandem_exit || (tandem_timeout > TANDEM_TIMEOUT_THRESHOLD)) begin
            rvfi_exit <= tracer_exit;
        end

    end
`else
    assign rvfi_exit = tracer_exit;
`endif

`ifdef VERILATOR
    initial begin
        string verbosity;
        if ($value$plusargs("UVM_VERBOSITY=%s",verbosity)) begin
          uvm_set_verbosity_level(verbosity);
          `uvm_info("ariane_testharness", $sformatf("Set UVM_VERBOSITY to %s", verbosity), UVM_NONE)
        end
    end
`endif


`ifdef AXI_SVA
  // AXI 4 Assertion IP integration - You will need to get your own copy of this IP if you want
  // to use it
  Axi4PC #(
    .DATA_WIDTH(ariane_axi_soc::DataWidth),
    .WID_WIDTH(ariane_axi_soc::IdWidthSlave),
    .RID_WIDTH(ariane_axi_soc::IdWidthSlave),
    .AWUSER_WIDTH(ariane_axi_soc::UserWidth),
    .WUSER_WIDTH(ariane_axi_soc::UserWidth),
    .BUSER_WIDTH(ariane_axi_soc::UserWidth),
    .ARUSER_WIDTH(ariane_axi_soc::UserWidth),
    .RUSER_WIDTH(ariane_axi_soc::UserWidth),
    .ADDR_WIDTH(ariane_axi_soc::AddrWidth)
  ) i_Axi4PC (
    .ACLK(clk_i),
    .ARESETn(ndmreset_n),
    .AWID(dram.aw_id),
    .AWADDR(dram.aw_addr),
    .AWLEN(dram.aw_len),
    .AWSIZE(dram.aw_size),
    .AWBURST(dram.aw_burst),
    .AWLOCK(dram.aw_lock),
    .AWCACHE(dram.aw_cache),
    .AWPROT(dram.aw_prot),
    .AWQOS(dram.aw_qos),
    .AWREGION(dram.aw_region),
    .AWUSER(dram.aw_user),
    .AWVALID(dram.aw_valid),
    .AWREADY(dram.aw_ready),
    .WLAST(dram.w_last),
    .WDATA(dram.w_data),
    .WSTRB(dram.w_strb),
    .WUSER(dram.w_user),
    .WVALID(dram.w_valid),
    .WREADY(dram.w_ready),
    .BID(dram.b_id),
    .BRESP(dram.b_resp),
    .BUSER(dram.b_user),
    .BVALID(dram.b_valid),
    .BREADY(dram.b_ready),
    .ARID(dram.ar_id),
    .ARADDR(dram.ar_addr),
    .ARLEN(dram.ar_len),
    .ARSIZE(dram.ar_size),
    .ARBURST(dram.ar_burst),
    .ARLOCK(dram.ar_lock),
    .ARCACHE(dram.ar_cache),
    .ARPROT(dram.ar_prot),
    .ARQOS(dram.ar_qos),
    .ARREGION(dram.ar_region),
    .ARUSER(dram.ar_user),
    .ARVALID(dram.ar_valid),
    .ARREADY(dram.ar_ready),
    .RID(dram.r_id),
    .RLAST(dram.r_last),
    .RDATA(dram.r_data),
    .RRESP(dram.r_resp),
    .RUSER(dram.r_user),
    .RVALID(dram.r_valid),
    .RREADY(dram.r_ready),
    .CACTIVE('0),
    .CSYSREQ('0),
    .CSYSACK('0)
  );
`endif
endmodule
