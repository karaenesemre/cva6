// Copyright 2026
// Standalone wrapper for Verilator self-checking testbench of axi_burst_merger (Phase 1A + 1B)

module tb_axi_burst_merger_wrap #(
    parameter bit          ENABLE_COALESCE        = 1'b1,
    parameter int unsigned WATCHDOG_CYCLES        = 3,
    parameter              ARID_COALESCE_MASK     = '0,
    parameter              ARID_COALESCE_MATCH    = '0,
    parameter              AWID_COALESCE_MASK     = '0,
    parameter              AWID_COALESCE_MATCH    = '0,
    parameter bit          REQUIRE_FULL_CACHEABLE = 1'b1,
    parameter int unsigned WBUF_DEPTH             = 32,
    parameter int unsigned ID_WIDTH               = 4,
    parameter int unsigned ADDR_WIDTH             = 64,
    parameter int unsigned DATA_WIDTH             = 64,
    parameter int unsigned USER_WIDTH             = 4
) (
    input  logic                    clk_i,
    input  logic                    rst_ni,

    // Slave AW
    input  logic [ID_WIDTH-1:0]     slv_aw_id,
    input  logic [ADDR_WIDTH-1:0]   slv_aw_addr,
    input  logic [7:0]              slv_aw_len,
    input  logic [2:0]              slv_aw_size,
    input  logic [1:0]              slv_aw_burst,
    input  logic                    slv_aw_lock,
    input  logic [3:0]              slv_aw_cache,
    input  logic [2:0]              slv_aw_prot,
    input  logic [3:0]              slv_aw_qos,
    input  logic [3:0]              slv_aw_region,
    input  logic [5:0]              slv_aw_atop,
    input  logic [USER_WIDTH-1:0]   slv_aw_user,
    input  logic                    slv_aw_valid,
    output logic                    slv_aw_ready,

    // Master AW
    output logic [ID_WIDTH-1:0]     mst_aw_id,
    output logic [ADDR_WIDTH-1:0]   mst_aw_addr,
    output logic [7:0]              mst_aw_len,
    output logic [2:0]              mst_aw_size,
    output logic [1:0]              mst_aw_burst,
    output logic                    mst_aw_lock,
    output logic [3:0]              mst_aw_cache,
    output logic [2:0]              mst_aw_prot,
    output logic [3:0]              mst_aw_qos,
    output logic [3:0]              mst_aw_region,
    output logic [5:0]              mst_aw_atop,
    output logic [USER_WIDTH-1:0]   mst_aw_user,
    output logic                    mst_aw_valid,
    input  logic                    mst_aw_ready,

    // Slave W
    input  logic [DATA_WIDTH-1:0]   slv_w_data,
    input  logic [DATA_WIDTH/8-1:0] slv_w_strb,
    input  logic                    slv_w_last,
    input  logic [USER_WIDTH-1:0]   slv_w_user,
    input  logic                    slv_w_valid,
    output logic                    slv_w_ready,

    // Master W
    output logic [DATA_WIDTH-1:0]   mst_w_data,
    output logic [DATA_WIDTH/8-1:0] mst_w_strb,
    output logic                    mst_w_last,
    output logic [USER_WIDTH-1:0]   mst_w_user,
    output logic                    mst_w_valid,
    input  logic                    mst_w_ready,

    // Slave B
    output logic [ID_WIDTH-1:0]     slv_b_id,
    output logic [1:0]              slv_b_resp,
    output logic [USER_WIDTH-1:0]   slv_b_user,
    output logic                    slv_b_valid,
    input  logic                    slv_b_ready,

    // Master B
    input  logic [ID_WIDTH-1:0]     mst_b_id,
    input  logic [1:0]              mst_b_resp,
    input  logic [USER_WIDTH-1:0]   mst_b_user,
    input  logic                    mst_b_valid,
    output logic                    mst_b_ready,

    // Slave AR
    input  logic [ID_WIDTH-1:0]     slv_ar_id,
    input  logic [ADDR_WIDTH-1:0]   slv_ar_addr,
    input  logic [7:0]              slv_ar_len,
    input  logic [2:0]              slv_ar_size,
    input  logic [1:0]              slv_ar_burst,
    input  logic                    slv_ar_lock,
    input  logic [3:0]              slv_ar_cache,
    input  logic [2:0]              slv_ar_prot,
    input  logic [3:0]              slv_ar_qos,
    input  logic [3:0]              slv_ar_region,
    input  logic [USER_WIDTH-1:0]   slv_ar_user,
    input  logic                    slv_ar_valid,
    output logic                    slv_ar_ready,

    // Master AR
    output logic [ID_WIDTH-1:0]     mst_ar_id,
    output logic [ADDR_WIDTH-1:0]   mst_ar_addr,
    output logic [7:0]              mst_ar_len,
    output logic [2:0]              mst_ar_size,
    output logic [1:0]              mst_ar_burst,
    output logic                    mst_ar_lock,
    output logic [3:0]              mst_ar_cache,
    output logic [2:0]              mst_ar_prot,
    output logic [3:0]              mst_ar_qos,
    output logic [3:0]              mst_ar_region,
    output logic [USER_WIDTH-1:0]   mst_ar_user,
    output logic                    mst_ar_valid,
    input  logic                    mst_ar_ready,

    // Slave R
    output logic [ID_WIDTH-1:0]     slv_r_id,
    output logic [DATA_WIDTH-1:0]   slv_r_data,
    output logic [1:0]              slv_r_resp,
    output logic                    slv_r_last,
    output logic [USER_WIDTH-1:0]   slv_r_user,
    output logic                    slv_r_valid,
    input  logic                    slv_r_ready,

    // Master R
    input  logic [ID_WIDTH-1:0]     mst_r_id,
    input  logic [DATA_WIDTH-1:0]   mst_r_data,
    input  logic [1:0]              mst_r_resp,
    input  logic                    mst_r_last,
    input  logic [USER_WIDTH-1:0]   mst_r_user,
    input  logic                    mst_r_valid,
    output logic                    mst_r_ready,

    // Perf counters
    output logic [63:0]             slv_ar_cnt_o,
    output logic [63:0]             mst_ar_cnt_o,
    output logic [63:0]             merged_ar_cnt_o,
    output logic [63:0]             slv_aw_cnt_o,
    output logic [63:0]             mst_aw_cnt_o,
    output logic [63:0]             merged_aw_cnt_o
);

  localparam int unsigned STRB_WIDTH = DATA_WIDTH / 8;

  typedef struct packed {
    logic [ID_WIDTH-1:0]   id;
    logic [ADDR_WIDTH-1:0] addr;
    logic [7:0]            len;
    logic [2:0]            size;
    logic [1:0]            burst;
    logic                  lock;
    logic [3:0]            cache;
    logic [2:0]            prot;
    logic [3:0]            qos;
    logic [3:0]            region;
    logic [5:0]            atop;
    logic [USER_WIDTH-1:0] user;
  } aw_chan_t;

  typedef struct packed {
    logic [DATA_WIDTH-1:0] data;
    logic [STRB_WIDTH-1:0] strb;
    logic                  last;
    logic [USER_WIDTH-1:0] user;
  } w_chan_t;

  typedef struct packed {
    logic [ID_WIDTH-1:0]   id;
    logic [1:0]            resp;
    logic [USER_WIDTH-1:0] user;
  } b_chan_t;

  typedef struct packed {
    logic [ID_WIDTH-1:0]   id;
    logic [ADDR_WIDTH-1:0] addr;
    logic [7:0]            len;
    logic [2:0]            size;
    logic [1:0]            burst;
    logic                  lock;
    logic [3:0]            cache;
    logic [2:0]            prot;
    logic [3:0]            qos;
    logic [3:0]            region;
    logic [USER_WIDTH-1:0] user;
  } ar_chan_t;

  typedef struct packed {
    logic [ID_WIDTH-1:0]   id;
    logic [DATA_WIDTH-1:0] data;
    logic [1:0]            resp;
    logic                  last;
    logic [USER_WIDTH-1:0] user;
  } r_chan_t;

  typedef struct packed {
    aw_chan_t aw;
    logic     aw_valid;
    w_chan_t  w;
    logic     w_valid;
    logic     b_ready;
    ar_chan_t ar;
    logic     ar_valid;
    logic     r_ready;
  } axi_req_t;

  typedef struct packed {
    logic    aw_ready;
    logic    ar_ready;
    logic    w_ready;
    logic    b_valid;
    b_chan_t b;
    logic    r_valid;
    r_chan_t r;
  } axi_resp_t;

  axi_req_t  slv_req;
  axi_req_t  mst_req;
  axi_resp_t slv_resp;
  axi_resp_t mst_resp;

  always_comb begin
    slv_req           = '0;
    slv_req.aw.id     = slv_aw_id;
    slv_req.aw.addr   = slv_aw_addr;
    slv_req.aw.len    = slv_aw_len;
    slv_req.aw.size   = slv_aw_size;
    slv_req.aw.burst  = slv_aw_burst;
    slv_req.aw.lock   = slv_aw_lock;
    slv_req.aw.cache  = slv_aw_cache;
    slv_req.aw.prot   = slv_aw_prot;
    slv_req.aw.qos    = slv_aw_qos;
    slv_req.aw.region = slv_aw_region;
    slv_req.aw.atop   = slv_aw_atop;
    slv_req.aw.user   = slv_aw_user;
    slv_req.aw_valid  = slv_aw_valid;

    slv_req.w.data    = slv_w_data;
    slv_req.w.strb    = slv_w_strb;
    slv_req.w.last    = slv_w_last;
    slv_req.w.user    = slv_w_user;
    slv_req.w_valid   = slv_w_valid;
    slv_req.b_ready   = slv_b_ready;

    slv_req.ar.id     = slv_ar_id;
    slv_req.ar.addr   = slv_ar_addr;
    slv_req.ar.len    = slv_ar_len;
    slv_req.ar.size   = slv_ar_size;
    slv_req.ar.burst  = slv_ar_burst;
    slv_req.ar.lock   = slv_ar_lock;
    slv_req.ar.cache  = slv_ar_cache;
    slv_req.ar.prot   = slv_ar_prot;
    slv_req.ar.qos    = slv_ar_qos;
    slv_req.ar.region = slv_ar_region;
    slv_req.ar.user   = slv_ar_user;
    slv_req.ar_valid  = slv_ar_valid;
    slv_req.r_ready   = slv_r_ready;

    mst_resp          = '0;
    mst_resp.aw_ready = mst_aw_ready;
    mst_resp.w_ready  = mst_w_ready;
    mst_resp.b_valid  = mst_b_valid;
    mst_resp.b.id     = mst_b_id;
    mst_resp.b.resp   = mst_b_resp;
    mst_resp.b.user   = mst_b_user;

    mst_resp.ar_ready = mst_ar_ready;
    mst_resp.r_valid  = mst_r_valid;
    mst_resp.r.id     = mst_r_id;
    mst_resp.r.data   = mst_r_data;
    mst_resp.r.resp   = mst_r_resp;
    mst_resp.r.last   = mst_r_last;
    mst_resp.r.user   = mst_r_user;
  end

  axi_burst_merger #(
    .ENABLE_COALESCE        ( ENABLE_COALESCE        ),
    .WATCHDOG_CYCLES        ( WATCHDOG_CYCLES        ),
    .ARID_COALESCE_MASK     ( ARID_COALESCE_MASK     ),
    .ARID_COALESCE_MATCH    ( ARID_COALESCE_MATCH    ),
    .AWID_COALESCE_MASK     ( AWID_COALESCE_MASK     ),
    .AWID_COALESCE_MATCH    ( AWID_COALESCE_MATCH    ),
    .REQUIRE_FULL_CACHEABLE ( REQUIRE_FULL_CACHEABLE ),
    .WBUF_DEPTH             ( WBUF_DEPTH             ),
    .axi_req_t              ( axi_req_t              ),
    .axi_resp_t             ( axi_resp_t             )
  ) i_dut (
    .clk_i           ( clk_i           ),
    .rst_ni          ( rst_ni          ),
    .slv_req_i       ( slv_req         ),
    .slv_resp_o      ( slv_resp        ),
    .mst_req_o       ( mst_req         ),
    .mst_resp_i      ( mst_resp        ),
    .slv_ar_cnt_o    ( slv_ar_cnt_o    ),
    .mst_ar_cnt_o    ( mst_ar_cnt_o    ),
    .merged_ar_cnt_o ( merged_ar_cnt_o ),
    .slv_aw_cnt_o    ( slv_aw_cnt_o    ),
    .mst_aw_cnt_o    ( mst_aw_cnt_o    ),
    .merged_aw_cnt_o ( merged_aw_cnt_o )
  );

  assign slv_aw_ready  = slv_resp.aw_ready;
  assign mst_aw_id     = mst_req.aw.id;
  assign mst_aw_addr   = mst_req.aw.addr;
  assign mst_aw_len    = mst_req.aw.len;
  assign mst_aw_size   = mst_req.aw.size;
  assign mst_aw_burst  = mst_req.aw.burst;
  assign mst_aw_lock   = mst_req.aw.lock;
  assign mst_aw_cache  = mst_req.aw.cache;
  assign mst_aw_prot   = mst_req.aw.prot;
  assign mst_aw_qos    = mst_req.aw.qos;
  assign mst_aw_region = mst_req.aw.region;
  assign mst_aw_atop   = mst_req.aw.atop;
  assign mst_aw_user   = mst_req.aw.user;
  assign mst_aw_valid  = mst_req.aw_valid;

  assign slv_w_ready   = slv_resp.w_ready;
  assign mst_w_data    = mst_req.w.data;
  assign mst_w_strb    = mst_req.w.strb;
  assign mst_w_last    = mst_req.w.last;
  assign mst_w_user    = mst_req.w.user;
  assign mst_w_valid   = mst_req.w_valid;

  assign slv_b_id      = slv_resp.b.id;
  assign slv_b_resp    = slv_resp.b.resp;
  assign slv_b_user    = slv_resp.b.user;
  assign slv_b_valid   = slv_resp.b_valid;
  assign mst_b_ready   = mst_req.b_ready;

  assign slv_ar_ready  = slv_resp.ar_ready;
  assign mst_ar_id     = mst_req.ar.id;
  assign mst_ar_addr   = mst_req.ar.addr;
  assign mst_ar_len    = mst_req.ar.len;
  assign mst_ar_size   = mst_req.ar.size;
  assign mst_ar_burst  = mst_req.ar.burst;
  assign mst_ar_lock   = mst_req.ar.lock;
  assign mst_ar_cache  = mst_req.ar.cache;
  assign mst_ar_prot   = mst_req.ar.prot;
  assign mst_ar_qos    = mst_req.ar.qos;
  assign mst_ar_region = mst_req.ar.region;
  assign mst_ar_user   = mst_req.ar.user;
  assign mst_ar_valid  = mst_req.ar_valid;

  assign slv_r_id      = slv_resp.r.id;
  assign slv_r_data    = slv_resp.r.data;
  assign slv_r_resp    = slv_resp.r.resp;
  assign slv_r_last    = slv_resp.r.last;
  assign slv_r_user    = slv_resp.r.user;
  assign slv_r_valid   = slv_resp.r_valid;
  assign mst_r_ready   = mst_req.r_ready;

endmodule
