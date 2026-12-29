// Copyright 2026
//
// Licensed under the Solderpad Hardware Licence, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
// You may obtain a copy of the License at https://solderpad.org/licenses/
//
// Description: Host-Agnostic & Memory-Backend-Agnostic Interface Package for VPU/VLSU.
//              Defines vendor-neutral structs and canonical parameter defaults for:
//                1. Host control interface (issue / commit / result)
//                2. Memory backend request / response interface
//                3. Explicit host <-> VLSU ordering handshake

package vlsu_if_pkg;

  // Canonical default widths (overrideable via module parameters where applicable)
  localparam int unsigned VLSU_HOST_XLEN   = 64;
  localparam int unsigned VLSU_HOST_ID_W   = 8;
  localparam int unsigned VLSU_HOST_HART_W = 64;

  localparam int unsigned VLSU_ADDR_W      = 56;
  localparam int unsigned VLSU_DATA_W      = 64;
  localparam int unsigned VLSU_BE_W        = VLSU_DATA_W / 8;
  localparam int unsigned VLSU_TID_W       = 4;

  // ---------------------------------------------------------------------------
  // 1. Host-Agnostic Control Interface (Issue / Commit / Result)
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic [31:0]                  instr;
    logic [VLSU_HOST_ID_W-1:0]    id;
    logic [VLSU_HOST_HART_W-1:0]  hartid;
    logic [VLSU_HOST_XLEN-1:0]    rs0;
    logic [VLSU_HOST_XLEN-1:0]    rs1;
    logic [1:0]                   rs_valid;
  } vlsu_host_issue_req_t;

  typedef struct packed {
    logic       claimed;       // 1 = opcode belongs to VPU (accepted or illegal VPU op)
    logic       accept;        // 1 = legal VPU instruction accepted
    logic       writeback;     // 1 = scalar destination rd writeback on result channel
    logic [1:0] register_read; // [0] = rs1 required, [1] = rs2 required
    logic       exc;           // 1 = result may carry an exception (fault-only-first element 0)
  } vlsu_host_issue_resp_t;

  typedef struct packed {
    logic [VLSU_HOST_ID_W-1:0]    id;
    logic [VLSU_HOST_HART_W-1:0]  hartid;
    logic                         commit_kill;
  } vlsu_host_commit_t;

  typedef struct packed {
    logic [VLSU_HOST_ID_W-1:0]    id;
    logic [VLSU_HOST_HART_W-1:0]  hartid;
    logic [VLSU_HOST_XLEN-1:0]    data;
    logic [4:0]                   rd;
    logic                         we;
    logic                         exc;
    logic [5:0]                   exccode;
  } vlsu_host_result_t;

  // ---------------------------------------------------------------------------
  // 2. Memory-Backend-Agnostic Request / Response Interface
  // ---------------------------------------------------------------------------
  typedef enum logic [1:0] {
    VLSU_MEM_OP_LOAD  = 2'd0,
    VLSU_MEM_OP_STORE = 2'd1
  } vlsu_mem_op_e;

  typedef struct packed {
    vlsu_mem_op_e             op;
    logic [VLSU_ADDR_W-1:0]   addr;
    logic [2:0]               size;
    logic [VLSU_BE_W-1:0]     be;
    logic [VLSU_DATA_W-1:0]   wdata;
    logic [VLSU_TID_W-1:0]    tid;
    logic                     cacheable;
    logic                     bufferable;
    logic                     idempotent;
  } vlsu_mem_req_t;

  typedef struct packed {
    logic [VLSU_DATA_W-1:0]   rdata;
    logic [VLSU_TID_W-1:0]    tid;
    logic                     error;
    logic                     aborted;
  } vlsu_mem_rsp_t;

  // ---------------------------------------------------------------------------
  // 3. Explicit Host <-> VLSU Ordering Handshake Bundle
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic                     host_stbuf_empty;
    logic                     vlsu_st_pending;
    logic                     vlsu_st_addr_valid;
    logic [VLSU_ADDR_W-1:0]   vlsu_st_addr;
  } vlsu_order_sync_t;

endpackage
