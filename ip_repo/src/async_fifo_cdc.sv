// ============================================================================
// async_fifo_cdc.sv — Asynchronous FIFO with Gray-Code Pointers
// Clock Domain Crossing bridge for AXI4-Stream interfaces
// ============================================================================
module async_fifo_cdc #(
  parameter int DATA_W = 8,
  parameter int DEPTH  = 16,
  parameter int ADDR_W = $clog2(DEPTH)
)(
  // Write side (clk_wr domain)
  input  logic              clk_wr,
  input  logic              rst_wr_n,
  input  logic [DATA_W-1:0] wr_data,
  input  logic              wr_valid,
  output logic              wr_ready,

  // Read side (clk_rd domain)
  input  logic              clk_rd,
  input  logic              rst_rd_n,
  output logic [DATA_W-1:0] rd_data,
  output logic              rd_valid,
  input  logic              rd_ready
);

  // ---- Dual-Port RAM ----
  logic [DATA_W-1:0] mem [0:DEPTH-1];

  // ---- Write Pointer (binary & gray) ----
  logic [ADDR_W:0] wr_ptr_bin, wr_ptr_bin_next;
  logic [ADDR_W:0] wr_ptr_gray, wr_ptr_gray_next;
  logic [ADDR_W:0] wr_ptr_gray_sync; // gray ptr synchronized to rd domain

  // ---- Read Pointer (binary & gray) ----
  logic [ADDR_W:0] rd_ptr_bin, rd_ptr_bin_next;
  logic [ADDR_W:0] rd_ptr_gray, rd_ptr_gray_next;
  logic [ADDR_W:0] rd_ptr_gray_sync; // gray ptr synchronized to wr domain

  // ---- Status Flags ----
  logic full, empty;
  logic wr_en, rd_en;

  // ---- Binary to Gray Conversion ----
  function automatic logic [ADDR_W:0] bin2gray(input logic [ADDR_W:0] bin);
    return bin ^ (bin >> 1);
  endfunction

  // ---- Write Logic ----
  assign wr_en   = wr_valid & wr_ready;
  assign wr_ready = ~full;
  assign wr_ptr_bin_next  = wr_ptr_bin + (ADDR_W+1)'(wr_en);
  assign wr_ptr_gray_next = bin2gray(wr_ptr_bin_next);

  always_ff @(posedge clk_wr or negedge rst_wr_n) begin
    if (!rst_wr_n) begin
      wr_ptr_bin  <= '0;
      wr_ptr_gray <= '0;
    end else begin
      wr_ptr_bin  <= wr_ptr_bin_next;
      wr_ptr_gray <= wr_ptr_gray_next;
    end
  end

  // Write to memory
  always_ff @(posedge clk_wr) begin
    if (wr_en)
      mem[wr_ptr_bin[ADDR_W-1:0]] <= wr_data;
  end

  // ---- Read Logic ----
  assign rd_en   = rd_valid & rd_ready;
  assign rd_valid = ~empty;
  assign rd_ptr_bin_next  = rd_ptr_bin + (ADDR_W+1)'(rd_en);
  assign rd_ptr_gray_next = bin2gray(rd_ptr_bin_next);

  always_ff @(posedge clk_rd or negedge rst_rd_n) begin
    if (!rst_rd_n) begin
      rd_ptr_bin  <= '0;
      rd_ptr_gray <= '0;
    end else begin
      rd_ptr_bin  <= rd_ptr_bin_next;
      rd_ptr_gray <= rd_ptr_gray_next;
    end
  end

  // Read from memory
  assign rd_data = mem[rd_ptr_bin[ADDR_W-1:0]];

  // ---- Synchronizers ----
  // Write gray pointer → Read domain
  sync_2ff #(.WIDTH(ADDR_W+1)) u_sync_wr2rd (
    .clk_dst (clk_rd),
    .rst_n   (rst_rd_n),
    .d_in    (wr_ptr_gray),
    .d_out   (wr_ptr_gray_sync)
  );

  // Read gray pointer → Write domain
  sync_2ff #(.WIDTH(ADDR_W+1)) u_sync_rd2wr (
    .clk_dst (clk_wr),
    .rst_n   (rst_wr_n),
    .d_in    (rd_ptr_gray),
    .d_out   (rd_ptr_gray_sync)
  );

  // ---- Full & Empty Flags ----
  // Full: MSB and MSB-1 differ, rest same (gray code comparison)
  assign full  = (wr_ptr_gray[ADDR_W]     != rd_ptr_gray_sync[ADDR_W]) &&
                 (wr_ptr_gray[ADDR_W-1]   != rd_ptr_gray_sync[ADDR_W-1]) &&
                 (wr_ptr_gray[ADDR_W-2:0] == rd_ptr_gray_sync[ADDR_W-2:0]);

  // Empty: pointers are identical
  assign empty = (rd_ptr_gray == wr_ptr_gray_sync);

endmodule
