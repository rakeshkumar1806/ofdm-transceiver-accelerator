// ============================================================================
// sync_2ff.sv — 2-Flop Synchronizer for CDC
// Parameterized width, double-register synchronizer
// ============================================================================
module sync_2ff #(
  parameter int WIDTH = 1
)(
  input  logic             clk_dst,
  input  logic             rst_n,
  input  logic [WIDTH-1:0] d_in,
  output logic [WIDTH-1:0] d_out
);

  (* ASYNC_REG = "TRUE" *) logic [WIDTH-1:0] sync_r1;
  (* ASYNC_REG = "TRUE" *) logic [WIDTH-1:0] sync_r2;

  always_ff @(posedge clk_dst or negedge rst_n) begin
    if (!rst_n) begin
      sync_r1 <= '0;
      sync_r2 <= '0;
    end else begin
      sync_r1 <= d_in;
      sync_r2 <= sync_r1;
    end
  end

  assign d_out = sync_r2;

endmodule
