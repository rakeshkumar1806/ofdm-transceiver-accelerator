// ============================================================================
// cp_insertion.sv — Cyclic Prefix Insertion Engine
// Programmable CP length: 4, 8, or 16 samples
// Dual-port circular buffer with state machine
// AXI4-Stream input/output
// ============================================================================
module cp_insertion
  import pkg_ofdm::*;
(
  input  logic              clk,
  input  logic              rst_n,
  input  logic [1:0]        cp_sel,   // CP_4/CP_8/CP_16

  // Slave AXI4-Stream
  input  logic [AXIS_CORE_W-1:0] s_tdata,
  input  logic              s_tvalid,
  output logic              s_tready,
  input  logic              s_tlast,

  // Master AXI4-Stream
  output logic [AXIS_CORE_W-1:0] m_tdata,
  output logic              m_tvalid,
  input  logic              m_tready,
  output logic              m_tlast
);

  // ---- CP Length Decoder ----
  logic [4:0] cp_len;
  always_comb begin
    case (cp_sel)
      CP_4:    cp_len = 5'd4;
      CP_8:    cp_len = 5'd8;
      CP_16:   cp_len = 5'd16;
      default: cp_len = 5'd4;
    endcase
  end

  // ---- Circular Buffer (64 samples) ----
  logic [AXIS_CORE_W-1:0] symbol_buf [0:FFT_N-1];
  logic [5:0]             wr_ptr;
  logic [5:0]             rd_ptr;

  // ---- State Machine ----
  typedef enum logic [1:0] {
    ST_CAPTURE = 2'b00,   // Capture 64 IFFT samples
    ST_PREFIX  = 2'b01,   // Output CP (tail of symbol)
    ST_PAYLOAD = 2'b10    // Output full symbol
  } state_t;

  state_t state, state_next;
  logic [5:0] sample_cnt;
  logic       cnt_done;

  // State transitions
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n)
      state <= ST_CAPTURE;
    else
      state <= state_next;
  end

  always_comb begin
    state_next = state;
    case (state)
      ST_CAPTURE: if (sample_cnt == 6'd63 && s_tvalid && s_tready)
                    state_next = ST_PREFIX;
      ST_PREFIX:  if (cnt_done && m_tvalid && m_tready)
                    state_next = ST_PAYLOAD;
      ST_PAYLOAD: if (sample_cnt == 6'd63 && m_tvalid && m_tready)
                    state_next = ST_CAPTURE;
      default:    state_next = ST_CAPTURE;
    endcase
  end

  // ---- Sample Counter ----
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      sample_cnt <= '0;
    end else begin
      case (state)
        ST_CAPTURE: begin
          if (s_tvalid && s_tready) begin
            if (sample_cnt == 6'd63)
              sample_cnt <= '0;
            else
              sample_cnt <= sample_cnt + 1;
          end
        end
        ST_PREFIX: begin
          if (m_tvalid && m_tready) begin
            if (cnt_done)
              sample_cnt <= '0;
            else
              sample_cnt <= sample_cnt + 1;
          end
        end
        ST_PAYLOAD: begin
          if (m_tvalid && m_tready) begin
            if (sample_cnt == 6'd63)
              sample_cnt <= '0;
            else
              sample_cnt <= sample_cnt + 1;
          end
        end
        default: sample_cnt <= '0;
      endcase
    end
  end

  // cnt_done is a simple comparator — combinational is fine at 300 MHz
  assign cnt_done = (sample_cnt == {1'b0, cp_len} - 1);

  // ---- Buffer Write (during CAPTURE) ----
  always_ff @(posedge clk) begin
    if (state == ST_CAPTURE && s_tvalid && s_tready)
      symbol_buf[sample_cnt] <= s_tdata;
  end

  // ---- Read Pointer for PREFIX (reads from tail) ----
  // Register the address to break the cp_len → adder → RAM address path
  logic [5:0] prefix_rd_addr;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n)
      prefix_rd_addr <= '0;
    else
      prefix_rd_addr <= (FFT_N[5:0] - {1'b0, cp_len}) + sample_cnt;
  end

  // ---- Output MUX ----
  logic [AXIS_CORE_W-1:0] rd_data;

  always_comb begin
    case (state)
      ST_PREFIX:  rd_data = symbol_buf[prefix_rd_addr];
      ST_PAYLOAD: rd_data = symbol_buf[sample_cnt];
      default:    rd_data = '0;
    endcase
  end

  // ---- AXI4-Stream Handshake ----
  assign s_tready = (state == ST_CAPTURE);
  assign m_tdata  = rd_data;
  assign m_tvalid = (state == ST_PREFIX) || (state == ST_PAYLOAD);
  assign m_tlast  = (state == ST_PAYLOAD) && (sample_cnt == 6'd63);

endmodule
