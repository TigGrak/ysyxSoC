module bitrev (
  input  sck,
  input  ss,
  input  mosi,
  output miso
);
  reg [3:0] bit_cnt;
  reg [7:0] shift_reg;
  always @(posedge sck or posedge ss) begin
    if (ss) begin
      bit_cnt <= 4'b0;
      shift_reg <= 8'b0;
    end 
    else begin
    if (bit_cnt < 8) begin
        shift_reg <= {shift_reg[6:0], mosi};
      end
      bit_cnt <= bit_cnt + 1;
    end
    end
  assign miso = ss ? 1'b1 : 
             ({1'b0, bit_cnt} >= 5'd8) ? shift_reg[bit_cnt[2:0]] : 1'b1;
endmodule
