// define this macro to enable fast behavior simulation
// for flash by skipping SPI transfers
//`define FAST_FLASH 1

module spi_top_apb #(
  parameter flash_addr_start = 32'h30000000,
  parameter flash_addr_end   = 32'h3fffffff,
  parameter spi_ss_num       = 8
) (
  input         clock,
  input         reset,
  input  [31:0] in_paddr,
  input         in_psel,
  input         in_penable,
  input  [2:0]  in_pprot,
  input         in_pwrite,
  input  [31:0] in_pwdata,
  input  [3:0]  in_pstrb,
  output        in_pready,
  output [31:0] in_prdata,
  output        in_pslverr,

  output                  spi_sck,
  output [spi_ss_num-1:0] spi_ss,
  output                  spi_mosi,
  input                   spi_miso,
  output                  spi_irq_out
);

`ifdef FAST_FLASH

wire [31:0] data;
parameter invalid_cmd = 8'h0;
flash_cmd flash_cmd_i(
  .clock(clock),
  .valid(in_psel && !in_penable),
  .cmd(in_pwrite ? invalid_cmd : 8'h03),
  .addr({8'b0, in_paddr[23:2], 2'b0}),
  .data(data)
);
assign spi_sck    = 1'b0;
assign spi_ss     = 8'b0;
assign spi_mosi   = 1'b1;
assign spi_irq_out= 1'b0;
assign in_pslverr = 1'b0;
assign in_pready  = in_penable && in_psel && !in_pwrite;
assign in_prdata  = data[31:0];

`else

wire is_flash = (in_paddr >= flash_addr_start) && (in_paddr <= flash_addr_end);
wire flash_write_err = is_flash && in_psel && in_penable && in_pwrite;
localparam S_IDLE       = 4'd0;
localparam S_SET_DIV    = 4'd1;
localparam S_SET_SS     = 4'd2;
localparam S_SET_TX1    = 4'd3;
localparam S_SET_TX0    = 4'd4;
localparam S_SET_CTRL   = 4'd5;
localparam S_READ_CTRL  = 4'd6;
localparam S_WAIT_ACK   = 4'd7;
localparam S_READ_RX0   = 4'd8;
localparam S_DONE       = 4'd9;

reg [3:0] state;
reg [31:0] flash_data;

wire wb_ack;
wire wb_err_o;
wire [31:0] wb_dat_o;

always @(posedge clock) begin
  if (reset) begin
    state <= S_IDLE;
    flash_data <= 32'b0;
  end else begin
    case (state)
      S_IDLE: begin
          if (in_psel && in_penable && is_flash && !in_pwrite) 
            state <= S_SET_DIV;
        end
      S_SET_DIV:   if (wb_ack) state <= S_SET_SS;
      S_SET_SS:    if (wb_ack) state <= S_SET_TX1;
      S_SET_TX1:   if (wb_ack) state <= S_SET_TX0;
      S_SET_TX0:   if (wb_ack) state <= S_SET_CTRL;
      S_SET_CTRL:  if (wb_ack) state <= S_READ_CTRL;
      S_READ_CTRL: begin
          if (wb_ack) begin
            if (wb_dat_o[8] == 1'b0) // 检查 GO_BSY是否清零
              state <= S_READ_RX0;
            else
              state <= S_WAIT_ACK;
          end
        end
        S_WAIT_ACK:  state <= S_READ_CTRL;
        S_READ_RX0: begin
          if (wb_ack) begin
            flash_data <= {wb_dat_o[7:0], wb_dat_o[15:8], wb_dat_o[23:16], wb_dat_o[31:24]};
            state <= S_DONE;
          end
        end
        S_DONE:      state <= S_IDLE;
        default:     state <= S_IDLE;
    endcase
  end
end

// FLASH 控制
wire xip_active = (state != S_IDLE);

reg [4:0]  xip_wb_adr;
reg [31:0] xip_wb_dat;
reg        xip_wb_we;
reg        xip_wb_stb;
always @(*) begin
  xip_wb_adr = 5'h0;
  xip_wb_dat = 32'h0;
  xip_wb_we  = 1'b0;
  xip_wb_stb = 1'b0;
  case (state)
    S_SET_DIV: begin
      xip_wb_adr = 5'h14;         // SPI_DIV
      xip_wb_dat = 32'h00000004;
      xip_wb_we  = 1'b1;
      xip_wb_stb = 1'b1;
    end
    S_SET_SS: begin
      xip_wb_adr = 5'h18;         // SPI_SS
      xip_wb_dat = 32'h00000001;
      xip_wb_we  = 1'b1;
      xip_wb_stb = 1'b1;
    end
    S_SET_TX1: begin
      xip_wb_adr = 5'h04;         // SPI_TX_1
      // 0x03 读指令
      xip_wb_dat = {8'h03, in_paddr[23:0]}; 
      xip_wb_we  = 1'b1;
      xip_wb_stb = 1'b1;
    end
    S_SET_TX0: begin
      xip_wb_adr = 5'h00;         // SPI_TX_0
      xip_wb_dat = 32'h00000000;
      xip_wb_we  = 1'b1;
      xip_wb_stb = 1'b1;
    end
    S_SET_CTRL: begin
      xip_wb_adr = 5'h10;         // SPI_CTRL
      // CTRL_ASS(0x2000) | CTRL_TX_NEG(0x0400) | CTRL_GO_BSY(0x0100) | 64(0x0040) = 0x2540
      xip_wb_dat = 32'h00002540;  
      xip_wb_we  = 1'b1;
      xip_wb_stb = 1'b1;
    end
    S_READ_CTRL: begin
      xip_wb_adr = 5'h10;         // 读 SPI_CTRL
      xip_wb_we  = 1'b0;
      xip_wb_stb = 1'b1;
    end
    S_READ_RX0: begin
      xip_wb_adr = 5'h00;         // 读 SPI_RX_0
      xip_wb_we  = 1'b0;
      xip_wb_stb = 1'b1;
    end
    default :begin end
      
  endcase
end

wire [4:0]  wb_adr_i = xip_active ? xip_wb_adr : in_paddr[4:0];
wire [31:0] wb_dat_i = xip_active ? xip_wb_dat : in_pwdata;
wire [3:0]  wb_sel_i = xip_active ? 4'hf       : in_pstrb;
wire        wb_we_i  = xip_active ? xip_wb_we  : in_pwrite;
wire        wb_stb_i = xip_active ? xip_wb_stb : in_psel;
wire        wb_cyc_i = xip_active ? xip_wb_stb : in_penable;

// 将结果回复给外部 APB 总线
// 处于 XIP 模式且完成读操作，或产生违规写时，反馈 pready
assign in_pready  = is_flash ? (flash_write_err ? 1'b1 : (state == S_DONE)) : wb_ack;
assign in_prdata  = is_flash ? flash_data : wb_dat_o;
assign in_pslverr = is_flash ? flash_write_err : wb_err_o;


// spi_top u0_spi_top (
//   .wb_clk_i(clock),
//   .wb_rst_i(reset),
//   .wb_adr_i(in_paddr[4:0]),
//   .wb_dat_i(in_pwdata),
//   .wb_dat_o(in_prdata),
//   .wb_sel_i(in_pstrb),
//   .wb_we_i (in_pwrite),
//   .wb_stb_i(in_psel),
//   .wb_cyc_i(in_penable),
//   .wb_ack_o(in_pready),
//   .wb_err_o(in_pslverr),
//   .wb_int_o(spi_irq_out),

//   .ss_pad_o(spi_ss),
//   .sclk_pad_o(spi_sck),
//   .mosi_pad_o(spi_mosi),
//   .miso_pad_i(spi_miso)
// );
spi_top u0_spi_top (
    .wb_clk_i(clock),
    .wb_rst_i(reset),
    .wb_adr_i(wb_adr_i),
    .wb_dat_i(wb_dat_i),
    .wb_dat_o(wb_dat_o),
    .wb_sel_i(wb_sel_i),
    .wb_we_i (wb_we_i),
    .wb_stb_i(wb_stb_i),
    .wb_cyc_i(wb_cyc_i),
    .wb_ack_o(wb_ack),
    .wb_err_o(wb_err_o),
    .wb_int_o(spi_irq_out),

    .ss_pad_o(spi_ss),
    .sclk_pad_o(spi_sck),
    .mosi_pad_o(spi_mosi),
    .miso_pad_i(spi_miso)
  );

`endif // FAST_FLASH

endmodule
