// ============================================================================
//  bt_uart.v  -  Modulo Bluetooth serie (HC-05 / HC-06 / HM-10), 8N1
//  RX: cada caracter recibido se entrega en rx_data/rx_valid. El control lo trata
//      como si fuera una tecla (digitos de la clave, '*' borra, '#' cierra).
//  TX: envia mensajes de estado cuando msg_go se pulsa (msg_id 1..6) + CR LF.
//  Conexion: modulo TXD -> bt_rx (FPGA), modulo RXD <- bt_tx (FPGA), GND comun.
// ============================================================================

// ---------------------------------------------------------------------------
module uart_rx #(
    parameter CLK_HZ = 50_000_000,
    parameter BAUD   = 9600
)(
    input  wire       clk,
    input  wire       rst,
    input  wire       rx,
    output reg        valid,
    output reg  [7:0] data
);
    localparam DIV = CLK_HZ / BAUD;

    reg [15:0] cnt;
    reg [3:0]  bitn;
    reg [7:0]  sh;
    reg        busy, s1, s2;

    always @(posedge clk) begin
        s1    <= rx;
        s2    <= s1;
        valid <= 1'b0;
        if (rst) begin
            busy <= 1'b0; cnt <= 16'd0; bitn <= 4'd0; sh <= 8'd0; data <= 8'd0;
        end else if (!busy) begin
            if (!s2) begin            // flanco de bajada: bit de inicio
                busy <= 1'b1;
                cnt  <= DIV/2;
                bitn <= 4'd0;
            end
        end else begin
            if (cnt == 16'd0) begin
                cnt <= DIV - 1;
                if (bitn == 4'd0) begin            // mitad del bit de inicio
                    if (s2) busy <= 1'b0;          // falso inicio
                    else    bitn <= 4'd1;
                end else if (bitn <= 4'd8) begin   // 8 bits de datos, LSB primero
                    sh   <= {s2, sh[7:1]};
                    bitn <= bitn + 4'd1;
                end else begin                     // bit de parada
                    busy  <= 1'b0;
                    valid <= s2;
                    data  <= sh;
                end
            end else begin
                cnt <= cnt - 16'd1;
            end
        end
    end
endmodule

// ---------------------------------------------------------------------------
module uart_tx #(
    parameter CLK_HZ = 50_000_000,
    parameter BAUD   = 9600
)(
    input  wire       clk,
    input  wire       rst,
    input  wire       start,
    input  wire [7:0] data,
    output reg        tx,
    output reg        busy
);
    localparam DIV = CLK_HZ / BAUD;

    reg [15:0] cnt;
    reg [3:0]  bitn;
    reg [9:0]  sh;

    always @(posedge clk) begin
        if (rst) begin
            tx <= 1'b1; busy <= 1'b0; cnt <= 16'd0; bitn <= 4'd0; sh <= 10'h3FF;
        end else if (!busy) begin
            tx <= 1'b1;
            if (start) begin
                sh   <= {1'b1, data, 1'b0};
                busy <= 1'b1;
                bitn <= 4'd0;
                cnt  <= DIV - 1;
                tx   <= 1'b0;             // bit de inicio
            end
        end else begin
            if (cnt == 16'd0) begin
                cnt <= DIV - 1;
                if (bitn == 4'd9) begin
                    busy <= 1'b0;
                    tx   <= 1'b1;
                end else begin
                    bitn <= bitn + 4'd1;
                    tx   <= sh[bitn + 4'd1];
                end
            end else begin
                cnt <= cnt - 16'd1;
            end
        end
    end
endmodule

// ---------------------------------------------------------------------------
module bt_uart #(
    parameter CLK_HZ = 50_000_000,
    parameter BAUD   = 9600
)(
    input  wire       clk,
    input  wire       rst,
    input  wire       bt_rx,
    output wire       bt_tx,
    output wire       rx_valid,
    output wire [7:0] rx_data,
    input  wire       msg_go,
    input  wire [2:0] msg_id
);
    uart_rx #(.CLK_HZ(CLK_HZ), .BAUD(BAUD)) u_rx (
        .clk(clk), .rst(rst), .rx(bt_rx), .valid(rx_valid), .data(rx_data)
    );

    reg        tx_start;
    reg  [7:0] tx_data;
    wire       tx_busy;

    uart_tx #(.CLK_HZ(CLK_HZ), .BAUD(BAUD)) u_tx (
        .clk(clk), .rst(rst), .start(tx_start), .data(tx_data), .tx(bt_tx), .busy(tx_busy)
    );

    // ---- Mensajes (16 caracteres con relleno; se envian solo "len" + CR LF) ----
    function [4:0] mlen;
        input [2:0] id;
        begin
            case (id)
                3'd1:    mlen = 5'd7;    // ABIERTO
                3'd2:    mlen = 5'd7;    // CERRADO
                3'd3:    mlen = 5'd8;    // DENEGADO
                3'd4:    mlen = 5'd13;   // ALERTA PUERTA
                3'd5:    mlen = 5'd9;    // BLOQUEADO
                3'd6:    mlen = 5'd16;   // TARJETA INVALIDA
                default: mlen = 5'd0;
            endcase
        end
    endfunction

    function [127:0] mstr;
        input [2:0] id;
        begin
            case (id)
                3'd1:    mstr = "ABIERTO         ";
                3'd2:    mstr = "CERRADO         ";
                3'd3:    mstr = "DENEGADO        ";
                3'd4:    mstr = "ALERTA PUERTA   ";
                3'd5:    mstr = "BLOQUEADO       ";
                3'd6:    mstr = "TARJETA INVALIDA";
                default: mstr = "                ";
            endcase
        end
    endfunction

    reg         sending;
    reg  [4:0]  idx, curlen;
    reg  [127:0] curstr;

    wire [7:0] chr = (idx < curlen)  ? curstr[{~idx[3:0], 3'b000} +: 8] :
                     (idx == curlen) ? 8'h0D : 8'h0A;

    always @(posedge clk) begin
        tx_start <= 1'b0;
        if (rst) begin
            sending <= 1'b0; idx <= 5'd0; curlen <= 5'd0; curstr <= 128'd0; tx_data <= 8'd0;
        end else begin
            if (msg_go && !sending && msg_id != 3'd0) begin
                sending <= 1'b1;
                idx     <= 5'd0;
                curlen  <= mlen(msg_id);
                curstr  <= mstr(msg_id);
            end else if (sending && !tx_busy && !tx_start) begin
                if (idx < curlen + 5'd2) begin
                    tx_data  <= chr;
                    tx_start <= 1'b1;
                    idx      <= idx + 5'd1;
                end else begin
                    sending <= 1'b0;
                end
            end
        end
    end
endmodule
